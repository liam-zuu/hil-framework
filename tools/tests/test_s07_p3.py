"""S07 P3 tool (tools/s07_p3.py): plan rows, schedules, the final-plan reader, the commanded phase, the reference."""
import csv
import hashlib
import io
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'rpi5'), str(ROOT / 'fwsim')]


@pytest.fixture
def p3():
    import s07_p3
    return s07_p3


def man(p3):
    gains = {o: dict(label=f'{o}_G1', gain_set_id=f'{o}/G1', sha256='0' * 64) for o in p3.OWNERS}
    return dict(mu=0.436, esp32_sha='f8bd538', h7_sha='5ccbd4a', pi_sha='030bea4', env=dict(p3.ENV), gains=gains,
                schedules={p3.schedule_name(f): 'x' for f in p3.FAULT_NAMES})


def test_plan_rows(p3):
    rows = p3.plan_rows(man(p3))
    assert len(rows) == 54 and len({r['id'] for r in rows}) == 54           # P3 section 1: 6 x 3 x 3
    assert all(r['seed'] == 1 and '--seed 1 ' in r['args'] for r in rows)
    ctrl = [r['controller'] for r in rows]
    assert ctrl == ['PID'] * 27 + ['LADRC'] * 27                            # one env change
    assert [r['owner'] for r in rows[::9]] == ['A-PID', 'B-PID', 'RQ2-INIT-PID', 'A-LADRC', 'B-LADRC',
                                                'RQ2-INIT-LADRC']
    assert [(r['task'], r['fault']) for r in rows[:4]] == [('O1-F02', 'imu_loss'), ('O1-F02', 'imu_delay'),
                                                           ('O1-F02', 'gyro_scale'), ('O1-F05', 'imu_loss')]
    assert rows[0]['id'] == 'P3-HIL-CD-A-PID_G1-F02-imu_loss-1'
    assert all(r['env'] == p3.ENV[r['controller']] for r in rows)
    assert '--faults ~/s07_p3/p3_gyro_scale.csv' in rows[2]['args']


def test_schedules_parse(p3):
    import fault_schedule
    for f in p3.FAULT_NAMES:
        rows = fault_schedule.parse(p3.schedule_text(f))
        assert [(r.fault, r.start_ms, r.end_ms) for r in rows] == [(f, 5000, 7000)]
    d = dict(fault_schedule.parse(p3.schedule_text('imu_delay'))[0].params)
    s = dict(fault_schedule.parse(p3.schedule_text('gyro_scale'))[0].params)
    assert d['d_ms'] == 100 and float(s['s']) == 0.3


def test_window_inside_every_command(p3):
    import o1_tasks
    for t in p3.TASKS:
        assert p3.END_MS < o1_tasks.task(t)[0] * 1000


def test_command_phase(p3):
    ph = {t: p3.command_phase(t) for t in p3.TASKS}
    for t, x in ph.items():
        assert 0 < x['progress_cmd'] < 1 and x['wz_min_rad_s'] <= x['wz_start_rad_s'] <= x['wz_max_rad_s']
    # the same 5 s cover more of the figure 8 at a higher speed (P3 section 2: phases differ between speeds)
    assert ph['O1-F02']['progress_cmd'] < ph['O1-F05']['progress_cmd'] < ph['O1-F08']['progress_cmd']


def write_final_plan(folder, sets, platform='hil'):
    cols = ['owner', 'gain_set_id', 'gain_file', 'gain_sha256']
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=cols, lineterminator='\n')
    w.writeheader()
    for o, s in sets.items():
        w.writerow(dict(owner=o, **s))
    raw = buf.getvalue().encode()
    (folder / 'ke_hoach.csv').write_bytes(raw)
    (folder / 's05_kiem_cuoi_plan.json').write_text(json.dumps(dict(
        platform=platform, trial=False, seed=7, ke_hoach_sha256=hashlib.sha256(raw).hexdigest(), sets=sets)))


def gain_file(tmp, name, ctrl):
    body = (dict(ctrl='PID', id=2, gains=dict(kp_xy=1.5, ki_xy=0.05, kp_wz=1.1, ki_wz=0.05, pos_kp=6.0, pos_ki=3.0,
                                              k_psi=1.0)) if ctrl == 'PID'
            else dict(ctrl='ADRC', id=10, gains=dict(omega_c_xy=12.0, omega_o_xy=28.0, omega_c_wz=70.0,
                                                     omega_o_wz=16.0, pos_kp=5.5, pos_ki=2.0, k_psi=0.8)))
    p = tmp / '05_DATA' / f'gain_{name}.json'
    p.parent.mkdir(exist_ok=True)
    p.write_text(json.dumps(body))
    return p


def test_load_sets(p3, tmp_path):
    import gain_line_check as glc
    sets = {}
    for o in p3.OWNERS:
        p = gain_file(tmp_path, o, p3.controller_of(o))
        glc.parse_gain_file(p.read_bytes(), str(p))
        sets[o] = dict(gain_set_id=f'{o}/G1', gain_file=f'05_DATA/{p.name}',
                       gain_sha256=hashlib.sha256(p.read_bytes()).hexdigest())
    run = tmp_path / 'kc'
    run.mkdir()
    write_final_plan(run, sets)
    info, got = p3.load_sets(run, tmp_path)
    assert sorted(got) == sorted(p3.OWNERS) and got['B-PID']['label'] == 'B-PID_G1'
    (tmp_path / '05_DATA' / 'gain_B-PID.json').write_text('{}')            # file changed after the final plan
    with pytest.raises(ValueError):
        p3.load_sets(run, tmp_path)
    write_final_plan(run, {**sets, 'B-PID': sets['A-PID']}, platform='real')
    with pytest.raises(ValueError):
        p3.read_final_plan(run)


def test_references(p3, tmp_path):
    cols = ['stage', 'platform', 'gain_set_id', 'trajectory', 'run_outcome', 'notes', 'results_dir',
            'gate_json_sha256', 'run_uid']
    rows = []

    def score_file(name, seed, outcome):
        d = tmp_path / '05_DATA' / name
        d.mkdir(parents=True)
        sc = dict(imu_noise=dict(seed=seed), completed='true', e_perp_max=0.05, plant=dict(mu=0.436),
                  gate_v3={c: dict(state=outcome, q=0.0) for c in p3.GATES})
        (d / 'score.json').write_text(json.dumps(sc))
        return f'05_DATA/{name}', hashlib.sha256((d / 'score.json').read_bytes()).hexdigest()

    for uid, seed, outcome, notes in (('r1', 2, 'dat', ''), ('r2', 1, 'hong_he_do', ''),
                                      ('r3', 1, 'khong_dat', p3.RETRO_FLAG), ('r4', 1, 'dat', ''),
                                      ('r5', 1, 'khong_dat', '')):
        d, sha = score_file(uid, seed, outcome)
        rows.append(dict(stage='final_hil', platform='HIL', gain_set_id='A-PID/G1', trajectory='O1-F05',
                         run_outcome=outcome, notes=notes, results_dir=d, gate_json_sha256=sha, run_uid=uid))
    ds = tmp_path / 'm7.csv'
    with ds.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    refs, skipped = p3.references(ds, tmp_path, {'A-PID/G1'})
    # r1 another repetition, r2 lost, r3 flagged: the first sample run of seed 1 is r4
    assert refs[('A-PID/G1', 'O1-F05')]['run_uid'] == 'r4' and not skipped
    assert refs[('A-PID/G1', 'O1-F05')]['g5_state'] == 'dat'
