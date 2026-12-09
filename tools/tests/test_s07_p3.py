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
    assert all(0 < x['progress_cmd_danh_dinh'] < 1 for x in ph.values())
    # the same 5 s cover more of the figure 8 at a higher speed (P3 section 2: phases differ between speeds)
    assert (ph['O1-F02']['progress_cmd_danh_dinh'] < ph['O1-F05']['progress_cmd_danh_dinh']
            < ph['O1-F08']['progress_cmd_danh_dinh'])


def test_wz_phase_reads_mosi(p3):
    import numpy as np
    import protocol as P
    mosi = np.stack([np.frombuffer(P.encode_state([0] * 10, traj_ref=[0.0, 0.0, 0.5 if k < 20 else -1.0], seq=k),
                                   np.uint8) for k in range(40)])
    w = p3.wz_phase(mosi, 10, 30)
    assert w['wz_cmd_fault_rad_s'] == pytest.approx(0.5, abs=1e-3)
    assert w['wz_cmd_min_rad_s'] == pytest.approx(-1.0, abs=1e-3) and w['wz_cmd_max_rad_s'] == pytest.approx(0.5, abs=1e-3)


def test_initial_state(p3):
    import numpy as np
    esp = dict(timestamp_us=np.array([0., 10., 20., 30.]), wz_src=np.array([1., 1., 0., 0.]),
               g_valid=np.array([1., 1., 0., 0.]), slip_flag=np.zeros(4), ws_flag=np.zeros(4))
    assert p3.initial_state(esp, 15)['trang_thai_dau'] == 'như dự kiến'
    s = p3.initial_state(esp, 25)                       # wz already from the encoders before the fault
    assert s['trang_thai_dau'] == 'trạng thái đầu khác' and s['wz_src_truoc_bom'] == 0


def test_run_config_defaults(p3):
    """Explicit --ground traction --mu 0.436 and the params.py defaults give the same configuration (S7P3-1)."""
    blob = '724f83e31aca635a5678dbee7ccebc8a43924a45'      # params.py of the L202 plant (P2 run11 frame manifest)
    if p3.params_defaults(blob) == (None, None):
        pytest.skip('params.py blob not in this repo')
    fm = dict(plant='MecanumPlant', plant_src=dict(params_py=blob), imu_noise=dict(seed=1), enc_ripple=dict(seed=1),
              swa_mode='arm', imu_source='plant')
    explicit = p3.run_config(fm, '--o1 O1-F05 --seed 1 --imu-noise 20 --ground traction --mu 0.436 --swa arm')
    default = p3.run_config(fm, '--o1 O1-F05 --seed 1 --swa arm')
    assert explicit == default and explicit['ground'] == 'traction' and explicit['mu'] == 0.436
    assert p3.run_config(fm, '--o1 O1-F05 --seed 1 --mu 0.3 --swa arm') != default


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
        # S7P3-4: an initial set written relative to M7_dataset (s05_kiem_cuoi_plan parse_init keeps it as given)
        name = f'../{p.name}' if o.startswith('RQ2') else f'05_DATA/{p.name}'
        sets[o] = dict(gain_set_id=f'{o}/G1', gain_file=name,
                       gain_sha256=hashlib.sha256(p.read_bytes()).hexdigest())
    run = tmp_path / 'kc'
    run.mkdir()
    write_final_plan(run, sets)
    ds_dir = tmp_path / '05_DATA' / 'M7_dataset'
    info, got = p3.load_sets(run, tmp_path, ds_dir)
    assert sorted(got) == sorted(p3.OWNERS) and got['B-PID']['label'] == 'B-PID_G1'
    (tmp_path / '05_DATA' / 'gain_B-PID.json').write_text('{}')            # file changed after the final plan
    with pytest.raises(ValueError):
        p3.load_sets(run, tmp_path, ds_dir)
    write_final_plan(run, {**sets, 'B-PID': sets['A-PID']}, platform='real')
    with pytest.raises(ValueError):
        p3.read_final_plan(run)


def test_references(p3, tmp_path):
    cols = ['stage', 'platform', 'gain_set_id', 'trajectory', 'run_outcome', p3.RETRO_FLAG, 'results_dir',
            'gate_json_sha256', 'run_uid']
    rows = []

    def add(uid, cell, seed, outcome, retro=''):
        d = tmp_path / '05_DATA' / uid
        d.mkdir(parents=True)
        sc = dict(imu_noise=dict(seed=seed), completed='true', e_perp_max=0.05, frame_log='x_frames.npz',
                  gate_v3={c: dict(state=outcome, q=0.0) for c in p3.GATES})
        (d / 'diem.json').write_text(json.dumps(sc))              # any name (rq3_log.h0_file)
        rows.append(dict(stage='final_hil', platform='HIL', gain_set_id=cell[0], trajectory=cell[1],
                         run_outcome=outcome, results_dir=f'05_DATA/{uid}', run_uid=uid, **{p3.RETRO_FLAG: retro},
                         gate_json_sha256=hashlib.sha256((d / 'diem.json').read_bytes()).hexdigest()))

    a, b, c, e = ('S/1', 'O1-F05'), ('S/1', 'O1-F02'), ('S/1', 'O1-F08'), ('T/1', 'O1-F05')
    add('a1', a, 1, 'hong_he_do')
    add('a2', a, 1, 'khong_dat', retro='1')           # flagged by rq3_log: out of the sample
    add('a3', a, 1, 'dat')                            # fills repetition 1 (lost run before it replaced)
    add('a4', a, 2, 'dat')
    add('b1', b, 2, 'dat')                            # first valid run of the cell has seed 2: not repetition 1
    add('b2', b, 1, 'dat')
    for i in range(3):
        add(f'c{i}', c, 1, 'hong_he_do')              # three lost runs in a row: the cell stopped
    add('c9', c, 1, 'dat')
    add('e1', e, 1, 'dat')                            # another gain set
    ds = tmp_path / '05_DATA' / 'M7_dataset' / 'm7.csv'
    ds.parent.mkdir(parents=True)
    with ds.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    refs = p3.references(ds, tmp_path, {'S/1'})
    assert refs[a]['run_uid'] == 'a3' and refs[a]['status'] == 'có' and refs[a]['g5_state'] == 'dat'
    assert refs[b]['run_uid'] == 'b1' and refs[b]['status'].startswith('seed')
    assert refs[c]['status'] == p3.MISSING and e not in refs


def test_initial_state_outside_the_mapping_bound(p3):
    import numpy as np
    esp = dict(timestamp_us=np.array([990., 998., 1003., 1010.]), wz_src=np.ones(4), g_valid=np.ones(4),
               slip_flag=np.array([0., 0., 1., 1.]), ws_flag=np.zeros(4))
    assert p3.initial_state(esp, 1005, 0)['trang_thai_dau'] == 'trạng thái đầu khác'
    # S7P3-R2-3, R3-2: 998 is surely before the fault; the flag rises at 1003, within the bound: not decided
    assert p3.initial_state(esp, 1005, 5)['trang_thai_dau'].startswith('chưa kết luận')
    assert p3.initial_state(esp, 1020, 5)['trang_thai_dau'] == 'trạng thái đầu khác'
    quiet = dict(esp, slip_flag=np.zeros(4))
    assert p3.initial_state(quiet, 1005, 5)['trang_thai_dau'] == 'như dự kiến'


def test_session_ref(p3, tmp_path):
    run = tmp_path / 'run'
    (run / 'luot' / 'X').mkdir(parents=True)
    (tmp_path / 'other').mkdir()
    assert p3.session_ref(run / 'luot' / 'X', run.resolve()) == 'luot/X'
    assert Path(p3.session_ref(tmp_path / 'other', run.resolve())).is_absolute()


def test_reference_config_reads_only_the_run_folder(p3, tmp_path):
    """S7P3-R2-1: a backup copy of the session in a sub-folder is never read; no session -> None."""
    import shutil
    src = Path(r'D:/CLAUDE_THESIS/05_DATA/results/S05/B-LADRC_HIL/2026-12-07_h2/B-LADRC_GA3_l1_O1-F08')
    if not src.exists():
        pytest.skip('no B candidate run folder here')
    d = tmp_path / 'run'
    (d / 'frames').mkdir(parents=True)
    shutil.copy(src / 'frames' / 'f08_frames.npz', d / 'frames')
    shutil.copy(src / 'session.json', d)
    sc = dict(frame_log='f08_frames.npz')
    base = p3.reference_config(d, sc)
    assert base is not None and base['mu'] == 0.436
    bak = d / 'zz_backup'
    bak.mkdir()
    sess = json.loads((src / 'session.json').read_text(encoding='utf-8'))
    sess['runs'][0]['args'] += ' --mu 0.3'
    (bak / 'session.json').write_text(json.dumps(sess), encoding='utf-8')
    assert p3.reference_config(d, sc) == base
    (d / 'session.json').unlink()
    assert p3.reference_config(d, sc) is None
