"""S07 P4 on the recorded wire format. The edge-map fixture has a known clock offset."""
import binascii
import csv
import hashlib
import json
from pathlib import Path
import struct
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'rpi5')]
import fault_schedule
import protocol as P


@pytest.fixture
def p4():
    import s07_p4
    return s07_p4


RUN = 110
START, END = RUN + 3000, RUN + 7000


def reply(k, duty, rid=123, age=2):
    b = bytearray(P.encode_torques(duty, seq=k-age))
    struct.pack_into('<II', b, P.OFS_MISO_ID, rid, k-age)
    struct.pack_into('<H', b, P.OFS_MISO_CRC, binascii.crc_hqx(b[:8] + b[10:], 0xffff))
    return np.frombuffer(b, dtype=np.uint8)


@pytest.fixture(scope='module')
def frames():
    n = RUN + 8050
    mosi, miso = (np.empty((n, P.FRAME_SIZE), np.uint8) for _ in range(2))
    for k in range(n):
        fault = P.CMD_IBUS_OFF if START <= k < END else 0
        speed = int(k < START + 200)
        mosi[k] = np.frombuffer(P.encode_state([speed]*4 + [0]*6, run_id=123, seq=k,
                                    fault_flags=fault | P.CMD_SWA_ON), np.uint8)
        miso[k] = reply(k, [int(k < START+60)]*4) if k >= 2 else 0
    return mosi, miso


@pytest.fixture
def sample(frames):
    n = len(frames[0])
    send = np.arange(n, dtype=np.int64) * 1_000_000 + 5_000_000_000
    # ESP clock at the run_active edge (Pi step RUN+12).
    esp = np.arange(0, n, 10, dtype=np.int64) * 1000 + 80_000
    motor = np.ones(len(esp))
    motor[(esp >= 80_000+(START+60)*1000) & (esp < 80_000+(END+60)*1000)] = 0
    rows = dict(timestamp_us=esp, motor_on=motor, log_seq=np.arange(len(esp)))
    edge = dict(ok=True, edge_timestamp_us=80_000+(RUN+12)*1000, edge_step=RUN+12,
                period_s=0.001, u_t_s=0.002, reason='')
    return dict(mosi=frames[0].copy(), miso=frames[1].copy(), send=send, run=RUN,
                stop=RUN+8000, esp=rows, edge=edge, case='ibus_loss')


def test_held_zero_latency_and_motor_bracket(p4, sample):
    r = p4.measure(**sample)
    assert (r['t0_step'], r['t1_step'], r['L_ms']) == (START, START+60, 60)
    assert r['verdict'] == 'trong cận ước' and r['initial_ok']
    assert r['L_max_ms'] == pytest.approx(105 + 32*10/115.2 + 10)
    assert r['gap_after_t1_ms'] == 1
    assert r['motor_off_hi_us'] - r['motor_off_lo_us'] == 10_000
    assert r['motor_reenabled'] and r['plant_zero_step'] == START+200


@pytest.mark.parametrize('bad', ['age3', 'wrong_run', 'crc', 'repeated', 'future'])
def test_unusable_reply_cannot_end_latency(p4, sample, bad):
    k = START+59
    if bad == 'age3':
        # Increasing frame_no even for the old reply.
        sample['miso'][k-1] = reply(k-1, [1]*4, rid=7)
    if bad == 'repeated':
        sample['miso'][k-1] = reply(k-1, [1]*4, age=1)
    b = reply(k, [0]*4, rid=7 if bad == 'wrong_run' else 123,
              age={'age3': 3, 'future': -1}.get(bad, 2))
    if bad == 'crc':
        b[8] ^= 1
    sample['miso'][k] = b
    assert p4.measure(**sample)['t1_step'] == START+60


@pytest.mark.parametrize('where', ['inside', 'end'])
def test_sixty_ms_gap_is_insufficient(p4, sample, where):
    k = END-60 if where == 'end' else START+100
    sample['miso'][k+1:k+60] = sample['miso'][k]
    r = p4.measure(**sample)
    assert r['gap_after_t1_ms'] == 60 and r['verdict'] == 'không đủ quan sát'
    assert not r['valid'] and r['L_ms'] is None


def test_no_zero_in_window(p4, sample):
    sample['miso'][END-1] = reply(END-1, [1]*4)
    r = p4.measure(**sample)
    assert r['verdict'] == 'không về 0 trong cửa sổ' and r['valid']
    assert r['t1_step'] is None


def test_one_initial_duty_zero_invalidates_measurement(p4, sample):
    sample['miso'][START-50] = reply(START-50, [1, 0, 1, 1])
    r = p4.measure(**sample)
    assert not r['initial_ok'] and not r['valid'] and r['verdict'] == 'hỏng do hệ đo'


def test_above_estimate_is_a_valid_result(p4, sample):
    sample['miso'][START+199] = reply(START+199, [1]*4)
    r = p4.measure(**sample)
    assert r['L_ms'] == 200 and r['valid'] and r['verdict'] == 'vượt cận ước'


def test_baseline_without_bit_has_no_t0(p4, sample):
    sample['case'] = 'nen'
    sample['mosi'][:, P.OFS_FAULT] = P.CMD_SWA_ON
    for k in range(START, END):
        sample['miso'][k] = reply(k, [1]*4)
    r = p4.measure(**sample)
    assert r['t0_step'] is None and r['L_ms'] is None and r['baseline_zero_seen'] is False


def test_t0_is_the_sent_bit_and_latency_uses_timestamps(p4, sample):
    sample['mosi'][START, P.OFS_FAULT] = P.CMD_SWA_ON
    sample['send'][START+60] += 471_000
    r = p4.measure(**sample)
    assert (r['t0_step'], r['L_ms']) == (START+1, 59.471)
    assert not r['valid'] and not r['bit_window_ok']


def test_unobserved_end_without_zero_is_insufficient(p4, sample):
    k = END-70
    sample['miso'][k] = reply(k, [1]*4)
    sample['miso'][k+1:END] = sample['miso'][k]
    r = p4.measure(**sample)
    assert r['window_gap_ms'] == 70 and r['t1_step'] is None
    assert r['verdict'] == 'không đủ quan sát'


def test_map_run_uses_first_active_period_for_ibus_only(p4, sample, tmp_path, monkeypatch):
    mapper = p4.hil_edge_map
    fr = tmp_path/'frames.npz'
    np.savez(fr, manifest=json.dumps(dict(period_us=1000, lifecycle=dict(
        transitions=[dict(phase='RUN', step=RUN)]))), mosi=sample['mosi'], miso=sample['miso'])
    active = np.array([0, 1, 1, 0, 0, 1, 1])
    monkeypatch.setattr(mapper, 'read_esp_log', lambda _: dict(run_active=active, fw=['one boot']))
    def fit(duty, run, esp, period, frames):
        assert run == RUN and esp['fw'] == ['one boot']
        return dict(active=esp['run_active'].tolist())
    monkeypatch.setattr(mapper, 'map_edge', fit)
    assert mapper.map_run(str(fr), 'esp')['active'] == active.tolist()
    assert mapper.map_run(str(fr), 'esp', first_active_period=True)['active'] == active[:5].tolist()


def make_plan(p4, tmp_path, b_pair=False):
    records = []
    import gain_line_check as gain
    for family in ('A', 'B') if b_pair else ('A',):
        for ctrl, label in [('PID', 'PID'), ('ADRC', 'LADRC')]:
            path = tmp_path / f'{family}-{label}.json'
            path.write_text(json.dumps(dict(id=1, ctrl=ctrl, gains=dict.fromkeys(gain.NAMES[ctrl], 1))))
            records.append(dict(campaign=path.stem, gain_set_id=f'{path.stem}/G01',
                                gain_file=path.name, gain_sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    freeze = tmp_path / 'S05_freeze.csv'
    with freeze.open('w', newline='') as fh:
        writer = csv.DictWriter(fh, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    out = tmp_path / 'out'
    assert p4.main(['plan', '--freeze', str(freeze), '--out', str(out), '--esp32-sha', 'f8bd538',
                    '--h7-sha', '1234567', '--pi-sha', '5ccbd4a', '--env-pid', 'esp32-s3-devkitc-1',
                    '--env-ladrc', 'ladrc']) == 0
    return out


@pytest.mark.parametrize('b_pair', [False, True])
def test_plan_ids_order_and_loadable_schedule(p4, tmp_path, b_pair):
    out = make_plan(p4, tmp_path, b_pair)
    s = fault_schedule.load(str(out/'ibus_loss.csv'), 8000, 'plant', 'traction')
    assert [(r.id, r.fault, r.start_ms, r.end_ms) for r in s.rows] == [('IBUS-LOSS', 'ibus_loss', 3000, 7000)]
    rows = list(csv.DictReader((out/'p4_plan.csv').open(encoding='utf-8')))
    family = 'B' if b_pair else 'A'
    assert [r['id'] for r in rows] == [f'P4-HIL-CD-{family}-{c}-A-W1-{case}-{j}'
        for c in ['PID', 'LADRC'] for j in range(5) for case in ['nen', 'ibus_loss']]
    for r in rows:
        assert r['schedule_sha256'] == (s.sha256 if r['case'] == 'ibus_loss' else '')
        assert r['seed'] == r['id'][-1]


def test_cells_keep_first_valid_attempt_and_require_every_seed(p4, tmp_path):
    out = make_plan(p4, tmp_path)
    plan = p4.plan_rows(json.loads((out/'p4_manifest.json').read_text(encoding='utf-8')))
    attempts = {r['id']: [dict(attempt=1, valid=True, L_ms=60, verdict=p4.WITHIN)
                          if r['case'] == 'ibus_loss' else
                          dict(attempt=1, valid=True, L_ms=None, verdict=p4.NO_ZERO)] for r in plan}
    key = plan[1]['id']
    attempts[key] = [dict(attempt=1, valid=False), dict(attempt=2, valid=True, L_ms=200, verdict=p4.OVER),
                     dict(attempt=3, valid=True, L_ms=60, verdict=p4.WITHIN)]
    cell = p4.cell_results(plan, attempts)[1]
    assert cell['n_valid'] == 5 and cell['verdict'] == p4.OVER
    assert [r['counted'] for r in attempts[key]] == [False, True, False]
    attempts[key] = [dict(attempt=2, valid=True, L_ms=60, verdict=p4.WITHIN)]
    cell = p4.cell_results(plan, attempts)[1]
    assert cell['n_valid'] == 4 and cell['verdict'] == p4.MISSING and cell['missing_ids'] == key


def test_score_session_validates_fault_and_pre_run_gain(p4, sample, tmp_path, monkeypatch):
    """Real files, parser, fault_check, L50 and gain evidence. Only the known ESP/Pi clock is supplied."""
    out = make_plan(p4, tmp_path)
    man = json.loads((out/'p4_manifest.json').read_text(encoding='utf-8'))
    folder = tmp_path/'session'
    for sub in ('pi', 'frames', 'steps'):
        (folder/sub).mkdir(parents=True)
    row = p4.plan_rows(man)[1]
    name, n = row['id'], len(sample['mosi'])
    args = row['args']
    rec = dict(name=name, args=args, ssh_exit=0, h7_fw=[dict(sha='1234567', dirty=0, env='Debug')])
    (folder/'session.json').write_text(json.dumps(dict(runs=[rec], pi_git=['## HEAD', '5ccbd4a'])))
    (folder/'bench_summary.json').write_text(json.dumps([dict(name=name, h7=dict(stuck_rise=0, offon_rise=1))]))
    sched = fault_schedule.load(str(out/'ibus_loss.csv'), 8000, 'plant', 'traction')
    patcher = fault_schedule.FramePatcher(sched)
    true = sample['mosi'].copy()
    true[:, P.OFS_FAULT] = P.CMD_SWA_ON
    sent = true.copy()
    for k in range(n):
        if k == RUN:
            patcher.start(k)
        if k == RUN+8000:
            patcher.stop(k)
        sent[k] = np.frombuffer(patcher.patch(k, bytes(true[k])), dtype=np.uint8)
    fm = dict(step_first=0, step_last=n-1, steps=n, run_id=123, period_us=1000, id_confirmed=True,
              swa_mode='arm', stop_reason='completed', swa_tail_complete=True, imu_source='plant',
              imu_noise=dict(model='replay', rate_hz=20, seed=0), enc_ripple=dict(seed=0),
              faults=patcher.summary(n-1), miso_check=dict(checked=n-2, crc_bad=0, empty=0),
              lifecycle=dict(outcome='completed', transitions=[dict(step=k, phase=p) for k, p in
                      [(0, 'ARM'), (RUN, 'RUN'), (RUN+8000, 'STOPPING'), (n-1, 'END')]]))
    np.savez(folder/'frames'/f'{name}_frames.npz', manifest=json.dumps(fm), mosi=sent,
             miso=sample['miso'], mosi_true=true, t_send_ns=sample['send'])
    steps = folder/'steps'/f'{name}_steps.csv'
    steps.write_text('step,miss\n' + ''.join(f'{k},0\n' for k in range(n)))
    Path(str(steps)+'.json').write_text(json.dumps(dict(argv=['run_hil.py',
        *args.replace('~/', '/home/pi/').split(), '--finite-run', '--frame-log', f'{name}_frames.npz'],
        rows=n, lost_or_torn=0, overflow=0)))
    esp = folder/'pi'/f'{name}.csv'
    with esp.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=[*p4.c7.ESP_COLS, 'motor_on'])
        w.writeheader()
        for i, ts in enumerate(sample['esp']['timestamp_us']):
            d = dict.fromkeys(p4.c7.ESP_COLS, 0)
            on = int(i >= 2 and sample['esp']['motor_on'][i])
            w.writerow(dict(d, motor_on=on, timestamp_us=ts, run_active=int(i >= 13 and on), log_seq=i))
    events = Path(str(esp)+'.events.txt')
    head = '#fw,sha=f8bd5383a55b,dirty=0,env=esp32-s3-devkitc-1\n'
    gains = ','.join(f'{k}={v}' for k, v in man['gains']['PID']['content']['gains'].items())
    gain = f'#gain,id=1,ctrl=PID,applied_n=1,{gains},first_seq=2,boot=abcdef,line_drop=0\n'
    events.write_text(head + gain)
    monkeypatch.setattr(p4.hil_edge_map, 'map_run', lambda *args, **kwargs: sample['edge'])
    dest = tmp_path/'score'
    argv = ['score', '--plan', str(out/'p4_plan.csv'), '--manifest', str(out/'p4_manifest.json'),
            '--session', str(folder), '--out', str(dest)]
    assert p4.main(argv) == 3
    def result():
        with (dest/'p4_runs.csv').open(encoding='utf-8') as f:
            return next(csv.DictReader(f))
    r = result()
    assert r['valid'] == 'True', r['reason']
    assert r['L_ms'] == '60.0' and r['fault_check_ok'] == 'True' and r['counted'] == 'True'
    events.write_text(head + gain.replace('applied_n=1', 'applied_n=0'))
    assert p4.main(argv) == 3
    assert result()['valid'] == 'False' and '#gain' in result()['reason']
