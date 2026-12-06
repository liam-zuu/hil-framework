"""Offline P1 examples. Times below are exact firmware ticks, in microseconds."""
import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


@pytest.fixture
def p1():
    import s07_p1
    return s07_p1


def log():
    t = np.arange(0, 6510, 10)
    ones = np.ones(len(t), dtype=int)
    zeros = ones * 0
    return dict(us=t * 1000, tick=t // 10, wz_src=ones.copy(), g_valid=ones.copy(),
                age_g_ms=t % 50, gyro_n=t // 50, slip_eval=ones.copy(), r=zeros.copy(),
                slip_flag=zeros.copy(), ws_eval=ones.copy(), ws_res=zeros.copy(),
                ws_th=ones.copy(), ws_flag=zeros.copy())


def evaluate(p1, data, **kwargs):
    return p1.evaluate(data, origin_us=0, **kwargs)


def test_source_age_exact_tick(p1):
    d = log()
    d['age_g_ms'][301:321] = np.arange(10, 201, 10)
    d['g_valid'][313:321] = 0
    d['wz_src'][313:326] = 0
    row = evaluate(p1, d)
    assert row['src_rule'] == 'khớp'
    assert (row['src_tc_ms'], row['src_event_ms'], row['src_L_ms'], row['src_L_max_ms']) == (3000, 3130, 130, 135)
    assert row['src_off_ticks'] == [326] and row['src_recovery_ms'] == []


def test_slip_one_tick_early(p1):
    d = log()
    d['r'][300:350] = 1
    d['slip_flag'][319:370] = 1
    row = evaluate(p1, d)
    assert row['slip_rule'] == 'không khớp'
    assert row['slip_unexpected_ticks'] == [319]
    assert row['slip_missing_ticks'] == [320]


def test_observed_edge_without_prediction(p1):
    d = log()
    d['ws_flag'][351:411] = 1
    row = evaluate(p1, d)
    assert row['ws_rule'] == 'không khớp' and row['ws_unexpected_ticks'] == [351]


def test_missing_log_line_local_to_edge(p1):
    d = log()
    d['ws_res'][300:360] = 3
    d['ws_flag'][321:380] = 1
    assert evaluate(p1, d)['ws_rule'] == 'không khớp'
    assert evaluate(p1, {k: np.delete(v, 319) for k, v in d.items()})['ws_rule'] == 'khớp'
    assert evaluate(p1, {k: np.delete(v, 219) for k, v in d.items()})['ws_rule'] == 'không khớp'


def test_hold_before_replay_unknown(p1):
    d = log()
    d['ws_res'][:60] = 3
    d['ws_flag'][12:80] = 1
    row = evaluate(p1, d, pre=dict(ws_eval=1, ws_res=3, ws_th=1, ws_flag=0))
    assert row['ws_rule'] == 'chưa xác định' and row['ws_unknown_ticks'] == [12]


@pytest.mark.parametrize('start,expected', [(492, 'phát hiện muộn'), (501, 'sau bơm')])
def test_late_hold_origin(p1, start, expected):
    d = log()
    d['ws_res'][start:start + 40] = 3
    d['ws_flag'][start + 20:start + 60] = 1
    row = evaluate(p1, d)
    assert row['ws_detection'] == expected
    assert row['ws_rule'] == 'khớp' and row['ws_tc_ms'] == start * 10


def test_recovery_alone_is_not_detection(p1):
    d = log()
    d['wz_src'][:510] = 0
    row = evaluate(p1, d)
    assert row['src_detection'] == 'không phát hiện' and row['src_recovery_ms'] == [5100]
    assert row['initial_state'] == 'trạng thái đầu khác'


def test_slip_class_reset_between_gyro_samples(p1):
    d = log()
    d['r'][300:] = 1
    d['slip_eval'][309:311] = 0
    d['slip_flag'][335:] = 1
    assert evaluate(p1, d)['slip_rule'] == 'khớp'


def test_slip_band_and_new_report_only(p1):
    d = log()
    d['r'][300:380] = 1
    d['r'][307] = .06  # retained class between reports
    d['r'][315] = .06  # new report inside the hysteresis band clears the upper hold
    d['slip_flag'][340:400] = 1
    assert evaluate(p1, d)['slip_rule'] == 'khớp'


def test_quantized_reports_and_equal_alternatives(p1):
    t = np.arange(0, 6, .05)
    reports = dict(t=t, gz_true=np.ones(len(t)), gz_sent=np.full(len(t), .95))
    us = np.rint(t * 1e6)
    d = dict(us=us, gyro_n=np.arange(1, len(t) + 1), bias_gz=t*0)
    for observed, arrival in ((.95, 'tới'), (1., 'không tới')):
        d['gz'] = np.full(len(t), float(format(p1.view_gz(observed), '.6g')))
        assert p1.fws_arrival('gyro_s005', d, reports, {}) == arrival
    reports['gz_sent'][:] = 1
    assert p1.fws_arrival('gyro_s005', d, reports, {}) == 'không phân biệt được'


def test_coverage_and_missing_columns(p1):
    d = log()
    del d['ws_eval'], d['slip_eval']
    row = evaluate(p1, d)
    assert row['covered'] and row['src_rule'] == 'khớp'
    assert row['ws_rule'] == row['slip_rule'] == 'không kiểm được'
    assert not evaluate(p1, {k: v[:570] for k, v in d.items()})['covered']
    assert evaluate(p1, {k: v[:600] for k, v in d.items()}, tick_period_us=10000)['covered']
    missing_window = (d['us'] < 2000000) | (d['us'] >= 6000000)
    assert not evaluate(p1, {k: v[missing_window] for k, v in d.items()})['covered']


def test_mapping_uncertainty_at_window_and_latency_bound(p1):
    d = log()
    d['ws_res'][481:550] = 2
    d['ws_flag'][501:570] = 1
    row = evaluate(p1, d, uncertainty_ms=15)
    assert row['ws_detection'] == 'chưa kết luận'
    assert row['ws_bound'] == 'chưa kết luận' and row['ws_rule'] == 'khớp'


SCHEDULES = dict(enc_FL='enc_loss,FL,3000,5000,', imu_loss='imu_loss,imu,3000,5000,',
                 imu_delay100='imu_delay,imu,3000,5000,d_ms=100', gyro_s005='gyro_scale,gz,3000,5000,s=0.05',
                 gyro_s03='gyro_scale,gz,3000,5000,s=0.3')


def plan_files(p1, root, platform='FWS', campaigns=('A',)):
    freeze = root / 'S05_freeze.csv'
    with freeze.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['campaign', 'gain_set_id', 'gain_file', 'gain_sha256'])
        for prefix in campaigns:
            for ctrl in ('PID', 'LADRC'):
                names = ('kp_xy ki_xy kp_wz ki_wz' if ctrl == 'PID' else 'omega_c_xy omega_o_xy omega_c_wz omega_o_wz')
                label = f'{prefix}-{ctrl}'
                raw = json.dumps(dict(id=2, ctrl='PID' if ctrl == 'PID' else 'ADRC',
                                      gains=dict.fromkeys((names + ' pos_kp pos_ki k_psi').split(), 1))).encode()
                gain = root / (label + '.json')
                gain.write_bytes(raw)
                w.writerow([label, label + '/G02', gain, hashlib.sha256(raw).hexdigest()])
    for name, body in SCHEDULES.items():
        (root / (name + '.csv')).write_bytes(('# hil-fault-schedule v1\r\nid,fault,target,start_ms,end_ms,params\r\n'
                                              + 'X,' + body + '\r\n').encode())
    args = ['plan', '--platform', platform, '--freeze', str(freeze), '--schedules', str(root), '--out', str(root),
            '--esp32-sha', 'f8bd538', '--h7-sha', 'abcdef1', '--pi-sha', '5ccbd4a',
            '--env-pid', 'esp32-s3-devkitc-1', '--env-ladrc', 'ladrc']
    assert p1.main(args) == 0
    with (root / 'p1_plan.csv').open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def test_plan_order_seed_sha(p1, tmp_path, capsys):
    rows = plan_files(p1, tmp_path, 'HIL', ('A', 'B'))
    assert len(set(r['id'] for r in rows)) == len(rows) == 60
    assert [r['case'] for r in rows[:6]] == ['base', *SCHEDULES]
    assert rows[0]['id'] == 'P1-HIL-CD-B-PID-A-W1-base-0'
    for r in rows:
        assert r['seed'] == r['j'] and r['gain_set_id'].startswith('B-')
        if r['case'] != 'base':
            raw = Path(r['schedule_file']).read_bytes().replace(b'\r\n', b'\n')
            assert hashlib.sha256(raw).hexdigest() == r['schedule_sha256']
    out = capsys.readouterr().out
    assert out.count('--run ') == 60 and '--swa arm' in out and '--mu 0.436' in out


def test_retry_replaces_only_invalid_and_missing_cell(p1, tmp_path):
    rows = plan_files(p1, tmp_path)
    chosen = [r for r in rows if (r['controller'], r['case']) == ('PID', 'base')]
    records = []
    for r in chosen:
        data = evaluate(p1, log())
        records.append(dict(r, **data, attempt=1, valid=r['j'] != '0', arrival='không áp dụng',
                            motor_disabled_inside=0))
    cells, code = p1.summarize(chosen, records)
    assert code == 3 and cells[0]['n_valid'] == 4
    records.append(dict(records[0], attempt=2, valid=True))
    cells, code = p1.summarize(chosen, records)
    assert code == 0 and all(c['n_valid'] == 5 for c in cells)
    assert records[0]['valid'] is False and len(records) == 6


def test_hil_session_retry_l50_motor_and_gain(p1, tmp_path, monkeypatch):
    rows = plan_files(p1, tmp_path, 'HIL')
    r = rows[0]
    session = tmp_path / 'session'
    (session / 'pi').mkdir(parents=True)
    (session / 'frames').mkdir()
    attempts, summaries = [], []
    fw = dict(sha='f8bd5383a55b', dirty=0, env='esp32-s3-devkitc-1')
    for j, suffix in enumerate(('', '_r2')):
        name = r['id'] + suffix
        args = '--test A-W1 --seed 0 --imu-noise 20 --ground traction --mu 0.436 --swa arm'
        attempts.append(dict(name=name, args=args, esp32_fw=[fw], h7_fw=[dict(sha='abcdef123456')]))
        summaries.append(dict(name=name, clean=False, frames=dict(miso_crc_bad=0, empty_in_run=0),
                              h7=dict(stuck_rise=1-j), esp32=dict(motor_disabled_inside=1)))
        d = log()
        n = len(d['us'])
        d.update(timestamp_us=1000000 + d.pop('us'), log_seq=10 + np.arange(n),
                 motor_on=np.ones(n, int), run_active=np.ones(n, int))
        d['motor_on'][[0, -1]] = 0
        d['run_active'][[0, 1, -1]] = 0  # --swa arm: motor-on precedes run_active
        path = session / 'pi' / (name + '.csv')
        with path.open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(d)
            w.writerows(zip(*d.values()))
        gain = json.loads(Path(r['gain_file']).read_text())
        gains = ','.join(f'{k}={v}' for k, v in gain['gains'].items())
        Path(str(path) + '.events.txt').write_text(
            '2026-12-06T10:00:00.000000 #fw,sha=f8bd5383a55b,dirty=0,env=esp32-s3-devkitc-1\n'
            f'2026-12-06T10:00:00.000100 #gain,id=2,applied_n=1,ctrl=PID,{gains},first_seq=11,line_drop=0,boot=abcd\n'
            '2026-12-06T10:00:00.000110 #us,ev=start,boot=abcd,first_seq=11,line_drop=0\n')
        # Actual frame IDs and MISO CRC. RS-4's separate fitter is exercised in its own tests.
        import binascii
        P = p1.c7.P
        nf = 6502
        frame = np.frombuffer(P.encode_state([0.] * 10, run_id=1, frame_no=0), np.uint8)
        mosi = np.tile(frame, (nf, 1))
        mosi[:, P.OFS_FRAME_NO:P.OFS_FRAME_NO + 4] = np.arange(nf, dtype='<u4').view('uint8').reshape(-1, 4)
        reply = bytearray(P.FRAME_SIZE)
        crc = binascii.crc_hqx(reply[:P.OFS_MISO_CRC] + reply[P.OFS_MISO_CRC + 2:], 0xffff)
        reply[P.OFS_MISO_CRC:P.OFS_MISO_CRC + 2] = crc.to_bytes(2, 'little')
        phases = [dict(phase='RUN', step=1), dict(phase='STOPPING', step=6501)]
        man = dict(steps=nf, step_first=0, step_last=nf - 1, period_us=1000, lifecycle=dict(transitions=phases),
                   imu_noise=dict(rate_hz=20, seed=0, model='replay'), imu_source='plant', swa_mode='arm',
                   enc_ripple=dict(seed=0))
        np.savez(session / 'frames' / (name + '_frames.npz'), manifest=json.dumps(man), mosi=mosi,
                 t_send_ns=np.arange(nf) * 1000000, miso=np.tile(np.frombuffer(reply, np.uint8), (nf, 1)))
    (session / 'session.json').write_text(json.dumps(dict(runs=attempts, pi_git=['## main', '5ccbd4a'])))
    (session / 'bench_summary.json').write_text(json.dumps(summaries))
    monkeypatch.setattr(p1.hil_edge_map, 'map_run', lambda *_: dict(ok=True, reason='', k_run=1, early_step=0,
                                                                   late_step=2, edge_timestamp_us=1020000))
    out = tmp_path / 'results'
    args = ['score', '--session', str(session), '--plan', str(tmp_path / 'p1_plan.csv'),
            '--manifest', str(tmp_path / 'p1_manifest.json'), '--out', str(out)]
    assert p1.main(args) == 3
    first, second = p1.read_csv(out / 'p1_runs.csv')
    assert 'stuck_rise' in first['reason'] and first['valid'] == 'False'
    assert second['valid'] == 'True' and second['motor_disabled_inside'] == '1', second['reason']
    assert second['clock_error_ms'] == '1.0'
    path = session / 'pi' / (name + '.csv.events.txt')
    path.write_text(path.read_text().replace('id=2,applied_n', 'id=7,applied_n'))
    assert p1.main(args) == 3
    assert p1.read_csv(out / 'p1_runs.csv')[1]['valid'] == 'False'


def test_fws_gain_readback_and_wrong_directory(p1, tmp_path):
    rows = plan_files(p1, tmp_path)
    r = rows[0]
    root = tmp_path / 'runs'
    folder = root / r['id']
    folder.mkdir(parents=True)
    raw = json.loads(Path(r['gain_file']).read_text())
    gain = dict(sha256=r['gain_sha256'], ctrl='PID', id=raw['id'], readback=raw['gains'])
    cfg = dict(task='A-W1', mode='PID', seed=0, imu_noise_seed=0, enc_ripple_seed=0,
               ground='traction', mu=.436, imu_rate=20, imu_noise='replay', baseline=True)
    faults = dict(rows=[], sha256='', complete=True)
    text = ('firmware:\n  esp32: {"commit":"f8bd538","dirty":false}\n'
            '  hil_framework: {"commit":"5ccbd4a"}\n  ctrl_mode: PID\nconfig: ' + json.dumps(cfg)
            + '\nplant: ' + json.dumps(dict(mu_hd=[.436]*4, ground_model='traction', enc_ripple=dict(seed=0)))
            + '\nfaults: ' + json.dumps(faults) + '\ngain: ')
    (folder / 'meta.yaml').write_text(text + json.dumps(gain))
    (folder / 'faults.json').write_text(json.dumps(faults))
    d = log()
    d['t'] = d.pop('us') / 1e6
    d['en'] = np.ones(len(d['t']))
    with (folder / 'log.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(d)
        w.writerows(zip(*d.values()))
    (folder / 'faults_imu.csv').write_text('t,mask\n0.05,0\n')
    (folder / 'faults_tick.csv').write_text('t,mask\n0.01,0\n')
    out = tmp_path / 'out'
    args = ['score', '--fwsim-root', str(root), '--plan', str(tmp_path / 'p1_plan.csv'),
            '--manifest', str(tmp_path / 'p1_manifest.json'), '--out', str(out)]
    assert p1.main(args) == 3
    assert p1.read_csv(out / 'p1_runs.csv')[0]['valid'] == 'True'
    gain['readback']['kp_xy'] = 999
    (folder / 'meta.yaml').write_text(text + json.dumps(gain))
    assert p1.main(args) == 3
    assert 'gain.readback' in p1.read_csv(out / 'p1_runs.csv')[0]['reason']
    folder.rename(root / 'P1-wrong')
    assert p1.main(args) == 2
