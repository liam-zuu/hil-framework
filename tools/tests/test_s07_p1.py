"""Offline P1 examples. Times below are exact firmware ticks, in microseconds."""
import csv
import hashlib
import json
import shlex
import sys
from argparse import Namespace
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
    before_window = d['us'] < 2000000
    assert not evaluate(p1, {k: v[before_window] for k, v in d.items()})['covered']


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
    schedule_ids = ('ENC-FL', 'IMU-LOSS', 'IMU-DLY100', 'GYRO-S005', 'GYRO-S03')
    for (name, body), row_id in zip(SCHEDULES.items(), schedule_ids):
        (root / (name + '.csv')).write_bytes(('# hil-fault-schedule v1\r\nid,fault,target,start_ms,end_ms,params\r\n'
                                              + row_id + ',' + body + '\r\n').encode())
    assert p1.main(plan_args(root, platform)) == 0
    return p1.read_csv(root / 'p1_plan.csv')


def plan_args(root, platform='FWS'):
    return ['plan', '--platform', platform, '--freeze', str(root / 'S05_freeze.csv'), '--schedules', str(root), '--out', str(root),
            '--esp32-sha', 'f8bd538', '--h7-sha', 'abcdef1', '--pi-sha', '5ccbd4a',
            '--env-pid', 'esp32-s3-devkitc-1', '--env-ladrc', 'ladrc']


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
    assert sum(line.startswith('--') for line in out.splitlines()) == 60
    assert '--swa arm' in out and '--mu 0.436' in out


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


def hil_session(p1, tmp_path, monkeypatch):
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
        attempts.append(dict(name=name, args=args, esp32_fw=[fw], h7_fw=[dict(sha='abcdef123456', dirty=0)]))
        summaries.append(dict(name=name, clean=False, frames=dict(miso_crc_bad=0, empty_in_run=0),
                              h7=dict(stuck_rise=1-j), esp32=dict(motor_disabled_inside=1)))
        d = log()
        n = len(d['us'])
        d.update({k: np.zeros(n, int) for k in ('slip_on_count', 'ws_on_count', 'src_switch_count')})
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
    return session, args, out, r['id']


def test_hil_session_retry_l50_motor_and_gain(p1, tmp_path, monkeypatch):
    session, args, out, first_name = hil_session(p1, tmp_path, monkeypatch)
    name = first_name + '_r2'
    assert p1.main(args) == 3
    first, second = p1.read_csv(out / 'p1_runs.csv')
    assert 'stuck_rise' in first['reason'] and first['valid'] == 'False'
    assert second['valid'] == 'True' and second['motor_disabled_inside'] == '1', second['reason']
    assert second['clock_error_ms'] == '1.0'
    path = session / 'pi' / (name + '.csv.events.txt')
    path.write_text(path.read_text().replace('id=2,applied_n', 'id=7,applied_n'))
    assert p1.main(args) == 3
    assert p1.read_csv(out / 'p1_runs.csv')[1]['valid'] == 'False'


def test_fws_gain_readback_and_wrong_directory(p1, tmp_path, monkeypatch):
    rows = plan_files(p1, tmp_path)
    r = rows[0]
    root = tmp_path / 'runs'
    folder = root / r['id']
    folder.mkdir(parents=True)
    raw = json.loads(Path(r['gain_file']).read_text())
    gain = dict(path=r['gain_file'], sha256=r['gain_sha256'], ctrl='PID', id=raw['id'], readback=raw['gains'])
    cfg = dict(task='A-W1', mode='PID', seed=0, seed_chung=0, imu_noise_seed=0, enc_ripple_seed=0,
               ground='traction', mu=.436, imu_rate=20, imu_noise='replay', baseline=True)
    faults = dict(rows=[], sha256='', complete=True)
    text = ('firmware:\n  esp32: {"commit":"f8bd538","dirty":false}\n'
            '  hil_framework: {"commit":"5ccbd4a"}\n  ctrl_mode: PID\nconfig: ' + json.dumps(cfg)
            + '\nplant: ' + json.dumps(dict(mu_hd=[.436]*4, ground_model='traction', enc_ripple=dict(seed=0)))
            + '\nfaults: ' + json.dumps(faults) + '\ngain: ')
    (folder / 'meta.yaml').write_text(text + json.dumps(gain))
    (folder / 'faults.json').write_text(json.dumps(faults))
    d = log()
    d.update({k: np.zeros(len(d['us']), int) for k in ('slip_on_count', 'ws_on_count', 'src_switch_count')})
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
    # S7C1-R2-2: a missing side CSV neither hides a short log.csv nor
    # makes a covered log valid.
    full = (folder / 'log.csv').read_text()
    (folder / 'faults_tick.csv').unlink()
    p1.main(args)
    row = p1.read_csv(out / 'p1_runs.csv')[0]
    assert row['valid'] not in ('True', 'False') and 'faults_tick.csv' in row['reason']
    (folder / 'log.csv').write_text('\n'.join(full.splitlines()[:551]) + '\n')   # t < 5,5 s
    p1.main(args)
    row = p1.read_csv(out / 'p1_runs.csv')[0]
    assert row['valid'] == 'False' and 'log không phủ' in row['reason'] and 'faults_tick.csv' in row['reason']
    # S7C1-R3-1: a side CSV that reads but breaks the arrival check (wrong grid,
    # missing column) does not drop the coverage result either.
    (folder / 'faults_tick.csv').write_text('t,mask\n0.01,0\n')

    def broken(*args):
        raise ValueError('faults_tick.csv và log.csv khác lưới thời gian')
    with monkeypatch.context() as m:
        m.setattr(p1, 'fws_arrival', broken)
        p1.main(args)
    row = p1.read_csv(out / 'p1_runs.csv')[0]
    assert row['valid'] == 'False' and 'log không phủ' in row['reason'] and 'khác lưới' in row['reason']
    (folder / 'log.csv').write_text(full)
    gain['readback']['kp_xy'] = 999
    (folder / 'meta.yaml').write_text(text + json.dumps(gain))
    assert p1.main(args) == 3
    assert 'gain.readback' in p1.read_csv(out / 'p1_runs.csv')[0]['reason']
    folder.rename(root / 'P1-wrong')
    assert p1.main(args) == 2


def test_hil_plan_passes_session_validators(p1, tmp_path, capsys):
    import hil_bench_session as bench
    rows = plan_files(p1, tmp_path, 'HIL')
    lines = capsys.readouterr().out.splitlines()
    commands = [shlex.split(s)[2:] for s in lines if s.startswith('python tools/hil_bench_session.py ')]
    assert len(commands) == 2
    for argv, controller in zip(commands, p1.CONTROLLERS):
        group = [r for r in rows if r['controller'] == controller]
        def values(opt):
            return [argv[i+1] for i, token in enumerate(argv) if token == opt]
        runs = bench.plan_runs(values('--run'))
        assert [name for name, _, _ in runs] == [r['id'] for r in group]
        assert '--boot' in argv and '--gain-query' in argv and values('--esp-port') == ['none']
        assert values('--expect-esp32') == ['f8bd538'] and values('--expect-h7') == ['abcdef1']
        assert values('--esp32-ip') and values('--out')
        gains = bench.plan_run_gains(values('--gain-per-run'), runs, True)
        a = Namespace(gain_file=next(iter(values('--gain-file')), None),
                      gain_nguon_tay=next(iter(values('--gain-nguon-tay')), None),
                      gain_nguon_per_run=values('--gain-nguon-per-run'))
        sources = bench.plan_gain_sources(a, runs, gains)
        for r in group:
            assert Path(gains.get(r['id']) or a.gain_file) == Path(r['gain_file'])
            kind, label = sources[r['id']]
            assert kind == 'tay' and all(s in label for s in ('S05_freeze.csv', r['gain_set_id'], r['gain_sha256']))


def test_fws_real_gain_record_and_three_seeds(p1, tmp_path):
    # Shape and float32 readback copied from aw1_imu/meta.yaml (7f76327).
    gain = {"path": "gain_A-LADRC_G10.json", "ctrl": "ADRC", "id": 10,
            "readback": {"pos_kp": 5.5, "pos_ki": 2.0, "k_psi": 0.800000011920929,
                         "omega_c_xy": 12.0, "omega_o_xy": 28.0, "omega_c_wz": 70.0, "omega_o_wz": 16.0}}
    path = tmp_path / gain['path']
    path.write_text(json.dumps(dict(id=10, ctrl='ADRC', gains=dict(gain['readback'], k_psi=0.8))))
    gain.update(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    r = dict(controller='LADRC', seed=1, case='imu_loss', gain_file=str(path), gain_sha256=gain['sha256'])
    m = dict(mu=.436, esp32={'LADRC': dict(sha='f8bd538')})
    cfg = dict(task='A-W1', mode='ADRC', seed_chung=1, seed=1, imu_noise_seed=1, enc_ripple_seed=1,
               ground='traction', mu=.436, imu_rate=20, imu_noise='replay', baseline=False)
    meta = dict(config=cfg, esp32=dict(commit='f8bd538', dirty=False),
                plant=dict(mu_hd=[.436]*4, ground_model='traction', enc_ripple=dict(seed=1)))
    def problems():
        (tmp_path / 'meta.yaml').write_text('  ctrl_mode: ADRC\ngain: ' + json.dumps(gain))
        result = []
        p1.fws_manifest(tmp_path, r, m, meta, result)
        return result
    assert not problems()
    for key in ('enc_ripple_seed', 'seed', 'imu_noise_seed'):
        del cfg[key]
        assert problems(), key
        cfg[key] = 1
    gain['path'] += '.old'
    assert problems()


def test_campaign_sha_and_controller_env(p1, tmp_path):
    plan_files(p1, tmp_path)
    for opt, value in (('--esp32-sha', '5bde4c5'), ('--env-pid', 'ladrc'), ('--env-ladrc', 'ladrc_debug')):
        args = plan_args(tmp_path)
        args[args.index(opt) + 1] = value
        assert p1.main(args) == 2


def test_cls_none_retains_lower_hold(p1):
    d = log()
    d['r'][300:330] = d['r'][355:] = 1
    d['slip_eval'][330:349] = 0
    d['slip_flag'][320:350] = d['slip_flag'][375:] = 1
    row = evaluate(p1, d)
    assert row['slip_rule'] == p1.MATCH
    assert [e['tick'] for e in row['slip_predicted']] == [320, 375]


def test_rounded_thresholds_and_dependent_rises(p1):
    d = log()
    d['g_valid'][320] = d['wz_src'][320] = 0
    d['age_g_ms'][320] = 125
    d['r'] = d['r'].astype(float)
    d['r'][300:330] = p1.R_TH
    d['slip_flag'][320:350] = 1
    d['ws_res'][300:330] = d['ws_th'][300:330] = 10
    d['ws_flag'][320:350] = 1
    row = evaluate(p1, d)
    for mech in p1.MECHANISMS:
        assert row[mech + '_rule'] == p1.UNKNOWN
        assert 320 in row[mech + '_unknown_ticks']
    d['r'][300:330] = d['r'][355:] = 1
    d['r'][330:355] = p1.R_TH / 2
    d['slip_flag'][375:] = 1
    row = evaluate(p1, d)
    assert 375 in row['slip_unknown_ticks'] and 320 not in row['slip_unknown_ticks']
    d['slip_flag'][280:290] = 1
    assert evaluate(p1, d)['slip_unexpected_ticks'] == [280]


def test_counter_rise_inside_log_gap(p1):
    for first, last, expected in ((309, 498, p1.YES), (299, 498, p1.INCONCLUSIVE)):
        d = log()
        for key, changes in (('ws_on_count', 1), ('src_switch_count', 2), ('slip_on_count', 1)):
            d[key] = np.where(d['tick'] >= last, changes, 0)
        keep = (d['tick'] <= first) | (d['tick'] >= last)
        row = evaluate(p1, {k: v[keep] for k, v in d.items()})
        assert row['covered']
        for mech in p1.MECHANISMS:
            assert row[mech + '_rule'] == p1.UNKNOWN and row[mech + '_detection'] == expected
            assert row[mech + '_events'][0]['event_range_ms'] == [10 * first, 10 * last]
            assert row[mech + '_n_on'] == 1
    hole = (d['us'] < 2000000) | (d['us'] >= 6000000)
    assert evaluate(p1, {k: v[hole] for k, v in d.items()})['covered']


def test_flag_edge_inside_log_hole_is_unknown(p1):
    # S7C1-R2-1: both counterexamples of Sol round 2.
    d = log()
    d['ws_res'][300:330] = d['ws_res'][390:420] = 3
    d['ws_flag'][320:350] = d['ws_flag'][410:440] = 1
    d['ws_on_count'] = (d['tick'] >= 320).astype(int) + (d['tick'] >= 410)
    assert evaluate(p1, d)['ws_rule'] == p1.MATCH
    for lo, hi in ((309, 400), (309, 329)):
        keep = (d['tick'] <= lo) | (d['tick'] >= hi)
        row = evaluate(p1, {k: v[keep] for k, v in d.items()})
        assert row['ws_rule'] == p1.UNKNOWN, (lo, hi)
        assert not row['ws_missing_ticks'] and not row['ws_unexpected_ticks']


def test_edge_after_log_hole_has_no_start(p1):
    # S7C1-R3-3 (Sol round 3): above at 4980, below at 4990, above again from
    # 5000, flag at 5200. Rows 4990 and 5000 lost: no t_c, no latency, and the
    # edge is not counted as a detection inside the window.
    d = log()
    d['ws_res'][498] = 3
    d['ws_res'][500:530] = 3
    d['ws_flag'][520:550] = 1
    d['ws_on_count'] = (d['tick'] >= 520).astype(int)
    row = evaluate(p1, d)
    assert row['ws_rule'] == p1.MATCH and row['ws_tc_ms'] == 5000 and row['ws_L_ms'] == 200
    assert row['ws_detection'] == p1.AFTER
    keep = (d['tick'] != 499) & (d['tick'] != 500)
    row = evaluate(p1, {k: v[keep] for k, v in d.items()})
    assert row['ws_rule'] == p1.UNKNOWN
    assert row['ws_tc_ms'] is None and row['ws_L_ms'] is None
    assert row['ws_detection'] == p1.INCONCLUSIVE


def test_unreadable_attempt_with_and_without_l50(p1, tmp_path, monkeypatch):
    session, args, out, name = hil_session(p1, tmp_path, monkeypatch)
    log_path = session / 'pi' / (name + '.csv')
    log_path.write_text('\n'.join(log_path.read_text().splitlines()[:3]) + '\n')
    assert p1.main(args) == 3
    rows = p1.read_csv(out / 'p1_runs.csv')
    assert rows[0]['valid'] == 'False' and 'stuck_rise' in rows[0]['reason']
    assert rows[1]['valid'] == rows[1]['eligible'] == 'True'
    path = session / 'bench_summary.json'
    summaries = p1.read_json(path)
    summaries[0]['h7']['stuck_rise'] = 0
    p1.write_json(path, summaries)
    log_path.unlink()
    assert p1.main(args) == 3
    rows = p1.read_csv(out / 'p1_runs.csv')
    assert rows[0]['validity'] == p1.UNKNOWN and str(log_path) in rows[0]['reason']
    assert rows[1]['eligible'] == 'False'


def test_wide_bracket_rechecks_pwm_and_restores_cap(p1, monkeypatch):
    cap = p1.hil_edge_map.BRACKET_MAX_STEPS
    calls = []
    def map_run(*_):
        limit = p1.hil_edge_map.BRACKET_MAX_STEPS
        calls.append(limit)
        reason = f'bracket 30.00 steps > {cap}' if limit == cap else 'PWM cross-check failed: no fit'
        return dict(ok=False, reason=reason, early_step=1000, late_step=1030)
    monkeypatch.setattr(p1.hil_edge_map, 'map_run', map_run)
    mapping = p1.s07_map_run('frame', 'esp')
    assert not mapping['ok'] and mapping['reason'].startswith('PWM')
    assert mapping['rs4_over_cap'] and mapping['rs4_bracket_steps'] == 30
    assert calls == [cap, float('inf')] and p1.hil_edge_map.BRACKET_MAX_STEPS == cap
    def broken(*args):
        if p1.hil_edge_map.BRACKET_MAX_STEPS != cap:
            raise ValueError('corrupt log')
        return map_run(*args)
    monkeypatch.setattr(p1.hil_edge_map, 'map_run', broken)
    with pytest.raises(ValueError, match='corrupt log'):
        p1.s07_map_run('frame', 'esp')
    assert p1.hil_edge_map.BRACKET_MAX_STEPS == cap


def test_coverage_band_does_not_authorize_retry(p1, tmp_path, monkeypatch):
    session, args, out, name = hil_session(p1, tmp_path, monkeypatch)
    path = session / 'bench_summary.json'
    summaries = p1.read_json(path)
    summaries[0]['h7']['stuck_rise'] = 0
    p1.write_json(path, summaries)
    log_path = session / 'pi' / (name + '.csv')
    log_path.write_text('\n'.join(log_path.read_text().splitlines()[:604]) + '\n')
    monkeypatch.setattr(p1, 'hil_clock', lambda *_: (1015000, 14, p1.WINDOW))
    assert p1.main(args) == 3
    rows = p1.read_csv(out / 'p1_runs.csv')
    assert rows[0]['validity'] == p1.UNKNOWN and rows[1]['eligible'] == 'False'
    d = log()
    for last, covered in ((5980, False), (6010, None), (6020, True)):
        assert evaluate(p1, {k: v[d['us'] <= last * 1000] for k, v in d.items()}, uncertainty_ms=14)['covered'] is covered


def test_initial_detection_recovery_ranges(p1):
    d = log()
    d['us'] -= 5000
    d['ws_flag'][300:601] = 1
    row = evaluate(p1, d, uncertainty_ms=14)
    assert row['initial_state'] == row['ws_detection'] == p1.INCONCLUSIVE
    assert row['ws_events'][0]['event_range_ms'] == [2981, 3009]
    assert row['ws_recovery_ms'] == []
    assert row['ws_recovery'][0]['status'] == p1.INCONCLUSIVE
    assert row['ws_recovery'][0]['event_range_ms'] == [5991, 6019]
    d['ws_flag'][:] = 0
    d['ws_res'][500:] = 5
    d['ws_flag'][520:] = 1
    e = evaluate(p1, d, uncertainty_ms=14)['ws_events'][0]
    assert e['detection'] == p1.INCONCLUSIVE and e['tc_range_ms'] == [4981, 5009]


def test_h7_sample_can_precede_esp_callback(p1):
    def frame(gz):
        return np.frombuffer(p1.c7.P.encode_state([0.] * 10, imu=(gz, 0, 0, 0, 0)), np.uint8)
    sent = np.tile(frame(2), (6000, 1))
    true = sent.copy()
    sent[3998:4000] = frame(1)
    true[4000:] = frame(1)
    d = dict(us=np.array([4001000]), age_g_ms=np.array([0.]), gyro_n=np.array([1]), gz=np.array([1.]))
    arrival = p1.hil_arrival('gyro_s03', d, {'gyro_n': 0}, sent, true,
                             np.arange(len(sent))*1000000, 0, (0., 0., p1.WINDOW))
    assert arrival == p1.AMBIGUOUS
    # Enough ordered, distinct observations to exclude pre-capture values;
    # the old sent frame is still possible at the later callback.
    times = np.r_[np.arange(50, 2500, 50), 4001, 4011]
    n = len(times)
    observed = np.arange(n, dtype=float) / 64
    for t, v in zip(times[:-2], observed[:-2]):
        sent[t-1] = true[t-1] = frame(v)
    observed[-2:] = 1
    d = dict(us=times*1000, age_g_ms=np.zeros(n), gyro_n=np.r_[np.arange(1,n), n-1], gz=observed)
    def arrival():
        return p1.hil_arrival('gyro_s03', d, {'gyro_n': 0}, sent, true,
                              np.arange(len(sent))*1000000, 0, (0., 2., p1.WINDOW))
    assert arrival() == p1.AMBIGUOUS
    true[4000:] = frame(2)
    assert arrival() == p1.ARRIVED
    true[3998:4000], sent[3998:4000] = frame(1), frame(2)
    assert arrival() == p1.ABSENT


def test_schedule_matches_c7_filename_and_digest(p1, tmp_path):
    plan_files(p1, tmp_path)
    path = tmp_path / 'enc_FL.csv'
    raw = path.read_bytes()
    path.write_bytes(raw.replace(b'ENC-FL,', b'OTHER-ID,'))
    assert p1.main(plan_args(tmp_path)) == 2
    other = tmp_path / 'copy.csv'
    other.write_bytes(raw)
    with pytest.raises(ValueError):
        p1.schedule_info(other, 'enc_FL')


def test_sparse_motor_off_before_upper_hold(p1):
    d = log()
    d['ws_res'][:60] = 3
    d['ws_flag'][12:80] = 1
    pre = dict(timestamp_us=-100000, tick=-10, motor_on=0, ws_eval=0, ws_th=1, ws_res=0, ws_flag=0)
    row = evaluate(p1, d, pre=pre)
    assert row['ws_rule'] == p1.UNKNOWN and row['ws_unknown_ticks'] == [12]
    pre.update(timestamp_us=-10000, tick=-1)
    assert evaluate(p1, d, pre=pre)['ws_rule'] == p1.MISMATCH


def test_clean_h7_and_esp32_required(p1, tmp_path, monkeypatch):
    session, args, out, _ = hil_session(p1, tmp_path, monkeypatch)
    path = session / 'session.json'
    data = p1.read_json(path)
    for target in ('h7_fw', 'esp32_fw'):
        fw = data['runs'][1][target][0]
        fw['dirty'] = 1
        p1.write_json(path, data)
        assert p1.main(args) == 3
        assert p1.read_csv(out / 'p1_runs.csv')[1]['valid'] == 'False', target
        fw['dirty'] = 0
    manifest = p1.read_json(tmp_path / 'p1_manifest.json')
    assert manifest['h7_dirty'] == 0
    manifest['h7_dirty'] = 1
    p1.write_json(tmp_path / 'p1_manifest.json', manifest)
    assert p1.main(args) == 2
