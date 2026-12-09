"""Tests of tools/s06_t9_check.py (S06 T9): STOP ACK and the panel function table. Line formats as the real
capture S06/2026-12-03_thu_T6b (s06_load 4b63f13: '#run_start,run=1,...', '#run_end,run=1,...,reason=...').
Run: python -m pytest tools/tests/test_s06_t9_check.py -q"""
import csv
from datetime import datetime, timedelta
import hashlib
import json
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import s06_t9_check as t9  # noqa: E402

RS = '#run_start,run={run},first_data_seq=23689,timestamp_us=238036157,profile=heavy,duration_s=610,auto_end=0,' \
     'fw=4b63f138d2ec,dirty=0,env=s06_load,cfg_hash=7147dc16,imu_init=0,imu_init_ms=455,qseq=20440'
RE = '#run_end,run={run},last_data_seq=27188,log_qdrop=345,log_send_err=0,timestamp_us=273036448,reason={reason},' \
     'elapsed_us=35000291,log_qdrop_run=0,ev_qdrop_run=0,enc_ovf_run=0,imu_drop_run=0/0/3,gyro_gap_max_us=11433,qseq=41986'


def capture(tmp_path, lines, name='cap'):
    d = tmp_path / name
    d.mkdir()
    (d / 'esp32_events.txt').write_text(''.join(f'{t}\t{l}\n' for t, l in lines), encoding='utf-8')
    return d


def stop_meta(tmp_path, t_send, text='STOP panel', sent=True, name='meta.json'):
    p = tmp_path / name
    p.write_text(json.dumps(dict(test='A-L1', stop_udp=[dict(t_mono_us=t_send, text=text, sent=sent)])),
                 encoding='utf-8')
    return p


@pytest.mark.parametrize('dt_us, code', [(42_000, 0), (100_000, 0), (100_001, 1), (0, 1)])
def test_ack_limit(tmp_path, dt_us, code):
    cap = capture(tmp_path, [(5_000_000, RS.format(run=2)), (9_000_000 + dt_us, RE.format(run=2, reason='panel'))])
    m = stop_meta(tmp_path, 9_000_000)
    assert t9.main(['ack', '--stop', str(m), '--capture', str(cap), '--out', str(tmp_path / 'o')]) == code
    r = json.loads((tmp_path / 'o' / 'ack.json').read_text(encoding='utf-8'))
    assert r['ack_us'] == dt_us and r['run'] == '2'


def test_ack_needs_the_run_of_the_stop_and_the_stop_reason(tmp_path):
    ev = [(1_000, RS.format(run=1)), (2_000, RE.format(run=1, reason='panel')),     # an earlier run
          (5_000_000, RS.format(run=2)), (9_050_000, RE.format(run=2, reason='pi_stop'))]
    r = t9.ack_result(dict(stop_udp=[dict(t_mono_us=9_000_000, text='STOP panel', sent=True)]), ev, 'panel')
    assert r['run'] == '2' and not r['ok'] and 'pi_stop' in r['why']
    r = t9.ack_result(dict(stop_udp=[dict(t_mono_us=9_000_000, text='STOP panel', sent=True)]), ev[:3], 'panel')
    assert not r['ok'] and r['conclusive'] and 'not acknowledged' in r['why']
    r = t9.ack_result(dict(stop_udp=[dict(t_mono_us=9_000_000, text='STOP panel', sent=False)]), ev, 'panel')
    assert not r['ok'] and not r['conclusive']                       # never sent: no evidence, exit 3
    r = t9.ack_result(dict(stop_udp=[]), ev, 'panel')
    assert not r['conclusive']
    r = t9.ack_result(dict(stop_udp=[dict(t_mono_us=500, text='STOP panel', sent=True)]), ev, 'panel')
    assert not r['conclusive'] and 'run_start' in r['why']


def test_ack_first_stop_counts_not_a_retry(tmp_path):
    ev = [(5_000_000, RS.format(run=3)), (9_090_000, RE.format(run=3, reason='panel'))]
    meta = dict(stop_udp=[dict(t_mono_us=9_000_000, text='STOP panel', sent=True),
                          dict(t_mono_us=9_080_000, text='STOP panel', sent=True)])
    assert t9.ack_result(meta, ev, 'panel')['ack_us'] == 90_000


def _table(tmp_path, rows):
    p = tmp_path / 't9.csv'
    with open(p, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=t9.COLS)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, '') for c in t9.COLS})
    return p


def _evidence(tmp_path, third_ack=40_000, third_zero=0, third_tail='idle'):
    for k in (1, 2, 3):
        send = k * 100_000_000
        dt = third_ack if k == 3 else 40_000
        idle = 'S,41988,273536448,0,0,0,0,0,0,0,0,0,0,0,0,30.1'
        events = [(send - 5_000_000, RS.format(run=k)), (send + dt, RE.format(run=k, reason='panel'))]
        if k != 3 or third_tail != 'missing':
            events.append((send + dt + 500_000, idle))
        if k == 3 and third_tail == 'active':
            events.append((send + dt + 510_000, 'E,234,273546448,273546450,0,0,0,0,3'))
        d = capture(tmp_path, events, f'run{k}')
        p = stop_meta(d, send)
        meta = json.loads(p.read_text())
        meta.update(run_id=f'run{k}', outcome='user_stop', stop_request_us=send - 20_000,
                    plant_zero_us=send + (third_zero if k == 3 else 0))
        p.write_text(json.dumps(meta))
        assert t9.main(['ack', '--stop', str(p), '--capture', str(d), '--out', str(tmp_path / f'ack{k}')]) == (
            1 if dt > 100_000 else 0)
    (tmp_path / 'fault').mkdir()
    (tmp_path / 'fault' / 'meta.json').write_text(json.dumps(dict(test='A-C1', outcome='error', error='ibus_loss')))


def _good_rows():
    rows = []
    for k in (1, 2, 3):
        g = f'2026-12-05T09:0{k}:00'
        rows += [dict(chuc_nang='xem_trang_thai', lan=k, gio=g, quan_sat='IDLE, H7 on', ket_qua='dung',
                      bang_chung='run1/meta.json'),
                 dict(chuc_nang='chon_cau_hinh', lan=k, gio=g, mong_doi='A-L1', quan_sat='A-L1 shown', ket_qua='dung',
                      bang_chung='run1/meta.json'),
                 dict(chuc_nang='start_stop', lan=k, gio=g, quan_sat='RUN then END', ket_qua='dung',
                      bang_chung=f'run{k}/meta.json', ack=f'ack{k}/ack.json'),
                 dict(chuc_nang='bao_loi', lan=k, gio=g, quan_sat='FAULT 1 ibus_loss', ket_qua='dung',
                      bang_chung='fault/meta.json')]
    return rows


def test_bang_all_functions_three_times(tmp_path):
    _evidence(tmp_path)
    assert t9.main(['bang', '--table', str(_table(tmp_path, _good_rows())), '--out', str(tmp_path / 'o')]) == 0


@pytest.mark.parametrize('change, want', [
    (dict(chuc_nang='chon_cau_hinh', field='mong_doi', value='A-K1'), 'chon_cau_hinh'),     # another test ran
    (dict(chuc_nang='bao_loi', field='bang_chung', value='run1/meta.json'), 'bao_loi'),     # no error recorded
    (dict(chuc_nang='xem_trang_thai', field='quan_sat', value=''), 'xem_trang_thai'),
    (dict(chuc_nang='xem_trang_thai', field='ket_qua', value='sai'), 'xem_trang_thai'),
])
def test_bang_one_bad_row_fails_its_function(tmp_path, change, want):
    _evidence(tmp_path)
    rows = _good_rows()
    r = next(r for r in rows if r['chuc_nang'] == change['chuc_nang'])
    r[change['field']] = change['value']
    assert t9.main(['bang', '--table', str(_table(tmp_path, rows)), '--out', str(tmp_path / 'o')]) == 1
    res = json.loads((tmp_path / 'o' / 't9_bang.json').read_text(encoding='utf-8'))
    assert [fn for fn, v in res['funcs'].items() if not v['ok']] == [want]


def _bang(tmp_path, rows, *extra, out='out'):
    return t9.main(['bang', '--table', str(_table(tmp_path, rows)), *map(str, extra), '--out', str(tmp_path / out)])


@pytest.mark.parametrize('zero, tail', [(80_000, 'idle'), (0, 'missing'), (0, 'active')])
def test_s6t9_2_fast_ack_requires_ordered_zero_and_idle_tail(tmp_path, zero, tail):
    _evidence(tmp_path, third_zero=zero, third_tail=tail)
    assert _bang(tmp_path, _good_rows()) == 1


def test_s6t9_3_ack_must_belong_to_this_row(tmp_path, capsys):
    _evidence(tmp_path, third_ack=145_000)
    rows = _good_rows()
    row = next(r for r in rows if r['chuc_nang'] == 'start_stop' and r['lan'] == 3)
    capsys.readouterr()
    row['ack'] = 'ack2/ack.json'
    assert _bang(tmp_path, rows) == 2
    assert '#ket_qua' not in capsys.readouterr().out
    row['ack'] = 'ack3/ack.json'
    assert _bang(tmp_path, rows) == 1


RS_RX = 1_002_000_000
STOP = RS_RX + 610_012_000
END_RX = STOP + 40_000
PI_DIR = '/home/pi/s06/run01'


def _t2_capture(tmp_path, pi_dir=PI_DIR):
    # DATA has separate source and receiver clocks. Several DATA records may arrive in one UART read.
    src = 238_036_157
    duration = END_RX - RS_RX
    seq0 = 23689
    n = (duration - 1) // 10_000 + 1
    rs = RS.format(run=7)
    end = RE.format(run=7, reason='pi_stop').replace('273036448', str(src + duration)).replace('27188', str(seq0+n-1))
    (tmp_path / 'pi').mkdir()
    d = capture(tmp_path / 'pi', [(RS_RX, rs), (END_RX, end)], 'T2p_esp')
    session = dict(pi_dir=pi_dir.replace('/home/pi/', '~/'), host='pi@bench',
                   runs=[dict(name='T2p', args=f'--step-log {pi_dir}/steps.csv --steps 625000',
                              s06=dict(profile='heavy', duration=610, no_auto_end=True))])
    (tmp_path / 'session.json').write_text(json.dumps(session))
    cap = dict(started_wall='2026-12-05T10:00:00+07:00', t0_rx_us=RS_RX - 2_000_000,
               profile='heavy', duration_s=610, auto_end=0,
               run_start=dict(t_rx_us=RS_RX, line=rs), run_end=dict(t_rx_us=END_RX, line=end),
               commands=[dict(t_us=RS_RX-90_000, cmd='START heavy 610 0 n=ab.1'), dict(t_us=STOP, cmd='STOP pi_stop')])
    (d / 'capture.yaml').write_text(yaml.safe_dump(cap))
    with (d / 'esp32_data.txt').open('w') as f:
        f.write(f'{RS_RX}\ttimestamp_us,log_seq,log_qdrop,log_send_err\n')
        for k in range(n):
            f.write(f'{RS_RX + k*10_000}\t{src + k*10_000},{seq0 + k},0,0\n')
    return d


def _step_log(path, late_us=(), last_us=STOP+1_001_000, pi_dir=PI_DIR):
    # Plant starts before #run_start, so a relative --score-s window would select different steps.
    base = RS_RX - 3_000_000
    n = (last_us - base) // 1000 + 1
    with path.open('w') as f:
        f.write('step,t_sched_us,t_start_us,t_done_us,t_end_us,miss\n')
        for i in range(n):
            ts = base + 1000*i
            miss = int(ts in late_us)
            done = ts + (1100 if miss else 300)
            f.write(f'{i},{ts},{ts+5},{done},{done+1},{miss}\n')
    argv = ['run_hil.py', '--step-log', f'{pi_dir}/{path.name}', '--steps', '625000',
            '--marker', '10hz', '--frame-log', f'{pi_dir}/T2p_frames.npz']
    path.with_suffix('.csv.json').write_text(json.dumps(dict(rows=n, first_step=0, steps_written=n,
                                                             overflow=0, lost_or_torn=0, argv=argv,
                                                             csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest())))
    return path


@pytest.fixture(scope='module')
def steps(tmp_path_factory):
    # Misses just outside both edges must not affect the score.
    return _step_log(tmp_path_factory.mktemp('plant') / 'steps.csv', (RS_RX+9_999_000, STOP+1_001_000))


def _daemon_log(tmp_path, source='panel', reason='PC', wall='2026-12-05T10:07:03+07:00', mono=RS_RX+421_000_000):
    (tmp_path / 'daemon.log').write_text(f'#start_refused,wall={wall},t_mono_us={mono},index=3,name=A-L1,'
                                        f'source={source},reason={reason}\n')


def _t2_rows(tmp_path, last_view='2026-12-05T10:09:00', press='2026-12-05T10:07:00'):
    _evidence(tmp_path)
    _daemon_log(tmp_path)
    rows = _good_rows()
    for k, gio in enumerate(('2026-12-05T10:01:00', '2026-12-05T10:05:00', last_view), 1):
        rows.append(dict(chuc_nang='xem_trang_thai', lan=k, gio=gio, quan_sat='RUN', ket_qua='dung',
                         bang_chung='run1/meta.json', luot='t2'))
    rows.append(dict(chuc_nang='bao_loi', lan=1, gio=press, quan_sat='START: BUSY', ket_qua='dung',
                     bang_chung='daemon.log', luot='t2'))
    return rows


def test_s6t9_1_h2_scores_through_actual_stop_plus_one_second(tmp_path, steps):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 0
    late = _step_log(tmp_path / 'steps.csv', (STOP + 1_000_000,))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', late, out='late') == 1
    res = json.loads((tmp_path / 'late/t9_bang.json').read_text(encoding='utf-8'))['t2']
    assert res['h2']['misses'] == 1 and res['h2_window_us'] == [RS_RX + 10_000_000, STOP + 1_000_000]
    assert res['esp32_coverage']['ok']


def test_s6t9_1_esp32_log_ends_before_stop(tmp_path, steps):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    data = cap / 'esp32_data.txt'
    data.write_text(''.join(data.read_text().splitlines(keepends=True)[:-20]))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 1


def test_r2_1_step_log_from_another_session_with_same_uptime(tmp_path, steps, capsys):
    pi_dir = '/home/pi/s06/run02'
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path, pi_dir)
    own = _step_log(tmp_path / 'pi/steps.csv', (STOP + 500_000,), pi_dir=pi_dir)
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', own) == 1
    capsys.readouterr()
    # Both sessions called the run T2p and the file steps.csv. Only the foreign log is clean.
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps, out='foreign') == 2
    assert '#ket_qua' not in capsys.readouterr().out
    meta_path = own.with_suffix('.csv.json')
    meta = json.loads(meta_path.read_text())
    meta['argv'][2] = f'{PI_DIR}/steps.csv'  # Correct frame name and directory, conflicting --step-log.
    meta_path.write_text(json.dumps(meta))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', own, out='wrong_step') == 2
    del meta['argv']
    meta_path.write_text(json.dumps(meta))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', own, out='unidentified') == 2
    assert '#ket_qua' not in capsys.readouterr().out


def test_r3_2_csv_of_another_run_beside_this_runs_json(tmp_path, steps, capsys):
    # S6T9-R3-2: a clean CSV of another run beside this run's .json is a mix-up (input error), not a scored run.
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    own = _step_log(tmp_path / 'pi/steps.csv', (STOP + 500_000,))
    own_bytes = own.read_bytes()
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', own) == 1
    capsys.readouterr()
    own.write_bytes(steps.read_bytes())            # the clean CSV of another run, this run's .json unchanged
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', own, out='swapped') == 2
    assert '#ket_qua' not in capsys.readouterr().out
    own.write_bytes(own_bytes)
    meta_path = own.with_suffix('.csv.json')
    meta = json.loads(meta_path.read_text())
    del meta['csv_sha256']                         # a step log written before run_hil.py recorded the digest
    meta_path.write_text(json.dumps(meta))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', own, out='no_digest') == 2


@pytest.mark.parametrize('miss, code', [(False, 3), (True, 1)])
def test_r2_2_no_run_end_still_scores_h2(tmp_path, steps, miss, code, capsys):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    path = cap / 'capture.yaml'
    y = yaml.safe_load(path.read_text())
    y.update(result='no_run_end', run_end=dict(t_rx_us=None, line=''))
    path.write_text(yaml.safe_dump(y))
    (cap / 'esp32_events.txt').write_text(f"{RS_RX}\t{y['run_start']['line']}\n")
    log = _step_log(tmp_path / 'steps.csv', (STOP + 500_000,)) if miss else steps
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', log) == code
    res = json.loads((tmp_path / 'out/t9_bang.json').read_text(encoding='utf-8'))
    assert res['t2']['h2']['misses'] == int(miss)
    expected = '#ket_qua,ma=1' if miss else '#ket_qua,ma=3,ly_do=khong_du_dieu_kien'
    assert capsys.readouterr().out.splitlines()[-1] == expected


@pytest.mark.parametrize('gap, stats', [(True, False), (False, True), (True, True)])
def test_r3_3_no_run_end_keeps_the_loss_seen(tmp_path, steps, gap, stats, capsys):
    # S6T9-R3-3: without #run_end a loss already observed before the Pi STOP stays a failure (Z19).
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    path = cap / 'capture.yaml'
    y = yaml.safe_load(path.read_text())
    y.update(result='no_run_end', run_end=dict(t_rx_us=None, line=''))
    path.write_text(yaml.safe_dump(y))
    events = f"{RS_RX}\t{y['run_start']['line']}\n"
    if stats:
        events += (f"{STOP + 900_000}\t#run_stats,run=7,enc_reads_run=610000,log_send_err_run=2,"
                   "qseq=50000\n")
    (cap / 'esp32_events.txt').write_text(events)
    if gap:
        data = cap / 'esp32_data.txt'
        lines = data.read_text().splitlines(keepends=True)
        del lines[30_001:30_003]                   # two adjacent 10 ms DATA rows: a 30 ms hole
        data.write_text(''.join(lines))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 1
    res = json.loads((tmp_path / 'out/t9_bang.json').read_text(encoding='utf-8'))
    assert res['t2']['h2']['misses'] == 0
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=1'


def test_r3_3_loss_counter_fails_with_run_end_too(tmp_path, steps):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    ev = cap / 'esp32_events.txt'
    ev.write_text(ev.read_text() + (f"{STOP + 900_000}\t#run_stats,run=7,enc_reads_run=610000,"
                                    "log_send_err_run=2,qseq=50000\n"))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 1


def _no_run_end(cap):
    path = cap / 'capture.yaml'
    y = yaml.safe_load(path.read_text())
    y.update(result='no_run_end', run_end=dict(t_rx_us=None, line=''))
    path.write_text(yaml.safe_dump(y))
    (cap / 'esp32_events.txt').write_text(f"{RS_RX}\t{y['run_start']['line']}\n")   # no #run_end, no #run_stats


def test_r3_3_v4_data_counters_rise_without_run_end_and_stats(tmp_path, steps, capsys):
    # Sol vòng 4 S6T9-R3-3: #run_end and #run_stats both missing; the DATA rows before STOP show log_qdrop 0 -> 1
    # and log_send_err 0 -> 2. The loss is seen in the data at hand: mã 1, not mã 3.
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    _no_run_end(cap)
    data = cap / 'esp32_data.txt'
    lines = data.read_text().splitlines(keepends=True)
    lines[30_001:] = [ln.replace(',0,0\n', ',1,2\n') for ln in lines[30_001:]]
    data.write_text(''.join(lines))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 1
    res = json.loads((tmp_path / 'out/t9_bang.json').read_text(encoding='utf-8'))['t2']
    assert res['esp32_coverage']['data_counter_rise'] == ['qdrop', 'send_err']
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=1'


def test_r4_1_malformed_row_after_stop_is_outside_the_window(tmp_path, steps, capsys):
    # Sol vòng 4 S6T9-R4-1: clean DATA up to STOP, H2 clean, one broken row in the idle tail at STOP + 1.2 s:
    # the ESP32 DATA window ends at STOP (V2-1), so the run stays inconclusive (mã 3), not a failure.
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    _no_run_end(cap)
    data = cap / 'esp32_data.txt'
    data.write_text(data.read_text() + f'{STOP + 1_200_000}\t273000000,x,0,0\n')
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 3
    res = json.loads((tmp_path / 'out/t9_bang.json').read_text(encoding='utf-8'))['t2']
    assert res['esp32_coverage']['malformed_to_stop'] == 0
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=3,ly_do=khong_du_dieu_kien'
    # the same broken row before STOP is a failure
    data.write_text(data.read_text().replace(f'{STOP + 1_200_000}\t', f'{STOP - 5_000}\t'))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps, out='before') == 1


def test_r2_3_stop_retry_after_run_end_rx(tmp_path, steps):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    path = cap / 'capture.yaml'
    y = yaml.safe_load(path.read_text())
    y['commands'].append(dict(t_us=STOP + 201_000, cmd='STOP pi_stop'))
    path.write_text(yaml.safe_dump(y))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 0
    res = json.loads((tmp_path / 'out/t9_bang.json').read_text(encoding='utf-8'))['t2']
    assert res['stop_us'] == STOP and res['esp32_coverage']['duration_rx_us'] == 610_052_000
    del y['commands'][1]  # With only the late send, STOP cannot explain this #run_end.
    path.write_text(yaml.safe_dump(y))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps, out='late_only') == 2


@pytest.mark.parametrize('source, reason, sec, press, evidence, code', [
    ('panel', 'PC', 11, '10:00:04', 'daemon.log', 0),   # inside by daemon clock, handwritten time outside
    ('panel', 'PC', 5, '10:00:16', 'daemon.log', 1),    # outside by daemon clock, matched within 9 s
    ('panel', 'DUT', 420, '10:07:00', 'daemon.log', 1),
    ('web', 'PC', 420, '10:07:00', 'daemon.log', 1),
    ('panel', 'PC', 420, '10:07:40', 'daemon.log', 1),
    ('panel', 'PC', 420, '10:07:00', 'fault/meta.json', 1),
])
def test_s6t9_4_only_panel_pc_refusal_in_daemon_window(tmp_path, steps, source, reason, sec, press, evidence, code):
    rows, cap = _t2_rows(tmp_path, press='2026-12-05T' + press), _t2_capture(tmp_path)
    wall = datetime.fromisoformat('2026-12-05T10:00:02+07:00') + timedelta(seconds=sec)
    _daemon_log(tmp_path, source, reason, wall.isoformat(), RS_RX + sec*1_000_000)
    rows[-1]['bang_chung'] = evidence
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == code


@pytest.mark.parametrize('wrong', ['profile', 'auto_end', 'start_cmd', 'late_start', 'stop', 'end_id', 'end_reason'])
def test_s6t9_5_capture_must_match_pc_run(tmp_path, steps, wrong, capsys):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    path = cap / 'capture.yaml'
    y = yaml.safe_load(path.read_text())
    if wrong == 'profile':
        y['profile'] = 'zero'
    elif wrong == 'auto_end':
        y['auto_end'] = 1
    elif wrong == 'start_cmd':
        y['commands'][0]['cmd'] = 'START zero 610 0'
    elif wrong == 'late_start':
        y['commands'][0]['t_us'] = RS_RX + 1
    elif wrong == 'stop':
        y['commands'].pop()
    else:
        end = y['run_end']['line']
        y['run_end']['line'] = end.replace('run=7', 'run=8') if wrong == 'end_id' else end.replace('pi_stop', 'panel')
        ev = cap / 'esp32_events.txt'
        ev.write_text(ev.read_text().replace(end, y['run_end']['line']))
    path.write_text(yaml.safe_dump(y))
    capsys.readouterr()
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 2
    assert '#ket_qua' not in capsys.readouterr().out


@pytest.mark.parametrize('anchor, view, code', [
    ('00', '10:00:13', 0), ('00', '10:00:12', 3), ('00', '10:00:11', 1),
    ('00.500', '10:00:12.501', 0), ('00.500', '10:00:12.500', 3),
    ('00.500', '10:10:12.501', 1), ('00.500', '10:10:12.499', 0),
])
def test_s6t9_6_wall_resolution_at_both_edges(tmp_path, steps, anchor, view, code, capsys):
    rows, cap = _t2_rows(tmp_path, '2026-12-05T' + view), _t2_capture(tmp_path)
    path = cap / 'capture.yaml'
    path.write_text(path.read_text().replace('10:00:00+07:00', '10:00:' + anchor + '+07:00'))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == code
    suffix = ',ly_do=chua_ket_luan' if code == 3 else ''
    assert capsys.readouterr().out.splitlines()[-1] == f'#ket_qua,ma={code}{suffix}'


def test_s6t9_6_extra_uncertain_row_does_not_change_pass(tmp_path, steps):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    rows.append(dict(rows[-2], gio='2026-12-05T10:00:12', lan=4))
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 0


def test_s6t9_6_views_share_one_wall_anchor(tmp_path, steps):
    rows, cap = _t2_rows(tmp_path), _t2_capture(tmp_path)
    rows[-4]['gio'] = '2026-12-05T10:00:12.250000'
    rows[-2]['gio'] = '2026-12-05T10:10:12.750000'
    # These two views cannot both be inside: one needs the anchor offset <= .250, the other >= .750.
    assert _bang(tmp_path, rows, '--capture-t2', cap, '--steps-t2', steps) == 1


def test_s6t9_7_input_errors_never_close_a_run(tmp_path, capsys):
    ev = capture(tmp_path, [])
    args = ['ack', '--stop', str(tmp_path / 'missing'), '--capture', str(ev), '--out', str(tmp_path / 'out')]
    assert t9.main(args) == 2
    assert '#ket_qua' not in capsys.readouterr().out
    _evidence(tmp_path)
    rows = _good_rows()
    capsys.readouterr()
    rows[0]['bang_chung'] = 'missing/meta.json'
    assert _bang(tmp_path, rows) == 2
    assert '#ket_qua' not in capsys.readouterr().out


@pytest.mark.parametrize('dt, sent, code', [(40_000, True, 0), (145_000, True, 1), (0, False, 3)])
def test_s6t9_7_ack_result_is_last_line(tmp_path, dt, sent, code, capsys):
    cap = capture(tmp_path, [(1, RS.format(run=1)), (500+dt, RE.format(run=1, reason='panel'))])
    m = stop_meta(tmp_path, 500, sent=sent)
    assert t9.main(['ack', '--stop', str(m), '--capture', str(cap), '--out', str(tmp_path / 'out')]) == code
    detail, result = capsys.readouterr().out.splitlines()
    assert detail.startswith('#ack,')
    assert result == f'#ket_qua,ma={code}' + (',ly_do=thieu_bang_chung' if code == 3 else '')

