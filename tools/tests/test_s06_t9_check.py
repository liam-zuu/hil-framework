"""Tests of tools/s06_t9_check.py (S06 T9): STOP ACK and the panel function table. Line formats as the real
capture S06/2026-12-03_thu_T6b (s06_load 4b63f13: '#run_start,run=1,...', '#run_end,run=1,...,reason=...').
Run: python -m pytest tools/tests/test_s06_t9_check.py -q"""
import csv
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import s06_t9_check as t9  # noqa: E402

RS = '#run_start,run={run},first_data_seq=23689,timestamp_us=238036157,profile=heavy,duration_s=610,auto_end=0,' \
     'fw=4b63f138d2ec,dirty=0,env=s06_load,cfg_hash=7147dc16,imu_init=0,imu_init_ms=455,qseq=20440'
RE = '#run_end,run={run},last_data_seq=27188,log_qdrop=345,log_send_err=0,timestamp_us=273036448,reason={reason},' \
     'elapsed_us=35000291,log_qdrop_run=0,ev_qdrop_run=0,enc_ovf_run=0,imu_drop_run=0/0/3,gyro_gap_max_us=11433,qseq=41986'


def capture(tmp_path, lines, name='cap', yaml_extra=None):
    d = tmp_path / name
    d.mkdir()
    (d / 'esp32_events.txt').write_text(''.join(f'{t}\t{l}\n' for t, l in lines), encoding='utf-8')
    y = dict(started_wall='"2026-12-05T10:00:00+07:00"', t0_rx_us=1_000_000_000, auto_end=0,
             run_start='{t_rx_us: 1002000000, line: "x"}')
    y.update(yaml_extra or {})
    (d / 'capture.yaml').write_text(''.join(f'{k}: {v}\n' for k, v in y.items()), encoding='utf-8')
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


def _evidence(tmp_path):
    (tmp_path / 'run1').mkdir()
    (tmp_path / 'run1' / 'meta.json').write_text(json.dumps(dict(test='A-L1', outcome='user_stop')), encoding='utf-8')
    (tmp_path / 'run2').mkdir()
    (tmp_path / 'run2' / 'meta.json').write_text(json.dumps(dict(test='A-C1', outcome='error', error='ibus_loss')),
                                                 encoding='utf-8')
    (tmp_path / 'ack1').mkdir()
    (tmp_path / 'ack1' / 'ack.json').write_text(json.dumps(dict(ok=True, ack_us=40000)), encoding='utf-8')
    (tmp_path / 'ack2').mkdir()
    (tmp_path / 'ack2' / 'ack.json').write_text(json.dumps(dict(ok=False, ack_us=140000)), encoding='utf-8')


def _good_rows():
    rows = []
    for k in (1, 2, 3):
        g = f'2026-12-05T09:0{k}:00'
        rows += [dict(chuc_nang='xem_trang_thai', lan=k, gio=g, quan_sat='IDLE, H7 on', ket_qua='dung',
                      bang_chung='run1/meta.json'),
                 dict(chuc_nang='chon_cau_hinh', lan=k, gio=g, mong_doi='A-L1', quan_sat='A-L1 shown', ket_qua='dung',
                      bang_chung='run1/meta.json'),
                 dict(chuc_nang='start_stop', lan=k, gio=g, quan_sat='RUN then END', ket_qua='dung',
                      bang_chung='run1/meta.json', ack='ack1/ack.json'),
                 dict(chuc_nang='bao_loi', lan=k, gio=g, quan_sat='FAULT 1 ibus_loss', ket_qua='dung',
                      bang_chung='run2/meta.json')]
    return rows


def test_bang_all_functions_three_times(tmp_path):
    _evidence(tmp_path)
    assert t9.main(['bang', '--table', str(_table(tmp_path, _good_rows())), '--out', str(tmp_path / 'o')]) == 0


@pytest.mark.parametrize('change, want', [
    (dict(chuc_nang='start_stop', field='ack', value='ack2/ack.json'), 'start_stop'),       # ACK over 100 ms
    (dict(chuc_nang='chon_cau_hinh', field='mong_doi', value='A-K1'), 'chon_cau_hinh'),     # another test ran
    (dict(chuc_nang='bao_loi', field='bang_chung', value='run1/meta.json'), 'bao_loi'),     # no error recorded
    (dict(chuc_nang='xem_trang_thai', field='quan_sat', value=''), 'xem_trang_thai'),
    (dict(chuc_nang='xem_trang_thai', field='bang_chung', value='nope/meta.json'), 'xem_trang_thai'),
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


def test_bang_t2_counts_inside_the_scored_ten_minutes(tmp_path):
    _evidence(tmp_path)
    # run_start t_rx 1002 s on the Pi clock = 10:00:02 local (t0_rx_us 1000 s at 10:00:00+07:00): scored 10:00:12-10:10:12
    cap = capture(tmp_path, [], name='t2')
    t2 = [dict(chuc_nang='xem_trang_thai', lan=k, gio=g, quan_sat='RUN', ket_qua='dung', bang_chung='run1/meta.json',
               luot='t2') for k, g in ((1, '2026-12-05T10:01:00'), (2, '2026-12-05T10:05:00'), (3, '2026-12-05T10:09:00'))]
    _daemon_log(tmp_path, '2026-12-05T10:07:02+07:00')
    t2.append(dict(chuc_nang='bao_loi', lan=1, gio='2026-12-05T10:07:00', quan_sat='START: BUSY', ket_qua='dung',
                   bang_chung='daemon.log', luot='t2'))
    args = ['bang', '--table', str(_table(tmp_path, _good_rows() + t2)), '--capture-t2', str(cap)]
    assert t9.main(args + ['--out', str(tmp_path / 'o1')]) == 0
    t2[2]['gio'] = '2026-12-05T10:10:30'                    # after the scored window: only 2 views count
    assert t9.main(['bang', '--table', str(_table(tmp_path, _good_rows() + t2)), '--capture-t2', str(cap),
                    '--out', str(tmp_path / 'o2')]) == 1
    t2[2]['gio'] = '2026-12-05T10:00:13'                    # 1 s after the window opens: near the edge, not counted
    assert t9.main(['bang', '--table', str(_table(tmp_path, _good_rows() + t2)), '--capture-t2', str(cap),
                    '--out', str(tmp_path / 'o3')]) == 1
    res = json.loads((tmp_path / 'o3' / 't9_bang.json').read_text(encoding='utf-8'))
    assert res['t2']['near_edge'] == ['xem_trang_thai 3'] and res['t2']['counts']['xem_trang_thai'] == 2


def test_bang_t2_capture_must_be_a_pi_stop_run(tmp_path):
    _evidence(tmp_path)
    cap = capture(tmp_path, [], name='t2', yaml_extra=dict(auto_end=1))
    assert t9.main(['bang', '--table', str(_table(tmp_path, _good_rows())), '--capture-t2', str(cap),
                    '--out', str(tmp_path / 'o')]) == t9.BAD


def _daemon_log(tmp_path, wall, name='daemon.log'):
    (tmp_path / name).write_text('hil_daemon on /dev/ttyAMA0\n'
                                 f'#start_refused,wall={wall},t_mono_us=1,index=3,name=A-L1,source=panel,reason=PC\n',
                                 encoding='utf-8')


def _t2_rows(bao_loi):
    rows = [dict(chuc_nang='xem_trang_thai', lan=k, gio=g, quan_sat='RUN', ket_qua='dung', bang_chung='run1/meta.json',
                 luot='t2') for k, g in ((1, '2026-12-05T10:01:00'), (2, '2026-12-05T10:05:00'), (3, '2026-12-05T10:09:00'))]
    return rows + [dict(dict(chuc_nang='bao_loi', lan=1, gio='2026-12-05T10:07:00', quan_sat='START: BUSY',
                             ket_qua='dung', luot='t2'), **bao_loi)]


@pytest.mark.parametrize('wall, evidence, code', [
    ('2026-12-05T10:07:03+07:00', 'daemon.log', 0),          # TS-15: refused START logged 3 s after the noted time
    ('2026-12-05T10:07:40+07:00', 'daemon.log', 1),          # the refusal is another press (40 s away)
    ('2026-12-05T10:07:03+07:00', 'run2/meta.json', 1),      # TS-15: a meta.json error is not the T2 evidence
])
def test_bang_t2_bao_loi_is_the_refused_start_in_the_daemon_log(tmp_path, wall, evidence, code):
    _evidence(tmp_path)
    _daemon_log(tmp_path, wall)
    cap = capture(tmp_path, [], name='t2')
    rows = _good_rows() + _t2_rows(dict(bang_chung=evidence))
    assert t9.main(['bang', '--table', str(_table(tmp_path, rows)), '--capture-t2', str(cap),
                    '--out', str(tmp_path / 'o')]) == code

