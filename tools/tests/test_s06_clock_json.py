"""S6K5-02 (Sol round 5 S06, v3.7 K23): the marker clock comes from the clock.json of the same run (anti mix-up,
L183), and with it the J/I cover and the epoch anchor use the same clock as the window. S6K5-14: T6 takes u_duty
from la_duty.json of the same run.
Written by Claude (CODE_S06, 02/12/2026). Run: python -m pytest tools/tests/test_s06_clock_json.py"""
import json
import os
import sys
from types import SimpleNamespace

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
import s06_frames_decode as dec  # noqa: E402
import s06_stream as stm  # noqa: E402
import s06_t6_check as t6  # noqa: E402


def _files(tmp_path):
    fr, ev = tmp_path / 'R_frames.npz', tmp_path / 'events.txt'
    fr.write_bytes(b'x')
    ev.write_text('x\n')
    return str(fr), str(ev)


def _clock(tmp_path, fr, ev, **kw):
    c = dict(offset_us=-2e6, rate=1.00002, delta_sync_us=12.5, ma=0, frames=os.path.basename(fr),
             esp32_events=os.path.basename(ev), frames_abs=os.path.abspath(fr), esp32_events_abs=os.path.abspath(ev))
    c.update(kw)
    p = tmp_path / 'clock.json'
    p.write_text(json.dumps(c))
    return str(p)


def _ns(cj, delta=True):
    a = SimpleNamespace(clock_json=cj, clock_affine=None)
    if delta:
        a.delta_sync_us = None
    return a


def test_clock_json_of_the_run_fills_the_affine(tmp_path):
    fr, ev = _files(tmp_path)
    a = _ns(_clock(tmp_path, fr, ev))
    assert stm.apply_clock_json(a, fr, ev) is None
    assert a.clock_affine == [-2e6, 1.00002] and a.delta_sync_us == 12.5
    b = _ns(_clock(tmp_path, fr, ev), delta=False)                       # tools without --delta-sync-us
    assert stm.apply_clock_json(b, fr, ev) is None and not hasattr(b, 'delta_sync_us')


def test_clock_json_of_another_run_is_refused(tmp_path):
    fr, ev = _files(tmp_path)
    (tmp_path / 'other').mkdir()
    fr2, ev2 = _files(tmp_path / 'other')
    assert 'không phải file của lệnh này' in stm.apply_clock_json(_ns(_clock(tmp_path, fr2, ev)), fr, ev)
    assert 'không phải file của lệnh này' in stm.apply_clock_json(_ns(_clock(tmp_path, fr, ev2)), fr, ev)


@pytest.mark.parametrize('kw, msg', [(dict(ma=1, problem='x'), 'mã 1'), (dict(offset_us=None), 'offset_us'),
                                     (dict(delta_sync_us=None), 'delta_sync_us')])
def test_clock_json_that_cannot_be_used(tmp_path, kw, msg):
    fr, ev = _files(tmp_path)
    assert msg in stm.apply_clock_json(_ns(_clock(tmp_path, fr, ev, **kw)), fr, ev)


def test_clock_json_and_manual_numbers_together_refused(tmp_path):
    fr, ev = _files(tmp_path)
    a = _ns(_clock(tmp_path, fr, ev))
    a.clock_affine = [0.0, 1.0]
    assert 'chỉ dùng một' in stm.apply_clock_json(a, fr, ev)


def test_cli_tools_refuse_a_clock_json_of_another_run(tmp_path):
    import s06_t1_check as t1
    import s06_t4_values as t4
    import s06_z8_check as z8
    import t3b_score as t3b
    fr, ev = _files(tmp_path)
    (tmp_path / 'other').mkdir()
    fr2, _ = _files(tmp_path / 'other')
    cj = _clock(tmp_path, fr2, ev)
    out = str(tmp_path / 'o')
    assert t1.main([fr, '--out', out, '--esp32-events', ev, '--clock-json', cj]) == 2
    assert t4.main([fr, ev, '--out', out, '--clock-json', cj]) == 2
    assert t6.main([fr, '--esp32-events', ev, '--out', out, '--clock-json', cj]) == 2
    assert z8.main([fr, '--esp32-events', ev, '--h7-serial', ev, '--out', out, '--test', 'heavy',
                    '--clock-json', cj]) == 2
    assert t3b.main(['--schedule', ev, '--frames', fr, '--esp32-events', ev, '--out', out, '--clock-json', cj]) == 2
    assert t3b.main(['--schedule', ev, '--frames', fr, '--esp32-events', ev, '--out', out]) == 2   # no clock at all


def test_s6k5_02_jj_cover_on_the_window_clock():
    # the window is on the marker clock; J received late over UDP cover it on t_rx but not on t_pi_map
    t_send = [0.0, 30e6]
    J = [dict(t_rx=0.0, t_pi_map=2.5e6), dict(t_rx=30e6, t_pi_map=30e6)]
    win = (3e6, 27e6)
    assert dec.pad_check(win, t_send, J, [], j_time='t_rx') == ''
    assert 'J/I' in dec.pad_check(win, t_send, J, [], j_time='t_pi_map')


def test_s6k5_14_t6_u_duty_from_la_duty_json(tmp_path):
    _, ev = _files(tmp_path)
    p = tmp_path / 'la_duty.json'
    p.write_text(json.dumps(dict(u_duty=0.0034, exit_code=0, esp32_events=os.path.abspath(ev))))
    a = SimpleNamespace(la_duty=str(p), u_duty=None, esp32_events=ev)
    assert t6.la_duty_from_json(a) is None and a.u_duty == 0.0034
    p.write_text(json.dumps(dict(u_duty=None, exit_code=3, esp32_events=os.path.abspath(ev))))
    assert 'không có u_duty' in t6.la_duty_from_json(SimpleNamespace(la_duty=str(p), u_duty=None, esp32_events=ev))
    (tmp_path / 'b').mkdir()
    _, ev2 = _files(tmp_path / 'b')
    p.write_text(json.dumps(dict(u_duty=0.0034, exit_code=0, esp32_events=os.path.abspath(ev2))))
    assert 'không phải file' in t6.la_duty_from_json(SimpleNamespace(la_duty=str(p), u_duty=None, esp32_events=ev))
