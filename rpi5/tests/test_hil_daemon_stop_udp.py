"""S06 T9 (spec S06 line 135, Z17; CODE 04/12 local_6051a2db): hil_daemon --stop-udp sends 'STOP <reason>' to the
DUT (s06_load, port 5011) after run_hil.py reports STOPPING, and records every copy in
meta.json 'stop_udp' (t_mono_us = time.monotonic_ns() // 1000 before sendto, the clock of tools/s06_logger.py).
run_hil.py is tests/fake_run_hil.py as in test_hil_daemon.py."""
import json
import os
import socket
import sys
import threading
import time

import pytest

import hil_daemon as hd
import panel_proto as pp
from hil_daemon import HilDaemon

STUB = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fake_run_hil.py')


def make(tmp_path, calls, **kw):
    def stop_fn(proc, level):
        calls.append(('signal', level))
        if level:
            proc.kill()
        else:
            proc.stdin.write('STOP\n')
            proc.stdin.flush()
    return HilDaemon(str(tmp_path), tests=[('T-1', ['--test', 'A-L1'])],
                     child_cmd=lambda args: [sys.executable, '-u', STUB, *args], stop_fn=stop_fn,
                     busy_check=lambda pid: False, **kw)


def wait_state(d, states, timeout=10.0):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if d.snapshot().run_state in states and (d.snapshot().run_state in pp.ST_ACTIVE or d.proc is None):
            return
        time.sleep(0.01)
    raise AssertionError(f'state {d.snapshot().run_state} never in {states}')


def meta(d):
    with open(os.path.join(d.run_dir, 'meta.json'), encoding='utf-8') as f:
        return json.load(f)


@pytest.fixture
def run_env(monkeypatch):
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')


def test_s6t9_2_stop_waits_for_plant_zero_and_records_every_copy(tmp_path, run_env, monkeypatch):
    monkeypatch.setattr(hd, 'STOP_UDP_GAP_S', 0.005)  # the fake plant spends only 50 ms in STOPPING
    calls = []
    d = make(tmp_path, calls, stop_udp='10.0.0.2', udp_sendto=lambda b, a: calls.append(('udp', b, a)))
    d.start(0)
    wait_state(d, (pp.ST_RUN,))
    t_before = time.monotonic_ns() // 1000
    assert d.stop() == pp.RES_OK and d.stop() == pp.RES_OK               # STOP again: no new copies
    wait_state(d, (pp.ST_END,))
    time.sleep(hd.STOP_UDP_GAP_S * hd.STOP_UDP_COPIES + 0.2)
    assert calls[0] == ('signal', 0) and calls[1] == ('udp', b'STOP panel', ('10.0.0.2', hd.S06_CMD_PORT))
    rec = meta(d)['stop_udp']
    assert 1 <= len(rec) <= hd.STOP_UDP_COPIES
    assert len(rec) == sum(1 for c in calls if c[0] == 'udp')
    assert [r['text'] for r in rec] == ['STOP panel'] * len(rec)
    assert all(r['sent'] is True and r['to'] == '10.0.0.2:5011' for r in rec)
    t = [r['t_mono_us'] for r in rec]
    log = (tmp_path / meta(d)['run_id'] / 'run_hil.log').read_text(encoding='utf-8')
    zero_us = int(log.split('#phase,STOPPING,t_ns=')[1].splitlines()[0]) // 1000
    assert t_before <= meta(d)['stop_request_us'] <= zero_us == meta(d)['plant_zero_us'] <= t[0]
    assert t == sorted(t)
    assert meta(d)['outcome'] == 'user_stop'


def test_without_stop_udp_nothing_is_sent(tmp_path, run_env):
    calls = []
    d = make(tmp_path, calls, udp_sendto=lambda b, a: calls.append(('udp', b, a)))
    d.start(0)
    wait_state(d, (pp.ST_RUN,))
    d.stop()
    wait_state(d, (pp.ST_END,))
    assert not [c for c in calls if c[0] == 'udp'] and 'stop_udp' not in meta(d)


def test_real_udp_datagram_and_the_clock(tmp_path, run_env):
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', 0))
    rx.settimeout(5)
    port = rx.getsockname()[1]
    d = make(tmp_path, [], stop_udp=f'127.0.0.1:{port}')
    d.start(0)
    wait_state(d, (pp.ST_RUN,))
    d.stop()
    data, _ = rx.recvfrom(100)
    t_rx = time.monotonic_ns() // 1000
    rx.close()
    wait_state(d, (pp.ST_END,))
    assert data == b'STOP panel'
    first = meta(d)['stop_udp'][0]
    assert first['t_mono_us'] <= t_rx and first['to'] == f'127.0.0.1:{port}'


def test_send_error_is_recorded_and_the_run_still_stops(tmp_path, run_env):
    calls = []

    def bad(b, a):
        raise OSError('network unreachable')
    d = make(tmp_path, calls, stop_udp='10.0.0.2:6000', udp_sendto=bad)
    d.start(0)
    wait_state(d, (pp.ST_RUN,))
    assert d.stop() == pp.RES_OK
    wait_state(d, (pp.ST_END,))
    time.sleep(hd.STOP_UDP_GAP_S * hd.STOP_UDP_COPIES + 0.2)
    rec = meta(d)['stop_udp']
    assert rec[0]['sent'] is False and 'unreachable' in rec[0]['err'] and rec[0]['to'] == '10.0.0.2:6000'
    assert ('signal', 0) in calls and meta(d)['outcome'] == 'user_stop'


def test_shutdown_stop_says_shutdown(tmp_path, run_env):
    calls = []
    d = make(tmp_path, calls, stop_udp='10.0.0.2', udp_sendto=lambda b, a: calls.append(('udp', b, a)))
    d.start(0)
    wait_state(d, (pp.ST_RUN,))
    assert d.shutdown()
    assert ('udp', b'STOP shutdown', ('10.0.0.2', hd.S06_CMD_PORT)) in calls


@pytest.mark.parametrize('next_run', [False, True])
def test_s6t9_8_retry_wakes_after_run_closed_or_replaced(tmp_path, run_env, monkeypatch, next_run):
    calls = []
    d = make(tmp_path, calls, stop_udp='10.0.0.2', udp_sendto=lambda b, a: calls.append(('udp', b)))
    asleep, wake, finished = threading.Event(), threading.Event(), threading.Event()
    retry = d._udp_more

    def delayed(text, rec):
        asleep.set()
        wake.wait(10)
        try:
            retry(text, rec)
        finally:
            finished.set()

    monkeypatch.setattr(d, '_udp_more', delayed)
    try:
        assert d.start(0) == pp.RES_OK
        wait_state(d, (pp.ST_RUN,))
        assert d.stop() == pp.RES_OK and asleep.wait(5)
        wait_state(d, (pp.ST_END,))
        if next_run:
            deadline = time.monotonic() + 5
            while d.snapshot().check_code == pp.CHK_RUNNING and time.monotonic() < deadline:
                time.sleep(0.01)
            assert d.start(0) == pp.RES_OK
            wait_state(d, (pp.ST_RUN,))
        wake.set()
        assert finished.wait(5)
        assert [c for c in calls if c[0] == 'udp'] == [('udp', b'STOP panel')]
    finally:
        wake.set()
        d.shutdown()


@pytest.mark.parametrize('text, want', [('10.0.0.2', ('10.0.0.2', 5011)), ('192.168.1.181:6000', ('192.168.1.181', 6000))])
def test_parse_stop_udp(text, want):
    assert hd.parse_stop_udp(text) == want


@pytest.mark.parametrize('text', ['esp32.local', '10.0.0.2:0', '10.0.0.2:70000', '10.0.0.2:x', '10.0.0.256'])
def test_parse_stop_udp_refuses(text):
    with pytest.raises(ValueError):
        hd.parse_stop_udp(text)


def test_cli_option_reaches_the_daemon():
    import inspect
    src = inspect.getsource(hd)
    assert "ap.add_argument('--stop-udp', type=parse_stop_udp" in src and 'stop_udp=None if a.stop_udp is None' in src
