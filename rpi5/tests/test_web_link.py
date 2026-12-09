"""web_link.py: the HTTP side of hil_daemon for the panel web (contract
03_CODE/docs/panel/2026-11-28_Hop_dong_web_hil_daemon_v1.md, web-hil-v1). Real HTTP on 127.0.0.1
(port chosen by the OS), one HilDaemon shared with PanelLink as on the Pi; run_hil.py replaced by
tests/fake_run_hil.py as in test_hil_daemon.py. Checks: token (401, nothing called), frame
errors (400, nothing called), the info and status fields, START from both sides (one owner of the
run: the second gets BUSY, also when both press at the same moment), STOP from the web while the
panel's run is running, meta.json source, token file rules."""
import http.client
import json
import math
import os
import socket
import stat
import sys
import threading
import time

import pytest

import panel_link
import panel_proto as pp
from panel_link import RunSnapshot
from test_hil_daemon import make, run_meta, wait_for
import web_link

TOKEN = 'k3y-for-tests-only'


class Spy:
    """RunControl that records every call: a refused request must call nothing."""

    def __init__(self, snap=None):
        self.calls = []
        self.snap = snap or RunSnapshot()
        self._checkout = {'branch': 'b', 'sha': 'abc', 'dirty': False}

    def profiles(self):
        self.calls.append('profiles')
        return ['T-1', 'T-2']

    def select(self, index):
        self.calls.append(('select', index))
        return pp.RES_OK

    def start(self, index, source='panel'):
        self.calls.append(('start', index, source))
        return pp.RES_OK

    def start_run_no(self, index, source='panel'):
        self.calls.append(('start', index, source))
        return pp.RES_OK, 1

    def stop(self):
        self.calls.append('stop')
        return pp.RES_OK

    def snapshot(self):
        self.calls.append('snapshot')
        return self.snap


@pytest.fixture
def serve():
    links = []

    def _serve(daemon, token=TOKEN):
        w = web_link.WebLink(daemon, token, host='127.0.0.1', port=0).start()
        links.append(w)
        return w

    yield _serve
    for w in links:
        w.close()


def call(w, method, path, body=None, token=TOKEN, raw=None, headers=None):
    c = http.client.HTTPConnection('127.0.0.1', w.port, timeout=5)
    h = dict(headers or {})
    if token is not None:
        h['X-HIL-Token'] = token
    data = raw if raw is not None else (json.dumps(body).encode() if body is not None else None)
    if data is not None:
        h['Content-Type'] = 'application/json'
    c.request(method, path, body=data, headers=h)
    r = c.getresponse()
    text = r.read().decode('utf-8')
    c.close()
    return r.status, (json.loads(text) if text else None)


# ── token and frame errors: nothing reaches the daemon ─────────────────────

@pytest.mark.parametrize('token', [None, '', 'wrong', TOKEN + 'x', TOKEN.upper()])
@pytest.mark.parametrize('method,path,body', [
    ('GET', '/api/hil/info', None), ('GET', '/api/hil/status', None),
    ('POST', '/api/hil/select', {'index': 0}), ('POST', '/api/hil/start', {'index': 0}),
    ('POST', '/api/hil/stop', {}),
])
def test_wrong_or_missing_token_is_401_and_calls_nothing(serve, token, method, path, body):
    spy = Spy()
    w = serve(spy)
    code, out = call(w, method, path, body, token=token)
    assert code == 401 and 'error' in out
    assert spy.calls == []


@pytest.mark.parametrize('raw', [b'', b'{', b'[]', b'null', b'{"idx": 0}', b'{"index": "0"}',
                                 b'{"index": 1.0}', b'{"index": true}', b'{"index": null}',
                                 b'\xff\xfe'])
@pytest.mark.parametrize('path', ['/api/hil/select', '/api/hil/start'])
def test_bad_frame_is_400_and_calls_nothing(serve, raw, path):
    spy = Spy()
    w = serve(spy)
    code, out = call(w, 'POST', path, raw=raw)
    assert code == 400 and 'error' in out
    assert spy.calls == []


def test_stop_body_must_be_an_object_when_present(serve):
    spy = Spy()
    w = serve(spy)
    assert call(w, 'POST', '/api/hil/stop', raw=b'[1]')[0] == 400
    assert call(w, 'POST', '/api/hil/stop', raw=b'{')[0] == 400
    assert call(w, 'POST', '/api/hil/stop', raw=b'null')[0] == 400       # Sol WEB-7: null is not empty
    assert spy.calls == []
    assert call(w, 'POST', '/api/hil/stop', raw=b'') == (200, {'res': 'OK'})
    assert call(w, 'POST', '/api/hil/stop', {}) == (200, {'res': 'OK'})
    assert spy.calls == ['stop', 'stop']


def raw_exchange(w, data, shut_write=False, wait_s=5.0):
    """Send raw bytes, optionally close our sending side, return what the server sends back."""
    s = socket.create_connection(('127.0.0.1', w.port), timeout=wait_s)
    try:
        s.sendall(data)
        if shut_write:
            s.shutdown(socket.SHUT_WR)
        out = b''
        while True:
            try:
                part = s.recv(4096)
            except (ConnectionResetError, ConnectionAbortedError):
                break
            if not part:
                break
            out += part
        return out
    finally:
        s.close()


def head(token=TOKEN, method='POST', path='/api/hil/start', extra=''):
    return (f'{method} {path} HTTP/1.0\r\nHost: x\r\nX-HIL-Token: {token}\r\n{extra}\r\n').encode('latin-1')


def test_too_big_body_is_refused_before_it_is_sent(serve):
    # Sol WEB-15: only the header goes out; the 413 must come back without the body
    spy = Spy()
    w = serve(spy)
    out = raw_exchange(w, head(extra='Content-Length: 5000\r\n'), wait_s=3.0)
    assert out.startswith(b'HTTP/1.0 413') and spy.calls == []


@pytest.mark.parametrize('extra,body,why', [
    ('Content-Length: 12\r\n', b'{"index":0}', 'body shorter than declared'),
    ('Transfer-Encoding: chunked\r\n', b'2\r\n{}\r\n0\r\n\r\n', 'chunked STOP'),
    ('Content-Length: 11\r\nContent-Length: 11\r\n', b'{"index":0}', 'repeated length'),
    ('Content-Length: +11\r\n', b'{"index":0}', 'signed length'),
    ('Content-Length: \xb2\r\n', b'{', 'non-ASCII digit (Sol WEB2-3)'),
])
def test_bad_http_framing_is_400_and_calls_nothing(serve, extra, body, why):
    # Sol WEB-6, WEB2-3, WEB2-5; the answer is the JSON 400, not a dropped connection
    spy = Spy()
    w = serve(spy)
    path = '/api/hil/stop' if 'chunked' in why else '/api/hil/start'
    out = raw_exchange(w, head(path=path, extra=extra).decode('latin-1').encode('latin-1') + body, shut_write=True)
    assert b'"error"' in out, why
    assert out.startswith(b'HTTP/1.0 400'), why
    assert spy.calls == []


def test_get_with_a_body_is_400(serve):
    spy = Spy()
    w = serve(spy)
    out = raw_exchange(w, head(method='GET', path='/api/hil/status', extra='Content-Length: 2\r\n') + b'{}',
                       shut_write=True)
    assert out.startswith(b'HTTP/1.0 400') and spy.calls == []


@pytest.mark.parametrize('raw', [b'{"index": 0, "x": NaN}', b'{"index": 0, "x": Infinity}',
                                 b'{"index": -Infinity}'])
def test_json_constants_outside_json_are_400(serve, raw):
    # Sol WEB-7
    spy = Spy()
    w = serve(spy)
    assert call(w, 'POST', '/api/hil/start', raw=raw)[0] == 400 and spy.calls == []


@pytest.mark.parametrize('method', ['PATCH', 'PUT', 'DELETE', 'OPTIONS', 'HEAD', 'TRACE', 'CONNECT'])
def test_other_methods_go_through_the_token_then_405(serve, method):
    # Sol WEB-8
    spy = Spy()
    w = serve(spy)
    assert raw_exchange(w, head(token='bad', method=method, path='/api/hil/status')).startswith(b'HTTP/1.0 401')
    out = raw_exchange(w, head(method=method, path='/api/hil/status'))
    assert out.startswith(b'HTTP/1.0 405') and b'Allow: GET' in out
    assert spy.calls == []


def test_connections_over_the_limit_are_closed_and_slots_come_back(serve):
    # Sol WEB-4: idle connections cannot use up the daemon's threads
    spy = Spy()
    w = serve(spy)
    idle = [socket.create_connection(('127.0.0.1', w.port), timeout=5) for _ in range(web_link.MAX_CONN)]
    time.sleep(0.3)                                                   # all accepted, each holds a slot
    extra = socket.create_connection(('127.0.0.1', w.port), timeout=5)
    try:
        extra.sendall(head(method='GET', path='/api/hil/status'))
        try:
            got = extra.recv(100)
        except (ConnectionResetError, ConnectionAbortedError):
            got = b''
        assert got == b''                                             # closed at accept, no answer
    finally:
        extra.close()
    for s in idle:
        s.close()
    t_end = time.monotonic() + 5
    while time.monotonic() < t_end:
        try:
            if call(w, 'GET', '/api/hil/status')[0] == 200:
                break
        except OSError:
            pass
        time.sleep(0.05)
    assert call(w, 'GET', '/api/hil/status')[0] == 200


def test_unknown_path_and_wrong_method(serve):
    spy = Spy()
    w = serve(spy)
    assert call(w, 'GET', '/api/hil/nothing')[0] == 404
    assert call(w, 'GET', '/')[0] == 404
    assert call(w, 'POST', '/api/hil/status', {})[0] == 405
    assert call(w, 'GET', '/api/hil/start')[0] == 405
    assert spy.calls == []


# ── fields ────────────────────────────────────────────────────────────────

def test_info_follows_the_contract(serve):
    spy = Spy(RunSnapshot(ctrl='LADRC'))
    w = serve(spy)
    code, out = call(w, 'GET', '/api/hil/info')
    assert code == 200
    assert out == {'contract': 'web-hil-v1', 'tests': [{'index': 0, 'name': 'T-1'}, {'index': 1, 'name': 'T-2'}],
                   'ctrl': 'LADRC', 'checkout': {'branch': 'b', 'sha': 'abc', 'dirty': False},
                   'mode': 'panel', 'data_valid': False}


def test_status_names_and_result_rule():
    snap = RunSnapshot(run_state=pp.ST_RUN, phase_s=1.25, profile=1, outcome=pp.OUT_NONE,
                       quality=pp.Q_LOST | pp.Q_DUT_UNCONF, h7_ok=True, esp32_ok=None, error_code=0,
                       error_text='', ctrl='PID', loop_us=None, overruns=None, result=('old line',),
                       run_no=3, result_run=2)
    s = web_link.status_json(snap)
    assert s == {'run_state': 'RUN', 'active': True, 'phase_s': 1.25, 'profile': 1, 'run_no': 3,
                 'result_run': 2, 'outcome': 'NONE', 'quality': ['LOST', 'DUT_UNCONF'], 'h7_ok': True,
                 'esp32_ok': None, 'ctrl': 'PID', 'loop_us': None, 'overruns': None, 'error_code': 0,
                 'error_text': '', 'result': []}                      # running: no result lines
    end = RunSnapshot(run_state=pp.ST_END, outcome=pp.OUT_USER_STOP, result=('a', 'b'), run_no=3, result_run=3,
                      loop_us=42, overruns=1)
    s = web_link.status_json(end)
    assert s['run_state'] == 'END' and not s['active'] and s['outcome'] == 'USER_STOP'
    assert s['result'] == ['a', 'b'] and s['loop_us'] == 42 and s['overruns'] == 1
    assert web_link.status_json(RunSnapshot(run_state=pp.ST_END, result=('a',), result_run=0))['result'] == []
    assert web_link.status_json(RunSnapshot(profile=None))['profile'] is None
    for st, name in [(pp.ST_IDLE, 'IDLE'), (pp.ST_PREPARE, 'PREPARE'), (pp.ST_ARM, 'ARM'),
                     (pp.ST_STOPPING, 'STOPPING'), (pp.ST_ERROR, 'ERROR')]:
        assert web_link.status_json(RunSnapshot(run_state=st))['run_state'] == name
    assert web_link.status_json(RunSnapshot(quality=pp.Q_SP_STALE | pp.Q_SPI_STALE | pp.Q_DATA_INVALID))[
        'quality'] == ['SP_STALE', 'SPI_STALE', 'DATA_INVALID']


def test_res_names_are_the_res_constants_without_prefix():
    assert web_link.RES_NAME == {pp.RES_NONE: 'NONE', pp.RES_OK: 'OK', pp.RES_BUSY: 'BUSY',
                                 pp.RES_BAD_PROFILE: 'BAD_PROFILE', pp.RES_NOT_IDLE: 'NOT_IDLE',
                                 pp.RES_UNKNOWN: 'UNKNOWN', pp.RES_FAILED: 'FAILED'}


# ── one owner of the run (real HilDaemon, fake run_hil.py) ────────────────

def test_web_start_runs_with_source_web_and_panel_start_gets_busy(serve, tmp_path, monkeypatch):
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')
    d = make(tmp_path)
    d.h7_ok = True
    w = serve(d)
    code, out = call(w, 'POST', '/api/hil/start', {'index': 1})
    assert code == 200 and out == {'res': 'OK', 'run_no': 1}
    assert d.start(0) == pp.RES_BUSY                                 # the panel, while the web run runs
    assert call(w, 'POST', '/api/hil/start', {'index': 0}) == (200, {'res': 'BUSY', 'run_no': 1})
    assert call(w, 'POST', '/api/hil/select', {'index': 0}) == (200, {'res': 'BUSY'})
    wait_for(d, (pp.ST_RUN,))
    assert run_meta(d)['source'] == 'web' and run_meta(d)['mode'] == 'panel'
    assert run_meta(d)['data_valid'] is False
    # Liam 01/12: the panel shows a WEB chip for this run (EXTRA bit 2), on RUN and after it
    assert d.snapshot().web_run and panel_link.extra_of(d.snapshot(), 1).flags & pp.X_WEB_RUN
    assert call(w, 'POST', '/api/hil/stop', {}) == (200, {'res': 'OK'})
    s = wait_for(d, (pp.ST_END,))
    assert s.outcome == pp.OUT_USER_STOP and s.web_run


def test_panel_start_has_source_panel_and_web_start_gets_busy(serve, tmp_path, monkeypatch):
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')
    d = make(tmp_path)
    d.h7_ok = True
    w = serve(d)
    assert d.start(0) == pp.RES_OK                                   # PanelLink calls start(index)
    assert call(w, 'POST', '/api/hil/start', {'index': 1}) == (200, {'res': 'BUSY', 'run_no': 1})
    assert run_meta(d)['source'] == 'panel'
    wait_for(d, (pp.ST_RUN,))
    assert not d.snapshot().web_run and not panel_link.extra_of(d.snapshot(), 1).flags & pp.X_WEB_RUN
    _, st = call(w, 'GET', '/api/hil/status')
    assert st['run_state'] == 'RUN' and st['active'] and st['profile'] == 0 and st['result'] == []
    # STOP from the web while the panel's run is running: same effect as the panel's STOP
    assert call(w, 'POST', '/api/hil/stop', {}) == (200, {'res': 'OK'})
    s = wait_for(d, (pp.ST_END,))
    assert s.outcome == pp.OUT_USER_STOP and run_meta(d)['outcome'] == 'user_stop'
    _, st = call(w, 'GET', '/api/hil/status')
    assert st['run_state'] == 'END' and st['outcome'] == 'USER_STOP' and st['result_run'] == 1
    assert st['result'] and st['result'] == list(s.result)
    assert call(w, 'POST', '/api/hil/stop', {}) == (200, {'res': 'NOT_IDLE'})


def test_web_and_panel_press_start_at_the_same_moment_one_run_only(serve, tmp_path, monkeypatch):
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')
    for k in range(5):
        d = make(tmp_path / f'r{k}')
        d.h7_ok = True
        w = serve(d)
        gate = threading.Barrier(2)
        got = {}

        def web():
            gate.wait()
            got['web'] = call(w, 'POST', '/api/hil/start', {'index': 1})[1]['res']

        def panel():
            gate.wait()
            got['panel'] = d.start(0)

        ts = [threading.Thread(target=web), threading.Thread(target=panel)]
        for t in ts:
            t.start()
        for t in ts:
            t.join(10)
        results = sorted([got['web'], {pp.RES_OK: 'OK', pp.RES_BUSY: 'BUSY'}[got['panel']]])
        assert results == ['BUSY', 'OK'], got
        assert d.snapshot().run_no == 1 and len(os.listdir(tmp_path / f'r{k}')) == 1
        d.stop()
        wait_for(d, (pp.ST_END,))


def test_stop_in_error_acknowledges_from_the_web(serve, tmp_path, monkeypatch):
    monkeypatch.setenv('FAKE_RUN_HIL', 'crash')
    d = make(tmp_path)
    d.h7_ok = True
    w = serve(d)
    assert call(w, 'POST', '/api/hil/start', {'index': 0})[1]['res'] == 'OK'
    wait_for(d, (pp.ST_ERROR,))
    _, st = call(w, 'GET', '/api/hil/status')
    assert st['run_state'] == 'ERROR' and st['error_code'] != 0
    assert call(w, 'POST', '/api/hil/stop', {}) == (200, {'res': 'OK'})
    assert d.snapshot().run_state == pp.ST_IDLE


def test_web_requests_do_not_wait_for_the_run(serve, tmp_path, monkeypatch):
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')
    d = make(tmp_path)
    d.h7_ok = True
    w = serve(d)
    t0 = time.monotonic()
    assert call(w, 'POST', '/api/hil/start', {'index': 0})[1]['res'] == 'OK'
    for _ in range(5):
        assert call(w, 'GET', '/api/hil/status')[0] == 200
    assert time.monotonic() - t0 < 3.0                               # a 30 s run is still going
    assert d.snapshot().run_state in pp.ST_ACTIVE
    d.stop()
    wait_for(d, (pp.ST_END,))


# ── token file ────────────────────────────────────────────────────────────

def test_token_file_missing_or_empty_is_refused(tmp_path):
    with pytest.raises(web_link.TokenError):
        web_link.load_token(str(tmp_path / 'none'))
    p = tmp_path / 'empty'
    p.write_text('  \n')
    if os.name == 'posix':
        os.chmod(p, 0o600)
    with pytest.raises(web_link.TokenError):
        web_link.load_token(str(p))


def test_create_token_once_then_load(tmp_path):
    p = str(tmp_path / 'tok')
    assert web_link.create_token(p) is True
    tok = web_link.load_token(p)
    assert len(tok) >= 32 and tok.strip() == tok
    assert web_link.create_token(p) is False and web_link.load_token(p) == tok    # never overwritten
    if os.name == 'posix':
        assert stat.S_IMODE(os.stat(p).st_mode) == 0o600


@pytest.mark.skipif(os.name != 'posix', reason='file modes: run on the Pi')
def test_token_file_readable_by_others_is_refused(tmp_path):
    p = tmp_path / 'tok'
    p.write_text('abcdefabcdefabcdefabcdefabcdefab\n')
    os.chmod(p, 0o644)
    with pytest.raises(web_link.TokenError):
        web_link.load_token(str(p))
    os.chmod(p, 0o600)
    assert web_link.load_token(str(p)) == 'abcdefabcdefabcdefabcdefabcdefab'


def test_daemon_flags_web_port_and_token_file():
    import hil_daemon
    a = hil_daemon.build_parser().parse_args(['--web-port', '8090', '--web-token-file', '/x/tok'])
    assert a.web_port == 8090 and a.web_token_file == '/x/tok'
    a = hil_daemon.build_parser().parse_args([])
    assert a.web_port is None                                         # off unless asked
    assert a.web_token_file == os.path.expanduser('~/.hil_web_token')


# ── review round 1 (Sol WEB-1, 2, 4, 9, 10, 11, 12, 15) ─────────────────

def test_web_start_needs_the_h7_like_the_panel(serve, tmp_path, monkeypatch):
    # Sol WEB-2: the panel's START button needs Pi + H7; so does the web's
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    d = make(tmp_path / 'runs')
    w = serve(d)
    assert not d.h7_ok
    assert call(w, 'POST', '/api/hil/start', {'index': 0}) == (200, {'res': 'BUSY', 'run_no': 0})
    assert d.snapshot().run_state == pp.ST_IDLE and d.proc is None
    assert not (tmp_path / 'runs').exists() or not os.listdir(tmp_path / 'runs')


def test_start_being_read_when_the_daemon_stops_is_busy(serve, tmp_path, monkeypatch):
    # Sol WEB-1: the handler already holds the request when the stop begins
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    d = make(tmp_path / 'runs')
    d.h7_ok = True
    w = serve(d)
    s = socket.create_connection(('127.0.0.1', w.port), timeout=5)
    try:
        body = b'{"index": 0}'
        s.sendall(head(extra=f'Content-Length: {len(body)}\r\n'))     # header only: the handler waits
        time.sleep(0.3)
        d.begin_close()                                                # as main(): before web.close()
        w.close()
        s.sendall(body)
        out = b''
        while True:
            part = s.recv(4096)
            if not part:
                break
            out += part
    finally:
        s.close()
    assert out.startswith(b'HTTP/1.0 200') and json.loads(out.split(b'\r\n\r\n', 1)[1])['res'] == 'BUSY'
    assert d.snapshot().run_state == pp.ST_IDLE and d.proc is None


def test_main_closes_the_daemon_before_the_web(monkeypatch, tmp_path):
    # Sol WEB-1: order in main(): begin_close, then web.close, then shutdown
    import types
    import hil_daemon
    order = []

    class FakeWeb:
        def start(self):
            order.append('web.start')
            raise KeyboardInterrupt                # Ctrl+C right as the web thread starts (Sol WEB2-1)

        def close(self):
            order.append('web.close')

    def no_panel(*a):
        raise AssertionError('not reached')

    monkeypatch.setattr(hil_daemon, 'make_web', lambda a, d: FakeWeb())
    monkeypatch.setattr(hil_daemon, '_serve_panel', no_panel)
    monkeypatch.setattr(hil_daemon.HilDaemon, 'begin_close', lambda self: order.append('begin_close'))
    monkeypatch.setattr(hil_daemon.HilDaemon, 'shutdown', lambda self, *a, **k: order.append('shutdown') or True)
    monkeypatch.setattr(hil_daemon.signal, 'signal', lambda *a: None)
    monkeypatch.setitem(sys.modules, 'serial', types.ModuleType('serial'))
    rc = hil_daemon.main(['--runs-dir', str(tmp_path / 'r'), '--epoch-file', str(tmp_path / 'ep'),
                          '--lock-dir', str(tmp_path / 'lk'), '--web-port', '0'])
    assert rc == 0 and order == ['web.start', 'begin_close', 'web.close', 'shutdown']


def test_stop_still_signals_when_no_thread_can_be_made(tmp_path, monkeypatch):
    # Sol WEB-4: STOP must not depend on creating the escalation thread
    import hil_daemon
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')
    d = make(tmp_path)
    d.start(0)
    wait_for(d, (pp.ST_RUN,))
    real = hil_daemon.threading.Thread

    class NoThread(real):
        def start(self):
            if self.name == 'stop-escalate':
                raise RuntimeError("can't start new thread")
            super().start()

    monkeypatch.setattr(hil_daemon.threading, 'Thread', NoThread)
    assert d.stop() == pp.RES_OK
    assert d._t_stop is None and 0 in d._meta.get('stop_signals', [])
    monkeypatch.setattr(hil_daemon.threading, 'Thread', real)
    s = wait_for(d, (pp.ST_END,))
    assert s.outcome == pp.OUT_USER_STOP


def test_panel_stop_over_the_uart_stops_a_web_run(serve, tmp_path, monkeypatch):
    # Sol WEB-15: the panel side goes through PanelLink (reference panel client), not d.stop()
    from test_panel_link import Wire
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')
    d = make(tmp_path)
    d.h7_ok = True
    w = serve(d)
    wire = Wire(d)
    wire.step(30)
    assert call(w, 'POST', '/api/hil/start', {'index': 1})[1]['res'] == 'OK'
    wait_for(d, (pp.ST_RUN,))
    wire.step(5)
    wire.press(pp.CMD_STOP, 0)
    t_end = time.monotonic() + 10
    while time.monotonic() < t_end and d.snapshot().run_state in pp.ST_ACTIVE:
        wire.step(2)
        time.sleep(0.01)
    s = wait_for(d, (pp.ST_END,))
    assert s.outcome == pp.OUT_USER_STOP and run_meta(d)['source'] == 'web'


def test_start_reply_pairs_res_and_run_no_under_one_lock(tmp_path):
    # Sol WEB-12: res and run_no come from the same call
    d = make(tmp_path)
    d.h7_ok = True
    assert d.start_run_no(5, source='web') == (pp.RES_BAD_PROFILE, 0)


@pytest.mark.parametrize('value,name', [('esp32-s3-devkitc-1', 'PID'), ('wheels_lifted', 'PID'), ('PID', 'PID'),
                                        ('ladrc', 'LADRC'), ('LADRC', 'LADRC'), ('ladrc_wheels_lifted', 'LADRC'),
                                        ('s06_load', ''), ('', ''), ('pid ', 'PID')])
def test_ctrl_names_follow_the_contract(value, name):
    # Sol WEB-10
    assert web_link.ctrl_name(value) == name
    assert web_link.ctrl_display(value) == (name or value.strip().upper())   # Liam 01/12: capitals
    assert web_link.status_json(RunSnapshot(ctrl=value))['ctrl'] == value      # Sol WEB2-4: as is
    spy = Spy(RunSnapshot(ctrl=value))
    assert web_link.info_json(spy)['ctrl'] == name


def test_phase_s_is_not_rounded():
    # Sol WEB-11
    assert web_link.status_json(RunSnapshot(phase_s=0.00049))['phase_s'] == 0.00049


@pytest.mark.parametrize('content', [b'abcdefabcdefabcd\nsecond\n', b'abcdefab\x00cdefabcdef\n', b'short\n',
                                     b'abcdef abcdefabcdef\n', b'\n\nabcdefabcdefabcdef\n'])
def test_token_file_must_be_one_clean_line(tmp_path, content):
    # Sol WEB-9
    p = tmp_path / 'tok'
    p.write_bytes(content)
    if os.name == 'posix':
        os.chmod(p, 0o600)
    with pytest.raises(web_link.TokenError):
        web_link.load_token(str(p))


def test_token_file_directory_is_refused(tmp_path):
    with pytest.raises(web_link.TokenError):
        web_link.load_token(str(tmp_path))


@pytest.mark.skipif(os.name != 'posix', reason='FIFO: run on the Pi')
def test_token_fifo_does_not_hang(tmp_path):
    import subprocess
    p = tmp_path / 'fifo'
    os.mkfifo(p, 0o600)
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    code = ('import sys, web_link\n'
            'try:\n    web_link.load_token(sys.argv[1])\nexcept web_link.TokenError:\n    sys.exit(7)\n'
            'sys.exit(0)\n')
    r = subprocess.run([sys.executable, '-c', code, str(p)], cwd=here, timeout=5)   # a hang fails here
    assert r.returncode == 7


# ── review round 2 (Sol WEB-1 rest) ──────────────────────────────────────

def test_serve_panel_closes_start_before_the_uart_closes(monkeypatch, tmp_path):
    # Sol WEB-1 (round 2): Ctrl+C inside the UART loop: begin_close runs before the port closes
    import argparse
    import hil_daemon
    order = []

    class FakePort:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            order.append('port closed')
            return False

    class FakeDaemon:
        tests = []
        dut_ip = None
        h7_ok = False

        def begin_close(self):
            order.append('begin_close')

    def ctrl_c(port, link):
        raise KeyboardInterrupt

    monkeypatch.setattr(hil_daemon, 'open_uart_when_ready', lambda *a, **k: FakePort())
    monkeypatch.setattr(hil_daemon.pp, 'next_daemon_epoch', lambda *a, **k: 1)
    a = argparse.Namespace(panel_reset_gpio=-1, mock=True, no_probe=True, port='p', baud=1,
                           epoch_file=str(tmp_path / 'e'), create_epoch=False, runs_dir=str(tmp_path))
    with pytest.raises(KeyboardInterrupt):
        hil_daemon._serve_panel(a, FakeDaemon(), None, lambda *x, **k: object(), lambda p: None, ctrl_c)
    assert order == ['begin_close', 'port closed']


# ── review round 3 (Sol WEB3-1 … WEB3-4) ─────────────────────────────────

def test_content_length_leading_zeros_and_big_numbers(serve):
    # Sol WEB3-4: 0000011 is 11; seven or more digits after the zeros is over MAX_BODY (413)
    spy = Spy()
    w = serve(spy)
    out = raw_exchange(w, head(extra='Content-Length: 0000012\r\n') + b'{"index": 0}', shut_write=True)
    assert out.startswith(b'HTTP/1.0 200') and spy.calls == [('start', 0, 'web')]
    out = raw_exchange(w, head(extra='Content-Length: 1000000\r\n'), wait_s=3.0)
    assert out.startswith(b'HTTP/1.0 413')
    out = raw_exchange(w, head(extra='Content-Length: 00000000000000005000\r\n'), wait_s=3.0)
    assert out.startswith(b'HTTP/1.0 413')                             # many zeros, then over MAX_BODY
    out = raw_exchange(w, head(extra='Content-Length: ' + '9' * 4400 + '\r\n'), wait_s=3.0)
    assert out.startswith(b'HTTP/1.0 413') and b'"error"' in out       # Sol WEB2-3: no int() of it
    assert spy.calls == [('start', 0, 'web')]


def test_refused_request_does_not_hold_its_slot(serve):
    # Sol WEB3-3: a wrong token with a body announced but never sent is answered in about DRAIN_S
    spy = Spy()
    w = serve(spy)
    t0 = time.monotonic()
    s_ = socket.create_connection(('127.0.0.1', w.port), timeout=5)
    try:
        s_.sendall(head(token='bad', extra='Content-Length: 2\r\n'))   # no body follows
        got = s_.recv(100)
    finally:
        s_.close()
    assert got.startswith(b'HTTP/1.0 401') and time.monotonic() - t0 < 2.0
    assert spy.calls == []


def test_close_never_hangs_when_the_web_thread_did_not_start(monkeypatch):
    # Sol WEB3-1: Thread.start fails (or Ctrl+C) after _thread is set: close() must return
    spy = Spy()
    w = web_link.WebLink(spy, TOKEN, host='127.0.0.1', port=0)
    real = web_link.threading.Thread

    class Broken(real):
        def start(self):
            raise RuntimeError("can't start new thread")

    monkeypatch.setattr(web_link.threading, 'Thread', Broken)
    with pytest.raises(RuntimeError):
        w.start()
    monkeypatch.setattr(web_link.threading, 'Thread', real)
    done = threading.Event()
    t = threading.Thread(target=lambda: (w.close(), done.set()), daemon=True)
    t.start()
    assert done.wait(3.0), 'close() hung'


def test_close_before_the_thread_serves_then_it_never_serves(monkeypatch):
    # Sol WEB3-1: close() wins the race: the late thread returns without serve_forever
    spy = Spy()
    w = web_link.WebLink(spy, TOKEN, host='127.0.0.1', port=0)
    gate = threading.Event()
    served = []
    real_off = web_link._off_plant_core
    monkeypatch.setattr(web_link, '_off_plant_core', lambda: (gate.wait(5), real_off()))
    monkeypatch.setattr(w._server, 'serve_forever', lambda *a, **k: served.append(1))
    w.start()
    done = threading.Event()
    threading.Thread(target=lambda: (w.close(), done.set()), daemon=True).start()
    assert done.wait(3.0), 'close() hung'
    gate.set()
    w._thread.join(3)
    assert not w._thread.is_alive() and served == []


def test_epoch_error_still_closes_start_before_the_uart(monkeypatch, tmp_path):
    # Sol WEB3-2: an epoch file error inside the UART block: begin_close runs before the port closes
    import argparse
    import hil_daemon
    order = []

    class FakePort:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            order.append('port closed')
            return False

    class FakeDaemon:
        tests = []
        dut_ip = None
        h7_ok = False

        def begin_close(self):
            order.append('begin_close')

    def bad_epoch(*a, **k):
        raise OSError('no epoch file')

    monkeypatch.setattr(hil_daemon, 'open_uart_when_ready', lambda *a, **k: FakePort())
    monkeypatch.setattr(hil_daemon.pp, 'next_daemon_epoch', bad_epoch)
    a = argparse.Namespace(panel_reset_gpio=-1, mock=True, no_probe=True, port='p', baud=1,
                           epoch_file=str(tmp_path / 'e'), create_epoch=False, runs_dir=str(tmp_path))
    with pytest.raises(OSError):
        hil_daemon._serve_panel(a, FakeDaemon(), None, lambda *x, **k: object(), lambda p: None,
                                lambda port, link: None)
    assert order == ['begin_close', 'port closed']


# GET /api/hil/track (contract 3b, Liam 01/12 at CODE_BAN: the web draws the run after it ends)
DIAG = tuple((i * 100, i * 100) for i in range(11))
_SIDE = ([(x, 0) for x in range(0, 600, 100)] + [(600, y) for y in range(0, 400, 100)]
         + [(x, 400) for x in range(600, 0, -100)] + [(0, y) for y in range(400, 0, -100)])
RING30 = tuple((round(x * math.cos(math.radians(30)) - y * math.sin(math.radians(30))),
                round(x * math.sin(math.radians(30)) + y * math.cos(math.radians(30)))) for x, y in _SIDE)


def _ended(**kw):
    base = dict(run_state=pp.ST_END, outcome=pp.OUT_COMPLETED, result_run=4, run_no=4, check_run=4,
                check_code=pp.CHK_CLEAN_NO_SPIFIX, check_text='SPIfix not checked',
                result=('completed #4', 'e_max 12 e_end 3', 'p99 1 max 2us'),
                tracks={pp.TR_REF: (DIAG[:6], DIAG[6:]), pp.TR_PLANT: (((5, 0), (900, 1000)),)},
                track_times={pp.TR_REF: tuple(range(0, 1100, 100)), pp.TR_PLANT: (0, 7)})
    base.update(kw)
    return RunSnapshot(**base)


def test_track_after_the_run_is_the_panel_data_in_world_mm():
    body = web_link.track_json(_ended())
    assert body['ready'] and body['run_no'] == 4 and body['units'] == 'mm' and body['frame'] == 'world'
    assert body['series'] == {'ref': [list(p) for p in DIAG], 'plant': [[5, 0], [900, 1000]], 'dut': []}
    assert body['rotation_deg'] == 45.0 and body['check'] == 'CLEAN_NO_SPIFIX'
    assert body['t_ms'] == {'ref': list(range(0, 1100, 100)), 'plant': [0, 7], 'dut': []}
    # a time list that does not match the points is dropped, never misaligned
    odd = web_link.track_json(_ended(track_times={pp.TR_REF: (0, 1)}))
    assert odd['t_ms']['ref'] == [] and odd['series']['ref']
    assert body['result'] == ['completed #4', 'e_max 12 e_end 3', 'p99 1 max 2us']


@pytest.mark.parametrize('kw', [dict(run_state=pp.ST_RUN), dict(run_state=pp.ST_PREPARE),
                                dict(check_code=pp.CHK_RUNNING), dict(result_run=0), dict(tracks={})])
def test_track_is_empty_while_a_run_or_its_check_runs(kw):
    body = web_link.track_json(_ended(**kw))
    assert not body['ready'] and body['run_no'] == 0 and body['result'] == []
    assert body['series'] == {'ref': [], 'plant': [], 'dut': []} == body['t_ms']


@pytest.mark.parametrize('pts,deg', [
    (DIAG, 45.0), (DIAG[::-1], -135.0),                         # the path starts to the right after turning
    (tuple((i * 100, 0) for i in range(11)), 0.0),              # already level
    (RING30, 0.0),                                              # long axis at 30 deg, axis ratio below 1.5
])
def test_track_rotation_follows_the_panel_rule(pts, deg):
    assert web_link.plot_rotation_deg({'ref': [list(p) for p in pts]}) == pytest.approx(deg)


def test_track_route_is_get_only_and_needs_the_token(serve):
    spy = Spy(_ended())
    w = serve(spy)
    code, body = call(w, 'GET', '/api/hil/track')
    assert code == 200 and body['ready'] and body['rotation_deg'] == 45.0
    assert call(w, 'POST', '/api/hil/track', {})[0] == 405
    assert call(w, 'GET', '/api/hil/track', token='x' * 32)[0] == 401
