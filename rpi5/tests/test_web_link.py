"""web_link.py: the HTTP side of hil_daemon for the panel web (contract
03_CODE/docs/panel/2026-11-28_Hop_dong_web_hil_daemon_v1.md, web-hil-v1). Real HTTP on 127.0.0.1
(port chosen by the OS), one HilDaemon shared with PanelLink as on the Pi; run_hil.py replaced by
tests/fake_run_hil.py as in test_hil_daemon.py. Checks: token (401, nothing called), frame
errors (400, nothing called), the info and status fields, START from both sides (one owner of the
run: the second gets BUSY, also when both press at the same moment), STOP from the web while the
panel's run is running, meta.json source, token file rules."""
import http.client
import json
import os
import stat
import threading
import time

import pytest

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
    assert spy.calls == []
    assert call(w, 'POST', '/api/hil/stop', raw=b'') == (200, {'res': 'OK'})
    assert call(w, 'POST', '/api/hil/stop', {}) == (200, {'res': 'OK'})
    assert spy.calls == ['stop', 'stop']


def test_too_big_body_is_refused_unread(serve):
    spy = Spy()
    w = serve(spy)
    code, _ = call(w, 'POST', '/api/hil/start', raw=b'{"index": 0, "x": "' + b'a' * 5000 + b'"}')
    assert code == 413 and spy.calls == []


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
    w = serve(d)
    code, out = call(w, 'POST', '/api/hil/start', {'index': 1})
    assert code == 200 and out == {'res': 'OK', 'run_no': 1}
    assert d.start(0) == pp.RES_BUSY                                 # the panel, while the web run runs
    assert call(w, 'POST', '/api/hil/start', {'index': 0}) == (200, {'res': 'BUSY', 'run_no': 1})
    assert call(w, 'POST', '/api/hil/select', {'index': 0}) == (200, {'res': 'BUSY'})
    wait_for(d, (pp.ST_RUN,))
    assert run_meta(d)['source'] == 'web' and run_meta(d)['mode'] == 'panel'
    assert run_meta(d)['data_valid'] is False
    assert call(w, 'POST', '/api/hil/stop', {}) == (200, {'res': 'OK'})
    s = wait_for(d, (pp.ST_END,))
    assert s.outcome == pp.OUT_USER_STOP


def test_panel_start_has_source_panel_and_web_start_gets_busy(serve, tmp_path, monkeypatch):
    monkeypatch.setenv('FAKE_RUN_HIL', 'ok')
    monkeypatch.setenv('FAKE_RUN_S', '30')
    d = make(tmp_path)
    w = serve(d)
    assert d.start(0) == pp.RES_OK                                   # PanelLink calls start(index)
    assert call(w, 'POST', '/api/hil/start', {'index': 1}) == (200, {'res': 'BUSY', 'run_no': 1})
    assert run_meta(d)['source'] == 'panel'
    wait_for(d, (pp.ST_RUN,))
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
