"""web_link.py: HTTP side of hil_daemon for the panel web (contract web-hil-v1,
03_CODE/docs/panel/2026-11-28_Hop_dong_web_hil_daemon_v1.md; written by CODE_PANEL 29/11, Liam at
CODE: "thôi, thay vì astra, cho panel tự viết cho xong luôn đi").

    laptop page -> fwsim_server.py (adds X-HIL-Token) --HTTP/LAN--> WebLink --> HilDaemon <-- PanelLink <-- panel

* One owner of the run (contract 1.2): WebLink calls the SAME HilDaemon object as PanelLink, through
  the RunControl calls only (profiles, select, start, stop, snapshot), none of which waits for a
  run. The daemon's lock decides who started first; the other side gets BUSY. STOP from either side
  acts at once; STOP in ERROR acknowledges the fault (as the panel).
* No new ability for the bench (1.1): no gain, no test parameters, no command, no file access.
* Not in the 1 kHz loop (1.3): it runs in the daemon process (run_hil.py is a separate process
  whose plant loop has its own core and SCHED_FIFO), in plain threads at normal priority.
* Panel runs are never thesis data (1.4, L79): meta.json keeps mode: panel, data_valid: false, and
  records source: web (HilDaemon.start(index, source='web')).
* Network (1.5): every request needs the header X-HIL-Token equal to the token file (compared in
  constant time); otherwise 401 and nothing is called. No CORS headers: the browser never calls the
  Pi, the laptop server forwards. Frame errors: 400 {"error": ...}, nothing called.

Decisions of contract section 5 (CODE_PANEL, 29/11; the reasons are in the handover file):
  - replay of a web run's files: not here (v2, as the contract says);
  - no "web is in control" flag on the panel: the panel already shows the web's run (same daemon,
    RUN / RESULT screens) and its STOP works on it; a flag would need protocol v8 on both sides or
    reuse the EXTRA note, which hides the run check line of RESULT for 3 s.
Own choices: body at most MAX_BODY bytes (413); 5 s socket timeout per connection; request lines are
not logged (the web polls twice a second; the journal would fill); the token file must be a single
non-empty line, not readable by group or others on POSIX (as ssh does for keys).
"""
from __future__ import annotations

import hmac
import json
import os
import secrets
import stat
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional

import panel_proto as pp

CONTRACT = 'web-hil-v1'
DEFAULT_PORT = 8090
MAX_BODY = 4096          # a request body is {"index": n}; anything big is refused unread
SOCKET_TIMEOUT_S = 5.0   # a stalled client cannot hold a handler thread

RES_NAME = {pp.RES_NONE: 'NONE', pp.RES_OK: 'OK', pp.RES_BUSY: 'BUSY', pp.RES_BAD_PROFILE: 'BAD_PROFILE',
            pp.RES_NOT_IDLE: 'NOT_IDLE', pp.RES_UNKNOWN: 'UNKNOWN', pp.RES_FAILED: 'FAILED'}
ST_NAME = {pp.ST_IDLE: 'IDLE', pp.ST_PREPARE: 'PREPARE', pp.ST_ARM: 'ARM', pp.ST_RUN: 'RUN',
           pp.ST_STOPPING: 'STOPPING', pp.ST_END: 'END', pp.ST_ERROR: 'ERROR'}
OUT_NAME = {pp.OUT_NONE: 'NONE', pp.OUT_COMPLETED: 'COMPLETED', pp.OUT_USER_STOP: 'USER_STOP',
            pp.OUT_ERROR: 'ERROR'}
Q_NAME = ((pp.Q_LOST, 'LOST'), (pp.Q_SP_STALE, 'SP_STALE'), (pp.Q_SPI_STALE, 'SPI_STALE'),
          (pp.Q_DUT_UNCONF, 'DUT_UNCONF'), (pp.Q_DATA_INVALID, 'DATA_INVALID'))


class TokenError(Exception):
    """The token file is missing, empty, or readable by others: the web side does not start."""


def create_token(path: str) -> bool:
    """Create the token file once (mode 600, 32 random bytes as hex). False when it exists: an
    existing token is never overwritten (the laptop holds a copy)."""
    path = os.path.expanduser(path)
    try:
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
        return False
    with os.fdopen(fd, 'w', encoding='ascii') as f:
        f.write(secrets.token_hex(32) + '\n')
    return True


def load_token(path: str) -> str:
    path = os.path.expanduser(path)
    try:
        st = os.stat(path)
        with open(path, encoding='ascii') as f:
            token = f.read().strip()
    except (OSError, UnicodeDecodeError) as exc:
        raise TokenError(f'{path}: {exc}') from None
    if os.name == 'posix' and stat.S_IMODE(st.st_mode) & 0o077:
        raise TokenError(f'{path}: readable by group or others (chmod 600 {path})')
    if not token or any(c.isspace() for c in token):
        raise TokenError(f'{path}: one non-empty line expected')
    return token


def status_json(snap) -> dict:
    """RunSnapshot -> /api/hil/status (contract 3). No result lines while a run is active or
    without the run they belong to: the rule of panel_link.info_of."""
    active = snap.run_state in pp.ST_ACTIVE
    result = [] if active or not snap.result_run else list(snap.result)
    return {
        'run_state': ST_NAME.get(snap.run_state, str(snap.run_state)), 'active': active,
        'phase_s': round(float(snap.phase_s), 3), 'profile': snap.profile, 'run_no': snap.run_no,
        'result_run': snap.result_run, 'outcome': OUT_NAME.get(snap.outcome, str(snap.outcome)),
        'quality': [name for bit, name in Q_NAME if snap.quality & bit],
        'h7_ok': snap.h7_ok, 'esp32_ok': snap.esp32_ok, 'ctrl': snap.ctrl, 'loop_us': snap.loop_us,
        'overruns': snap.overruns, 'error_code': snap.error_code, 'error_text': snap.error_text,
        'result': result,
    }


def info_json(daemon) -> dict:
    return {'contract': CONTRACT,
            'tests': [{'index': i, 'name': n} for i, n in enumerate(daemon.profiles())],
            'ctrl': daemon.snapshot().ctrl, 'checkout': getattr(daemon, '_checkout', {}),
            'mode': 'panel', 'data_valid': False}


class _BadRequest(Exception):
    def __init__(self, code: int, text: str):
        super().__init__(text)
        self.code = code


def _make_handler(daemon, token: str):
    want = token.encode('utf-8')

    class Handler(BaseHTTPRequestHandler):
        server_version = 'hil-web/1'
        sys_version = ''
        timeout = SOCKET_TIMEOUT_S
        protocol_version = 'HTTP/1.0'

        def log_message(self, fmt, *args):     # no line per request (polled twice a second)
            pass

        def _send(self, code: int, body: dict) -> None:
            data = json.dumps(body).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def _authorised(self) -> bool:
            got = self.headers.get('X-HIL-Token', '').encode('utf-8', 'replace')
            return hmac.compare_digest(got, want)

        def _body(self) -> Optional[object]:
            """None for an empty body; the parsed JSON otherwise."""
            try:
                n = int(self.headers.get('Content-Length') or 0)
            except ValueError:
                raise _BadRequest(400, 'bad Content-Length') from None
            if n < 0:
                raise _BadRequest(400, 'bad Content-Length')
            if n > MAX_BODY:
                self.close_connection = True       # the body is not read
                raise _BadRequest(413, f'body over {MAX_BODY} bytes')
            raw = self.rfile.read(n) if n else b''
            if not raw:
                return None
            try:
                return json.loads(raw.decode('utf-8'))
            except (UnicodeDecodeError, ValueError):
                raise _BadRequest(400, 'body is not JSON') from None

        def _index(self) -> int:
            body = self._body()
            if not isinstance(body, dict) or 'index' not in body:
                raise _BadRequest(400, 'expected {"index": n}')
            i = body['index']
            if type(i) is not int:                 # bool is an int subclass: refused too
                raise _BadRequest(400, 'index must be an integer')
            return i

        def _route(self, method: str) -> None:
            path = self.path.split('?', 1)[0]
            routes = {'/api/hil/info': 'GET', '/api/hil/status': 'GET', '/api/hil/select': 'POST',
                      '/api/hil/start': 'POST', '/api/hil/stop': 'POST'}
            if not self._authorised():
                self._send(401, {'error': 'missing or wrong X-HIL-Token'})
                return
            if path not in routes:
                self._send(404, {'error': 'unknown path'})
                return
            if routes[path] != method:
                self._send(405, {'error': f'use {routes[path]}'})
                return
            try:
                if path == '/api/hil/info':
                    self._send(200, info_json(daemon))
                elif path == '/api/hil/status':
                    self._send(200, status_json(daemon.snapshot()))
                elif path == '/api/hil/select':
                    i = self._index()
                    self._send(200, {'res': RES_NAME.get(daemon.select(i), 'UNKNOWN')})
                elif path == '/api/hil/start':
                    i = self._index()
                    res = daemon.start(i, source='web')
                    self._send(200, {'res': RES_NAME.get(res, 'UNKNOWN'), 'run_no': daemon.snapshot().run_no})
                else:
                    body = self._body()
                    if body is not None and not isinstance(body, dict):
                        raise _BadRequest(400, 'expected {}')
                    self._send(200, {'res': RES_NAME.get(daemon.stop(), 'UNKNOWN')})
            except _BadRequest as exc:
                self._send(exc.code, {'error': str(exc)})

        def do_GET(self):
            self._route('GET')

        def do_POST(self):
            self._route('POST')

        def do_PUT(self):
            self._route('PUT')

        def do_DELETE(self):
            self._route('DELETE')

    return Handler


class WebLink:
    """HTTP server on (host, port) in its own thread; port 0 = chosen by the OS (tests)."""

    def __init__(self, daemon, token: str, host: str = '0.0.0.0', port: int = DEFAULT_PORT):
        if not token:
            raise TokenError('empty token')
        self._server = ThreadingHTTPServer((host, port), _make_handler(daemon, token))
        self._server.daemon_threads = True
        self.port = self._server.server_address[1]
        self._thread: Optional[threading.Thread] = None

    def start(self) -> 'WebLink':
        self._thread = threading.Thread(target=self._server.serve_forever, name='web-link', daemon=True)
        self._thread.start()
        return self

    def close(self) -> None:
        if self._thread is not None:
            self._server.shutdown()
            self._thread.join(5)
        self._server.server_close()
