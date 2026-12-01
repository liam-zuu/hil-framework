"""web_link.py: HTTP side of hil_daemon for the panel web (contract web-hil-v1,
03_CODE/docs/panel/2026-11-28_Hop_dong_web_hil_daemon_v1.md; written by CODE_PANEL 29/11, Liam at
CODE: "thôi, thay vì astra, cho panel tự viết cho xong luôn đi").

    laptop page -> fwsim_server.py (adds X-HIL-Token) --HTTP/LAN--> WebLink --> HilDaemon <-- PanelLink <-- panel

* One owner of the run (contract 1.2): WebLink calls the SAME HilDaemon object as PanelLink, through
  the RunControl calls only (profiles, select, start, stop, snapshot), none of which waits for a
  run. The daemon's lock decides who started first; the other side gets BUSY. STOP from either side
  acts at once; STOP in ERROR acknowledges the fault (as the panel). A web START of a test needs
  the H7 answering, as the panel's START button (Sol WEB-2); BUSY otherwise. From the start of the
  daemon stop every START is BUSY (HilDaemon.begin_close, Sol WEB-1).
* No new ability for the bench (1.1): the web does what the panel does, nothing else (no gain, no
  test parameters, no command, no file access). The test list is HilDaemon.profiles() as is: it
  includes the fault demos and RESET DUT; START on RESET DUT pulses the DUT EN line like the panel's
  entry, creates no run and leaves run_no unchanged (Sol WEB-14).
* Not in the 1 kHz loop (1.3): it runs in the daemon process (the plant loop is in run_hil.py, its
  own process, core 0, SCHED_FIFO 90), in plain threads at normal priority, kept off core 0 on
  Linux. At most MAX_CONN connections are handled at once; more are closed at accept, so a flood of
  connections cannot use up the daemon's threads (Sol WEB-4).
* Panel runs are never thesis data (1.4, L79): meta.json keeps mode: panel, data_valid: false, and
  records source: web (HilDaemon.start_run_no(index, source='web')).
* Network (1.5): every request needs the header X-HIL-Token equal to the token file (compared in
  constant time); otherwise 401 and nothing is called, whatever the method. No CORS headers: the
  browser never calls the Pi, the laptop server forwards. Frame errors (Sol WEB-6, WEB-7): 400
  {"error": ...} and nothing called: Transfer-Encoding, repeated or bad Content-Length, a body
  shorter than declared, a body on GET, non-JSON or NaN/Infinity, a STOP body other than empty or
  an object; body over MAX_BODY: 413, unread. Unknown path 404; known path, other method 405 + Allow.

Decisions of contract section 5 (CODE_PANEL, 29/11; review: 03_CODE/docs/review/
2026-11-29_Tham_dinh_Panel_web_vong1.md):
  - replay of a web run's files: not here (v2, as the contract says);
  - no "web is in control" flag on the panel: the panel already shows the web's run (same daemon,
    RUN / RESULT screens) and its STOP works on it; a flag would need protocol v8 on both sides or
    reuse the EXTRA note, which hides the run check line of RESULT for 3 s. The panel guide says
    when the web is on (section 9).
Known limits (review, DEFERRED): a STOP that arrives while a START's body is still being read
does not cancel that START (the next STOP stops it); START holds the daemon lock through the DUT
query (0.15 s) and the run folder I/O, as for the panel; a PC run started between the daemon's
/proc check and its Popen is not seen (rule: stop hil-panel before a PC session).
"""
from __future__ import annotations

import hmac
import json
import math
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
MAX_CONN = 8             # connections handled at once; more are closed at accept (Sol WEB-4)
SOCKET_TIMEOUT_S = 5.0   # per socket operation: a stalled client releases its slot
DRAIN_S = 0.2            # reading the unused body of a refused request (401, 404, 405)
PLANT_CORE = 0           # hil_node.HilConfig.cpu_core: the web threads stay off it
TOKEN_MIN = 16
TOKEN_FILE_MAX = 4096

ROUTES = {'/api/hil/info': 'GET', '/api/hil/status': 'GET', '/api/hil/select': 'POST',
          '/api/hil/start': 'POST', '/api/hil/stop': 'POST', '/api/hil/track': 'GET'}

RES_NAME = {pp.RES_NONE: 'NONE', pp.RES_OK: 'OK', pp.RES_BUSY: 'BUSY', pp.RES_BAD_PROFILE: 'BAD_PROFILE',
            pp.RES_NOT_IDLE: 'NOT_IDLE', pp.RES_UNKNOWN: 'UNKNOWN', pp.RES_FAILED: 'FAILED'}
ST_NAME = {pp.ST_IDLE: 'IDLE', pp.ST_PREPARE: 'PREPARE', pp.ST_ARM: 'ARM', pp.ST_RUN: 'RUN',
           pp.ST_STOPPING: 'STOPPING', pp.ST_END: 'END', pp.ST_ERROR: 'ERROR'}
OUT_NAME = {pp.OUT_NONE: 'NONE', pp.OUT_COMPLETED: 'COMPLETED', pp.OUT_USER_STOP: 'USER_STOP',
            pp.OUT_ERROR: 'ERROR'}
Q_NAME = ((pp.Q_LOST, 'LOST'), (pp.Q_SP_STALE, 'SP_STALE'), (pp.Q_SPI_STALE, 'SPI_STALE'),
          (pp.Q_DUT_UNCONF, 'DUT_UNCONF'), (pp.Q_DATA_INVALID, 'DATA_INVALID'))

# /api/hil/info "ctrl" (contract 2: "PID"|"LADRC"|""): DUT firmware env (AGV_FIRMWARE platformio.ini,
# CTRL_MODE of each) or the declared --ctrl -> the contract's names (Sol WEB-10). Envs of
# measurements (s06_load, imu_*, ...): not known -> ''. /api/hil/status "ctrl" stays the snapshot's
# value as is (contract 3, Sol WEB2-4).
CTRL_OF_ENV = {'esp32-s3-devkitc-1': 'PID', 'wheels_lifted': 'PID', 'pid': 'PID',
               'ladrc': 'LADRC', 'ladrc_wheels_lifted': 'LADRC'}


def ctrl_name(value: str) -> str:
    return CTRL_OF_ENV.get((value or '').strip().lower(), '')


def ctrl_display(value: str) -> str:
    """Controller as shown on the panel and in /api/hil/status (Liam 01/12 at CODE_BAN: "chỗ
    LADRC và PID viết in hoa full hết lên chứ"): the contract name for a known env, else the
    env or declared --ctrl in capitals (s06_load -> S06_LOAD)."""
    return ctrl_name(value) or (value or '').strip().upper()


class TokenError(Exception):
    """The token file is missing, not a regular file, badly formed, or readable by others: the
    web side does not start."""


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
    """One line of printable ASCII without spaces (header-safe), at least TOKEN_MIN characters,
    an optional final newline; a regular file, on POSIX not readable by group or others. Opened
    without blocking (a FIFO cannot hang the start) and checked on the descriptor it reads (Sol
    WEB-9)."""
    path = os.path.expanduser(path)
    flags = os.O_RDONLY | getattr(os, 'O_NONBLOCK', 0) | getattr(os, 'O_BINARY', 0)
    try:
        fd = os.open(path, flags)
    except OSError as exc:
        raise TokenError(f'{path}: {exc}') from None
    try:
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode):
            raise TokenError(f'{path}: not a regular file')
        if os.name == 'posix' and stat.S_IMODE(st.st_mode) & 0o077:
            raise TokenError(f'{path}: readable by group or others (chmod 600 {path})')
        raw = os.read(fd, TOKEN_FILE_MAX + 1)
    except OSError as exc:
        raise TokenError(f'{path}: {exc}') from None
    finally:
        os.close(fd)
    if len(raw) > TOKEN_FILE_MAX:
        raise TokenError(f'{path}: over {TOKEN_FILE_MAX} bytes')
    if raw.endswith(b'\r\n'):
        raw = raw[:-2]
    elif raw.endswith(b'\n'):
        raw = raw[:-1]
    if len(raw) < TOKEN_MIN or any(not 0x21 <= c <= 0x7E for c in raw):
        raise TokenError(f'{path}: one line of at least {TOKEN_MIN} printable ASCII characters expected')
    return raw.decode('ascii')


def status_json(snap) -> dict:
    """RunSnapshot -> /api/hil/status (contract 3). No result lines while a run is active or
    without the run they belong to: the rule of panel_link.info_of."""
    active = snap.run_state in pp.ST_ACTIVE
    result = [] if active or not snap.result_run else list(snap.result)
    return {
        'run_state': ST_NAME.get(snap.run_state, str(snap.run_state)), 'active': active,
        'phase_s': snap.phase_s, 'profile': snap.profile, 'run_no': snap.run_no,
        'result_run': snap.result_run, 'outcome': OUT_NAME.get(snap.outcome, str(snap.outcome)),
        'quality': [name for bit, name in Q_NAME if snap.quality & bit],
        'h7_ok': snap.h7_ok, 'esp32_ok': snap.esp32_ok, 'ctrl': snap.ctrl, 'loop_us': snap.loop_us,
        'overruns': snap.overruns, 'error_code': snap.error_code, 'error_text': snap.error_text,
        'result': result,
    }


CHK_NAME = {pp.CHK_NONE: 'NONE', pp.CHK_CLEAN: 'CLEAN', pp.CHK_CLEAN_NO_SPIFIX: 'CLEAN_NO_SPIFIX',
            pp.CHK_BAD: 'BAD', pp.CHK_INCONCLUSIVE: 'INCONCLUSIVE', pp.CHK_RUNNING: 'RUNNING'}
TRACK_NAME = {pp.TR_REF: 'ref', pp.TR_PLANT: 'plant', pp.TR_DUT: 'dut'}


def plot_rotation_deg(series: dict) -> float:
    """Angle (deg, counterclockwise) of the long axis of the ref (else plant), the same rule as the
    panel's RESULT plot (panel/src/ui.cpp plot_rotation): the path starts towards the right after
    turning by minus this angle; 0 when the axis ratio is below 1.5 or the axis is within 3 deg."""
    pts = series.get('ref') or series.get('plant') or []
    if len(pts) < 3:
        return 0.0
    n = len(pts)
    mx, my = sum(x for x, _ in pts) / n, sum(y for _, y in pts) / n
    sxx = sum((x - mx) ** 2 for x, _ in pts)
    syy = sum((y - my) ** 2 for _, y in pts)
    sxy = sum((x - mx) * (y - my) for x, y in pts)
    x0, y0 = pts[0]
    dx = dy = 0.0
    for x, y in pts[1:]:
        if math.hypot(x - x0, y - y0) > 50:
            dx, dy = x - x0, y - y0
            break
    tr, det = sxx + syy, sxx * syy - sxy * sxy
    disc = math.sqrt(max(0.0, tr * tr / 4 - det))
    l1, l2 = tr / 2 + disc, tr / 2 - disc
    if l1 <= 0 or l1 < 2.25 * max(l2, 0.0):
        return 0.0
    th = 0.5 * math.atan2(2 * sxy, sxx - syy)
    if dx * math.cos(th) + dy * math.sin(th) < 0:
        th += math.pi
    if abs(math.remainder(th, 2 * math.pi)) < math.radians(3):
        return 0.0
    return math.degrees(math.remainder(th, 2 * math.pi))


def track_json(snap) -> dict:
    """RunSnapshot -> /api/hil/track (contract 3b, Liam 01/12 at CODE_BAN: the web draws the run
    after it ends). The points the panel's RESULT screen gets (world frame, mm, at most 200 per
    series, from pose.csv and the DUT log read once after the run): no file read here, nothing
    while a run is active or its check runs."""
    ready = (snap.run_state not in pp.ST_ACTIVE and snap.check_code != pp.CHK_RUNNING
             and bool(snap.result_run) and bool(snap.tracks))
    series = {name: [] for name in TRACK_NAME.values()}
    t_ms = {name: [] for name in TRACK_NAME.values()}
    if ready:
        for k, chunks in snap.tracks.items():
            if k in TRACK_NAME:
                pts = [[int(x), int(y)] for chunk in chunks for x, y in chunk]
                times = list((snap.track_times or {}).get(k, ()))
                series[TRACK_NAME[k]] = pts
                # the replay needs one time per point; a mismatch (never expected) gives none
                t_ms[TRACK_NAME[k]] = [int(t) for t in times] if len(times) == len(pts) else []
    return {'ready': ready, 'run_no': snap.result_run if ready else 0, 'units': 'mm', 'frame': 'world',
            'rotation_deg': round(plot_rotation_deg(series), 3) if ready else 0.0,
            'check': CHK_NAME.get(snap.check_code, str(snap.check_code)) if ready else 'NONE',
            'check_text': snap.check_text if ready else '',
            'result': list(snap.result) if ready else [], 'series': series, 't_ms': t_ms}


def info_json(daemon) -> dict:
    return {'contract': CONTRACT,
            'tests': [{'index': i, 'name': n} for i, n in enumerate(daemon.profiles())],
            'ctrl': ctrl_name(daemon.snapshot().ctrl), 'checkout': getattr(daemon, '_checkout', {}),
            'mode': 'panel', 'data_valid': False}


class _BadRequest(Exception):
    def __init__(self, code: int, text: str):
        super().__init__(text)
        self.code = code


_NO_BODY = object()


def _no_constant(name):
    raise ValueError(f'{name} is not JSON')


def _make_handler(daemon, token: str):
    want = token.encode('ascii')

    class Handler(BaseHTTPRequestHandler):
        server_version = 'hil-web/1'
        sys_version = ''
        timeout = SOCKET_TIMEOUT_S
        protocol_version = 'HTTP/1.0'

        def log_message(self, fmt, *args):     # no line per request (polled twice a second)
            pass

        def _send(self, code: int, body: dict, allow: Optional[str] = None) -> None:
            data = json.dumps(body).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            if allow:
                self.send_header('Allow', allow)
            self.end_headers()
            if self.command != 'HEAD':
                self.wfile.write(data)

        def _authorised(self) -> bool:
            got = self.headers.get('X-HIL-Token', '').encode('utf-8', 'replace')
            return hmac.compare_digest(got, want)

        def _length(self) -> int:
            """Declared body length after the frame checks (Sol WEB-6); 0 when none."""
            if self.headers.get_all('Transfer-Encoding'):
                raise _BadRequest(400, 'Transfer-Encoding not supported')
            values = self.headers.get_all('Content-Length') or []
            if len(values) > 1:
                raise _BadRequest(400, 'repeated Content-Length')
            if not values:
                return 0
            v = values[0].strip(' \t')
            if not v or any(c not in '0123456789' for c in v):                 # Sol WEB2-3: ASCII only
                raise _BadRequest(400, 'bad Content-Length')
            v = v.lstrip('0') or '0'                                           # Sol WEB3-4: 0011 = 11
            n = int(v) if len(v) <= 6 else MAX_BODY + 1                        # never int() a long string
            if n > MAX_BODY:
                self.close_connection = True       # the body is not read
                raise _BadRequest(413, f'body over {MAX_BODY} bytes')
            return n

        def _body(self, n: int):
            """_NO_BODY for an empty body; the parsed JSON otherwise."""
            raw = b''
            while len(raw) < n:
                part = self.rfile.read(n - len(raw))
                if not part:
                    raise _BadRequest(400, 'body shorter than Content-Length')
                raw += part
            if not raw:
                return _NO_BODY
            try:
                return json.loads(raw.decode('utf-8'), parse_constant=_no_constant)
            except (UnicodeDecodeError, ValueError):
                raise _BadRequest(400, 'body is not JSON') from None

        def _index(self, n: int) -> int:
            body = self._body(n)
            if not isinstance(body, dict) or 'index' not in body:
                raise _BadRequest(400, 'expected {"index": n}')
            i = body['index']
            if type(i) is not int:                 # bool is an int subclass: refused too
                raise _BadRequest(400, 'index must be an integer')
            return i

        def _drain(self) -> None:
            """Before a refusal: read and drop a small declared body, so closing the socket does not
            reset the connection under the client's feet (Windows RST: the reply would be lost).
            Anything odd or over MAX_BODY is left unread; at most DRAIN_S of waiting, so a refused
            request never holds its slot long (Sol WEB3-3)."""
            try:
                n = self._length()
                if n:
                    self.connection.settimeout(DRAIN_S)
                    self.rfile.read(n)
            except (_BadRequest, OSError):
                pass

        def _route(self) -> None:
            method = self.command
            path = self.path.split('?', 1)[0]
            if not self._authorised():
                self._drain()
                self.close_connection = True
                self._send(401, {'error': 'missing or wrong X-HIL-Token'})
                return
            if path not in ROUTES:
                self._drain()
                self._send(404, {'error': 'unknown path'})
                return
            if ROUTES[path] != method:
                self._drain()
                self._send(405, {'error': f'use {ROUTES[path]}'}, allow=ROUTES[path])
                return
            try:
                n = self._length()
                if method == 'GET':
                    if n:
                        raise _BadRequest(400, 'GET has no body')
                    body = (info_json(daemon) if path == '/api/hil/info' else
                            track_json(daemon.snapshot()) if path == '/api/hil/track' else
                            status_json(daemon.snapshot()))
                    self._send(200, body)
                elif path == '/api/hil/select':
                    self._send(200, {'res': RES_NAME.get(daemon.select(self._index(n)), 'UNKNOWN')})
                elif path == '/api/hil/start':
                    res, run_no = daemon.start_run_no(self._index(n), source='web')
                    self._send(200, {'res': RES_NAME.get(res, 'UNKNOWN'), 'run_no': run_no})
                else:
                    body = self._body(n)
                    if body is not _NO_BODY and not isinstance(body, dict):
                        raise _BadRequest(400, 'expected {}')
                    self._send(200, {'res': RES_NAME.get(daemon.stop(), 'UNKNOWN')})
            except _BadRequest as exc:
                self._send(exc.code, {'error': str(exc)})

        do_GET = do_POST = do_PUT = do_DELETE = do_PATCH = do_HEAD = do_OPTIONS = do_TRACE = do_CONNECT = _route

    return Handler


class _Server(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, addr, handler):
        self._slots = threading.BoundedSemaphore(MAX_CONN)
        super().__init__(addr, handler)

    def process_request(self, request, client_address):
        if not self._slots.acquire(blocking=False):
            self.shutdown_request(request)         # over MAX_CONN: closed, no thread (Sol WEB-4)
            return
        try:
            super().process_request(request, client_address)
        except BaseException:
            self._slots.release()
            raise

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._slots.release()


def _off_plant_core() -> None:
    """Threads created after this inherit the mask (Linux): the web never runs on the plant core."""
    if hasattr(os, 'sched_setaffinity'):
        try:
            cores = os.sched_getaffinity(0) - {PLANT_CORE}
            if cores:
                os.sched_setaffinity(0, cores)
        except OSError:
            pass


class WebLink:
    """HTTP server on (host, port) in its own thread; port 0 = chosen by the OS (tests)."""

    def __init__(self, daemon, token: str, host: str = '0.0.0.0', port: int = DEFAULT_PORT):
        if not token:
            raise TokenError('empty token')
        self._server = _Server((host, port), _make_handler(daemon, token))
        self.port = self._server.server_address[1]
        self._thread: Optional[threading.Thread] = None
        self._state = threading.Lock()
        self._serving = False             # serve_forever is (about to be) running: shutdown() can wait
        self._closed = False

    def _serve(self) -> None:
        _off_plant_core()
        with self._state:
            if self._closed:                  # close() came first: never serve
                return
            self._serving = True
        self._server.serve_forever()

    def start(self) -> 'WebLink':
        self._thread = threading.Thread(target=self._serve, name='web-link', daemon=True)
        self._thread.start()
        return self

    def close(self) -> None:
        """Stops accepting; a request already being handled may still finish (its START is BUSY
        once HilDaemon.begin_close has run, as main() does first). Never hangs (Sol WEB3-1):
        socketserver's shutdown() waits for serve_forever to report its end, so it is called only
        once the serving thread got that far (a shutdown request made just before serve_forever
        starts is still seen by it); a start that failed or was interrupted is just closed."""
        with self._state:
            self._closed = True
            serving = self._serving
        if serving:
            self._server.shutdown()
            if self._thread is not None:
                self._thread.join(5)
        self._server.server_close()           # a thread not serving yet returns on _closed
