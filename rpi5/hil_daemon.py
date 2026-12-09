"""
hil_daemon — stage E of the HIL workflow, reduced version (L79, Liam 11/11, CODE session
local_b2daa0f4: "Panel trước", "Tạm thời làm thu gọn").

The run manager behind the panel: it implements panel_link.RunControl, so the panel (ESP32-S3,
UART ttyAMA0, protocol v7) can list the tests, start one and stop it. One run at a time. Each
run is `run_hil.py <test args> --finite-run` started as a child process; the daemon follows it
from the lines it prints and never touches the 1 kHz loop (QĐ 17, workflow 9.6).

    panel <--UART--> PanelLink (panel_link.py) <--RunControl--> HilDaemon --Popen--> run_hil.py

What a panel run is (workflow 03_CODE/docs/2026-10-28_Luong_du_lieu_HIL_2_che_do.md, use 1):
a quick look / demo, NOT thesis data. meta.json of every run says mode: panel, data_valid:
false. Thesis numbers still come from the PC (tools/hil_bench_session.py, use 2).

Reduced version, what it leaves for the full one of 28/10 (sections 8.4-8.5, 9.4):
  * tests: a fixed list (spec S02 group A, O1 figure eights, four fault demos and RESET DUT) instead of
    profiles rpi5/profiles/<id>.yaml; no load profile check, no manifest, no hil_ctl over SSH,
    no hil_session on the PC, no request_id. The DUT firmware environment, when known, is
    shown in preference to the controller declared with --ctrl.
  * H7 state while idle: no SPI frame is exchanged between runs, so the 'H7' light is the
    evidence of the last H7 check: a short probe run at daemon start (probe_h7; --no-probe skips it),
    a new probe every REPROBE_S while idle with the light off (the H7 may boot after the Pi),
    then every finished run (it reached RUN only if the H7 answered for 1 s in ARM; MISO CRC /
    empty frames counted by hil_node). The panel only sends START while that light is on.
  * LOOP on the panel: p99 of the plant-step lateness of the last stats window (rt_monitor,
    printed every 10 s and for the whole run), not a loop turnaround time.
  * One run at a time on the Pi: START (and the probe) are refused while any other
    run_hil.py runs (e.g. one started from the PC), checked in /proc (is_run_hil_argv,
    is_run_hil_worker). That is a check, not a lock: nothing stops the PC from starting
    run_hil.py a moment later. Do not mix the two uses: stop the service before a PC session.
  * Each run and each probe is its own session / process group (POSIX). STOP = SIGINT to
    run_hil.py, then the daemon's timer: SIGTERM to the group after STOP_TERM_S, SIGKILL after
    STOP_KILL_S more; a run is finished only once its whole group is gone.

Run on the Pi (rpi5/ folder of the checkout):
    python hil_daemon.py --port /dev/ttyAMA0 --ctrl LADRC      # H7 probe first, then serve the panel
    python hil_daemon.py --port /dev/ttyAMA0 --mock            # run_hil.py --mock (fake H7), no probe
"""
from __future__ import annotations

import argparse
import datetime as _dt
import ipaddress
import json
import os
from pathlib import Path
import re
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Callable, List, Optional, Sequence, Tuple

import panel_proto as pp
import fault_schedule
from panel_link import RunSnapshot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(HERE, '..', 'tools'))   # after rpi5/: a tools/ module never shadows one of rpi5/
import gain_send
import panel_result
from web_link import ctrl_display

def _o1_panel() -> Tuple[str, ...]:
    import o1_tasks                               # the figure-8 levels, never FINAL_SET (K1, K2)
    return tuple(t for t in o1_tasks.FIG8 if t not in o1_tasks.FINAL_SET)


O1_PANEL = _o1_panel()
DEMO_BASE = 'O1-F05'
# All 11 faults of fault_schedule.FAULTS (Liam 30/11 at CODE: "vậy giờ chốt sẽ dùng đủ 11 lỗi trên panel"):
# signal faults, then plant faults; levels and their sources in each panel_faults/<name>.csv.
DEMO_NAMES = ('DEMO-ENC', 'DEMO-IMU', 'DEMO-IMU-DELAY', 'DEMO-GYRO', 'DEMO-IBUS',
              'DEMO-JAM', 'DEMO-SLIP', 'DEMO-SLIP-ZONE', 'DEMO-BATT', 'DEMO-DRAG', 'DEMO-LOAD')
# DEMO-IBUS needs the H7 part of the iBUS loss: run_hil.py refuses ibus_loss on the bench until
# fault_schedule.IBUS_LOSS_H7 is True, so the panel lists it only from then on (panel_tests).
DEMO_NEEDS_IBUS_H7 = ('DEMO-IBUS',)
# run_hil.py --mock refuses the others (IMU source, traction plant needed: Sol PDS-10, 28/11)
DEMO_MOCK = ('DEMO-ENC',)
# Faults of fault_schedule.FAULTS with no panel demo: bench only. The panel keeps its 11 demos (L184; Liam 09/12
# at CODE local_4699e56d: "Giữ 11 bài"); gyro_bias (CODE 09/12) is not in fwsim either (fwsim/fault_run.py NOT_IN_FWSIM).
NO_DEMO = ('gyro_bias',)
# RUN banner text, English like the panel screens (Liam 28/11 at CODE_PANEL: "dùng tiếng anh full nhé")
FAULT_NAMES = {'enc_loss': 'ENC LOSS', 'imu_loss': 'IMU LOSS', 'imu_delay': 'IMU DELAY', 'gyro_scale': 'GYRO SCALE',
               'ibus_loss': 'RC LOSS', 'wheel_jam': 'WHEEL JAM', 'mu_time': 'LOW GRIP', 'mu_zone': 'SLIP ZONE',
               'batt_sag': 'BATT SAG', 'body_drag': 'BODY DRAG', 'load_dist': 'LOAD PUSH'}
_WHEEL_TARGET = ('enc_loss', 'wheel_jam')   # the wheel is named; imu / gz targets are implied by the name
RESET_DUT = 'RESET DUT'
DUT_RESET_GPIO = 27
# RESET DUT with the IMU on (CODE_BAN 01/12, bench: a DUT that boots while the Pi sends no frames gets
# no BNO085 answer from the H7 and ends with imu_init=3; Liam at CODE_BAN: "báo nó đi, cho nó làm"):
# the reset runs inside a probe-like run_hil.py (wheels 0, IMU static and level, SWA off, motors off),
# EN is pulled RESET_PULL_AT_S after that process starts, the run lasts RESET_IMU_STEPS ms so the DUT
# finds the IMU within its 4 s init window (ESP-IMU-INIT-TIMEOUT). The daemon never resets the DUT
# at start-up (only the panel, --panel-reset-gpio).
RESET_IMU_STEPS = 10000   # [ĐỀ XUẤT] 10 s of frames
RESET_PULL_AT_S = 2.0     # [ĐỀ XUẤT] after the process start: run_hil.py is up and sending frames

# Idle H7 re-check (CODE_PANEL 14/11, Liam Q3 "tự chạy": the daemon starts with the Pi, the H7
# may still be off or booting): while idle and the H7 light is off, probe again this often.
REPROBE_S = 15.0   # [ĐỀ XUẤT]

# Panel reset line (CG2): Pi GPIO22 (pin 15) -> 1 kOhm -> EN of the WeAct board, open drain:
# the Pi only pulls EN low, then lets the line go (input); the board's own pull-up raises EN.
PANEL_RESET_GPIO = 22
PANEL_RESET_LOW_S = 0.1   # [ĐỀ XUẤT]
RPI5_GPIOCHIP = 4         # as gpio_sync.py

# error_code on the FAULT screen (panel shows the number and error_text)
E_RUN = 1          # run_hil.py ended in error:<reason> or with exit code != 0
E_SPAWN = 2        # run_hil.py could not be started
E_NO_SUMMARY = 3   # run_hil.py ended without a #run_summary line (killed, crashed early)
E_GROUP = 4        # a process of the run survived SIGKILL (PPI-1/4): START refused until restart
E_DUT_FW = 5       # DUT reported dirty or unexpected firmware during RUN

# STOP escalation (PPI-1, Codex 14/11 round 1), run by the daemon's own timer from the first STOP,
# whatever the child prints: level 0 = SIGINT to run_hil.py (soft STOP: setpoint 0, then END);
# STOP_TERM_S later level 1 = SIGTERM to the run's whole process group; STOP_KILL_S after that
# level 2 = SIGKILL to the group. A run ends only once its whole group is gone (_reap_group).
STOP_TERM_S = 5.0   # [ĐỀ XUẤT]
STOP_KILL_S = 3.0   # [ĐỀ XUẤT]
# S06 T9 (spec S06 line 135, Z17; CODE 04/12 local_6051a2db, Liam 04/12 'phải làm chứ'): with --stop-udp, the first
# STOP of a run also sends 'STOP <reason>' to the DUT's s06_load command port, so the DUT ends its run with
# '#run_end ... reason=<reason>'; every copy is recorded in meta.json 'stop_udp' with t_mono_us =
# time.monotonic_ns() // 1000 taken right before sendto (the clock of tools/s06_logger.py t_rx_us, so
# tools/s06_t9_check.py ack measures STOP written -> '#run_end' received <= 100 ms). reason: the source of the
# run (panel / web; the STOP button is not told apart, T9 scores panel runs only, Q5), 'dut_fw' for the firmware
# check, 'shutdown' for the daemon stop. Copies against UDP loss; s06_load answers a STOP when idle with
# '#ack ... why=idle' and changes nothing.
S06_CMD_PORT = 5011            # s06_load.c S06_CMD_PORT
STOP_UDP_COPIES = 3            # [ĐỀ XUẤT]
STOP_UDP_GAP_S = 0.1           # [ĐỀ XUẤT] between copies (the ACK counts from the first)
REAP_S = 3.0        # after the owner exits: the group's last processes get this long, then SIGKILL
SHUTDOWN_S = 12.0   # daemon stop (Ctrl+C, systemd; TimeoutStopSec 15): wait this long for the run
LOGGER_READY_S = 3.0
_RE_FW = re.compile(r'^(?:\S+\s+)?#fw,sha=([^,\s]+),dirty=([01]),env=([^,\s]+)(?:,.*)?$')

_PHASES = ('PREPARE', 'ARM', 'RUN', 'STOPPING', 'END')
_PHASE_ST = {'PREPARE': pp.ST_PREPARE, 'ARM': pp.ST_ARM, 'RUN': pp.ST_RUN,
             'STOPPING': pp.ST_STOPPING, 'END': pp.ST_STOPPING}   # END of the loop: child still closing
_RE_PHASE = re.compile(r'#phase,(' + '|'.join(_PHASES) + r'),t_ns=(\d+)\s*$')
_SHA12 = re.compile(r'[0-9a-fA-F]{12}')
_RE_SUMMARY = re.compile(r'#run_summary,(\{.*\})\s*$')
_RE_MISO = re.compile(r'#miso,checked=(\d+),crc_bad=(\d+),empty=(\d+)')
_RE_SWA = re.compile(r'#swa,mode=(\w+)')
_RE_STATS = re.compile(r'p99=([0-9.]+|None) us\s+max=([0-9.]+|None) us\s+>warn: \d+\s+overruns=(\d+)')
_RE_WHOLE = re.compile(r'whole run .*?p99=([0-9.]+|None) us .*?max=([0-9.]+) us .*?overruns=(\d+)')


def panel_tests(mock: bool = False) -> List[Tuple[str, List[str]]]:
    """(name shown on the panel, run_hil.py arguments) of every test, fixed order. --mock: only
    the fault demos run_hil.py --mock accepts (DEMO_MOCK)."""
    from trajectory_pub import GROUP_A
    tests = [(tid, ['--test', tid]) for tid in GROUP_A]
    tests += [(tid, ['--o1', tid]) for tid in O1_PANEL]
    names = DEMO_MOCK if mock else tuple(n for n in DEMO_NAMES
                                         if fault_schedule.IBUS_LOSS_H7 or n not in DEMO_NEEDS_IBUS_H7)
    tests += [(name, ['--o1', DEMO_BASE, '--faults', os.path.join(HERE, 'panel_faults', name + '.csv')])
              for name in names]
    tests.append((RESET_DUT, []))
    return tests


def _expected_sha(value: str) -> str:
    if not _SHA12.fullmatch(value):
        raise argparse.ArgumentTypeError('expected 12 hexadecimal digits')
    return value.lower()


def parse_stop_udp(text: str) -> Tuple[str, int]:
    """--stop-udp IP[:PORT] -> (IPv4, port); the port defaults to S06_CMD_PORT. ValueError if malformed."""
    host, sep, port = str(text).partition(':')
    ip = str(ipaddress.IPv4Address(host))
    n = int(port) if sep else S06_CMD_PORT
    if not 0 < n < 65536:
        raise ValueError(f'--stop-udp port {n}')
    return ip, n


def _query_dut(ip: str) -> dict:
    # exchange builds the nonce-tagged datagram and parses replies from the matching IP and port.
    # gain_send's --query supplies this GET literal directly to exchange.
    try:
        ack, _ = gain_send.exchange(ip, gain_send.PORT, lambda tx: f'#gain_get,v=1,tx={tx}',
                                    timeout=0.15, tries=1, log=lambda _: None)
    except OSError:
        return {}
    return ack if ack and ack.get('ok') == '1' else {}


# Short options of the interpreter that take a value (CPython getopt: '-W x', '-Wx', '-uW x');
# 'c' and 'm' end the options with no script. Long options that take the next token as value.
_PY_SHORT_ARG = b'WX'
_PY_SHORT_END = b'cm'
_PY_LONG_ARG = {b'--check-hash-based-pycs'}


def is_run_hil_argv(argv: Sequence[bytes]) -> bool:
    """True if argv (a /proc cmdline split on NUL) is a Python interpreter running the script
    run_hil.py (PPI-3, PPI-R2-3): options are read as CPython does, letter by letter inside a
    token ('-uW ignore', '-BXdev', '-uc …'); the first non-option argument is the script; '-c'
    or '-m' (alone or inside a token) mean no script. 'vim run_hil.py' is not a run."""
    argv = [a for a in argv if a != b'']
    if not argv or not os.path.basename(argv[0]).startswith(b'python'):
        return False
    i = 1
    while i < len(argv):
        a = argv[i]
        if a == b'--':
            i += 1
            break
        if a == b'-' or not a.startswith(b'-'):
            break                                  # '-' = script from stdin: no run_hil.py
        if a.startswith(b'--'):
            i += 2 if a in _PY_LONG_ARG else 1
            continue
        i += 1
        for k in range(1, len(a)):
            ch = a[k:k + 1]
            if ch in _PY_SHORT_END:
                return False
            if ch in _PY_SHORT_ARG:
                if k + 1 == len(a):
                    i += 1                         # its value is the next token
                break                              # else the rest of this token is its value
    return i < len(argv) and os.path.basename(argv[i]) == b'run_hil.py'


def is_run_hil_worker(argv: Sequence[bytes], cwd: Optional[str], folder: str = HERE) -> bool:
    """A multiprocessing 'spawn' worker (HIL-Plant, HIL-TrajPub: run_hil.py sets 'spawn', so the
    cmdline does not name run_hil.py) started from this rpi5 folder (PPI-3/PPI-4: an orphan of a
    killed run_hil.py may still hold the SPI)."""
    joined = b' '.join(argv)
    return (b'multiprocessing' in joined and b'spawn_main' in joined and cwd is not None
            and os.path.realpath(cwd) == os.path.realpath(folder))


def other_run_hil_running(exclude_pid: Optional[int] = None) -> bool:
    """True if a run_hil.py process, or a spawn worker of one started from this rpi5 folder,
    runs on this machine (Linux /proc; False elsewhere). Not a lock: a PC run can still start a
    moment later (documented: never mix the two uses; stop the service before a PC session)."""
    if not os.path.isdir('/proc'):
        return False
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) in (os.getpid(), exclude_pid):
            continue
        try:
            with open(f'/proc/{d}/cmdline', 'rb') as f:
                argv = f.read().split(b'\0')
        except OSError:
            continue
        if is_run_hil_argv(argv):
            return True
        try:
            cwd = os.readlink(f'/proc/{d}/cwd')
        except OSError:
            cwd = None
        if is_run_hil_worker(argv, cwd):
            return True
    return False


def _group_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _reap_group(pgid: Optional[int], wait_s: float = REAP_S) -> bool:
    """POSIX: give what is left of the process group pgid wait_s to exit, then SIGKILL it.
    True once the group is gone (always True off POSIX or without a group)."""
    if pgid is None or os.name != 'posix':
        return True
    t_end = time.monotonic() + wait_s
    while _group_alive(pgid) and time.monotonic() < t_end:
        time.sleep(0.05)
    if _group_alive(pgid):
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        t_end = time.monotonic() + 2.0
        while _group_alive(pgid) and time.monotonic() < t_end:
            time.sleep(0.05)
    return not _group_alive(pgid)


def checkout_id(folder: str = HERE) -> dict:
    """SHA and dirty flag of the git checkout the daemon runs from (None if not a checkout)."""
    def git(*a):
        return subprocess.run(['git', *a], cwd=folder, capture_output=True, text=True, timeout=10)
    try:
        sha = git('rev-parse', 'HEAD')
        st = git('status', '--porcelain', '--untracked-files=no')
    except (OSError, subprocess.TimeoutExpired):
        return {'sha': None, 'dirty': None}
    if sha.returncode:
        return {'sha': None, 'dirty': None}
    return {'sha': sha.stdout.strip(), 'dirty': bool(st.stdout.strip())}


def reset_panel(gpio: int = PANEL_RESET_GPIO, chip: int = RPI5_GPIOCHIP, low_s: float = PANEL_RESET_LOW_S,
                lg=None, sleep: Callable[[float], None] = time.sleep,
                say: Callable[..., None] = print) -> str:
    """Pull the panel's EN low for low_s, then let it go: the line is requested open drain
    (writing 1 = released, never driven high) and left an input before the chip is closed, on
    every path once it was pulled low, including an exception or Ctrl+C during the wait (PPI-5).
    The code cannot see whether the wire is there: 'done' only means the GPIO calls succeeded.
    Returns 'done', 'skipped: …' (no lgpio, no chip: the daemon still serves the panel), or
    'failed: …'. A failed release is said at once through say (PPI-R2-5: also when Ctrl+C is
    on its way out and nothing is returned), and the original exception (if any) still raised.
    lg: lgpio module, say: where the release error is printed (tests)."""
    if lg is None:
        try:
            import lgpio as lg
        except ImportError:
            return 'skipped: lgpio not installed'
    try:
        h = lg.gpiochip_open(chip)
    except Exception as exc:                      # lgpio raises its own error type
        return f'skipped: gpiochip{chip}: {exc}'
    pulled, result = False, 'done'
    try:
        try:
            lg.gpio_claim_output(h, gpio, 0, lg.SET_OPEN_DRAIN)
            pulled = True
            sleep(low_s)
        except Exception as exc:
            result = f'failed: GPIO{gpio}: {exc}'
    finally:
        try:
            if pulled:
                try:
                    try:
                        lg.gpio_free(h, gpio)
                    finally:
                        lg.gpio_claim_input(h, gpio)  # RP1 may keep the last direction after close
                except Exception as exc:
                    result = f'failed: GPIO{gpio} release: {exc} (EN may stay low: check the wire)'
                    try:                          # PPI-R3-3: a failing say never cuts the cleanup
                        say('panel reset ' + result, flush=True)
                    except Exception:
                        pass
        finally:
            try:
                lg.gpiochip_close(h)
            except Exception as exc:
                if result == 'done':
                    result = f'failed: gpiochip{chip} close: {exc}'
    return result


def _num(s: str) -> Optional[float]:
    return None if s == 'None' else float(s)


def _posix_stop(proc, level: int) -> None:
    """level 0: SIGINT to run_hil.py only (soft STOP: setpoint 0, then END). level 1: SIGTERM,
    level 2: SIGKILL, both to the whole process group of the run (start_new_session: group id =
    the owner's pid), so HIL-Plant / HIL-TrajPub go too (PPI-1)."""
    if level == 0:
        os.kill(proc.pid, signal.SIGINT)
    else:
        os.killpg(proc.pid, signal.SIGTERM if level == 1 else signal.SIGKILL)


def _spawn_kw() -> dict:
    """Popen arguments: on POSIX the child leads its own session / process group, so the
    terminal's or systemd's SIGINT to the daemon does not reach it twice (PPI-2) and the
    daemon can signal the whole group (PPI-1, PPI-4)."""
    return {'start_new_session': True} if os.name == 'posix' else {}


class HilDaemon:
    """RunControl of panel_link.py (see its docstring for the contract). Thread-safe: the
    panel link calls select/start/stop/snapshot from its loop, a reader thread per run
    parses the child's output. No call waits for a run."""

    def __init__(self, runs_dir: str, tests: Optional[Sequence[Tuple[str, List[str]]]] = None,
                 extra_args: Sequence[str] = (), ctrl: str = '', mock: bool = False,
                 child_cmd: Optional[Callable[[List[str]], List[str]]] = None,
                 stop_fn: Callable = _posix_stop, clock: Callable[[], float] = time.monotonic,
                 busy_check: Callable[[Optional[int]], bool] = other_run_hil_running,
                 dut_reset_gpio: int = DUT_RESET_GPIO, dut_ip: Optional[str] = None,
                 expect_dut: Optional[str] = None, stop_udp: Optional[str] = None,
                 udp_sendto: Optional[Callable[[bytes, Tuple[str, int]], None]] = None):
        self.tests = list(tests) if tests is not None else panel_tests(mock)
        self.reset_index = next((i for i, (name, _) in enumerate(self.tests) if name == RESET_DUT),
                                pp.PROFILE_NONE)
        self.runs_dir = os.path.abspath(runs_dir)
        self.dut_reset_gpio = dut_reset_gpio
        self.dut_ip = str(ipaddress.IPv4Address(dut_ip)) if dut_ip is not None else None
        self.expect_dut = _expected_sha(expect_dut) if expect_dut is not None else None
        self.stop_udp = parse_stop_udp(stop_udp) if stop_udp else None     # (ip, port) or None
        self._udp_sendto = udp_sendto
        self.sha_state = pp.SHA_UNKNOWN if self.expect_dut or self.dut_ip else pp.SHA_NONE
        self.dut_sha = self.dut_env = self.note = ''
        self.run_source = ''                         # 'panel' / 'web' of the current or last run
        self._fw_error = ''
        self._fault_rows: Sequence[fault_schedule.Row] = ()
        self._run_ns: Optional[int] = None
        self.mock = mock
        self.extra_args = list(extra_args) + (['--mock'] if mock else [])
        self.ctrl = ctrl
        self.child_cmd = child_cmd or (lambda args: [sys.executable, '-u', os.path.join(HERE, 'run_hil.py'), *args])
        self.stop_fn, self.clock, self.busy_check = stop_fn, clock, busy_check
        self._lock = threading.Lock()
        self.state, self.t_phase = pp.ST_IDLE, clock()
        self.profile: Optional[int] = None
        self.outcome = pp.OUT_NONE
        self.error_code, self.error_text = 0, ''
        self.result: Tuple[str, ...] = ()
        self.run_no = self.result_run = 0
        self.h7_ok = False                  # evidence of the last H7 check (probe or run)
        self.loop_us: Optional[int] = None
        self.overruns: Optional[int] = None
        self.quality = 0
        self.proc = None
        self.run_dir: Optional[str] = None
        self._t_stop: Optional[float] = None
        self._stop_pending = False
        self._seen_phase: Optional[str] = None
        self._reader: Optional[threading.Thread] = None
        self._meta: dict = {}
        self._probing = False               # a probe run_hil.py is running: START is BUSY
        self._checking = False
        self.check_code, self.check_text = pp.CHK_NONE, ''
        self.tracks = {}
        self.track_times = {}                        # series -> ms of each track point (web replay)
        self._note_at = None
        self._logger_thread = None
        self._logger_proc = None            # the UDP logger of the run, for shutdown() (Sol PDS-3)
        self._logger_spawning = False       # its Popen is running outside the lock (Sol PDS3-1)
        self._run_done = threading.Event()
        self._shutdown = threading.Event()
        self._querying = False              # idle worker has reserved the DUT for a gain_get
        self._t_dut_query: Optional[float] = None
        # ESP32 light (CODE_BAN 01/12, Liam: "muốn panel hiện DUT đã link"): with --dut-ip, True when
        # the last gain_get was answered or the DUT sent a #fw line, False when it was not answered;
        # None (unknown) before the first query and without --dut-ip
        self._dut_ok: Optional[bool] = None
        self._resetting = False             # RESET DUT with the IMU on is running (dut-reset thread)
        self._wedged = False                # a run's / probe's process survived SIGKILL: START, probe refused
        self._closing = False               # shutdown started: no new START, no new probe
        self._probe_proc = None
        self.meta_error: Optional[str] = None
        self.stop_term_s, self.stop_kill_s = STOP_TERM_S, STOP_KILL_S
        self._t_probe: Optional[float] = None
        self._checkout = checkout_id()         # read once: the checkout must not change under the daemon

    # ── RunControl ────────────────────────────────────────────────────────
    def profiles(self) -> list:
        return [name for name, _ in self.tests]

    def select(self, index: int) -> int:
        with self._lock:
            if self.state in pp.ST_ACTIVE:
                return pp.RES_BUSY
            if not 0 <= index < len(self.tests):
                return pp.RES_BAD_PROFILE
            self.profile = index
            return pp.RES_OK

    def start(self, index: int, source: str = 'panel') -> int:
        """source: who pressed START, 'panel' (PanelLink) or 'web' (web_link.py); written to
        meta.json. One lock for both sides: whoever comes first runs, the other gets BUSY."""
        return self.start_run_no(index, source)[0]

    def start_run_no(self, index: int, source: str = 'panel') -> Tuple[int, int]:
        """start() and the run number seen under the same lock (Sol WEB-12: a reply never pairs
        one side's result with the other side's run)."""
        with self._lock:
            res = self._start_locked(index, source)
            return res, self.run_no

    def _refuse_start(self, index: int, source: str, reason: str) -> int:
        # TS-15: log the decision under the lock, without polling the bench again.
        name = self.tests[index][0] if 0 <= index < len(self.tests) else str(index)
        print(f"#start_refused,wall={_dt.datetime.now().astimezone().isoformat(timespec='seconds')},"
              f"t_mono_us={time.monotonic_ns() // 1000},index={index},name={name},source={source},"
              f"reason={reason}", flush=True)
        return pp.RES_BUSY

    def _start_locked(self, index: int, source: str) -> int:
        if not 0 <= index < len(self.tests):
            return self._refuse_start(index, source, 'run') if self.state in pp.ST_ACTIVE else pp.RES_BAD_PROFILE
        reason = self._busy_reason()
        if reason:
            if index == self.reset_index:
                self.note = 'DUT reset skipped: ' + reason
                self._note_at = self.clock()
            return self._refuse_start(index, source, reason)
        if index == self.reset_index:
            self._note_at = self.clock()
            return self._reset_dut()
        if source == 'web' and not self.h7_ok:
            return self._refuse_start(index, source, 'H7')
        try:
            run_no = pp.next_run_no(self.run_no)
        except OverflowError:                  # no number left: refuse, change nothing
            return pp.RES_FAILED
        if self.dut_ip:
            # One bounded exchange in START so its ACK can report a refusal before spawning.
            self._apply_ack(_query_dut(self.dut_ip))
            if self.busy_check(None):          # a PC run could have started during the exchange
                return self._refuse_start(index, source, 'PC')
        if self.sha_state in (pp.SHA_DIRTY, pp.SHA_MISMATCH):
            return pp.RES_BAD_PROFILE          # panel: START: BAD TEST, firmware reason in EXTRA
        name, args = self.tests[index]
        self.profile, self.run_no = index, run_no
        self.outcome, self.error_code, self.error_text = pp.OUT_NONE, 0, ''
        self.result, self.result_run = (), 0
        self.tracks, self.check_code, self.check_text = {}, pp.CHK_NONE, ''
        self.track_times = {}
        self._logger_thread = None
        self._run_done.clear()
        # DUT? only after the check, when the DUT log does not reach the end of the run (Liam 01/12 at
        # CODE_PANEL: "bỏ chữ đó được không ... chỉ cần cuối nó hiện Quality ok thôi"): during the run
        # it carried no information
        self.quality = 0
        self.loop_us = self.overruns = None
        self._t_stop, self._stop_pending, self._seen_phase = None, False, None
        self._fw_error = self.note = ''
        self._fault_rows, self._run_ns = (), None
        self.run_dir, self._meta = None, {}
        try:
            self._open_run_dir(name)
            self._meta['source'] = source
            self.run_source = source
            args = [*args, '--finite-run', *self.extra_args]
            args.extend(['--pose-log', os.path.join(self.run_dir, 'pose.csv'),
                         '--frame-log', os.path.join(self.run_dir, 'frames.npz')])
            if '--faults' in args:
                args.extend(['--step-log', os.path.join(self.run_dir, 'steps.csv')])
            argv = self.child_cmd(args)
            self._meta['argv'] = argv
            self._meta['logger'] = dict(ready=False, reason='starting' if self.dut_ip else 'no --dut-ip')
            self._write_meta()
            if '--faults' in args:
                with open(args[args.index('--faults') + 1], encoding='utf-8') as f:
                    self._fault_rows = sorted(fault_schedule.parse(f.read()), key=lambda r: r.end_ms)
        except (OSError, ValueError) as exc:
            return self._spawn_failed(exc)
        self._enter(pp.ST_PREPARE)
        if not self.dut_ip:
            return self._spawn_run(argv)
        self._logger_thread = threading.Thread(target=self._logged_run, args=(argv,), name='udp-logger',
                                               daemon=True)
        self._logger_thread.start()
        return pp.RES_OK


    def _spawn_failed(self, exc):
        self._fail(E_SPAWN, f'start: {exc}', f'start failed: {exc}')
        if self.run_dir is not None:
            self.result_run = self.run_no
            self.result = (f'start failed #{self.run_no}', panel_result.error_line(None, None), panel_result.timing_line())
            self._start_check(None)
        return pp.RES_FAILED

    def _spawn_run(self, argv):
        try:
            self.proc = subprocess.Popen(argv, cwd=HERE, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True, bufsize=1,
                                         encoding='utf-8', errors='replace', **_spawn_kw())
        except (OSError, ValueError) as exc:
            return self._spawn_failed(exc)
        self._meta['pid'] = self.proc.pid
        acc = {'summary': None, 'miso': None, 'last': None}
        threading.Thread(target=self._watch_owner, args=(self.proc, acc), name='run-owner', daemon=True).start()
        self._reader = threading.Thread(target=self._read, args=(self.proc, acc), daemon=True)
        self._reader.start()
        return pp.RES_OK

    def _logger_cmd(self, folder):
        cmd = panel_result.tool_cmd('agv_logger.py', '--strict', '--src-ip', self.dut_ip, '--out',
                                    folder / 'esp32.csv', '--ready-file', folder / 'logger_ready.json')
        if hasattr(os, 'sched_getaffinity'):
            cores = os.sched_getaffinity(0) - {0}
            if cores:
                cmd = ['taskset', '-c', ','.join(map(str, sorted(cores))), *cmd]
        return cmd

    def _stop_logger(self, proc, info):
        for level, delay in enumerate((self.stop_term_s, self.stop_kill_s, REAP_S)):
            if proc.poll() is not None:
                break
            try:
                info.setdefault('stop_signals', []).append(level)
                self.stop_fn(proc, level)
            except OSError:
                pass
            try:
                proc.wait(timeout=delay)
                break
            except subprocess.TimeoutExpired:
                continue
        info['group_gone'] = _reap_group(proc.pid if _spawn_kw() else None) and proc.poll() is not None
        info['exit_code'] = proc.poll()
        with self._lock:
            if not info['group_gone']:
                self._wedged = True
            if self._logger_proc is proc:
                self._logger_proc = None
        try:
            proc.stdin.close()
        except OSError:
            pass  # a killed or already exited logger may have closed the pipe

    def _follow_fw(self, path):
        # agv_logger flushes timestamp + space + payload after each datagram.
        with path.open(encoding='utf-8', errors='replace') as f:
            partial = ''
            while True:
                finished = self._run_done.is_set()
                lines = (partial + f.read()).split('\n')
                partial = lines.pop()
                for line in lines:
                    match = _RE_FW.fullmatch(line.rstrip())
                    if match:
                        self.on_fw_line(*match.groups())
                if finished:
                    return
                self._run_done.wait(0.1)

    def _logged_run(self, argv):
        folder = Path(self.run_dir)
        ready = folder / 'logger_ready.json'
        info = dict(ready=False)
        logger = None
        try:
            try:
                cmd = info['argv'] = self._logger_cmd(folder)
                # Hand-over (Sol PDS2-1, PDS3-1): no spawn once shutdown() set _closing; the
                # spawn itself runs outside the lock (STOP, snapshot, shutdown never wait on it);
                # shutdown() waits for _logger_spawning, and a logger that appears after
                # shutdown() began is killed here at once.
                with self._lock:
                    spawn = not self._closing
                    if spawn:
                        self._logger_spawning = True
                    else:
                        info['reason'] = 'daemon closing'
                if spawn:
                    try:
                        with (folder / 'logger.log').open('wb') as log:
                            logger = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=log,
                                                      stderr=subprocess.STDOUT, text=True, **_spawn_kw())
                    finally:
                        with self._lock:
                            self._logger_spawning = False
                            self._logger_proc = logger
                            late = self._closing
                    if late and logger is not None:
                        try:
                            self.stop_fn(logger, 2)
                        except OSError:
                            pass
                deadline = time.monotonic() + LOGGER_READY_S
                while (logger is not None and logger.poll() is None and not self._stop_pending
                       and not self._closing and time.monotonic() < deadline):
                    if ready.is_file():
                        info['ready'] = True
                        break
                    time.sleep(0.05)
            except (OSError, ValueError) as exc:
                info['reason'] = str(exc)
            if not info['ready'] and logger is not None:
                info.setdefault('reason', 'logger not ready')
                self._stop_logger(logger, info)
                logger = None
            with self._lock:
                self._meta['logger'] = info.copy()
                self._write_meta()
                if self._stop_pending or self._closing:
                    self._finish(0, {'outcome': 'user_stop'}, None, None)
                    return
                if self._wedged or self.busy_check(None):
                    self._spawn_failed('logger group left' if self._wedged else 'PC run active')
                    return
                if self._spawn_run(argv) != pp.RES_OK:
                    return
            if info['ready']:
                try:
                    self._follow_fw(folder / 'esp32.csv.events.txt')
                except OSError as exc:
                    info['events_error'] = str(exc)
                    self._run_done.wait()
        except Exception as exc:
            # A launch error (for example the second /proc check failing) has no
            # run-owner thread to take PREPARE to its end.
            with self._lock:
                if self.proc is None and self.state in pp.ST_ACTIVE:
                    self._spawn_failed(exc)
                else:
                    info['error'] = str(exc)
        finally:
            if logger is not None:
                self._stop_logger(logger, info)
            with self._lock:
                self._meta['logger'] = info

    def stop(self, source: Optional[str] = None) -> int:
        with self._lock:
            if self.state == pp.ST_ERROR:          # STOP acknowledges the fault
                self._enter(pp.ST_IDLE)
                self.error_code, self.error_text = 0, ''
                return pp.RES_OK
            return self._stop_run(source)

    def _stop_run(self, source: Optional[str] = None) -> int:
        if self.state not in pp.ST_ACTIVE:
            return pp.RES_NOT_IDLE
        if self.proc is None:                      # logger readiness, before the plant starts
            self._stop_pending = True
            return pp.RES_OK
        self.outcome = pp.OUT_ERROR if self._fw_error else pp.OUT_USER_STOP
        if self._t_stop is not None:
            return pp.RES_OK                       # STOP again: the existing timer escalates
        self._t_stop = self.clock()
        if self.stop_udp and 'stop_request_us' not in self._meta:
            self._meta.update(stop_request_us=time.monotonic_ns() // 1000,
                              stop_reason=source or self.run_source or 'panel', stop_udp=[])
        try:
            threading.Thread(target=self._escalate, args=(self.proc,), name='stop-escalate', daemon=True).start()
        except RuntimeError:                       # Sol WEB-4: no thread left: still send STOP now,
            self._t_stop = None                    # and let the next STOP try the timer again
        if not self._seen_phase:
            self._stop_pending = True              # run_hil installs its STOP handler late: send at #phase
            return pp.RES_OK
        return self._signal(self.proc, 0)

    def snapshot(self) -> RunSnapshot:
        with self._lock:
            note = self.note
            if self._note_at is not None and self.clock() - self._note_at >= 3:
                note = ''
            return RunSnapshot(
                run_state=self.state, phase_s=self.clock() - self.t_phase, profile=self.profile,
                outcome=self.outcome, quality=self.quality, lost=0, data_age_ms=None,
                h7_ok=self.h7_ok, esp32_ok=self._dut_ok if self.dut_ip else None,
                error_code=self.error_code, error_text=self.error_text,
                ctrl=ctrl_display(self.dut_env or self.ctrl), ctrl_src=(pp.CTRL_SRC_FW if self.dut_env else
                                                          pp.CTRL_SRC_PROFILE if self.ctrl else pp.CTRL_SRC_NONE),
                loop_us=self.loop_us, overruns=self.overruns, result=self.result,
                run_no=self.run_no, result_run=self.result_run, reset_index=self.reset_index, note=note,
                check_run=self.result_run, check_code=self.check_code, check_text=self.check_text, tracks=self.tracks,
                track_times=self.track_times,
                sha_state=self.sha_state, dut_sha=self.dut_sha, dut_env=ctrl_display(self.dut_env), fault_text=self._fault_text(),
                web_run=self.run_source == 'web')

    def _fault_text(self) -> str:
        # The flag follows the RUN schedule clock, independently of the frames exchanged with the H7.
        if self.state == pp.ST_RUN and self._run_ns is not None:
            elapsed_ms = (time.monotonic_ns() - self._run_ns) // 1_000_000
            for row in self._fault_rows:           # earliest ending open window wins
                if row.start_ms <= elapsed_ms < row.end_ms:
                    name = FAULT_NAMES.get(row.fault, row.fault)
                    left_ds = (row.end_ms - elapsed_ms + 99) // 100
                    where = f' {row.target.upper()}' if row.fault in _WHEEL_TARGET else ''
                    return f'{name}{where} {left_ds / 10:.1f}s left'[:22]
        return ''

    def _busy_reason(self) -> str:
        """Lock held. The reason also fits the three characters left in a reset refusal."""
        if self.state in pp.ST_ACTIVE:
            return 'run'
        if self._resetting:
            return 'rst'
        if self._probing:
            return 'H7'
        if self._checking:
            return 'chk'
        if self._querying:
            return 'DUT'
        if self._closing:
            return 'end'
        if self._wedged:
            return 'err'
        return 'PC' if self.busy_check(None) else ''

    def _reset_dut(self) -> int:
        """Lock held. RES_OK = the reset run is accepted; its outcome comes in the note later
        ('DUT reset done', '... skipped: ...', '... failed: ...')."""
        if self.dut_reset_gpio < 0:
            self.note = 'DUT reset: no wire'
            return pp.RES_FAILED
        self._resetting = True
        self.note, self._note_at = 'DUT reset: IMU on', None    # shown until the reset ends
        threading.Thread(target=self._reset_with_imu, name='dut-reset', daemon=True).start()
        return pp.RES_OK

    def _reset_with_imu(self) -> None:
        """dut-reset thread: the probe run with the static IMU, EN pulled inside it."""
        pulled = threading.Event()

        def pull(p):
            if p.poll() is not None:
                return                              # the frames already stopped: no reset without IMU
            result = reset_panel(self.dut_reset_gpio)
            pulled.set()
            with self._lock:
                self._reset_result(result)

        try:
            self.probe_h7(steps=RESET_IMU_STEPS, timeout_s=RESET_IMU_STEPS / 1000 + 30,
                          during=(RESET_PULL_AT_S, pull), reserved=True)
        finally:
            with self._lock:
                self._resetting = False
                if not pulled.is_set():
                    self.note = 'DUT reset skipped: H7'
                self._note_at = self.clock()
                self._t_dut_query = None            # ask the DUT again soon (ESP32 light, firmware)

    def _reset_result(self, result: str) -> None:
        """Lock held: the note and identity after the EN pulse."""
        if result == 'done':
            self.note = 'DUT reset done'
            self.dut_sha = self.dut_env = ''
            self.sha_state = pp.SHA_UNKNOWN
            self._dut_ok = None if self.dut_ip else self._dut_ok
            return
        print('DUT reset ' + result, flush=True)
        if result.startswith('skipped'):
            self.note = 'DUT reset skipped: ' + ('lib' if 'lgpio' in result else 'I/O')
        else:
            self.note = 'DUT reset failed: GPIO'

    def _set_identity(self, sha: str, env: str, dirty: bool) -> None:
        # gain_get has no dirty bit. Only a successful RESET DUT clears an observed dirty build.
        if self.sha_state == pp.SHA_DIRTY:
            return
        self.dut_sha = sha.lower() if _SHA12.fullmatch(sha) else ''
        self.dut_env = env if self.dut_sha else ''
        if dirty:
            self.sha_state = pp.SHA_DIRTY
        elif not self.dut_sha:
            self.sha_state = pp.SHA_UNKNOWN
        elif not self.expect_dut:
            self.sha_state = pp.SHA_NONE
        else:
            self.sha_state = pp.SHA_OK if self.dut_sha == self.expect_dut else pp.SHA_MISMATCH

    def _apply_ack(self, ack: dict) -> None:
        self._t_dut_query = self.clock()
        self._dut_ok = bool(ack)
        self._set_identity(ack.get('sha', ''), ack.get('env', ''), dirty=False)

    def maybe_query_dut(self) -> None:
        """Called by the idle worker. Release the snapshot lock during the UDP exchange."""
        with self._lock:
            if (not self.dut_ip or
                    (self._t_dut_query is not None and self.clock() - self._t_dut_query < REPROBE_S)
                    or self._busy_reason()):
                return
            self._querying = True
        ack = {}
        try:
            ack = _query_dut(self.dut_ip)
        finally:
            with self._lock:
                self._querying = False
                self._apply_ack(ack)

    def on_fw_line(self, sha: str, dirty: bool | str, env: str) -> None:
        """Firmware identity from a DUT #fw line at motor-on."""
        with self._lock:
            self._dut_ok = True                     # the DUT is talking
            self._set_identity(sha, env, dirty in (True, '1'))
            if self.state == pp.ST_RUN:
                self._check_run_fw()

    def _check_run_fw(self) -> None:
        if self.proc is not None and self.sha_state in (pp.SHA_DIRTY, pp.SHA_MISMATCH):
            self._fw_error = 'DUT FW dirty' if self.sha_state == pp.SHA_DIRTY else 'DUT FW wrong'
            self.error_code, self.error_text = E_DUT_FW, self._fw_error
            self._stop_run('dut_fw')

    # ── H7 check while idle ───────────────────────────────────────────────
    def probe_h7(self, steps: int = 1500, timeout_s: float = 30.0, during=None, reserved: bool = False) -> bool:
        """Short run with no trajectory and no plant dynamics (wheel speeds 0, IMU static and
        level, SWA off: the DUT motors stay off) just to see the H7 answer; h7_ok = MISO
        frames were checked and none had a bad CRC or was empty (hil_node '#miso' line).
        Refused (False, h7_ok unchanged) while a run is active or another run_hil.py runs.
        during = (seconds, fn): fn(process) is called that long after the process starts, while
        it runs (RESET DUT); reserved: called by the RESET DUT thread, which holds 'rst'."""
        with self._lock:
            reason = self._busy_reason()
            if reason and not (reserved and reason == 'rst'):
                return False
            self._probing, self._t_probe = True, self.clock()
        argv = self.child_cmd(['--fixed-omega', '0,0,0,0', '--imu-static', '0,0,0,9.81,0',
                               '--steps', str(steps), '--no-traj', '--swa', 'off', *self.extra_args])
        p, gone, timer = None, False, None          # PPI-R2-2: 'gone' only from a real reap
        try:
            try:
                p = subprocess.Popen(argv, cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, encoding='utf-8', errors='replace', **_spawn_kw())
            except OSError:
                gone = True                         # nothing was started
                return self._probe_result('')
            with self._lock:
                self._probe_proc = p
                closing = self._closing             # PPI-R3-1: shutdown began before p was published
            if closing:
                self._kill_probe(p)
            elif during is not None:
                timer = threading.Timer(during[0], during[1], args=(p,))
                timer.daemon = True
                timer.start()
            try:
                text, _ = p.communicate(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                self._kill_probe(p)                 # PPI-4: the whole group, not only the owner
                text = p.communicate()[0] or ''
            gone = _reap_group(p.pid if _spawn_kw() else None)
            return self._probe_result(text)
        finally:
            if timer is not None:
                timer.cancel()                      # not fired yet: no pull after the frames stop
                timer.join(10)                      # fired: let the pull and its note finish
            if p is not None and not gone:          # exception, Ctrl+C, shutdown: still reap it
                self._kill_probe(p)
                try:
                    p.wait(timeout=5)
                except Exception:
                    pass
                gone = _reap_group(p.pid if _spawn_kw() else None) and p.poll() is not None
            with self._lock:
                self._probe_proc = None
                # a probe that would not die keeps START and probes refused until the daemon restarts
                self._probing, self._t_probe = False, self.clock()
                if not gone:
                    self._wedged = True

    def _probe_result(self, text: str) -> bool:
        m = _RE_MISO.search(text or '')
        ok = bool(m) and int(m.group(1)) > 0 and m.group(2) == '0' and m.group(3) == '0'
        with self._lock:
            self.h7_ok = ok
        return ok

    def _kill_probe(self, p) -> None:
        try:
            self.stop_fn(p, 2)
        except OSError:
            pass

    def maybe_reprobe(self, every_s: float = REPROBE_S) -> Optional[bool]:
        """Idle re-check of the H7 (daemon started before the H7 was up): probe when idle, the H7
        light is off and the last probe ended at least every_s ago. None = no probe this time.
        Never in --mock (the fake H7 always answers)."""
        with self._lock:
            if (self.mock or self.h7_ok or self.state in pp.ST_ACTIVE or self._probing or self._closing
                    or self._wedged
                    or (self._t_probe is not None and self.clock() - self._t_probe < every_s)):
                return None
        return self.probe_h7()

    # ── internals (called with the lock held unless noted) ───────────────
    def _enter(self, st: int) -> None:
        self.state, self.t_phase = st, self.clock()

    def _fail(self, code: int, text: str, detail: str) -> None:
        self.outcome, self.error_code = pp.OUT_ERROR, code
        self.error_text = text[:pp.ERROR_TEXT_LEN]
        self._meta['error'] = detail
        self._enter(pp.ST_ERROR)

    def _signal(self, proc, level: int) -> int:
        """Send STOP level 0 / 1 / 2 to proc (see _posix_stop); recorded in meta.json."""
        self._meta.setdefault('stop_signals', []).append(level)
        try:
            self.stop_fn(proc, level)
        except (OSError, ProcessLookupError):
            return pp.RES_FAILED                   # effect unknown
        return pp.RES_OK

    def _send_stop_udp(self, reason: str) -> None:
        """Lock held. The plant has published STOPPING after its first zero transfer."""
        if self.stop_udp is None:
            return
        text = f'STOP {reason}'
        rec = self._meta.setdefault('stop_udp', [])
        self._udp_copy(text, rec)
        if STOP_UDP_COPIES > 1:
            try:
                threading.Thread(target=self._udp_more, args=(text, rec), name='stop-udp', daemon=True).start()
            except RuntimeError:
                pass                               # no thread left: the first copy went
        self._write_meta()

    def _udp_copy(self, text: str, rec: list) -> None:
        t = time.monotonic_ns() // 1000
        try:
            if self._udp_sendto is not None:
                self._udp_sendto(text.encode('ascii'), self.stop_udp)
            else:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sk:
                    sk.sendto(text.encode('ascii'), self.stop_udp)
            rec.append(dict(t_mono_us=t, text=text, to=f'{self.stop_udp[0]}:{self.stop_udp[1]}', sent=True))
        except OSError as exc:
            rec.append(dict(t_mono_us=t, text=text, to=f'{self.stop_udp[0]}:{self.stop_udp[1]}', sent=False,
                            err=str(exc)))

    def _udp_more(self, text: str, rec: list) -> None:
        for _ in range(STOP_UDP_COPIES - 1):
            time.sleep(STOP_UDP_GAP_S)
            with self._lock:
                if (self._meta.get('stop_udp') is not rec or self._seen_phase != 'STOPPING'
                        or self.proc is None or self.proc.poll() is not None):
                    return
                self._udp_copy(text, rec)
                self._write_meta()

    def _escalate(self, proc) -> None:
        """Timer thread from the first STOP (PPI-1): soft STOP may not end the run (child hung,
        handler not installed, plant stuck), so level 1 after stop_term_s and level 2 after
        stop_term_s + stop_kill_s, whatever the child prints. Ends when the owner exits; the
        group's remaining processes are then reaped at once by _watch_owner (PPI-R2-1)."""
        t0, level = time.monotonic(), 0
        while proc.poll() is None:
            el = time.monotonic() - t0
            with self._lock:
                if self.proc is not proc:
                    return
                if level < 1 and el >= self.stop_term_s:
                    level = 1
                    self._stop_pending = False
                    self._signal(proc, 1)
                elif level < 2 and el >= self.stop_term_s + self.stop_kill_s:
                    level = 2
                    self._signal(proc, 2)
            time.sleep(0.05)

    def _watch_owner(self, proc, acc: dict) -> None:
        """Run thread (PPI-R2-1): as soon as the owner run_hil.py exits, by itself or killed,
        reap its process group (wait REAP_S, then SIGKILL), without waiting for the reader's EOF:
        a child of the group that still holds the stdout pipe would otherwise keep the reader,
        so the run, open for ever. The reader then sees EOF and finishes the run.
        PPI-R3-2: if the group will not go even by SIGKILL (a process stuck in the kernel still
        holding the pipe, so no EOF may ever come), the run is finished here with E_GROUP and
        START / probes are refused (_wedged); the reader, if it ever gets EOF, finishes nothing
        again (both finish only while self.proc is this proc)."""
        try:
            proc.wait()
        except Exception:
            return
        if _reap_group(proc.pid if _spawn_kw() else None):
            return
        with self._lock:
            if self.proc is proc:
                self._finish(proc.returncode, acc.get('summary'), acc.get('miso'), acc.get('last'), False)

    def begin_close(self) -> None:
        """First step of the daemon stop, before the web side closes (Sol WEB-1): from now on every
        START is BUSY ('end'), also one whose HTTP request was already being read."""
        with self._lock:
            self._closing = True

    def shutdown(self, wait_s: float = SHUTDOWN_S) -> bool:
        """Daemon stop (Ctrl+C, systemd SIGINT, a fatal error of the panel link; PPI-2, PPI-R2-2):
        no new START or probe from now on (closing), STOP the run, kill a probe in progress, then
        wait for the reader / probe to finish them (escalation and reaping included) so meta.json
        is closed. True only if nothing of the daemon's is left running (not after E_GROUP)."""
        with self._lock:
            self._closing = True
            self._shutdown.set()
            active = self.state in pp.ST_ACTIVE
            logger = self._logger_proc
        if active:
            self.stop('shutdown')
        if logger is not None and logger.poll() is None:
            # Sol PDS-3: the logger closes in parallel with the run, not after it (its own stop
            # chain starts only at the end of the run and could outlast wait_s)
            try:
                self.stop_fn(logger, 0)
            except OSError:
                pass
        killed = None
        t_end = time.monotonic() + wait_s
        while time.monotonic() < t_end:
            with self._lock:
                if (self.state not in pp.ST_ACTIVE and self.proc is None and not self._checking
                        and not self._probing and not self._querying and self._logger_proc is None
                        and not self._logger_spawning):
                    return not self._wedged
                probe = self._probe_proc            # read again each time (PPI-R3-1)
            if probe is not None and probe is not killed:
                self._kill_probe(probe)
                killed = probe
            time.sleep(0.05)
        with self._lock:
            logger = self._logger_proc
        if logger is not None and logger.poll() is None:
            # out of time: the logger dies with the daemon, never left holding the UDP port
            try:
                self.stop_fn(logger, 2)
            except OSError:
                pass
            _reap_group(logger.pid if _spawn_kw() else None, wait_s=0)
            try:
                logger.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                pass
        return False

    def _open_run_dir(self, name: str) -> None:
        now = _dt.datetime.now()
        run_id = f'{now:%Y%m%d_%H%M%S}_{name}_{secrets.token_hex(2)}'
        path = os.path.join(self.runs_dir, run_id)
        os.makedirs(path, exist_ok=False)
        self.run_dir = path
        self._meta = {'run_id': run_id, 'run_no': self.run_no, 'mode': 'panel', 'data_valid': False,
                      'data_valid_why': 'panel run = quick look / demo (L79, workflow use 1)',
                      'test': name, 'ctrl_declared': self.ctrl or None, 'swa_mode': None,
                      'pi_checkout': self._checkout, 'started': now.isoformat(timespec='seconds')}

    def _write_meta(self) -> None:
        """meta.json; a write error (full card) is kept in memory, never stops the run (PPI-6)."""
        path = os.path.join(self.run_dir, 'meta.json')
        try:
            with open(path + '.tmp', 'w', encoding='utf-8') as f:
                json.dump(self._meta, f, indent=1)
            os.replace(path + '.tmp', path)
        except OSError as exc:
            self.meta_error = str(exc)

    def _close_meta(self, rc: Optional[int]) -> None:
        self._meta.update(ended=_dt.datetime.now().isoformat(timespec='seconds'), exit_code=rc,
                          outcome={pp.OUT_COMPLETED: 'completed', pp.OUT_USER_STOP: 'user_stop',
                                   pp.OUT_ERROR: 'error', pp.OUT_NONE: None}[self.outcome],
                          h7_ok_after=self.h7_ok, result=list(self.result))
        self._write_meta()

    def _parse(self, line: str, acc: dict) -> None:
        """One output line of run_hil.py (lock held): pha, stats, summary, MISO, SWA into the
        snapshot or acc (summary, miso, last). The single parser used by the reader and the tests."""
        m = _RE_PHASE.search(line)
        if m:
            self._seen_phase = m.group(1)
            if self._stop_pending:
                self._stop_pending = False
                self._signal(self.proc, 0)
            st = _PHASE_ST[m.group(1)]
            if m.group(1) == 'STOPPING' and 'stop_request_us' in self._meta and 'plant_zero_us' not in self._meta:
                # hil_node.rt_poll publishes the previous step's phase: the first STOPPING
                # SPI transfer (VALID|NEW, setpoint zero) has completed before this report.
                zero_us = int(m.group(2)) // 1000
                if self._meta['stop_request_us'] <= zero_us and self.proc.poll() is None:
                    self._meta['plant_zero_us'] = zero_us
                    self._send_stop_udp(self._meta['stop_reason'])
            self._run_ns = int(m.group(2)) if st == pp.ST_RUN else None
            if st != self.state:
                self._enter(st)
            if st == pp.ST_RUN:
                self.h7_ok = True                  # ARM leaves only after 1 s of fresh H7 answers
                self._check_run_fw()               # the motor-on #fw can reach us before this stdout line
            return
        m = _RE_WHOLE.search(line) or _RE_STATS.search(line)
        if m:
            p99 = _num(m.group(1))
            self.loop_us = None if p99 is None else int(round(p99))
            self.overruns = int(m.group(3))
            if _RE_WHOLE.search(line):
                acc['last'] = (p99, float(m.group(2)), int(m.group(3)))
            return
        m = _RE_SUMMARY.search(line)
        if m:
            try:
                acc['summary'] = json.loads(m.group(1))
            except ValueError:
                acc['summary'] = {'outcome': 'error:bad_summary'}
            return
        m = _RE_MISO.search(line)
        if m:
            acc['miso'] = tuple(int(g) for g in m.groups())
            return
        m = _RE_SWA.search(line)
        if m:
            self._meta['swa_mode'] = m.group(1)    # what SWA did in this panel run (I8)

    def _read(self, proc, acc: Optional[dict] = None) -> None:
        """Reader thread: every line to run_hil.log, parsed for the panel; then the end. A log
        that cannot be written (full card), or a line the parser chokes on, never stops the
        reader (PPI-6): the output is still drained, the run still finished, the error kept."""
        if acc is None:
            acc = {'summary': None, 'miso': None, 'last': None}
        logf, errors = None, []
        try:
            try:
                logf = open(os.path.join(self.run_dir, 'run_hil.log'), 'w', encoding='utf-8')
            except OSError as exc:
                errors.append(f'log open: {exc}')
            for line in proc.stdout:
                if logf is not None:
                    try:
                        logf.write(line)
                    except OSError as exc:
                        errors.append(f'log write: {exc}')
                        try:
                            logf.close()
                        except OSError:
                            pass
                        logf = None
                try:
                    with self._lock:
                        if self.proc is proc:       # PPI-R4-1: once finished (watcher), only drain
                            self._parse(line, acc)
                except Exception as exc:           # keep draining, whatever the line
                    errors.append(f'parse: {type(exc).__name__}: {exc}')
        except Exception as exc:                   # stdout itself failed
            errors.append(f'read: {type(exc).__name__}: {exc}')
        finally:
            if logf is not None:
                try:
                    logf.close()
                except OSError:
                    pass
            try:
                rc = proc.wait()
            except Exception:
                rc = None
            gone = _reap_group(proc.pid if _spawn_kw() else None)
            with self._lock:
                if self.proc is proc:               # not finished yet by _watch_owner (PPI-R3-2)
                    if errors:
                        self._meta['reader_errors'] = errors[:20]
                    self._finish(rc, acc['summary'], acc['miso'], acc['last'], gone)

    def _finish(self, rc: Optional[int], summary: Optional[dict], miso, last, group_gone: bool = True) -> None:
        self._meta.update(run_summary=summary, miso=miso, group_gone=group_gone)
        # --mock: the fake H7 of run_hil.py does not build valid MISO CRCs (Pi check 11/11: 11093 of
        # 11096 frames 'bad'), so its counters say nothing about an H7; the light stays as it was
        if miso is not None and not self.mock:
            checked, crc_bad, empty = miso
            if crc_bad or empty:
                self.quality |= pp.Q_SPI_STALE
                self.h7_ok = False
        outcome = (summary or {}).get('outcome') or ''
        suffix = f' #{self.run_no}'
        title = self._fw_error or outcome or 'no summary'
        lines = [title[:pp.RESULT_LEN - len(suffix)] + suffix]
        lines.append(panel_result.error_line(None, None))
        lines.append(panel_result.timing_line(*last[:2]) if last else panel_result.timing_line())
        self.result, self.result_run = tuple(lines), self.run_no
        if not group_gone:
            # a process of the run would not die even by SIGKILL: it may hold the SPI
            self._fail(E_GROUP, 'run process left', 'process group of the run still alive after SIGKILL')
            self._wedged = True                    # START stays BUSY until the daemon restarts
        elif self._fw_error:
            self._fail(E_DUT_FW, self._fw_error, self._fw_error)
        elif summary is None:
            self._fail(E_NO_SUMMARY, f'no summary rc {rc}', f'run_hil.py exit {rc} without #run_summary')
        elif outcome.startswith('error:') or rc != 0:
            detail = summary.get('detail') or ''
            # rc 3 with a non-error outcome: END reached but its tail was cut (hil_node.run_failed)
            why = outcome[6:] if outcome.startswith('error:') else f'{outcome} exit {rc}'
            self._fail(E_RUN, f'{why} {detail}'.strip(), f'{outcome} {detail} exit {rc}')
            if outcome == 'error:arm_timeout' and detail == 'no_h7':
                self.h7_ok = False
        else:
            self.outcome = pp.OUT_USER_STOP if outcome == 'user_stop' else pp.OUT_COMPLETED
            self._enter(pp.ST_END)
        self.proc = None
        self._start_check(rc)

    def _start_check(self, rc):
        # Reserve the run folder and DUT until the logger is reaped and the verdict published.
        self._checking, self.check_code, self.check_text = True, pp.CHK_RUNNING, 'checking'
        self._run_done.set()
        self._close_meta(rc)
        threading.Thread(target=self._post_run, name='panel-result', daemon=True).start()

    def _post_run(self):
        folder = Path(self.run_dir)
        errors, other = [], []
        try:
            if self._logger_thread:
                self._logger_thread.join()
            if sys.platform.startswith('linux'):
                os.nice(10)  # Linux niceness is per thread; the UART thread keeps its priority.
            logger = self._meta.get('logger', {})
            logger_ready = logger.get('ready', False)
            # Alive until the daemon stopped it, then closed cleanly: only then can its log vouch
            # for the whole run (Sol PDS-1). A logger that died on its own gives no clean verdict.
            logger_ok = bool(logger_ready and logger.get('stop_signals') and logger.get('exit_code') == 0)
            dut = None
            if logger_ready:
                try:
                    dut = panel_result.read_dut(folder / 'esp32.csv')
                except (OSError, ValueError) as exc:
                    errors.append(str(exc))
            try:
                tracks, times, maximum, last = panel_result.trajectory_timed(folder / 'pose.csv', dut)
                with self._lock:
                    self.tracks, self.track_times = tracks, times
                    self.result = (self.result[0], panel_result.error_line(maximum, last), self.result[2])
                    self._meta['trajectory'] = dict(e_max_mm=maximum, e_end_mm=last)
            except (OSError, ValueError) as exc:
                errors.append(str(exc))
            check, other = panel_result.run_check(folder, '--faults' in self._meta.get('argv', ()),
                                                 logger_ok, dut, self._shutdown)
        except Exception as exc:
            check = panel_result.inconclusive(f'{type(exc).__name__}: {exc}')
        with self._lock:
            self.check_code, self.check_text = check['code'], check['text']
            if check.get('dut_log_complete') is not True:   # the DUT log does not vouch for the run
                self.quality |= pp.Q_DUT_UNCONF
            self._meta.update(check=check, check_other=other, result=list(self.result))
            if errors:
                self._meta['result_errors'] = errors
            self._write_meta()
            self._checking = False


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description='Panel run manager (stage E, reduced, L79)')
    ap.add_argument('--port', default='/dev/ttyAMA0', help='panel UART')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--epoch-file', default=os.path.expanduser('~/.hil_panel_epoch'))
    ap.add_argument('--create-epoch', action='store_true', help='first start only: create the epoch file')
    ap.add_argument('--runs-dir', default=os.path.expanduser('~/hil_panel_runs'))
    ap.add_argument('--ctrl', default='', help='controller flashed on the DUT, as declared (shown "declared")')
    ap.add_argument('--mock', action='store_true', help='run_hil.py --mock (fake H7, no SPI)')
    ap.add_argument('--no-probe', action='store_true',
                    help='skip only the H7 check at start; the idle re-check still turns the light on (PPI-8)')
    ap.add_argument('--panel-reset-gpio', type=int, default=PANEL_RESET_GPIO,
                    help='BCM GPIO wired to the panel EN (pulled low once at start); -1 = no wire')
    ap.add_argument('--dut-reset-gpio', type=int, default=DUT_RESET_GPIO,
                    help='BCM GPIO wired to DUT EN for RESET DUT (-1 = no wire)')
    ap.add_argument('--dut-ip', type=ipaddress.IPv4Address, help='DUT IPv4 for firmware queries and strict UDP logging')
    ap.add_argument('--expect-dut', type=_expected_sha, help='expected DUT firmware SHA (12 hex digits)')
    ap.add_argument('--stop-udp', type=parse_stop_udp, default=None, metavar='IP[:PORT]',
                    help=f'S06 T9: the first STOP of a run also sends "STOP <reason>" to this DUT (s06_load, port '
                         f'{S06_CMD_PORT}); recorded in meta.json stop_udp')
    ap.add_argument('--lock-dir', default=os.path.expanduser('~/.hil_panel_locks'),
                    help='lock folder: one daemon per account and folder (never change it in use)')
    # panel web (contract web-hil-v1, web_link.py): off unless --web-port is given
    ap.add_argument('--web-port', type=int, default=None,
                    help='serve the panel web contract on this TCP port (LAN; 8090 in the contract)')
    ap.add_argument('--web-token-file', default=os.path.expanduser('~/.hil_web_token'),
                    help='X-HIL-Token file (one line, mode 600); see --create-web-token')
    ap.add_argument('--create-web-token', action='store_true',
                    help='create the token file if it does not exist, then go on')
    return ap


def make_web(a, daemon):
    """WebLink for --web-port (bound, not serving yet), or None. A bad token file or a busy
    port stops the daemon before anything touches the panel or the H7 (no half-open web side).
    main() keeps the object before its thread starts, so the cleanup always closes it (Sol
    WEB2-1)."""
    if a.web_port is None:
        return None
    import web_link
    if a.create_web_token and web_link.create_token(a.web_token_file):
        print(f'web token created: {a.web_token_file} (copy it to the laptop config)', flush=True)
    try:
        token = web_link.load_token(a.web_token_file)
        link = web_link.WebLink(daemon, token, port=a.web_port)
    except (web_link.TokenError, OSError) as exc:  # bad token file, port in use
        raise SystemExit(f'web: {exc}') from None
    print(f'web: contract {web_link.CONTRACT} on port {link.port}', flush=True)
    return link


def main(argv=None) -> int:
    a = build_parser().parse_args(argv)
    os.makedirs(a.runs_dir, exist_ok=True)
    import serial  # pyserial
    from panel_link import PanelLink, nonblocking_writer, serve
    # PPI-7, PPI-R2-4, PPI-R3-4: one daemon per user account and lock folder (default
    # ~/.hil_panel_locks; the bench has one account, liam-zuu, also the systemd User=), whatever
    # the port name or epoch file, plus the epoch file's owner lock; both taken before anything
    # touches the panel or the H7. Two accounts, or a changed --lock-dir, are NOT kept apart.
    os.makedirs(a.lock_dir, exist_ok=True)
    with pp._FileLock(os.path.join(a.lock_dir, 'hil_daemon.lock'), timeout_s=0.5), \
            pp._FileLock(a.epoch_file + '.owner', timeout_s=0.5):
        daemon = HilDaemon(a.runs_dir, ctrl=a.ctrl, mock=a.mock, dut_reset_gpio=a.dut_reset_gpio,
                           dut_ip=a.dut_ip, expect_dut=a.expect_dut,
                           stop_udp=None if a.stop_udp is None else f'{a.stop_udp[0]}:{a.stop_udp[1]}')
        web = None
        try:
            web = make_web(a, daemon)              # inside the cleanup (Sol WEB-1: Ctrl+C at start-up)
            if web is not None:
                web.start()                        # after the assignment: finally sees it (Sol WEB2-1)
            return _serve_panel(a, daemon, serial, PanelLink, nonblocking_writer, serve)
        except KeyboardInterrupt:
            pass
        finally:
            # PPI-2: one way out for Ctrl+C, systemd (KillSignal SIGINT, KillMode mixed: only the
            # daemon gets it, the run is in its own session) and errors: STOP the run, wait for it
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            daemon.begin_close()                   # Sol WEB-1: START refused before the web closes
            if web is not None:
                web.close()
            if daemon.proc is not None or daemon._probing:
                print('daemon stopping: STOP to the running run_hil.py, waiting for it ...', flush=True)
            ok = daemon.shutdown()
            print('daemon stopped' + ('' if ok else ': the run did not end in time (systemd kills the rest)'),
                  flush=True)
    return 0


def open_uart_when_ready(serial, port_path: str, baud: int, retry_s: float = 2.0,
                         say=print, sleep=time.sleep):
    """PPI-9: wait for the UART instead of failing (and restarting, and spending an epoch);
    one line when it starts waiting, one when it opens."""
    told = False
    while True:
        port = serial.Serial(baudrate=baud, timeout=0, write_timeout=0)
        port.dtr = port.rts = False
        port.port = port_path
        try:
            port.open()
            if told:
                say(f'{port_path}: open', flush=True)
            return port
        except (OSError, serial.SerialException) as exc:
            if not told:
                say(f'{port_path}: not ready ({exc}); retrying every {retry_s:.0f} s', flush=True)
                told = True
            sleep(retry_s)


def _serve_panel(a, daemon, serial, PanelLink, nonblocking_writer, serve) -> int:
    if a.panel_reset_gpio >= 0:
        print(f'panel reset GPIO{a.panel_reset_gpio}:', reset_panel(a.panel_reset_gpio), flush=True)
    if a.mock:
        daemon.h7_ok = True                        # fake H7 of run_hil.py --mock always answers
    elif not a.no_probe:
        print('H7 probe ...', flush=True)
        print('H7 probe:', 'answers' if daemon.probe_h7()
              else f'NO ANSWER (panel START blocked; probing again every {REPROBE_S:.0f} s while idle)',
              flush=True)

    if not a.mock or daemon.dut_ip:
        def reprobe_loop():
            while not daemon._closing:              # PPI-R2-2: no probe once shutdown started
                r = daemon.maybe_reprobe()
                if r is not None:
                    print('H7 re-probe:', 'answers' if r else 'no answer', flush=True)
                daemon.maybe_query_dut()
                time.sleep(1.0)
        threading.Thread(target=reprobe_loop, name='idle-probes', daemon=True).start()
    port = open_uart_when_ready(serial, a.port, a.baud)
    with port:
        try:                                       # Sol WEB-1, WEB3-2: START refused before the UART closes,
            epoch = pp.next_daemon_epoch(a.epoch_file, create=a.create_epoch)   # whatever ends this block
            link = PanelLink(epoch, daemon, nonblocking_writer(port), baud=a.baud)
            print(f'hil_daemon on {a.port}, epoch {epoch}, {len(daemon.tests)} tests, runs in {a.runs_dir}; '
                  'Ctrl+C to quit', flush=True)
            serve(port, link)
        finally:
            daemon.begin_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
