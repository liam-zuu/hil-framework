"""
HIL Entry Point — RPi5

Spawns two independent OS processes:
  Process 1 — Plant loop (1 kHz, core 0, SCHED_FIFO)
  Process 2 — Trajectory publisher (50 Hz, core 2, normal)

Usage
──────
# 1. Dry run — simulated hardware, 5000 steps, idle trajectory
python run_hil.py --mock --steps 5000

# 2. Jitter measurement only (no SPI/GPIO)
python run_hil.py --jitter-only --jitter-n 2000

# 3. Real hardware, circle trajectory, 60 s
sudo python run_hil.py --traj circle --speed 0.3 --radius 0.5 --duration 60

# 4. Real hardware, line, default duration (forever)
sudo python run_hil.py --traj line --speed 0.3

# 5. SPI loopback test (short MOSI pin 19 to MISO pin 21)
python run_hil.py --loopback-test --steps 1000

# 6. EncoderGen check: send constant wheel speeds (no dynamics), 15 s
sudo python run_hil.py --fixed-omega 10,20,-10,-20 --steps 15000 --no-traj

# 6b. EncoderGen check with speed changes in one run (bug H7-ENC-RETIME): 2 rad/s
#     for 20 s, step to 39.2 for 30 s, stop 5 s ('~' = ramp from the previous speeds)
sudo python run_hil.py --omega-steps 2,2,2,2:20/39.2,39.2,39.2,39.2:30/0,0,0,0:5

# 6c. Finite run: ARM (setpoint 0) -> RUN -> STOPPING (setpoint 0, 1 s) -> END; Ctrl+C = STOP
sudo python run_hil.py --test A-K1 --finite-run
python run_hil.py --mock --test A-K1 --finite-run      # dry run on a fake H7

# 7. BNO085 emulator check (G2): constant IMU values, 60 s, no trajectory
#    (gz,ax,ay,az,yaw in rad/s, m/s^2, m/s^2, m/s^2, rad)
sudo python run_hil.py --imu-static 0.5,0.2,-0.1,9.81,1.0 --steps 60000 --no-traj

Notes
──────
- sudo required for SCHED_FIFO (or grant cap_sys_nice).
- Ensure SPI enabled: sudo raspi-config → Interface → SPI.
- Trajectory setpoints go RPi5 → SPI → H7 → UART → ESP32 (HIL v2).
  The direct RPi5 → ESP32 UART path is legacy (--traj-uart-direct);
  it may need: sudo raspi-config → Interface → Serial.
- multiprocessing start method is 'spawn' (avoids lgpio/spidev fork issues).
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager, nullcontext
import logging
import multiprocessing as mp
import os
import signal
import sys
import time

# ── Logging ───────────────────────────────────────────────────────────────
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s %(levelname)-8s %(name)s: %(message)s',
    datefmt='%H:%M:%S',
)
log = logging.getLogger('hil.main')


# ── Process target functions ──────────────────────────────────────────────

def _parse_fixed_omega(text: str) -> list:
    """'10,20,-10,-20' -> [10.0, 20.0, -10.0, -20.0] (wheel order 1-4, rad/s)."""
    vals = [float(v) for v in text.split(',')]
    if len(vals) != 4:
        raise ValueError(f'--fixed-omega needs 4 comma-separated values, got {len(vals)}')
    return vals


def _parse_omega_steps(text: str) -> list:
    """'2,2,2,2:20/~39.2,39.2,39.2,39.2:0.3' -> [([2.0]*4, 20.0, False), ([39.2]*4, 0.3, True)].
    Segments split by '/': W1,W2,W3,W4:seconds; a leading '~' ramps from the previous speeds.
    '@T5_pass1.csv' reads the segments from a T5 schedule (t5_schedule.py, S06 T5)."""
    if text.startswith('@'):
        import t5_schedule
        return t5_schedule.segments(t5_schedule.read_csv(text[1:]))
    segs = []
    for part in text.split('/'):
        part = part.strip()
        ramp = part.startswith('~')
        w, sep, dur = part.lstrip('~').partition(':')
        if not sep:
            raise ValueError(f'--omega-steps segment "{part}" needs W1,W2,W3,W4:seconds')
        omegas = _parse_fixed_omega(w)
        d = float(dur)
        if d <= 0:
            raise ValueError(f'--omega-steps segment "{part}": duration must be > 0')
        segs.append((omegas, d, ramp))
    if not segs:
        raise ValueError('--omega-steps needs at least one segment')
    return segs


def _run_plant(cfg, shared_state: mp.Array, shared_ref: mp.Array, use_mock: bool, seed: int = 0,
               wheels_lifted: bool = False, fixed_omega: list = None,
               omega_steps: list = None, monitor=None,
               ground: str = None, mu: float = None, omega_schedule: str = None,
               step_log=None, control=None) -> None:
    """Process 1 target: plant simulation loop."""
    import logging
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s %(levelname)-8s %(name)s: %(message)s',
        datefmt='%H:%M:%S',
    )
    # Pin before importing heavy deps
    os.sched_setaffinity(0, {cfg.cpu_core})

    from hil_node import HILNode
    from mecanum_plant import MecanumPlant
    from plant_interface import MockPlant, OmegaProfilePlant

    import numpy as np
    from params import MecanumParams
    params = MecanumParams()
    if wheels_lifted:
        params.update_physical(wheels_lifted=True)     # spec S02 A-K: wheels off the ground
    if ground:
        params.ground_model = ground                   # QD 25: 'traction' = slip method A
    if mu is not None:
        params.mu_hd = np.full(4, mu)
    if fixed_omega is not None:
        # EncoderGen check: constant wheel speeds, no dynamics; SPI/GPIO path stays real
        plant = MockPlant()
        plant.reset(list(fixed_omega) + [0.0] * 6)
        logging.getLogger('hil.main').info('Fixed wheel omega [rad/s] = %s (no plant dynamics)', fixed_omega)
    elif omega_schedule is not None:
        # S06 T3b: wheel speeds from T3b_schedule.csv (t3b_schedule.py), no dynamics
        from t3b_schedule import read_csv, ScheduleOmegaPlant
        sched = read_csv(omega_schedule)
        plant = ScheduleOmegaPlant(sched)
        logging.getLogger('hil.main').info('T3b schedule %s: %d transitions, %d steps, then 0',
                                           omega_schedule, len(sched), plant.total_steps)
    elif omega_steps is not None:
        # EncoderGen check with speed changes in one run (bug H7-ENC-RETIME)
        plant = OmegaProfilePlant(omega_steps, dt=cfg.period_us / 1e6)
        logging.getLogger('hil.main').info('Wheel omega profile (no plant dynamics): %s, %d steps, then 0',
                                           omega_steps, plant.total_steps)
    else:
        plant = MockPlant() if use_mock else MecanumPlant(params=params, dt=cfg.period_us / 1e6, seed=seed)
    logging.getLogger('hil.main').info('Plant RNG seed = %s, wheels_lifted = %s, ground_model = %s, mu_hd = %s',
                                       seed, wheels_lifted, params.ground_model, list(np.broadcast_to(params.mu_hd, (4,))))
    responder = None
    if use_mock and cfg.lifecycle is not None:
        # the --mock echo never leaves ARM (MISO seq does not change); section 9.1: fake_h7
        from fake_h7 import FakeH7
        responder = FakeH7()
    node  = HILNode(plant, config=cfg, shared_state=shared_state, shared_ref=shared_ref,
                    monitor=monitor, step_log=step_log, control=control, responder=responder)
    node.run()
    plant_mem_snapshot()                  # S06 T2 B1 (R134C-12): this process, after the loop, before it exits
    if node.run_failed:
        sys.exit(3)


def _report_plant_stats(p1, monitor, stats_interval: int, step_csv=None, owner=None) -> None:
    """
    Print the plant-loop lateness stats every stats_interval steps from this
    (non real-time) process while the plant process runs, then once for the
    whole run (THESIS H2: nothing printed or sorted inside the 1 kHz loop).
    step_csv (S06 T2): drained here every 0.2 s. owner (--finite-run): called every
    0.1 s, the heartbeat of the run owner (section 9.1, 10 Hz).
    """
    from rt_monitor import RTMonitor, I_STEP
    try:
        os.sched_setaffinity(0, {1, 3})        # stay off core 0 (plant loop)
    except (AttributeError, OSError, ValueError):
        pass
    prev, next_step, t0 = None, stats_interval, None
    while p1.is_alive():
        p1.join(timeout=0.1 if owner is not None else 0.2)
        if owner is not None:
            owner()
        if step_csv is not None:
            step_csv.drain()
        snap = monitor.snapshot()
        if t0 is None and snap[I_STEP] > 0:
            t0 = time.monotonic() - snap[I_STEP] / 1_000.0
        if snap[I_STEP] < next_step:
            continue
        while next_step <= snap[I_STEP]:
            next_step += stats_interval
        s = RTMonitor.window_stats(snap, prev)
        prev = snap
        el = time.monotonic() - t0
        log.info('step=%-8d  t=%5.1f s  rate=%6.0f Hz  jitter (last %d ticks) p99=%s us  max=%s us  '
                 '>warn: %d  overruns=%d',
                 s['step'], el, s['step'] / el if el > 0 else 0, s['n'], s.get('p99_us'),
                 s.get('max_us'), s['warn'], s['overruns'])
    s = RTMonitor.window_stats(monitor.snapshot())
    log.info('Plant loop jitter, whole run (n=%d): p99=%s us  p99.9=%s us  max=%.1f us  '
             '>warn: %d  overruns=%d',
             s['n'], s.get('p99_us'), s.get('p999_us'), s['max_all_us'], s['warn'], s['overruns'])


def _owner_tick(box, publisher) -> None:
    """One beat of the run owner: heartbeat, then what became of the publisher."""
    box.beat(time.monotonic_ns())
    if publisher.is_alive() or box.stop_requested():
        return                            # after STOP the publisher may leave any way it likes
    if publisher.exitcode == 0:
        box.publisher_done()
    else:
        box.publisher_dead()


MEM_SNAPSHOT_ENV ='HIL_MEM_SNAPSHOT'     # path of the plant process memory snapshot (S06 T2 B1, R134C-12)


def _meminfo(path='/proc/meminfo'):
    """(MemAvailable, MemTotal) in KiB, None where not readable."""
    out = {}
    try:
        with open(path, encoding='ascii') as f:
            for line in f:
                key, _, rest = line.partition(':')
                if key in ('MemAvailable', 'MemTotal'):
                    out[key] = int(rest.split()[0])
    except (OSError, ValueError, IndexError):
        pass
    return out.get('MemAvailable'), out.get('MemTotal')


def mem_snapshot_setup():
    """main(), before the processes start (S06 T2 B1): the path of the plant snapshot in the temporary folder,
    stale files removed, put in HIL_MEM_SNAPSHOT for the plant process. Any error (no usable temporary folder,
    a stale file that cannot be removed): a warning, HIL_MEM_SNAPSHOT unset, None (R134C2-6, R134C3-6)."""
    try:
        import tempfile
        path = os.path.join(tempfile.gettempdir(), f'hil_mem_{os.getpid()}.json')
        for stale in (path, path + '.tmp'):
            if os.path.exists(stale):
                os.remove(stale)
        os.environ[MEM_SNAPSHOT_ENV] = path
        return path
    except Exception as exc:              # noqa: BLE001 (report only)
        logging.getLogger('hil.main').warning('Memory snapshot (S06 T2 B1) not set up: %s', exc)
        os.environ.pop(MEM_SNAPSHOT_ENV, None)
        return None


def plant_mem_snapshot(path=None, status='/proc/self/status', meminfo='/proc/meminfo'):
    """S06 T2 B1 (Liam 12/11 THESIS local_f4d7c6ff, spec S06 T2 '[B1]'; R134 package, Liam 14/11 CODE_R134
    "duyet goi sua code fix/r134-answers"; Codex R134C-12, Liam 14/11 "Sua + vong 2 (Recommended)"; CODE 14/11
    allowed these lines in _run_plant). Called in the plant process right after node.run() returns, so after
    the 1 kHz loop and before the process exits: VmHWM (peak resident set of THIS process) and VmRSS of
    /proc/self/status, MemAvailable / MemTotal of /proc/meminfo, the PID and the wall time, as JSON to `path`
    (default: the file named by the environment variable HIL_MEM_SNAPSHOT, set by main() before the plant
    process starts). No path: nothing done. Any error is swallowed: a memory report never fails a run."""
    path = path or os.environ.get(MEM_SNAPSHOT_ENV)
    if not path:
        return None
    try:
        import json
        snap = dict(pid=os.getpid(), t_wall=time.time(), vm_hwm_kib=None, vm_rss_kib=None)
        try:
            with open(status, encoding='ascii') as f:
                for line in f:
                    key, _, rest = line.partition(':')
                    if key in ('VmHWM', 'VmRSS'):
                        snap['vm_hwm_kib' if key == 'VmHWM' else 'vm_rss_kib'] = int(rest.split()[0])
        except (OSError, ValueError, IndexError):
            pass
        snap['mem_available_kib'], snap['mem_total_kib'] = _meminfo(meminfo)
        with open(path + '.tmp', 'w', encoding='utf-8') as f:
            json.dump(snap, f)
        os.replace(path + '.tmp', path)
        return snap
    except Exception:                     # noqa: BLE001 (report only)
        return None


def mem_report(snapshot_path, plant_pid=None):
    """S06 T2 B1 (report only, never scored; section 6.5): the snapshot plant_mem_snapshot wrote in the plant
    process, read in the main process after the join (nothing runs in the 1 kHz loop), then removed:
      plant_peak_rss_kib  VmHWM of the plant process (/proc/<plant pid>/status), its own peak resident set
      plant_rss_kib       VmRSS at that moment
      mem_available_kib, mem_total_kib   /proc/meminfo after the loop, while the plant process still lives
      plant_pid, pid_match (snapshot PID = the plant process PID), t_wall (time of the snapshot)
    No snapshot (the plant process ended before it, or not Linux): those fields None, 'note' says why."""
    out = dict(plant_peak_rss_kib=None, plant_rss_kib=None, mem_available_kib=None, mem_total_kib=None,
               plant_pid=None, pid_match=None, t_wall=None,
               method='VmHWM, VmRSS of /proc/self/status and /proc/meminfo read in the plant process after '
                      'its loop, before it exits (run_hil.plant_mem_snapshot)')
    try:
        import json
        with open(snapshot_path, encoding='utf-8') as f:
            snap = json.load(f)
    except (OSError, ValueError, TypeError):
        out['note'] = 'no snapshot from the plant process (it ended before the end of its loop, or not Linux)'
        return out
    finally:
        try:
            if snapshot_path:
                os.remove(snapshot_path)
        except OSError:
            pass
    # R134C2-6: a snapshot of another shape, or of another process, gives no number under the plant labels
    keys = ('pid', 'vm_hwm_kib', 'vm_rss_kib', 'mem_available_kib', 'mem_total_kib', 't_wall')
    if not isinstance(snap, dict) or any(not (snap.get(k) is None or isinstance(snap.get(k), (int, float)))
                                         or isinstance(snap.get(k), bool) for k in keys):
        out['note'] = 'snapshot of an unknown shape: not used'
        return out
    out.update(plant_pid=snap.get('pid'), t_wall=snap.get('t_wall'),
               pid_match=None if plant_pid is None else snap.get('pid') == plant_pid)
    if out['pid_match'] is False:
        out['note'] = f"snapshot of PID {snap.get('pid')}, not of the plant process {plant_pid}: not used"
        return out
    out.update(plant_peak_rss_kib=snap.get('vm_hwm_kib'), plant_rss_kib=snap.get('vm_rss_kib'),
               mem_available_kib=snap.get('mem_available_kib'), mem_total_kib=snap.get('mem_total_kib'))
    return out


class _PhaseReporter:
    """Stage E (L79): one '#phase,<PHASE>,t_ns=<monotonic ns>' line each time the phase the
    1 kHz loop published in the control box changes, printed by the run owner (outside the
    loop; the box cell is read without the lock), so hil_daemon.py can follow the run live.
    The first line is the phase seen at the first call (PREPARE until the loop starts)."""

    def __init__(self, box):
        self.box, self.last = box, None

    def __call__(self) -> None:
        ph = self.box.phase()
        if ph != self.last:
            self.last = ph
            log.info('#phase,%s,t_ns=%d', ph, time.monotonic_ns())


# --swa arm: ARM length with the DUT motors on before RUN. 3 s > the DUT standstill times at f8bd538 (vel_ctrl
# STILL t_still 0.5 s, imu_fusion t_still 2 s); on the car the motors are on 17-32 s before the first packet
SWA_ARM_LEAD_S = 3.0


@contextmanager
def _pose_log(path, shared_state, control):
    """Sample the world pose from the run owner for the panel drawing."""
    import threading

    # hil_node writes shared_state under get_lock() every 1 ms in the SCHED_FIFO loop.
    # Preempting a normal-priority lock holder would invert priorities. A torn read
    # across pose fields is acceptable for this drawing, which is never thesis data.
    raw = shared_state.get_obj()
    done = threading.Event()

    def sample():
        try:
            os.sched_setaffinity(0, {1, 3})
        except (AttributeError, OSError):
            pass
        try:
            with open(path, 'w', encoding='ascii', newline='') as f:
                f.write('t_ns,phase,x,y,th\n')
                deadline = time.monotonic()
                last_phase = None
                while True:
                    closing = done.is_set()
                    phase = control.phase() if control is not None else ''
                    if not closing or phase != last_phase:
                        t_ns = time.monotonic_ns()
                        x, y, th = raw[:3]
                        f.write(f'{t_ns},{phase},{x},{y},{th}\n')
                        last_phase = phase
                    if closing:
                        break
                    deadline += 0.05
                    if deadline <= time.monotonic():
                        deadline = time.monotonic() + 0.05
                    done.wait(deadline - time.monotonic())
        except OSError as exc:
            log.error('Pose log %s: %s', path, exc)

    thread = threading.Thread(target=sample, name='panel-pose')
    thread.start()
    try:
        yield
    finally:
        done.set()
        thread.join()


def _finite_run_config(args, spec):
    """--finite-run: (LifecycleConfig, ceiling in steps), or SystemExit on a bad combination."""
    from run_lifecycle import LifecycleConfig
    bad = [name for name, on in (('--steps', args.steps), ('--no-traj', args.no_traj),
                                 ('--traj-loop', args.traj_loop), ('--fixed-omega', args.fixed_omega),
                                 ('--omega-steps', args.omega_steps), ('--omega-schedule', args.omega_schedule),
                                 ('--load-schedule', args.load_schedule)) if on]
    if bad:
        raise SystemExit(f'--finite-run decides the end of the run itself, it excludes {", ".join(bad)}')
    if spec.duration <= 0:
        raise SystemExit('--finite-run needs a finite trajectory (--duration or --test)')
    if getattr(args, 'o1', None):
        # L85 Q1 (Fable O1/C6 F-1): zeros, SWA and the frame log past the deadline T_cmd + t_late,
        # as fwsim runs to it; the default stop_s (1.0 s) cut the log before the completion window
        import o1_tasks
        lc = LifecycleConfig(run_s=spec.duration, stop_s=max(LifecycleConfig.stop_s, o1_tasks.O1_TAIL_S))
    else:
        lc = LifecycleConfig(run_s=spec.duration)
    if getattr(args, 'swa', None) == 'arm':
        # --swa arm (CODE_SWA 06/12, probe): SWA on from ARM, no ARM zero setpoints, ARM >= SWA_ARM_LEAD_S
        import dataclasses
        lc = dataclasses.replace(lc, arm_zero=False, arm_min_s=SWA_ARM_LEAD_S)
    # Ceiling only, the phases end first: it sizes the frame log, and a bug here cannot run forever
    return lc, int((lc.arm_timeout_s + lc.run_s + lc.run_grace_s + lc.stop_s + 2.0) * 1000)


def _run_traj(spec, port: str, simulate: bool, shared_ref: mp.Array, uart_direct: bool,
              control=None) -> None:
    """Process 2 target: trajectory publisher."""
    import logging
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s %(levelname)-8s %(name)s: %(message)s',
        datefmt='%H:%M:%S',
    )
    os.sched_setaffinity(0, {2})   # pin to core 2 (away from plant loop)

    from trajectory_pub import TrajectoryPublisher
    if getattr(spec, 'task', ''):
        import o1_tasks                    # C6: O1Spec -> o1_tasks setpoint (trajectory_pub unchanged)
        o1_tasks.install()
    if getattr(spec, 'fault_task', ''):
        import fault_tasks                 # L82: FaultTaskSpec (A-W1) -> fault_tasks setpoint
        fault_tasks.install()
    pub = TrajectoryPublisher(spec=spec, port=port, simulate=simulate,
                              shared_ref=shared_ref, uart_direct=uart_direct, control=control)
    pub.run()


def _traj_process(*args) -> None:
    """Process 2 target: _run_traj, then _traj_exit once it returned (an error in it raises as before)."""
    _run_traj(*args)
    _traj_exit()


def _traj_exit() -> None:
    """S06 4f (CODE_S06 p12, Liam 05/12 'Duyệt sửa'): the publisher ended normally (run() returned, UART closed
    in its finally). Leave at once with exit code 0, as before, without the usual multiprocessing exit of this
    forked child: that exit slowed the plant on core 0 about twofold for ~30 ms right when the trajectory ends
    (S06/2026-12-04_run34: t_done above 1 ms near the start of STOPPING; gone with this exit, mock and bench
    05/12). Log handlers and the std streams are flushed first. An error in run() still raises as before."""
    logging.shutdown()
    for s in (sys.stdout, sys.stderr):
        try:
            s.flush()
        except (AttributeError, OSError, ValueError):
            pass
    os._exit(0)


# ── Loopback test ─────────────────────────────────────────────────────────

def _run_loopback_test(n_steps: int) -> int:
    """
    SPI loopback test: short MOSI (pin 19) → MISO (pin 21).
    Sends encoded states, verifies decoded state round-trip.
    MISO = MOSI in hardware loopback → decode_state(encode_state(s)) ≈ s.
    """
    from protocol import encode_state, decode_state, STATE_RANGES
    from spi_master import SPIMaster

    import numpy as np
    rng = np.random.default_rng(42)
    n_pass = n_fail = 0

    print(f"[loopback] Running {n_steps} SPI loopback transactions …", flush=True)
    with SPIMaster(simulate=False) as spi:
        for i in range(n_steps):
            state = [rng.uniform(-r * 0.8, r * 0.8) for r in STATE_RANGES]
            mosi  = encode_state(state)
            miso  = spi.transfer(mosi)   # loopback: MISO = MOSI
            recovered = decode_state(miso)

            max_err = max(abs(a - b) for a, b in zip(state, recovered))
            lsb_max = max(STATE_RANGES) / 32767
            if max_err <= lsb_max * 1.5:
                n_pass += 1
            else:
                n_fail += 1
                print(f"  FAIL step {i}: max_err={max_err:.2e}", flush=True)

    print(f"[loopback] Result: {n_pass}/{n_steps} PASS", flush=True)
    return 0 if n_fail == 0 else 1


# ── CLI ───────────────────────────────────────────────────────────────────

def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description='HIL Node — RPi5 plant + trajectory publisher',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    # Mode flags
    p.add_argument('--mock',          action='store_true',
                   help='Simulate hardware (no GPIO/SPI/UART)')
    p.add_argument('--jitter-only',   action='store_true',
                   help='Measure timing jitter and exit')
    p.add_argument('--loopback-test', action='store_true',
                   help='SPI loopback test (short MOSI→MISO)')
    # Step/duration
    p.add_argument('--seed',          type=int,   default=0,
                   help='plant RNG seed (wheel-slip noise); record it with the run')
    p.add_argument('--steps',         type=int,   default=0,
                   help='Max plant steps (0 = forever)')
    p.add_argument('--jitter-n',      type=int,   default=2_000,
                   help='Number of ticks for jitter measurement')
    # Trajectory
    p.add_argument('--traj',          default='idle',
                   choices=['idle', 'line', 'circle', 'figure8', 'strafe',
                            'lift_step', 'lift_reverse', 'lift_ramp'],
                   help='Reference trajectory type')
    p.add_argument('--speed',         type=float, default=0.3,
                   help='Nominal linear speed [m/s]')
    p.add_argument('--radius',        type=float, default=0.5,
                   help='Circle/figure-8 radius [m]')
    p.add_argument('--duration',      type=float, default=0.0,
                   help='Run duration [s] (0 = forever)')
    p.add_argument('--test',          default=None,
                   help='Spec S02 group A test ID (A-L1 ... A-K3): sets trajectory, speed, '
                        'duration; A-K* also put the plant in wheels-lifted mode. A-W1 (fault_tasks.py, '
                        'L82 type II: turn on the spot, wz 0/+1/-1/0 rad/s, 2 s each), as fwsim fault_run.py')
    p.add_argument('--s02-prep',      type=float, default=None, metavar='S',
                   help='S02 P2-2 (CODE_S02, Liam 15/11 "Them co --s02-prep"): with --test and --finite-run, '
                        'RUN starts with S s of setpoint 0 (SWA on: run_active rises, the firmware resets) '
                        'before k = 0 of the test (s02_sender.prep_spec; S02: 3)')
    p.add_argument('--o1',            default=None,
                   choices=['O1-F02', 'O1-F05', 'O1-F08', 'O1-K1', 'O1-K2'],
                   help='C6 (L76): O1 floor task from o1_tasks.py (figure 8 = the S03/S04 schedule of '
                        'fwsim/o1_feasibility, K1, K2), plant on the floor; sets trajectory and duration')
    p.add_argument('--allow-final-set', action='store_true',
                   help='allow --o1 O1-K1 / O1-K2 (final test set, O1 3.7: not in any tuning step)')
    # Hardware
    p.add_argument('--uart-port',     default='/dev/ttyAMA0',
                   help='UART port for ESP32 (legacy --traj-uart-direct only)')
    p.add_argument('--traj-uart-direct', action='store_true',
                   help='Legacy: also send 18-byte packet RPi5→ESP32 over UART '
                        '(default path is SPI → H7 → UART relay)')
    p.add_argument('--spi-speed',     type=int,   default=1_000_000,
                   help='SPI clock [Hz]')
    p.add_argument('--rt-priority',   type=int,   default=90,
                   help='SCHED_FIFO priority for plant loop')
    p.add_argument('--gpio-pin',      type=int,   default=17,
                   help='BCM sync GPIO pin')
    p.add_argument('--no-traj',       action='store_true',
                   help='Skip trajectory publisher process')
    p.add_argument('--imu-static',    default=None, metavar='GZ,AX,AY,AZ,YAW',
                   help='BNO085 emulator check (G2): send these constant IMU values '
                        '[rad/s, m/s^2, m/s^2, m/s^2, rad] in every frame instead of the '
                        'plant values (imu_seq still changes every frame)')
    p.add_argument('--ground',        default=None, choices=['rigid', 'traction'],
                   help='plant ground contact (default: params.py ground_model); '
                        'traction = slip method A (QD 25)')
    p.add_argument('--mu',            type=float, default=None,
                   help='mu_hd of all four wheels for --ground traction')
    p.add_argument('--imu-noise',     default='20', choices=['20', '100', 'off'],
                   help='replay of the measured BNO085 noise on the plant IMU values (imu_model.ImuNoise, '
                        'L72): report rate of the DUT firmware (IMU_REPORT_PERIOD_US) or off; '
                        'seed = --seed (start row of the replay); not applied to --imu-static / --imu-profile')
    p.add_argument('--enc-ripple',    default='replay', choices=['off', 'replay'],
                   help='travel-indexed replay of the measured encoder ripple (enc_ripple.EncoderRipple) '
                        'on the wheel speeds sent to the H7 (default, part of the plant from 03/12, L186); '
                        'seed = --seed (start rows); off = only to re-run runs made before it')
    p.add_argument('--imu-profile',   default=None, choices=['t4', 't8'],
                   help='send a locked IMU sequence instead of the plant values: t4 = S06 T4 (4), '
                        't4_imu_profile.py (static levels then a 5 s ramp, 27 s cycle); t8 = S06 T8 type I, '
                        't8_imu_profile.py (wz, ax triangle ramps, 60 s monotonic segments)')
    p.add_argument('--step-log',      default='', metavar='CSV',
                   help='S06 T2: t_sched, t_start, t_done, t_end of every plant step to this CSV '
                        '(shared ring, written outside the 1 kHz loop); counts in <CSV>.json')
    p.add_argument('--fixed-omega',   default=None, metavar='W1,W2,W3,W4',
                   help='EncoderGen check: send these constant wheel speeds [rad/s] instead of '
                        'running the plant (use with --steps)')
    p.add_argument('--omega-steps',   default=None, metavar='W1,W2,W3,W4:S/...',
                   help='EncoderGen check: play this wheel-speed profile [rad/s, s] instead of the '
                        'plant, segments split by "/", a leading "~" ramps from the previous speeds; '
                        '"@CSV" plays a T5 schedule (t5_schedule.py); --steps 0 = the profile length')
    p.add_argument('--omega-schedule', default=None, metavar='CSV',
                   help='S06 T3b: play the wheel speeds of T3b_schedule.csv (t3b_schedule.py) instead '
                        'of the plant; --steps 0 = the schedule length')
    p.add_argument('--traj-loop',     action='store_true',
                   help='Trajectory publisher starts the trajectory again when --duration is '
                        'reached (S06 V7), instead of stopping')
    p.add_argument('--load-schedule', default=None, metavar='CSV',
                   help='S06 V7, Z8: play the file of s06_load_schedule.py: group A setpoints in its order, '
                        'heavy block on the omega sent to the H7, full plant dynamics; --steps 0 = its length')
    p.add_argument('--frame-log',     default='', metavar='NPZ',
                   help='S06: save raw MOSI + MISO of every frame and its send time '
                        '(time.monotonic_ns) to this .npz after the run')
    p.add_argument('--faults',        default=None, metavar='CSV',
                   help='L82 fault injection batch 1: schedule file of fault_schedule.py (enc_loss, imu_loss, '
                        'imu_delay, gyro_scale), windows in ms from the first RUN step (--finite-run) or '
                        'step 0 (--steps); needs --frame-log, which then also keeps the true frames')
    p.add_argument('--pose-log', metavar='CSV', help='sample world pose in the run owner at 20 Hz (panel drawing)')
    p.add_argument('--finite-run',    action='store_true',
                   help='Run phases of run_lifecycle.py: ARM (plant held, setpoint 0), RUN (the trajectory), '
                        'STOPPING (setpoint 0 for 1 s), END. Needs a finite trajectory; Ctrl+C = STOP, '
                        'a second Ctrl+C kills the run. --mock uses the fake H7. Exit code 3 = error')
    p.add_argument('--no-rt-tune',    action='store_true',
                   help='Without mlockall, GC off and touching the frame log, to compare timing '
                        '(the frame log manifest says which run was which)')
    p.add_argument('--swa',           choices=('auto', 'on', 'off', 'arm'), default='auto',
                   help='I8: RC switch SWA in the iBUS frames of the H7 (DUT motors). auto: with '
                        '--finite-run on in RUN and STOPPING only; without it on when a trajectory '
                        'runs and no omega mode is set, off otherwise (diagnostics). on / off: fixed. '
                        'arm (--finite-run only, probe CODE_SWA 06/12): on from ARM as on the car, no zero '
                        f'setpoints in ARM, ARM at least {SWA_ARM_LEAD_S} s, so the first RUN command packet '
                        'starts run_active of the DUT')
    p.add_argument('--marker',        choices=('t3', '10hz'), default=None,
                   help='S06 T3 marker pin (GPIO17, to the ESP32 GPIO38 under s06_load): rise right before the '
                        'transfer of a marked frame, fall after it, no sync pulse on the other frames. t3: '
                        'frames that retime a wheel (--omega-schedule of t3_schedule.py); 10hz: every 100th '
                        'frame (clock ESP32 <-> Pi in the other s06_load runs). Default: the pulse of every frame')
    return p.parse_args()


def load_faults(args, n_omega_modes: int, hil_cfg, load_schedule: bool, lifted: bool = False):
    """L82 --faults: the schedule loaded and checked for this run (fault_schedule.load), or SystemExit
    before any process or SPI is opened. Run length: RUN of --finite-run, else --steps. IMU source in the
    priority order of HILNode._imu_sample: static, profile, plant (MecanumPlant), none. Batch 2 (CODE_FAULT2):
    plant faults need MecanumPlant on the ground with ground_model 'traction'; their values are checked
    against the nominal parameters of _run_plant (--ground, --mu) here and again by fault_plant in the node."""
    import fault_schedule
    import fault_plant
    from params import MecanumParams
    nominal = MecanumParams()
    ground, mu = getattr(args, 'ground', None), getattr(args, 'mu', None)
    if ground:
        nominal.ground_model = ground
    if mu is not None:
        nominal.mu_hd = [mu] * 4
    plant = (None if (n_omega_modes or args.mock or lifted or fault_plant.nominal_problem(nominal))
             else 'traction')
    if load_schedule:
        raise SystemExit('--faults excludes --load-schedule (both write the wheel speeds)')
    if not args.frame_log:
        raise SystemExit('--faults needs --frame-log (the true frames are the record of the run)')
    if not args.step_log and not args.mock:
        # design 6.5, 8.1 step 4 (Codex FI1-10): the run itself shows that no step missed its deadline
        raise SystemExit('--faults needs --step-log on the Pi (tools/fault_check.py checks the missed steps)')
    if hil_cfg.lifecycle is not None:
        run_ms = int(round(hil_cfg.lifecycle.run_s * 1000))
    elif args.steps:
        run_ms = int(args.steps)
    else:
        raise SystemExit('--faults needs --finite-run or --steps (a window must end inside the run)')
    imu_source = ('static' if hil_cfg.imu_static is not None else
                  'profile' if hil_cfg.imu_profile else
                  None if (n_omega_modes or args.mock) else 'plant')
    try:
        sched = fault_schedule.load(args.faults, run_ms, imu_source, plant)
        fault_plant.check_params(sched.rows, nominal)
        if any(r.fault == 'ibus_loss' for r in sched.rows):     # batch 2 iBUS loss (CODE_FAULT2)
            if not args.mock and not fault_schedule.IBUS_LOSS_H7:
                raise fault_schedule.ScheduleError('ibus_loss needs the H7 part (byte 20 bit 4), not merged yet: '
                                                   'on the bench it would change nothing (--mock only)')
            if getattr(hil_cfg, 'swa_mode', 'off') == 'off':
                raise fault_schedule.ScheduleError('ibus_loss with --swa off: the DUT motors are never on, '
                                                   'the loss shows nothing')
        return sched
    except (OSError, fault_schedule.ScheduleError) as exc:
        raise SystemExit(f'--faults {args.faults}: {exc}')


def resolve_swa(swa: str, finite_run: bool, n_omega_modes: int, traj_kind: str, no_traj: bool) -> str:
    """I8 (Liam 09/11, "Duyet ca 5", bang 2.4 of the proposal): --swa -> HILConfig.swa_mode."""
    if swa in ('on', 'off'):
        return swa
    if swa == 'arm':
        if not finite_run:
            raise SystemExit('--swa arm needs --finite-run (SWA from the ARM phase)')
        return 'arm'
    if swa != 'auto':
        raise ValueError(f'--swa {swa!r}')
    if finite_run:
        return 'phase'
    # I8-2 (Codex round 1): --no-traj starts no publisher, so there is no trajectory to run
    return 'on' if (n_omega_modes == 0 and traj_kind != 'idle' and not no_traj) else 'off'


# ── Main ──────────────────────────────────────────────────────────────────

def main() -> int:
    args = _parse_args()
    if args.faults is not None and not args.faults.strip():
        # Codex FI2-3: '--faults ""' is a flag given with no file, not "no --faults"
        raise SystemExit('--faults needs a schedule file (empty path given)')
    if args.faults is not None and (args.jitter_only or args.loopback_test):
        # Codex FI1-3: both modes return before the schedule is read (and the loopback opens the SPI)
        raise SystemExit('--faults excludes --jitter-only and --loopback-test')

    # ── Jitter-only mode ─────────────────────────────────────────────────
    if args.jitter_only:
        from timing import jitter_ok, measure_jitter
        stats = measure_jitter(n_ticks=args.jitter_n, period_us=1_000, rt=True)
        return 0 if jitter_ok(stats) else 1         # a failed restore fails too (B0 round 3 N17)

    # ── Loopback test ────────────────────────────────────────────────────
    if args.loopback_test:
        return _run_loopback_test(n_steps=args.steps or 1_000)

    # ── Normal HIL run ───────────────────────────────────────────────────
    from hil_node import HILConfig
    from imu_model import parse_imu_static, ImuNoise
    from enc_ripple import EncoderRipple
    from trajectory_pub import TrajectorySpec, GROUP_A, LIFTED_TESTS

    # S06 (Y3, V7): the omega modes keep the trajectory publisher running
    # (before: they forced --no-traj); --no-traj still turns it off.
    omega_steps = _parse_omega_steps(args.omega_steps) if args.omega_steps else None
    n_modes = sum(x is not None and x is not False for x in (args.fixed_omega, args.omega_steps, args.omega_schedule))
    if n_modes > 1:
        raise SystemExit('--fixed-omega, --omega-steps and --omega-schedule exclude each other')
    if omega_steps is not None and not args.steps:
        args.steps = int(round(sum(d for _, d, _ in omega_steps) * 1000))
    if args.omega_schedule and not args.steps:
        from t3b_schedule import read_csv
        args.steps = max(r.slot_end_ms for r in read_csv(args.omega_schedule))

    if args.imu_static and args.imu_profile:
        raise SystemExit('--imu-static and --imu-profile exclude each other')
    load_rows, heavy_block, load_id = None, None, ''
    if args.load_schedule:
        # S06 Z8: full plant dynamics, relay running; nothing else may set omega or the trajectory
        if n_modes or args.test or args.o1 or args.traj != 'idle' or args.no_traj or args.traj_loop:
            raise SystemExit('--load-schedule excludes the omega modes, --test, --o1, --traj, --no-traj, --traj-loop')
        import s06_load_schedule as lsched
        load_rows = lsched.read_csv(args.load_schedule)
        try:
            lsched.check(load_rows)
        except ValueError as exc:
            raise SystemExit(str(exc))
        n_load = lsched.total_steps(load_rows)
        if args.steps not in (0, n_load):
            raise SystemExit(f'--steps {args.steps} differs from the schedule ({n_load} steps)')
        args.steps = n_load
        heavy_block = lsched.heavy_span(load_rows)
        load_id = f'{args.load_schedule} {lsched.file_sha256(args.load_schedule)}'
    hil_cfg = HILConfig(
        period_us    = 1_000,
        rt_priority  = args.rt_priority,
        cpu_core     = 0,
        gpio_pin     = args.gpio_pin,
        spi_speed_hz = args.spi_speed,
        max_steps    = args.steps,
        simulate_hw  = args.mock,
        imu_static   = parse_imu_static(args.imu_static) if args.imu_static else None,
        imu_profile  = args.imu_profile,
        imu_noise    = (None if args.imu_noise == 'off' else
                        ImuNoise(float(args.imu_noise), seed=args.seed)),
        enc_ripple   = (None if args.enc_ripple == 'off' else
                        EncoderRipple(seed=args.seed)),
        frame_log    = args.frame_log,
        rt_tune      = not args.no_rt_tune,
        heavy_block  = heavy_block,
        load_schedule = load_id,
        marker_mode  = args.marker or '',
    )
    log.info('IMU noise (L72): %s', 'off' if hil_cfg.imu_noise is None else
             hil_cfg.imu_noise.describe())
    log.info('Encoder ripple: %s', 'off' if hil_cfg.enc_ripple is None else
             hil_cfg.enc_ripple.describe())
    traj_spec = TrajectorySpec(
        kind     = args.traj,
        v        = args.speed,
        radius   = args.radius,
        duration = args.duration,
        loop     = args.traj_loop,
    )
    lifted = False
    fixed_omega = _parse_fixed_omega(args.fixed_omega) if args.fixed_omega else None
    if load_rows is not None:
        traj_spec = lsched.trajectory_spec(load_rows)
        args.traj = traj_spec.kind
    if args.test:
        import fault_tasks                 # L82 type II: A-W1 (trajectory_pub unchanged, S04 blob lock)
        if args.test in fault_tasks.TASKS:
            traj_spec = fault_tasks.make_spec(args.test)
            log.info('Fault-run task %s (L82 type II): %s', args.test, traj_spec)
        elif args.test not in GROUP_A:
            raise SystemExit(f'--test must be one of {sorted(GROUP_A)} or {sorted(fault_tasks.TASKS)}')
        else:
            traj_spec = GROUP_A[args.test]
            lifted = args.test in LIFTED_TESTS
            log.info('Group A test %s: %s', args.test, traj_spec)
        args.traj = traj_spec.kind
    if args.s02_prep is not None:
        if not (args.test and args.finite_run):
            raise SystemExit('--s02-prep needs --test and --finite-run')
        if args.test not in GROUP_A:
            raise SystemExit(f'--s02-prep is for the S02 group A tests, not {args.test}')
        import s02_sender
        try:
            traj_spec = s02_sender.prep_spec(traj_spec, args.s02_prep)
        except ValueError as exc:
            raise SystemExit(str(exc))
        log.info('#s02,test=%s,prep_s=%g,run_s=%g', args.test, args.s02_prep, traj_spec.duration)
    if args.o1:
        if args.test or args.traj != 'idle' or args.duration or args.traj_loop:
            raise SystemExit('--o1 excludes --test, --traj, --duration, --traj-loop')
        import o1_tasks
        try:
            traj_spec = o1_tasks.make_spec(args.o1, args.allow_final_set)
        except ValueError as exc:
            raise SystemExit(str(exc))
        args.traj = traj_spec.kind
        log.info('O1 task %s (C6): %s', args.o1, traj_spec)

    control, owner = None, None
    if args.finite_run:
        from run_lifecycle import ControlBox
        hil_cfg.lifecycle, hil_cfg.max_steps = _finite_run_config(args, traj_spec)
        args.steps = hil_cfg.max_steps
        control = ControlBox()
        control.beat(time.monotonic_ns())
    hil_cfg.swa_mode = resolve_swa(args.swa, args.finite_run, n_modes, args.traj, args.no_traj)
    log.info('SWA (I8): --swa %s -> %s', args.swa, hil_cfg.swa_mode)
    if args.faults is not None:
        hil_cfg.faults = load_faults(args, n_modes, hil_cfg, load_rows is not None, lifted)
        log.info('Faults (L82): %s sha256=%s, %d rows', args.faults, hil_cfg.faults.sha256,
                 len(hil_cfg.faults.rows))

    # Shared state array: plant writes, trajectory pub can read (optional)
    shared_state = mp.Array('d', 10)
    # Shared setpoint: trajectory pub writes [vx_ref, vy_ref, wz_ref, counter],
    # plant loop packs it into the SPI frame for the H7 → ESP32 relay
    shared_ref = mp.Array('d', 4)
    # Plant-loop lateness counters, read by this process (rt_monitor.py, THESIS H2)
    from rt_monitor import RTMonitor
    monitor = RTMonitor(warn_us=hil_cfg.jitter_warn_us)
    # S06 T2: per-step timestamps through a shared ring, drained by this process
    step_log, step_csv = None, None
    if args.step_log:
        from step_log import StepLog, StepLogCSV
        step_log = StepLog()
        step_csv = StepLogCSV(step_log, args.step_log, period_ns=hil_cfg.period_us * 1_000)

    # Build process list
    procs = []

    p1 = mp.Process(
        target=_run_plant,
        args=(hil_cfg, shared_state, shared_ref, args.mock, args.seed, lifted, fixed_omega,
              omega_steps, monitor, args.ground, args.mu, args.omega_schedule, step_log, control),
        name='HIL-Plant',
        daemon=True,
    )
    procs.append(p1)

    if not args.no_traj:
        p2 = mp.Process(
            target=_traj_process,
            args=(traj_spec, args.uart_port, args.mock, shared_ref, args.traj_uart_direct, control),
            name='HIL-TrajPub',
            daemon=True,
        )
        procs.append(p2)
        if control is not None:
            phase_rep = _PhaseReporter(control)
            owner = lambda: (_owner_tick(control, p2), phase_rep())

    log.info(
        "Starting HIL: traj=%s  mock=%s  steps=%d  spi=%d kHz",
        args.traj, args.mock, args.steps, args.spi_speed // 1_000,
    )

    # L34 (Codex S3D-3): blobs read in this process just before the plant process starts (it
    # imports the same files from this folder), and again after it; both go to the step-log JSON
    plant_src_before = None
    if step_csv is not None:
        from plant_blob import plant_source
        plant_src_before = plant_source()

    # S06 T2 B1 (R134C-12): where the plant process writes its memory snapshot (inherited environment)
    mem_path = mem_snapshot_setup()        # R134C2-6, R134C3-6: a memory report never stops the run
    for proc in procs:
        proc.start()
        log.info("  %s  pid=%d", proc.name, proc.pid)

    # ── Wait + clean shutdown ────────────────────────────────────────────
    def _stop(signum, _frame):
        if control is not None and not control.stop_requested():
            log.info("Received signal %d — STOP: setpoint 0, then the end of the run", signum)
            control.request_stop()
            return
        log.info("Received signal %d — shutting down …", signum)
        for proc in procs:
            if proc.is_alive():
                proc.terminate()

    signal.signal(signal.SIGINT,  _stop)
    signal.signal(signal.SIGTERM, _stop)

    # Primary: wait for plant loop, printing its stats from here
    with _pose_log(args.pose_log, shared_state, control) if args.pose_log else nullcontext():
        _report_plant_stats(p1, monitor, hil_cfg.stats_interval, step_csv, owner)
    p1.join()
    if owner is not None:
        phase_rep()                       # the last phase (END, or where an error left it)
    log.info("Plant process exited (code=%s)", p1.exitcode)
    mem = mem_report(mem_path, p1.pid)     # S06 T2 B1: snapshot of the plant process, read after the join
    log.info('Memory (S06 T2 B1): plant peak RSS %s KiB, MemAvailable %s KiB of %s KiB',
             mem['plant_peak_rss_kib'], mem['mem_available_kib'], mem['mem_total_kib'])
    if step_csv is not None:
        import json
        import platform
        meta = step_csv.close()
        # the whole command line: shows the load of the run (e.g. --frame-log shared with S06 T1)
        meta['argv'] = sys.argv
        meta['uname'] = ' '.join(platform.uname())       # X8: the kernel of the run
        from plant_blob import plant_source, same_plant   # L34 (Codex S3C-18, S3D-3): same files, this folder
        meta['plant_src'] = plant_src_before
        meta['plant_src_after'] = plant_source()
        # the two blobs only, not the method (S3E-3); limit: read in this process, not the plant one
        meta['plant_src_changed'] = not same_plant(meta['plant_src_after'], plant_src_before)
        meta['memory'] = mem                              # S06 T2 B1 (report only)
        with open(args.step_log + '.json', 'w') as f:
            json.dump(meta, f, indent=1)
        log.info('Step log: %d rows -> %s; overflow=%d lost_or_torn=%d', meta['rows'], args.step_log,
                 meta['overflow'], meta['lost_or_torn'])

    # Cleanup secondaries
    for proc in procs:
        if proc.is_alive():
            proc.terminate()
            proc.join(timeout=3.0)

    return p1.exitcode or 0


if __name__ == '__main__':
    # 'spawn' avoids fork-related issues with lgpio / spidev file descriptors
    mp.set_start_method('spawn', force=True)
    sys.exit(main())
