"""
fault_run.py: fault injection batch 1 in fwsim (L82, Q1 = F2), without changing any file of the S04 lock
(fwsim.py, imu_model.py, trajectory_pub.py, plant_step.py, params.py: fwsim/s04_ga.py SIM_SOURCES).

The same schedule file and the same integer operations as the Pi (rpi5/fault_schedule.py), applied around
fwsim.simulate while it runs:
  1. the module global fwsim.plant_step is wrapped: it keeps the plant state of every 1 ms step (IMU delay)
     and integrates wheel angle. The legacy enc_loss path omits each affected wheel's motion during its window.
  2. imu['noise'] becomes an object with .apply(sample, t_us) (simulate only calls that): the IMU sample of
     step k - D - d with its noise row at (k - d) ms (delay; D = params imu_delay_ms, the plant IMU delay that
     simulate and hil_node._imu_sample already apply, so the Pi ring of frame k - d carries state k - d - D),
     then gz * (1 - s) on the int16 of the frame
     (gyro scale); simulate then passes it through imu_model.firmware_view as on the HIL;
  3. imu['hook'] (fwsim extension point) drops the three reports in an imu_loss window;
  4. the fw proxy passes the resulting counts to fw.tick. With S07 replay, it holds the affected count after ripple.
  5. batch 2 plant faults (rpi5/fault_plant.py, design 2026-11-15 section 6): the wrapped plant_step of step k
     gets the parameters of fault_plant.PlantVariant (the same function the Pi uses) instead of the nominal
     ones while a plant row is on; every such step is recorded (fault_plant, faults_plant.csv). A step with an s14
     body row on (body_drag, load_dist) is fault_plant.body_step with the force of fault_plant.BodyForce instead
     of plant_step (the same traction branch with f_ext; the Pi does the same in FaultPlant.step).
  6. batch 2 ibus_loss is refused (BENCH_ONLY): the RC / iBUS logic is in the firmware main.c, which fwsim
     does not run (Liam 15/11 Q2 "Chi ban HIL").
The wrapper is removed in a finally block. Not re-entrant: one run at a time per process.

Assumptions (stated by the author, to be checked): inside one fwsim step k (t = k ms) simulate calls the
IMU report (noise.apply, then hook), then fw.tick, then plant_step(x_k) -> x_{k+1}, and adds omega(x_{k+1})*dt
to the wheel angle (fwsim.py 2b2426b lines 355-392; pinned by tests/test_fault_run.py). t0 = 0.

Differences to the bench (to state with the results): imu['noise'] is wrapped only when the run has IMU
noise (Codex FI1-5); then the IMU values go through firmware_view and fault_imu has a row per report; else
the IMU path is exactly simulate's and fault_imu is empty. An imu_delay / gyro_scale row with the noise off
is refused (Codex FI2-4: it would change the IMU path of the whole run, so the run would differ from its
baseline before any window). Compare a fault run with a --baseline run (this wrapper, no row) of the same noise;
the IMU loss acts from the next report (the H7 may still deliver one queued report); after an encoder loss
the count goes on from where it stood (the H7 restarts its pulse train with a new phase).

  python fwsim/fault_run.py --task A-W1 --mode PID --faults <CSV> --out <05_DATA/results/FAULT_C7/...>
  python fwsim/fault_run.py --task A-W1 --mode PID --baseline --out <...>

S07: build the selected AGV checkout (here .s07/firmware) into its own directory, then select that DLL:
  python fwsim/build_fwsim.py --fw .s07/firmware --out .s07/build
  python fwsim/fault_run.py --dll .s07/build/fwsim.dll --o1 O1-F05 --mode PID --gain-file <JSON> --seed-chung 0 --baseline --out <new-folder>
--gain-file verifies the supplied gains and fixed axis parameters before plant step 0.
--o1 and --gain-file require --seed-chung j for the plant, IMU and encoder replay.
On this path encoder loss suppresses pulses after ripple replay. Fault windows end within RUN.
The O1 baseline splits its P2 measurements at 5000 ms, the first injection in standard P2/P3
schedules. Simulation continues to the O1 completion deadline for G1-G5. A mid-run pose reset
writes run_bad and exits with code 3.
"""
from __future__ import annotations

import argparse
import copy
import ctypes
import hashlib
import json
import os
from pathlib import Path
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'rpi5'))
import fwsim                                                   # noqa: E402
import fault_plant                                             # noqa: E402
from fault_schedule import ActiveSet, Schedule, ScheduleError, check, has_plant_rows, scale_raw   # noqa: E402
from imu_model import ImuNoise, imu_from_plant                 # noqa: E402
from protocol import IMU_RANGES, _to_int16                     # noqa: E402
from o1_tasks import FIG8                                      # noqa: E402

GZ_RANGE = IMU_RANGES[0]
TAIL_S = 1.0                     # setpoint 0 after the task, as s02_groupA_sim.py STOP_TAIL_S
# fault_tick / fault_imu mask bits: wheels 0..3, then loss, delay, scale
M_LOSS, M_DELAY, M_SCALE = 16, 32, 64
BENCH_ONLY = ('ibus_loss',)      # batch 2: fwsim has no RC model (design 2026-11-15 section 6, Liam 15/11 Q2)
NOT_IN_FWSIM = ('gyro_bias',)    # CODE 09/12: bench only for now (fwsim: the gyro hook of quet_lech_gyro)
BASELINE_MARK_MS = 5000          # common reference time of S07 P2 and P3


def refuse_bench_only(rows) -> None:
    """ScheduleError when a row is a fault fwsim cannot run (the iBUS path is firmware main.c, not simulated)."""
    for r in rows:
        if r.fault in BENCH_ONLY:
            raise ScheduleError(f'{r.id!r}: {r.fault} runs on the HIL bench only (fwsim has no RC / iBUS model)')
        if r.fault in NOT_IN_FWSIM:
            raise ScheduleError(f'{r.id!r}: {r.fault} is not modelled in fault_run (use an imu hook in fwsim)')


class _EncoderLoss:
    """Suppress the nominal encoder pulses in each loss window, including the replay ripple."""

    def __init__(self, replay):
        self.replay = replay
        self.mask = 0
        self.lost = np.zeros(4)
        self.held = np.zeros(4)

    def transition(self, new_mask, theta):
        raw = theta * fwsim.COUNTS_PER_REV / (2 * np.pi)
        # A window edge can fall between two 100 Hz samples. Probe a copy so this extra
        # sample cannot advance the replay used by simulate() on any wheel.
        counts = np.floor(raw + copy.deepcopy(self.replay).offset_counts(raw))
        for i in range(4):
            if (self.mask ^ new_mask) & (1 << i):
                if new_mask & (1 << i):
                    self.held[i] = counts[i] - self.lost[i]
                else:
                    self.lost[i] = counts[i] - self.held[i]
        self.mask = new_mask

    def counts(self, nominal):
        return np.where([self.mask & (1 << i) for i in range(4)], self.held, nominal - self.lost)


class _FwProxy:
    def __init__(self, fw, owner):
        self._fw, self._o = fw, owner

    def __getattr__(self, name):
        return getattr(self._fw, name)

    def tick(self, t_us, counts, sp):
        o = self._o
        o.adv(int(t_us) // 1000)                     # the mask recorded is the one of this step
        sent = counts
        if o.encoder_loss is not None:
            sent = o.encoder_loss.counts(counts)
        elif o.enc_used:
            sent = np.floor(o.theta_sent * fwsim.COUNTS_PER_REV / (2 * np.pi))
        o.rec_tick.append((t_us * 1e-6, o.mask(), *[int(c) for c in counts], *[int(c) for c in sent]))
        return self._fw.tick(t_us, sent, sp)


class _Noise:
    def __init__(self, inner, owner):
        self._inner, self._o = inner, owner

    def _noisy(self, sample, t_us):
        return tuple(self._inner.apply(sample, t_us)) if self._inner is not None else tuple(sample)

    def apply(self, sample, t_us):
        o = self._o
        k = int(t_us) // 1000
        o.adv(k)
        a = o.act
        true = self._noisy(sample, t_us)
        out = true
        if a.delay:
            kd = k - o.imu_d - a.delay          # the frame k - d of the Pi carries state k - d - imu_delay_ms
            s = imu_from_plant(o.X[kd], o.X[kd - 1] if kd >= 1 else None, 0.001, o.g)
            out = self._noisy(s, t_us - a.delay * 1000)
        if a.scale is not None:
            raw = _to_int16(out[0], GZ_RANGE)
            out = (scale_raw(raw, a.scale) / 32767.0 * GZ_RANGE,) + tuple(out[1:])
        o.rec_imu.append((t_us * 1e-6, o.mask(), *true, *out))
        return out


class FwsimFaults:
    """run(fw, setpoint, duration, params, imu=..., **simulate kwargs) -> the log of fwsim.simulate plus
    'fault_tick' (t, mask, count_true x4, count_sent x4), 'fault_imu' (t, mask, true x5, sent x5; one row
    per report, the reports of an imu_loss window are dropped after the row), 'fault_plant' (one row per
    plant step with a plant row on, columns fault_plant.RECORD_COLS) and 'faults' (summary)."""

    def __init__(self, schedule: Schedule):
        self.schedule = schedule
        self.enc_used = any(r.fault == 'enc_loss' for r in schedule.rows)

    def adv(self, k: int) -> None:
        a = self.act
        if a.next is not None and k >= a.next:
            a.advance(k)

    def mask(self) -> int:
        a = self.act
        return a.enc_mask | (M_LOSS if a.loss else 0) | (M_DELAY if a.delay else 0) | \
            (M_SCALE if a.scale is not None else 0)

    def run(self, fw, setpoint, duration, params, imu=None, replay_encoder_loss=False, **kw):
        if imu is None:
            raise ValueError('fault_run needs the IMU (QD 23: every firmware has the IMU)')
        imu = dict(imu)
        if imu.get('injection') is not None:
            raise ValueError("imu['injection'] (method C before the noise) is replaced by gyro_scale (L82 Q2)")
        if fwsim.plant_step is not _REAL_PLANT_STEP:
            raise RuntimeError('fwsim.plant_step is already wrapped: one fault run at a time per process')
        run_ms = int(round(duration * 1000))
        for r in self.schedule.rows:
            if r.end_ms > run_ms:
                raise ValueError(f'{r.id!r} ends at {r.end_ms} ms, after the run ({run_ms} ms)')
        if self.schedule.rows:         # Codex FP1-8: the full check of the schedule, also for API callers
            check(self.schedule.rows, run_ms, 'plant', None if fault_plant.nominal_problem(params) else 'traction')
        refuse_bench_only(self.schedule.rows)
        self.has_plant = has_plant_rows(self.schedule.rows)
        self.act = ActiveSet(self.schedule.rows)
        self.X, self.theta_sent = [], np.zeros(4)
        self.encoder_loss = None
        ripple = kw.get('enc_ripple')
        if ripple is None:
            ripple = getattr(params, 'enc_ripple', None)
        if replay_encoder_loss and self.enc_used and ripple is not None:
            if isinstance(ripple, dict):
                seed = ripple.get('seed')
                ripple = fwsim.EncoderRipple(kw.get('seed', 0) if seed is None else seed)
            kw['enc_ripple'] = ripple
            self.encoder_loss = _EncoderLoss(ripple)
        self.rec_tick, self.rec_imu, self.rec_plant = [], [], []
        self.g = params.g
        self.imu_d = int(getattr(params, 'imu_delay_ms', 0) or 0)     # plant IMU delay (a993f22), as simulate
        if kw.get('timing') is not None and any(r.fault == 'imu_delay' for r in self.schedule.rows):
            # with a HIL timing replay simulate calls noise.apply at the state time, not the report time
            raise ValueError('imu_delay rows with a timing replay are not modelled in fault_run')
        fault_plant.check_params(self.schedule.rows, params)       # batch 2: against the nominal values
        var = fault_plant.PlantVariant(self.schedule.rows, params)
        body = fault_plant.BodyForce(self.schedule.rows)              # s14 body loads
        real = fwsim.plant_step
        j = [0]

        def step(x, u, p, dt, rng):
            if not self.X:
                self.X.append(np.array(x, copy=True))
            self.adv(j[0])
            on = self.act.plant_on
            f = None
            if on:                                     # batch 2: the parameters of this step
                if p is not params:
                    raise RuntimeError('fwsim.simulate passed a parameter object other than the one of run()')
                p, _ = var.at(on, j[0], x)
                f, fd, fdist = body.at(on, j[0], x)
                self.rec_plant.append((j[0], sum(1 << i for i in on), p.V_batt, *fault_plant.mu4(p), *p.motor_b,
                                       *p.motor_Tc, *p.motor_Ts, x[0], x[1], x[2], x[3], x[4], fd, fdist))
            x_new = real(x, u, p, dt, rng) if f is None else fault_plant.body_step(x, u, p, dt, f)
            self.X.append(x_new)
            w = x_new[6:10]
            m = self.act.enc_mask
            if self.encoder_loss is not None:
                if self.encoder_loss.mask != m:
                    self.encoder_loss.transition(m, self.theta_sent)
            elif m:
                w = w.copy()
                for i in range(4):
                    if m >> i & 1:
                        w[i] = 0.0
            self.theta_sent += w * dt
            j[0] += 1
            return x_new

        inner = imu.get('noise')
        if inner == 'replay':
            inner = ImuNoise(imu.get('rate_hz', 20.0), seed=int(imu['noise_seed']))
        elif isinstance(inner, str):
            raise ValueError(f"imu noise {inner!r}: 'replay', an ImuNoise or None")
        user_hook = imu.get('hook')

        def hook(t, kind, v):
            self.adv(int(round(t * 1000.0)))
            if self.act.loss:
                return None
            return user_hook(t, kind, v) if user_hook else v

        if inner is None and any(r.fault in ('imu_delay', 'gyro_scale') for r in self.schedule.rows):
            # Codex FI2-4: with the noise off the values would go through firmware_view for the whole run
            # (the baseline does not), so the run would differ from its baseline before any window. Type II
            # runs with the noise on (S06 T8); type I runs on the Pi, not in fwsim.
            raise ValueError('imu_delay / gyro_scale in fwsim need the IMU noise on (--imu-noise replay): '
                             'with the noise off the run would not share the IMU path of its baseline')
        if inner is not None:
            imu['noise'] = _Noise(inner, self)
        else:
            imu['noise'] = None                      # FI1-5: simulate's noise-free path, no firmware_view
        imu['hook'] = hook
        fwsim.plant_step = step
        try:
            log = fwsim.simulate(_FwProxy(fw, self), setpoint, duration, params, imu=imu, **kw)
        finally:
            fwsim.plant_step = real
        last = j[0]                                  # steps run; windows still open end here
        if self.act.next is not None or self.act.on:
            self.act.close(last)
        log['fault_tick'] = np.asarray(self.rec_tick, dtype=float).reshape(-1, 10)
        log['fault_imu'] = np.asarray(self.rec_imu, dtype=float).reshape(-1, 12)
        if self.has_plant:             # Codex FP1-10: the output of a run without plant rows stays as before
            log['fault_plant'] = np.asarray(self.rec_plant, dtype=float).reshape(-1, len(fault_plant.RECORD_COLS))
        cut = any(e[3] == 'cut' for e in self.act.events)
        nr = self.act.not_run()
        log['faults'] = dict(self.schedule.describe(), t0_step=0, events=[list(e) for e in self.act.events],
                             not_run=nr, cut=cut, complete=not cut and not nr)
        return log


_REAL_PLANT_STEP = fwsim.plant_step


def task_setpoint(task: str):
    """(setpoint(t), task duration [s]) of a group A test (trajectory_pub.GROUP_A) or A-W1
    (fwsim/imu_freq_exp.py); the setpoint is 0 after the task."""
    if task == 'A-W1':
        from imu_freq_exp import a_w1
        fn, dur = a_w1, 8.0
    else:
        from trajectory_pub import GROUP_A, LIFTED_TESTS, get_body_velocity
        if task not in GROUP_A or task in LIFTED_TESTS:
            raise SystemExit(f'--task {task!r}: A-W1 or a group A test on the ground')
        spec = GROUP_A[task]
        fn, dur = (lambda s: lambda t: get_body_velocity(t, s))(spec), spec.duration
    return (lambda t: fn(t) if t < dur else (0.0, 0.0, 0.0)), dur


def write_faults(out, log):
    """faults_tick.csv, faults_imu.csv, faults.json next to the fwsim.write_run files."""
    np.savetxt(os.path.join(out, 'faults_tick.csv'), log['fault_tick'], delimiter=',', comments='', fmt='%.9g',
               header='t,mask,count_true_fl,count_true_fr,count_true_rl,count_true_rr,'
                      'count_sent_fl,count_sent_fr,count_sent_rl,count_sent_rr')
    np.savetxt(os.path.join(out, 'faults_imu.csv'), log['fault_imu'], delimiter=',', comments='', fmt='%.9g',
               header='t,mask,gz_true,ax_true,ay_true,az_true,yaw_true,gz_sent,ax_sent,ay_sent,az_sent,yaw_sent')
    plant = 'fault_plant' in log                      # only with plant rows (Codex FP1-10)
    if plant:
        np.savetxt(os.path.join(out, 'faults_plant.csv'), log['fault_plant'], delimiter=',', comments='',
                   fmt='%.17g', header=','.join(fault_plant.RECORD_COLS))
    with open(os.path.join(out, 'faults.json'), 'w') as f:
        json.dump(log['faults'], f, indent=1)
    with open(os.path.join(out, 'meta.yaml'), 'a', encoding='utf-8') as f:
        f.write(f"faults: {json.dumps(log['faults'])}\n"
                "fault_files:\n"
                "  - faults_tick.csv: \"every firmware tick: mask (bits 0-3 enc_loss wheels FL FR RL RR, 16 imu_loss, "
                "32 imu_delay, 64 gyro_scale), counts of the plant wheel angle and counts given to the firmware\"\n"
                "  - faults_imu.csv: \"every IMU report: mask, true values (after the noise) and values given to "
                "firmware_view; reports of an imu_loss window are dropped after this row\"\n")
        if plant:
            f.write("  - faults_plant.csv: \"every plant step with a plant fault row on (batch 2): step, mask of "
                    "the rows on (bit = row index), the parameters used (V_batt, mu_hd, motor_b, motor_Tc, motor_Ts "
                    "per wheel FL FR RL RR), x, y, theta, vx, vy (world) at the start of the step, f_drag (the drag "
                    "F of a body_drag row on, 0 while |v| < 1e-3 m/s at the start of the step) and f_dist (F(k) of "
                    "a load_dist row on), 0 without such a row\"\n")


def load_gain(path, mode):
    import gain_send
    import gain_table

    try:
        path = Path(path).resolve()
        contents = path.read_bytes()
        ctrl, gain_id, raw = gain_send.load_file(path)
        if path.read_bytes() != contents:
            raise ValueError('gain file changed during load')
        if ('ADRC' if ctrl == 'LADRC' else ctrl) != mode:
            raise ValueError(f'file ctrl {ctrl!r} does not match --mode {mode}')
        gain_send.check_id(gain_id, path)
        gains = gain_send.normalize(mode, raw)
        violations, _ = gain_table.check(mode, gains)
        if violations:
            raise ValueError('; '.join(violations))
    except (OSError, ValueError, gain_send.UsageError) as exc:
        raise SystemExit(f'--gain-file {path}: {exc}') from exc
    return gains, dict(path=str(path), sha256=hashlib.sha256(contents).hexdigest(), ctrl=ctrl, id=gain_id)


def verified_setpoint(sp, fw, mode, gains, manifest):
    """Read the configured DLL at the first command, after simulate's reset/setters, before plant step 0."""
    try:
        heading_gain = fw.lib.fwsim_get_k_psi
    except AttributeError as exc:
        raise SystemExit('--gain-file needs fwsim_get_k_psi. Build with --out .s07/build '
                         'and run with --dll .s07/build/fwsim.dll') from exc
    heading_gain.argtypes = []
    heading_gain.restype = ctypes.c_float
    get_axis = fw.get_pid if mode == 'PID' else fw.get_adrc
    tuned = ('kp', 'ki') if mode == 'PID' else ('omega_c', 'omega_o')
    fixed = ('kd', 'int_limit', 'out_limit') if mode == 'PID' else ('b0', 'out_limit')
    axes = ('vx', 'vy', 'wz')
    # sim_kwargs has reset the firmware and selected the mode. simulate applies the setters later.
    defaults = {}
    for i, axis in enumerate(axes):
        params = get_axis(i)
        defaults[axis] = {key: params[key] for key in fixed}

    def checked(key, value, expected):
        if struct.pack('<f', value) != struct.pack('<f', expected):
            raise ValueError(f'gain readback {key}: {value} != {expected}')
        return value

    def command(t):
        if 'readback' not in manifest:
            if fw.ctrl_mode != mode:
                raise ValueError(f'gain readback mode: DLL {fw.ctrl_mode}, expected {mode}')
            pos = fwsim.pos_meta(fw, raw=True)
            if pos is None:
                raise ValueError('--gain-file needs a DLL with the position loop')
            read = {key: checked(key, value, gains[key]) for key, value in
                    [('pos_kp', pos['kp']), ('pos_ki', pos['ki']), ('k_psi', heading_gain())]}
            fixed_readback = {}
            for i, axis in enumerate(axes):
                axis_gains = get_axis(i)
                suffix = 'wz' if axis == 'wz' else 'xy'
                for name in tuned:
                    key = f'{name}_{suffix}'
                    read[key] = checked(key, axis_gains[name], gains[key])
                fixed_readback[axis] = {key: checked(f'{axis}.{key}', axis_gains[key], defaults[axis][key])
                                        for key in fixed}
            manifest.update(readback=read, fixed_defaults=defaults, fixed_readback=fixed_readback)
        return sp(t)

    return command


def perp_summary(frames, start_ms, run_end_s):
    """G2 samples on the RUN clock (half-open), split at the first injection or baseline reference."""
    from o1_gate import D
    ms = np.rint(frames['t'] * 1000).astype(int)
    e = frames['e_perp']
    before = e[ms < start_ms]
    after = (ms >= start_ms) & (ms < run_end_s * 1000)
    over = ms[after & (e > D)]
    return dict(start_ms=start_ms, run_end_s=run_end_s, d_m=D,
                pre_max_m=float(before.max()) if before.size else None,
                post_max_m=float(e[after].max()) if after.any() else None,
                first_over_d_s=int(over[0]) / 1000 if over.size else None,
                crossing='vượt' if over.size else ('không vượt' if after.any() else 'không có frame'))


def score_o1(log, sch, params, sched, validity=None):
    import o1_feasibility as o1
    import o1_gate as G
    import o1_gate_eval as E
    import s03_doe

    if validity is None:
        validity = fwsim.run_validity(log)
    if validity['run_bad'] == 1:
        empty = dict.fromkeys((*G.DECIDE_ALL, 'outcome', 'outcome_decide', 'complete', 'completed',
                               'any_certain_fail', 'decide', 'conditions', 'max_ratio', 'track_err',
                               't_end_s', 'e_perp', 'fault_phase'))
        return dict(empty, status='run_bad')
    path = o1.Path8()
    for key in ('pose', 'v_true', 'duty', 'pwm'):
        if not np.all(np.isfinite(log[key])):
            raise FloatingPointError(f'non-finite {key} in the log')
    res, rows, frames = E.evaluate_fig8(log, path, sch, lsum=params.lx + params.ly)
    v_max, wz_max = s03_doe.cmd_max(sch)
    gate = G.gate(frames, res['completed'], v_cmd_max=v_max, wz_cmd_max=wz_max, u_t=s03_doe.GATE_U_T,
                  decide=G.DECIDE_ALL, status=res['status'], g1_fields=E.g1_fields_v7(res))
    gate.update(status=res['status'], completed=res['completed'], t_end_s=res['t_end'])
    start = min((r.start_ms for r in sched.rows), default=BASELINE_MARK_MS)
    gate['e_perp'] = dict(perp_summary(frames, start, sch.Tcmd),
                          reference='first_fault' if sched.rows else 'baseline_5000_ms')
    gate['fault_phase'] = []
    # The firmware holds its command between updates. Include the value already held at
    # the left edge even for a fault shorter than one tick. At t=0 the figure 8 starts at rest.
    ms = np.r_[0, np.rint(log['t'] * 1000).astype(int)]
    wz = np.r_[sch.setpoint(0)[2], log['sp'][:, 2]]
    for r in sched.rows:
        i = int(np.searchsorted(ms, r.start_ms, side='right')) - 1
        j = int(np.searchsorted(ms, r.end_ms, side='left'))
        s_cmd = float(path.s_of_tau(sch.tau(r.start_ms / 1000)[0]))
        gate['fault_phase'].append(dict(id=r.id, start_ms=r.start_ms, end_ms=r.end_ms, s_cmd_m=s_cmd,
                                        progress_cmd=s_cmd / path.S, t_car_s=int(ms[i]) / 1000,
                                        s_car_m=rows[i - 1]['s_car'] if i else 0.0,
                                        wz_start_rad_s=float(wz[i]), wz_min_rad_s=float(wz[i:j].min()),
                                        wz_max_rad_s=float(wz[i:j].max())))
    return gate


def write_s07_meta(out, fields):
    path = Path(out) / 'meta.yaml'
    lines = path.read_text(encoding='utf-8').splitlines()
    # The locked writer emits an unquoted "PC: ..." in its setup scalar.
    for i, line in enumerate(lines):
        if line.startswith('setup: fwsim (PC:'):
            lines[i] = 'setup: ' + json.dumps(line.removeprefix('setup: '))
    lines.extend(f'{key}: {json.dumps(value, allow_nan=False)}' for key, value in fields.items())
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def main():
    from fault_schedule import load
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    task = ap.add_mutually_exclusive_group(required=True)
    task.add_argument('--task', help='A-W1 or a group A test on the ground')
    task.add_argument('--o1', choices=FIG8)
    ap.add_argument('--mode', choices=['PID', 'ADRC'], required=True)
    ap.add_argument('--dll', metavar='PATH', help='firmware DLL (S07 build example: .s07/build/fwsim.dll)')
    ap.add_argument('--gain-file', metavar='JSON', help='frozen PID or LADRC gain set')
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--faults', metavar='CSV', help='fault schedule (rpi5/fault_schedule.py), t0 = 0')
    g.add_argument('--baseline', action='store_true', help='the same wrapper with no row (the reference run)')
    ap.add_argument('--seed', type=int, help='plant RNG seed')
    ap.add_argument('--seed-chung', type=int, help='shared plant, IMU replay and encoder ripple seed')
    fwsim.add_plant_imu_args(ap)
    ap.set_defaults(imu_noise_seed=None)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    if a.no_imu:
        raise SystemExit('--no-imu: QD 23, every firmware has the IMU')
    needs_shared_seed = a.o1 is not None or a.gain_file is not None
    s07 = needs_shared_seed or a.seed_chung is not None
    if needs_shared_seed and a.seed_chung is None:
        raise SystemExit('--o1 / --gain-file requires --seed-chung N for plant, IMU and encoder')
    if a.seed_chung is not None:
        for key in ('seed', 'imu_noise_seed', 'enc_ripple_seed'):
            separate = getattr(a, key)
            if separate is not None and (needs_shared_seed or separate != a.seed_chung):
                raise SystemExit(f'use --seed-chung {a.seed_chung} alone. Remove --{key.replace("_", "-")} {separate}')
            setattr(a, key, a.seed_chung)
    else:
        a.seed = 0 if a.seed is None else a.seed
        a.imu_noise_seed = 0 if a.imu_noise_seed is None else a.imu_noise_seed
    if a.o1:
        import o1_feasibility as o1
        sch = o1.Schedule(FIG8[a.o1])
        sp, duration = sch.setpoint, sch.Tcmd + o1.T_LATE
        run_s = sch.Tcmd
    else:
        sp, dur = task_setpoint(a.task)
        duration = dur + TAIL_S
        run_s = dur if s07 else duration
    window_ms = int(round(run_s * 1000))  # run_hil rounds its nominal duration to the nearest ms
    imu = fwsim.imu_config(a)
    params = fwsim.plant_params(a)
    if a.faults:
        try:
            plant = None if fault_plant.nominal_problem(params) else 'traction'     # batch 2 plant faults
            sched = load(a.faults, window_ms, 'plant', plant)
            fault_plant.check_params(sched.rows, params)
            refuse_bench_only(sched.rows)
        except Exception as exc:                     # ScheduleError, OSError
            raise SystemExit(f'--faults {a.faults}: {exc}')
    else:
        sched = Schedule((), '', '')
    if a.gain_file is not None:
        gains, manifest = load_gain(a.gain_file, a.mode)
    dll_path = Path(a.dll).resolve() if a.dll is not None else Path(fwsim.HERE) / 'build' / 'fwsim.dll'
    if (s07 or a.dll is not None) and not dll_path.is_file():
        raise SystemExit(f'{dll_path} not found. Select the S07 build with --dll .s07/build/fwsim.dll')
    fw = fwsim.FirmwareSim(dll=str(dll_path))
    fields = {}
    if s07 or a.dll is not None:
        loaded = Path(fw.lib._name).resolve()
        fields['dll'] = dict(path=str(loaded), sha256=hashlib.sha256(loaded.read_bytes()).hexdigest(),
                             build_info=fw.build_info)
        recorded = (fw.build_info or {}).get('dll_sha256')
        if recorded != fields['dll']['sha256']:
            # S7C5-2 (Sol round 2): the build record next to the DLL must name this very DLL, else the
            # firmware commit written to meta.yaml would come from another build (CODE_S07 06/12)
            raise SystemExit(f'{loaded}: SHA-256 {fields["dll"]["sha256"]} is not the dll_sha256 {recorded!r} of '
                             'its fwsim_build.json (DLL copied from another build?)')
    kwargs = {}
    if a.gain_file is not None:
        from s03_doe import sim_kwargs
        kwargs = sim_kwargs(fw, a.mode, gains)
        sp = verified_setpoint(sp, fw, a.mode, gains, manifest)
    log = FwsimFaults(sched).run(fw, sp, duration, params, imu=imu, seed=a.seed, mode=a.mode,
                                 replay_encoder_loss=s07, **kwargs)
    met = fwsim.metrics(log)
    config = dict(vars(a), duration=duration)
    for key in ('o1', 'gain_file', 'seed_chung', 'dll'):
        if config[key] is None:
            del config[key]
    gate = None
    if s07:
        valid = fwsim.run_validity(log)
        validity = {k: None if isinstance(v, float) and np.isnan(v) else v for k, v in valid.items()}
        fields['run_validity'] = validity
        if a.gain_file is not None:
            fields['gain'] = manifest
        if a.o1:
            gate = score_o1(log, sch, params, sched, validity)
            gate.update(validity=validity, run_bad=validity['run_bad'], run_bad_reason=validity['run_bad_reason'])
            fields['o1_gate_file'] = 'o1_gate.json'
    fwsim.write_run(a.out, log, met, fw, config, params)
    write_faults(a.out, log)
    if fields:
        write_s07_meta(a.out, fields)
    if gate is not None:
        with open(os.path.join(a.out, 'o1_gate.json'), 'w', encoding='utf-8') as f:
            json.dump(gate, f, indent=2, ensure_ascii=False, allow_nan=False)
    if s07 and validity['run_bad'] == 1:
        print(f"{a.out}: {validity['run_bad_reason']}", file=sys.stderr)
        raise SystemExit(3)
    print(f'{a.o1 or a.task} {a.mode} {"baseline" if a.baseline else a.faults}: complete={log["faults"]["complete"]} '
          f'-> {a.out}')


if __name__ == '__main__':
    main()
