"""
fwsim.py: closed-loop PC simulation that runs the ESP32 firmware's own C code
(fwsim/build/fwsim.dll, built by build_fwsim.py) against the RPi5 plant
(rpi5/plant_step.py, motor model 'dc').

Timing, as on the HIL bench:
  plant         1 kHz  (rpi5/plant_step.py)
  firmware      100 Hz (10 ms tick: encoder_get_rpm over the last 10 ms, then
                vel_ctrl_step, then motor_set)
  setpoint      held at --sp-rate Hz (trajectory publisher on the RPi5: 50 Hz)
  encoder       wheel angle integrated at 1 kHz -> quadrature counts, 1320/rev
                (H7 ENC_PPR 330 x 4), fed to the firmware's PCNT through the shim
  PWM           the duty each GPIO carries after motor_set(), rpwm - lpwm per
                wheel (what H7 PWMCapture_GetDuty() sends to the plant)
  IMU           (simulate(imu=...)) accel, calibrated gyro, game RV reports at
                the report rate from rpi5/imu_model.py (shared with the RPi5:
                noise-free until the IMU noise measurement, K1), written into the
                firmware's imu_data_t at the report time; optional controlled
                gyro injection (method C, imu_model.GyroInjection) and chip resets

True body velocity (v_true) comes from the plant's body state (spec controller-IMU
v2 section 10), so it stays right with the wheels lifted.

Not modelled: RC, ultrasonic interlock, SPI/UART latency (--io-delay-ms adds a
pure delay on the duty). The HIL timing (IMU report arrival and age, irregular
control ticks, lost RV reports) is modelled only when simulate(timing=...) is
given: a replay of measured HIL runs (fwsim/hil_timing.py, Liam 07/12/2026);
without it the reports come on the tick grid with no delay, as before.

  python fwsim/fwsim.py --traj circle --speed 0.3 --radius 0.5 --duration 20 --out <dir>
  python fwsim/fwsim.py --traj steps --duration 12 --out <dir>
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'rpi5'))
from params import MecanumParams              # noqa: E402
from plant_step import plant_step, traction_nsub   # noqa: E402
from trajectory_pub import TrajectorySpec, get_body_velocity   # noqa: E402
from imu_model import imu_from_plant, firmware_view, ImuNoise          # noqa: E402
from enc_ripple import EncoderRipple, describe_replay                  # noqa: E402
from plant_blob import plant_source           # noqa: E402
import hil_timing                             # noqa: E402  (fwsim/, simulate(timing=...))
# L34 (Fable F-ND #7): git blobs of the plant_step.py / params.py imported just above, taken
# now (not from the DLL build); written by plant_meta() into every meta.yaml 'plant'
PLANT_SRC = plant_source()
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from run_validity import pos_reset_mid, run_bad_fields   # noqa: E402

COUNTS_PER_REV = 1320
PCNT_MODES = {'idf': 0, 'wrap16': 1}
FW_DT_US = 10_000
IMU_COLS = ['g_valid', 'r_valid', 'wz_src', 'wz_meas', 'gz', 'yaw', 'age_g_ms', 'age_r_ms',
            'bias_gz', 'r', 'r_th', 'slip_flag', 'slip_on_count', 'src_switch_count',
            'src_switch_dwz', 'wz_cmd', 'head_on', 'psi_ref', 'psi_imu', 'e_psi',
            'psi_reset_count', 'head_toggle_count', 'bias_updates', 'slip_eval']
# Position loop (pos_ctrl.c, AGV feat/pos-loop, O1 PA3): only with a DLL built from firmware that has it
POS_COLS = ['pos_on', 'pos_corr_vx', 'pos_corr_vy', 'pos_x_ref', 'pos_y_ref', 'pos_th_ref',
            'pos_x', 'pos_y', 'pos_th', 'pos_ex_b', 'pos_ey_b', 'pos_th_src',
            'pos_in_pos', 'still',     # (a) in-position window, (d) standstill hold (04/11)
            'pos_reset_n', 'run_active']   # 05/11 (Codex P6); 0 with firmware before them
# The firmware turns the loop, (a) and (d) ON by default since 04/11 (Liam, CODE session:
# "làm cách 1 ban khuyến nghị đi"). Velocity-loop-only runs pass vel_loop_only(fw) as fw_params.
VEL_LOOP_ONLY = dict(pos_on=0, pos_e_win=0.0, still_on=0)


def vel_loop_only(fw):
    """fw_params that turn the position loop, (a) and (d) off; {} for a DLL without pos_ctrl.c."""
    return dict(VEL_LOOP_ONLY) if fw.pos_cols else {}


def pos_meta(fw, raw=False):
    """Position loop + standstill hold parameters as the firmware holds them now (for meta.yaml;
    raw=True: exact float32 values); None for a DLL without pos_ctrl.c."""
    if not fw.pos_cols:
        return None
    return dict(zip(('on', 'kp', 'ki', 'v_corr_max', 'e_win', 'e_exit', 'still_on', 'v_still', 't_still_us'),
                    (float(x) for x in fw.pos_params(raw=raw))))


def run_validity(log):
    """pos_reset_mid, run_bad, run_bad_reason of one simulate() log (tools/run_validity.py,
    STATUS_CODE L37): a pose reset inside the run marks it broken. Not checkable (NaN) with a
    DLL without pos_ctrl.c, or one built before run_active / pos_reset_n (05/11)."""
    pos = np.asarray(log.get('pos', []), dtype=float)
    if pos.ndim != 2 or pos.shape[1] != len(POS_COLS):
        return run_bad_fields(None)
    return run_bad_fields(pos_reset_mid(pos[:, POS_COLS.index('run_active')],
                                        pos[:, POS_COLS.index('pos_reset_n')]))
# Wheel-consistency slip flag (wheel_slip.c, AGV feat/wheel-slip): only with a DLL that has it
WS_COLS = ['ws_res', 'ws_th', 'ws_eval', 'ws_flag', 'ws_on_count']
# PID integral clamp indicator "tick cham kep" (spec S03 v8.6 section 2.1; fw_sim.c fwsim_kep_last): only with
# a DLL that has it. kep_<axis>: 1 when, right after the clamp of pid.c, |integral| equals integral_limit (also
# when the sum lands on the limit without being cut); kep_I_<axis>: that integral; kep_lech: self-check of the
# DLL, must be 0: it is set when the replay of kep_step differs from the firmware PID state, or when, on a
# standstill hold tick, the firmware PID is not in its reset state. All 0 on a tick where the PID did not
# run (motor off, ADRC).
KEP_COLS = ['kep_vx', 'kep_vy', 'kep_wz', 'kep_I_vx', 'kep_I_vy', 'kep_I_wz', 'kep_lech']
# Bit-exact channels (Codex C3-13): every channel of simulate() except 'kep'. With the same firmware, compiler,
# build flags, plant sources and arguments, a DLL with the integral clamp export and one without it (fw_sim.c
# before the export, or built with -DFWSIM_NO_KEP) give these arrays bit for bit the same (dtype, shape, bytes),
# in this order ('pos', 'ws' only with a DLL that has them). 'kep' is the only other key and comes last, so
# whole-log outputs of the two DLLs (npz, s03_doe.log_digest, log.csv columns, hashes made of them) differ by
# the 'kep' entry only: compare them on these keys.
BIT_EXACT_KEYS = ('t', 'sp', 'v_true', 'v_fw', 'duty', 'pwm', 'rpm', 'omega', 'pose', 'en', 'count', 'tick',
                  'dpwm', 'sat', 'imu', 'r_true', 'inj', 'pos', 'ws')


class FirmwareSim:
    """ctypes wrapper around fwsim.dll. One instance per process is enough:
    the firmware keeps static state, reset() re-runs its init functions."""

    def __init__(self, dll=os.path.join(HERE, 'build', 'fwsim.dll')):
        if not os.path.isfile(dll):
            sys.exit(f'{dll} not found: run python fwsim/build_fwsim.py first')
        self.lib = ctypes.CDLL(dll)
        L = self.lib
        L.fwsim_abi.restype = ctypes.c_int
        L.fwsim_ctrl_mode.restype = ctypes.c_int
        L.fwsim_reset.argtypes = [ctypes.c_int]
        L.fwsim_set_pid.argtypes = [ctypes.c_int] + [ctypes.c_float] * 5
        L.fwsim_get_pid.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_float)]
        L.fwsim_set_ctrl_mode.argtypes = [ctypes.c_int]
        L.fwsim_set_adrc.argtypes = [ctypes.c_int] + [ctypes.c_float] * 4
        L.fwsim_get_adrc.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_float)]
        L.fwsim_tick.restype = ctypes.c_int
        L.fwsim_tick.argtypes = [ctypes.c_int64, ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_float),
                                 ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_float),
                                 ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float)]
        L.fwsim_last.argtypes = [ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_uint32)]
        L.fwsim_imu_report.argtypes = [ctypes.c_int, ctypes.c_int64, ctypes.POINTER(ctypes.c_float)]
        L.fwsim_imu_reset.argtypes = [ctypes.c_int64]
        L.fwsim_set_run.argtypes = [ctypes.c_int, ctypes.c_int]
        L.fwsim_motor_enable.argtypes = [ctypes.c_int]
        L.fwsim_set_param.restype = ctypes.c_int
        L.fwsim_set_param.argtypes = [ctypes.c_char_p, ctypes.c_double]
        L.fwsim_imu_cols.restype = ctypes.c_int
        L.fwsim_imu_last.argtypes = [ctypes.POINTER(ctypes.c_double)]
        if L.fwsim_abi() != 5 or L.fwsim_imu_cols() != len(IMU_COLS):
            sys.exit('fwsim.dll ABI mismatch: rebuild with build_fwsim.py')
        try:                                   # older DLLs have no position-loop entry points
            L.fwsim_pos_cols.restype = ctypes.c_int
            L.fwsim_pos_last.argtypes = [ctypes.POINTER(ctypes.c_double)]
            L.fwsim_get_pos.argtypes = [ctypes.POINTER(ctypes.c_float)]
            self.pos_cols = L.fwsim_pos_cols()
        except AttributeError:
            self.pos_cols = 0
        if self.pos_cols not in (0, len(POS_COLS)):
            sys.exit('fwsim.dll position-loop columns mismatch: rebuild with build_fwsim.py')
        try:                                   # older DLLs have no wheel-slip entry points
            L.fwsim_ws_cols.restype = ctypes.c_int
            L.fwsim_ws_last.argtypes = [ctypes.POINTER(ctypes.c_double)]
            self.ws_cols = L.fwsim_ws_cols()
        except AttributeError:
            self.ws_cols = 0
        if self.ws_cols not in (0, len(WS_COLS)):
            sys.exit('fwsim.dll wheel-slip columns mismatch: rebuild with build_fwsim.py')
        try:                                   # older DLLs have no integral-clamp entry points
            L.fwsim_kep_cols.restype = ctypes.c_int
            L.fwsim_kep_last.argtypes = [ctypes.POINTER(ctypes.c_double)]
            self.kep_cols = L.fwsim_kep_cols()
        except AttributeError:
            self.kep_cols = 0
        if self.kep_cols not in (0, len(KEP_COLS)):
            sys.exit('fwsim.dll integral-clamp columns mismatch: rebuild with build_fwsim.py')
        self._counts = (ctypes.c_int32 * 4)()
        self._sp = (ctypes.c_float * 3)()
        self._duty = (ctypes.c_double * 4)()
        self._actual = (ctypes.c_float * 3)()
        self._pwm = (ctypes.c_int * 4)()
        self._rpm = (ctypes.c_float * 4)()
        info = os.path.join(os.path.dirname(dll), 'fwsim_build.json')
        self.build_info = json.load(open(info)) if os.path.isfile(info) else {}

    @property
    def ctrl_mode(self):
        return {0: 'PID', 1: 'ADRC'}.get(self.lib.fwsim_ctrl_mode(), '?')

    def reset(self, pcnt_mode='idf'):
        self.lib.fwsim_reset(PCNT_MODES[pcnt_mode])

    def set_mode(self, mode):
        self.lib.fwsim_set_ctrl_mode({'PID': 0, 'ADRC': 1}[mode])

    def set_adrc(self, axis, omega_c, omega_o, b0, out_limit):
        self.lib.fwsim_set_adrc(axis, omega_c, omega_o, b0, out_limit)

    def get_adrc(self, axis):
        out = (ctypes.c_float * 4)()
        self.lib.fwsim_get_adrc(axis, out)
        return dict(zip(['omega_c', 'omega_o', 'b0', 'out_limit'], [float(v) for v in out]))

    def set_pid(self, axis, kp, ki, kd, int_limit, out_limit):
        self.lib.fwsim_set_pid(axis, kp, ki, kd, int_limit, out_limit)

    def get_pid(self, axis):
        out = (ctypes.c_float * 5)()
        self.lib.fwsim_get_pid(axis, out)
        return dict(zip(['kp', 'ki', 'kd', 'int_limit', 'out_limit'], [float(v) for v in out]))

    def imu_report(self, kind, t_us, v):
        """kind 'accel' (ax, ay, az), 'gyro' (gz) or 'rv' (yaw in degrees), as imu.cpp stores it."""
        k = {'accel': 0, 'gyro': 1, 'rv': 2}[kind]
        v3 = list(v) if k == 0 else [0.0, 0.0, v]
        self.lib.fwsim_imu_report(k, int(t_us), (ctypes.c_float * 3)(*v3))

    def imu_reset(self, t_us):
        self.lib.fwsim_imu_reset(int(t_us))

    def set_run(self, run_active=True, wheels_lifted=False):
        self.lib.fwsim_set_run(int(run_active), int(wheels_lifted))

    def motor_enable(self, on):
        """SWA: driver EN (reset() turns it on, as HIL_BYPASS_MOTOR_ENABLE)."""
        self.lib.fwsim_motor_enable(int(on))

    def imu_init_fail(self):
        """imu_init() failed at boot (spec section 7): motors stay disabled for the run."""
        self.lib.fwsim_imu_init_fail()

    def pos_last(self):
        """Position-loop columns of the last tick (POS_COLS); only when pos_cols > 0."""
        out = (ctypes.c_double * len(POS_COLS))()
        self.lib.fwsim_pos_last(out)
        return list(out)

    def ws_last(self):
        """Wheel-slip columns of the last tick (WS_COLS); only when ws_cols > 0."""
        out = (ctypes.c_double * len(WS_COLS))()
        self.lib.fwsim_ws_last(out)
        return list(out)

    def kep_last(self):
        """PID integral clamp columns of the last tick (KEP_COLS); only when kep_cols > 0."""
        out = (ctypes.c_double * len(KEP_COLS))()
        self.lib.fwsim_kep_last(out)
        return list(out)

    def pos_params(self, raw=False):
        """Position-loop parameters held by the firmware: on, kp, ki, v_corr_max, e_win, e_exit,
        still_on, v_still, t_still_us. Rounded to 6 decimals for meta.yaml; raw=True: the exact
        float32 values (S04 post-check read-back, S4C-8)."""
        out = (ctypes.c_float * 9)()
        self.lib.fwsim_get_pos(out)
        return [float(v) if raw else round(float(v), 6) for v in out]

    def set_param(self, name, value):
        if not self.lib.fwsim_set_param(name.encode(), float(value)):
            raise KeyError(f'unknown imu_fusion/heading parameter {name}')

    def imu_last(self):
        """IMU fusion / heading columns of the last tick (IMU_COLS)."""
        out = (ctypes.c_double * len(IMU_COLS))()
        self.lib.fwsim_imu_last(out)
        return np.array(out[:])

    def last(self):
        """encoder_get_count() per wheel and the vel_ctrl counters of the last tick:
        (counts[4], tick, dpwm_sum[4], sat_ticks[4])."""
        c, o = (ctypes.c_int32 * 4)(), (ctypes.c_uint32 * 9)()
        self.lib.fwsim_last(c, o)
        return np.array(c[:]), o[0], np.array(o[1:5]), np.array(o[5:9])

    def tick(self, t_us, counts, sp):
        for i in range(4):
            self._counts[i] = int(counts[i])
        for i in range(3):
            self._sp[i] = sp[i]
        en = self.lib.fwsim_tick(t_us, self._counts, self._sp, self._duty, self._actual, self._pwm, self._rpm)
        return (np.array(self._duty[:]), np.array(self._actual[:]), np.array(self._pwm[:]),
                np.array(self._rpm[:]), en)


def make_setpoint(args):
    """Setpoint function t -> (vx, vy, wz)."""
    if args.traj == 'steps':
        # Separate steps on each axis, 3 s each, with rests: vx, -vx, vy, wz
        v, w = args.speed, args.speed / args.radius
        seq = [(0.5, (0, 0, 0)), (3.0, (v, 0, 0)), (1.5, (0, 0, 0)), (3.0, (-v, 0, 0)), (1.5, (0, 0, 0)),
               (3.0, (0, v, 0)), (1.5, (0, 0, 0)), (3.0, (0, 0, w)), (1.5, (0, 0, 0))]
        edges = np.cumsum([d for d, _ in seq])

        def f(t):
            k = int(np.searchsorted(edges, t, side='right'))
            return seq[k][1] if k < len(seq) else (0.0, 0.0, 0.0)
        f.duration = float(edges[-1])
        return f
    spec = TrajectorySpec(kind=args.traj, v=args.speed, radius=args.radius, period=args.period)
    f = lambda t: get_body_velocity(t, spec)       # noqa: E731
    f.duration = None
    return f


def simulate(fw, setpoint, duration, params=None, seed=0, sp_rate_hz=50.0, pcnt_mode='idf',
             io_delay_ms=0, pid=None, mode=None, adrc=None, imu=None, run_active=True,
             fw_params=None, motor_on=True, enc_ripple=None, timing=None):
    """Run one closed-loop simulation. Returns a dict of arrays sampled at the
    firmware tick (100 Hz). With a DLL that has it, log['kep'] (KEP_COLS) is the PID integral clamp
    indicator of every tick. mode: 'PID' / 'ADRC' (None = firmware CTRL_MODE).
    pid: {axis: (kp, ki, kd, int_limit, out_limit)};
    adrc: {axis: (omega_c, omega_o, b0, out_limit)}; axis 0 vx, 1 vy, 2 wz.
    imu: None = no IMU reports (imu_get() never succeeds: wz from the encoders,
    heading loop off), or a dict:
      rate_hz     report rate of accel, gyro, game RV (default 20, IMU_REPORT_PERIOD_US);
                  also sets imu_fusion's T_age = 2.5 report periods, as the firmware built
                  with that IMU_REPORT_PERIOD_US has (fw_params can still override it)
      boot_reset  time of the chip's SH2_RESET at boot [s] (default -1.0: before the run).
                  On the chip, the boot reset comes while imu_init() opens it, before the
                  first control tick; set this from the measured init_ms (IMU READY line)
      init_fail   True: imu_init() failed (spec section 7), motors never turn on
      resets      further SH2_RESET times [s]
      injection   imu_model.GyroInjection (method C) or None
      noise       imu_model.ImuNoise (replay of the measured noise, L72), or 'replay' with
                  noise_seed (JSON form for meta.yaml: ImuNoise(rate_hz, noise_seed) is made
                  here, IMN-7), or None (default: noise-free, as before); applied after the
                  injection, once per report;
                  with noise the values then go through imu_model.firmware_view (SPI frame,
                  H7 SH-2 packing, ESP32 library: what the firmware gets on HIL, IMN-2)
      hook        f(t, kind, value) -> value or None (drop the report): faults for tests
    run_active: MODE_AUTO with a VALID trajectory (heading loop may run).
    motor_on: False = SWA off for the whole run (driver disabled, controller idle).
    enc_ripple: None = the params attribute enc_ripple when set, else off (count quantization
    as before); an enc_ripple.EncoderRipple (used as is); or a dict {'seed': s} (the JSON
    form: a fresh EncoderRipple is made here on every call, params objects are reused across
    many runs), s = None -> the seed of this call (the run seed: S02 rep, S03/S04 SEED, as the
    IMU noise replay). Travel-indexed replay of the measured encoder ripple
    (rpi5/enc_ripple.py), added to the continuous wheel angle before the count quantization.
    Default ON for every run whose params come from plant_params() (Liam 03/12, L186, via
    CODE); a bare MecanumParams() (unit tests, older tools) has no attribute, so off.
    fw_params: {name: value} thresholds of imu_fusion / heading (fwsim_set_param).
    timing: None (ticks every FW_DT_US, IMU reports on the report grid, no delay) or a
    hil_timing.TimingReplay (hil_timing.make builds it from the JSON form and the speed): firmware ticks
    and gyro / RV report arrivals of a measured HIL run on the 1 ms grid; a report carries the plant
    state lat_ms steps before its arrival (and the noise row of that time); accel goes with each gyro
    report; lost RV reports stay lost (Liam 07/12/2026)."""
    p = params or MecanumParams()
    rng = np.random.default_rng(seed)
    fw.reset(pcnt_mode)
    if mode:
        fw.set_mode(mode)
    for axis, g in (pid or {}).items():
        fw.set_pid(axis, *g)
    for axis, g in (adrc or {}).items():
        fw.set_adrc(axis, *g)
    if not motor_on:
        fw.motor_enable(False)
    fw.set_run(run_active, getattr(p, 'wheels_lifted', False))
    use_imu = imu is not None
    imu = imu or {}
    imu_period_us = int(round(1e6 / imu.get('rate_hz', 20.0)))
    if use_imu:
        fw.set_param('t_age_us', imu_period_us * 5 // 2)    # imu_fusion.h: IMU_REPORT_PERIOD_US * 5 / 2
        if imu.get('init_fail'):
            fw.imu_init_fail()
    for name, v in (fw_params or {}).items():
        fw.set_param(name, v)
    imu_next_us = imu_period_us
    resets = sorted(imu.get('resets', []))
    inj = imu.get('injection')
    noise = imu.get('noise')
    if noise == 'replay':
        noise = ImuNoise(imu.get('rate_hz', 20.0), seed=int(imu['noise_seed']))
    elif isinstance(noise, str):
        raise ValueError(f"imu noise {noise!r}: 'replay', an ImuNoise or None")
    hook = imu.get('hook') or (lambda t, kind, v: v)
    if use_imu:
        fw.imu_reset(int(round(imu.get('boot_reset', -1.0) * 1e6)))
    enc = enc_ripple if enc_ripple is not None else getattr(p, 'enc_ripple', None)
    if isinstance(enc, dict):
        enc = EncoderRipple(int(seed if enc.get('seed') is None else enc['seed']))
    elif enc is not None and not isinstance(enc, EncoderRipple):
        raise ValueError(f"enc_ripple {enc!r}: a dict with 'seed', an EncoderRipple or None")
    x_prev = None

    dt = 0.001
    n_plant = int(round(duration / dt))
    tr = timing
    if tr is not None:
        if not isinstance(tr, hil_timing.TimingReplay):
            raise ValueError(f'timing {tr!r}: a hil_timing.TimingReplay (hil_timing.make) or None')
        tr.check_duration(n_plant)
    # IMU delay of the plant (params imu_delay_ms, 07/12): a report carries the body state imu_delay_ms (+ the
    # replayed transport lat_ms) steps before its time, as hil_node._imu_sample sends it on HIL
    imu_d = int(getattr(p, 'imu_delay_ms', 0) or 0)
    n_back = imu_d + (tr.lat_ms if tr is not None else 0)
    hist = []                                      # (x, x_prev) of the last n_back + 1 steps
    x = np.zeros(10)
    theta_w = np.zeros(4)
    duty_q = [np.zeros(4)] * (io_delay_ms + 1)     # duty pipeline, 1 ms per slot
    duty_now = np.zeros(4)
    sp_period_us = int(round(1e6 / sp_rate_hz))
    sp_held, sp_next_us = (0.0, 0.0, 0.0), 0
    log = {k: [] for k in ['t', 'sp', 'v_true', 'v_fw', 'duty', 'pwm', 'rpm', 'omega', 'pose', 'en',
                           'count', 'tick', 'dpwm', 'sat', 'imu', 'r_true', 'inj']}
    if fw.pos_cols:
        log['pos'] = []
    if fw.ws_cols:
        log['ws'] = []
    if fw.kep_cols:
        log['kep'] = []

    for k in range(n_plant + 1):
        t_us = k * 1000
        if t_us >= sp_next_us:                       # trajectory publisher
            sp_held = setpoint(t_us * 1e-6)
            sp_next_us += sp_period_us
        while resets and resets[0] * 1e6 <= t_us:      # chip SH2_RESET
            fw.imu_reset(t_us)
            resets.pop(0)
        if tr is not None or imu_d:
            hist.append((x, x_prev))
            del hist[:-(n_back + 1)]
        if use_imu and tr is not None and (k in tr.gyro or k in tr.rv):   # replayed HIL report arrivals
            xs, xps = hist[0]
            t_s_us = (k - len(hist) + 1) * 1000           # time of the plant state the report carries
            gz, ax, ay, az, yaw = imu_from_plant(xs, xps, dt, p.g)
            t = t_us * 1e-6
            if inj is not None:
                gz = inj.apply(gz, t_s_us * 1e-6)
            if noise is not None:
                gz, acc, yaw_deg = firmware_view(noise.apply((gz, ax, ay, az, yaw), t_s_us))
            else:
                acc, yaw_deg = (ax, ay, az), math.degrees(yaw)
            kinds = ((('accel', acc), ('gyro', gz)) if k in tr.gyro else ()) + ((('rv', yaw_deg),) if k in tr.rv else ())
            for kind, v in kinds:
                v = hook(t, kind, v)
                if v is not None:
                    fw.imu_report(kind, t_us, v)
        elif use_imu and tr is None and t_us >= imu_next_us:   # BNO085 reports (host receive time = t_us)
            imu_next_us += imu_period_us
            xs, xps = hist[0] if imu_d else (x, x_prev)
            gz, ax, ay, az, yaw = imu_from_plant(xs, xps, dt, p.g)
            t = t_us * 1e-6
            if inj is not None:
                gz = inj.apply(gz, t)
            if noise is not None:
                gz, acc, yaw_deg = firmware_view(noise.apply((gz, ax, ay, az, yaw), t_us))
            else:
                acc, yaw_deg = (ax, ay, az), math.degrees(yaw)
            for kind, v in (('accel', acc), ('gyro', gz), ('rv', yaw_deg)):
                v = hook(t, kind, v)
                if v is not None:
                    fw.imu_report(kind, t_us, v)
        if k > 0 and ((k in tr.ticks) if tr is not None else t_us % FW_DT_US == 0):   # firmware tick
            if enc is None:
                counts = np.floor(theta_w * COUNTS_PER_REV / (2 * np.pi))
            else:
                theta_c = theta_w * COUNTS_PER_REV / (2 * np.pi)
                counts = np.floor(theta_c + enc.offset_counts(theta_c))
            duty, v_fw, pwm, rpm, en = fw.tick(t_us, counts, sp_held)
            p.motor_enable = float(en)
            duty_now = duty
            log['t'].append(t_us * 1e-6); log['sp'].append(sp_held); log['v_fw'].append(v_fw)
            log['v_true'].append(body_velocity(x)); log['duty'].append(duty); log['pwm'].append(pwm)
            log['rpm'].append(rpm); log['omega'].append(x[6:10].copy()); log['pose'].append(x[0:3].copy())
            log['en'].append(en)
            cnt, tk, dp, sat = fw.last()
            log['count'].append(cnt); log['tick'].append(tk); log['dpwm'].append(dp); log['sat'].append(sat)
            log['imu'].append(fw.imu_last())
            if fw.pos_cols:
                log['pos'].append(fw.pos_last())
            if fw.ws_cols:
                log['ws'].append(fw.ws_last())
            if fw.kep_cols:
                log['kep'].append(fw.kep_last())
            log['r_true'].append((p.H_fwd @ x[6:10])[2] - x[5])     # wz from wheels - body wz
            log['inj'].append(bool(inj is not None and inj.active(t_us * 1e-6)))
        if k == n_plant:
            break
        duty_q = duty_q[1:] + [duty_now]
        x_prev = x
        x = plant_step(x, duty_q[0], p, dt, rng)
        theta_w += x[6:10] * dt
    # no 'enc_ripple' entry in the log: the log holds arrays only (digests, BIT_EXACT_KEYS, isnan
    # of S03 / S04 / kep); the replay file, its SHA-256 and the seed rule go into meta.yaml through
    # plant_meta(), and the seed used is the run seed (or the forced one) of this call
    return {k: np.asarray(v, dtype=float) for k, v in log.items()}


def body_velocity(x):
    """True body velocity [vx, vy, wz] from the plant state: world velocity rotated by -theta."""
    c, s = math.cos(x[2]), math.sin(x[2])
    return np.array([c * x[3] + s * x[4], -s * x[3] + c * x[4], x[5]])


def metrics(log, t_from=0.0):
    """Body-velocity tracking metrics (true plant velocity vs setpoint)."""
    m = log['t'] >= t_from
    e = log['v_true'][m] - log['sp'][m]
    e_fw = log['v_fw'][m] - log['sp'][m]
    d = log['duty'][m]
    out = {}
    for i, ax in enumerate(['vx', 'vy', 'wz']):
        out[f'rms_{ax}'] = float(np.sqrt(np.mean(e[:, i] ** 2)))
        out[f'rms_{ax}_encoder'] = float(np.sqrt(np.mean(e_fw[:, i] ** 2)))
    out['sat_frac'] = float(np.mean(np.abs(log['pwm'][m]) >= 1000))
    out['tv_duty'] = float(np.sum(np.abs(np.diff(d, axis=0))) / max(log['t'][m][-1] - log['t'][m][0], 1e-9))
    return out


def kep_indicator(log, t_end):
    """PID integral clamp indicator "tick cham kep" of one simulate() log (spec S03 v8.6 section 2.1):
      kep_n_vx, kep_n_vy, kep_n_wz            ticks of the window with the DLL flag of the axis set
      kep_mau                                 ticks of the window with the motor on (log['en'] = 1): the denominator
      kep_frac_vx, kep_frac_vy, kep_frac_wz   kep_n / kep_mau (NaN when kep_mau = 0)
    Window: the O1 window [0, t_end] of the evaluator (o1_feasibility.evaluate_v7, o1_gate_eval.evaluate_fig8:
    the ticks with t <= t_end + 1e-9); the log does not hold it, so the caller passes the evaluator's t_end.
    ADRC: the DLL reports 0 on every tick, so every kep_n and kep_frac is 0 (kep_mau still counts the ticks).
    ValueError: no kep channel (DLL without fwsim_kep_last), t_end not a finite number >= 0, a flag that is
    not 0 / 1 or is set on a tick with the motor off, kep_lech set (the self-check of the DLL failed)."""
    t, en = np.asarray(log['t'], dtype=float), np.asarray(log['en'], dtype=float)
    kep = np.asarray(log.get('kep', []), dtype=float)
    if kep.shape != (len(t), len(KEP_COLS)):
        raise ValueError('log without the kep channel (KEP_COLS): fwsim.dll has no fwsim_kep_last, rebuild it')
    if isinstance(t_end, bool) or not isinstance(t_end, (int, float, np.integer, np.floating)) \
            or not math.isfinite(t_end) or t_end < 0:
        raise ValueError(f't_end = {t_end!r}: the evaluator t_end, a finite number >= 0')
    flag, on = kep[:, :3], en == 1
    if not np.all((flag == 0) | (flag == 1)) or np.any(flag[~on] != 0):
        raise ValueError('kep flag not 0 / 1, or set on a tick with the motor off')
    if np.any(kep[:, KEP_COLS.index('kep_lech')] != 0):
        raise ValueError('kep_lech set: the replay of fw_sim.c kep_step differs from the firmware PID state,'
                         ' or the firmware PID is not in its reset state on a standstill hold tick')
    m = on & (t <= t_end + 1e-9)
    mau = int(np.count_nonzero(m))
    n = [int(np.count_nonzero(flag[m, i])) for i in range(3)]
    out = {f'kep_n_{a}': n[i] for i, a in enumerate(('vx', 'vy', 'wz'))}
    out['kep_mau'] = mau
    out.update({f'kep_frac_{a}': n[i] / mau if mau else float('nan') for i, a in enumerate(('vx', 'vy', 'wz'))})
    return out


def plant_meta(params):
    """Plant settings for meta.yaml (one YAML flow mapping), with src: the git blobs of
    plant_step.py and params.py this process runs (PLANT_SRC, L34)."""
    d = dict(motor_model=params.motor_model, V_batt=params.V_batt,
             wheels_lifted=bool(getattr(params, 'wheels_lifted', False)),
             ground_model=params.ground_model, slip_legacy_enabled=bool(params.slip.enabled))
    if params.ground_model == 'traction':
        d.update(mu_hd=np.broadcast_to(params.mu_hd, (4,)).tolist(), slip_omega_s=params.slip_omega_s,
                 slip_nsub=traction_nsub(params))
    if getattr(params, 'enc_ripple', None) is not None:
        er = params.enc_ripple
        if isinstance(er, EncoderRipple):
            d['enc_ripple'] = er.describe()
        elif er.get('seed') is None:
            d['enc_ripple'] = dict(describe_replay(), seed='run seed (simulate seed=)')
        else:
            d['enc_ripple'] = EncoderRipple(int(er['seed'])).describe()
    d['src'] = PLANT_SRC
    return json.dumps(d)


def add_plant_imu_args(ap):
    """Plant ground contact and IMU options shared by fwsim.py, s02_groupA_sim.py and tune_ga.py."""
    ap.add_argument('--imu-rate', type=float, default=20.0, help='BNO085 report rate [Hz] (IMU_REPORT_PERIOD_US)')
    ap.add_argument('--imu-boot-reset', type=float, default=-1.0,
                    help="time of the chip's boot SH2_RESET [s] (default -1: before the run); set from the measured init_ms")
    ap.add_argument('--no-imu', action='store_true', help='no IMU reports: only to re-run pre-28/10 runs (QD 23: every firmware has the IMU)')
    ap.add_argument('--imu-noise', choices=['replay', 'off'], default='replay',
                    help='replay of the measured BNO085 noise (imu_model.ImuNoise, L72, IMN-7; default) '
                         'or off: noise-free reports, only to re-run runs made before 10/11/2026')
    ap.add_argument('--imu-noise-seed', type=int, default=0, help='seed of the noise replay (start row)')
    ap.add_argument('--ground', choices=['rigid', 'traction'], default=None,
                    help='plant ground contact (default: params.py ground_model); traction = slip method A')
    ap.add_argument('--mu', type=float, default=None, help='mu_hd of all four wheels for --ground traction')
    ap.add_argument('--enc-ripple', choices=['off', 'replay'], default='replay',
                    help='travel-indexed replay of the measured encoder ripple (rpi5/enc_ripple.py; default, '
                         'part of the plant from 03/12, L186); off = only to re-run runs made before it')
    ap.add_argument('--enc-ripple-seed', type=int, default=None,
                    help='force the seed of the encoder ripple replay (default: the run seed of simulate())')


def plant_params(a, wheels_lifted=False):
    """MecanumParams with the --ground / --mu options applied."""
    params = MecanumParams()
    if wheels_lifted:
        params.update_physical(wheels_lifted=True)
    if a.ground:
        params.ground_model = a.ground
    if a.mu is not None:
        params.mu_hd = np.full(4, a.mu)
    # default ON, also for a Namespace without the attribute (s03_doe.py, s04_ga.py,
    # o1_feas_search.py build Namespace(ground=, mu=)); seed None = the run seed
    mode = getattr(a, 'enc_ripple', 'replay')
    if mode not in ('replay', 'off'):
        raise ValueError(f'enc_ripple {mode!r}: replay or off')
    if mode == 'replay':
        s = getattr(a, 'enc_ripple_seed', None)
        params.enc_ripple = {'seed': None if s is None else int(s)}
    return params


def imu_config(a):
    """simulate(imu=...) from the --imu-rate / --imu-boot-reset / --no-imu / --imu-noise options
    (JSON-able: written as is into meta.yaml)."""
    if a.no_imu:
        return None
    cfg = dict(rate_hz=a.imu_rate, boot_reset=a.imu_boot_reset)
    if getattr(a, 'imu_noise', 'off') == 'replay':
        cfg.update(noise='replay', noise_seed=int(getattr(a, 'imu_noise_seed', 0)))
    return cfg


def lib_versions():
    import numpy, scipy  # noqa: E401
    v = dict(python=sys.version.split()[0], numpy=numpy.__version__, scipy=scipy.__version__)
    try:
        import pymoo
        v['pymoo'] = pymoo.__version__
    except ImportError:
        pass
    return v


def write_run(out, log, met, fw, args_dict, params):
    if os.path.isdir(out) and os.listdir(out):
        sys.exit(f'{out} already holds data: use a new folder.')
    os.makedirs(out, exist_ok=True)
    cols = (['t'] + [f'sp_{a}' for a in 'vx vy wz'.split()] + [f'v_{a}' for a in 'vx vy wz'.split()] +
            [f'vfw_{a}' for a in 'vx vy wz'.split()] + [f'duty_{w}' for w in 'fl fr rl rr'.split()] +
            [f'pwm_{w}' for w in 'fl fr rl rr'.split()] + [f'omega_{w}' for w in 'fl fr rl rr'.split()] +
            ['x', 'y', 'theta', 'en'] + IMU_COLS + ['r_true', 'inj'])
    data = np.column_stack([log['t'], log['sp'], log['v_true'], log['v_fw'], log['duty'], log['pwm'],
                            log['omega'], log['pose'], log['en'], log['imu'], log['r_true'], log['inj']])
    if len(log.get('pos', [])):                # position loop columns (firmware with pos_ctrl.c)
        cols += POS_COLS
        data = np.column_stack([data, log['pos']])
    if len(log.get('ws', [])):                 # wheel slip flag columns (firmware with wheel_slip.c)
        cols += WS_COLS
        data = np.column_stack([data, log['ws']])
    np.savetxt(os.path.join(out, 'log.csv'), data, delimiter=',', header=','.join(cols), comments='', fmt='%.6g')
    with open(os.path.join(out, 'metrics.json'), 'w') as f:
        json.dump(met, f, indent=2)
    b = fw.build_info
    with open(os.path.join(out, 'meta.yaml'), 'w', encoding='utf-8') as f:
        f.write(f"""spec: null
date: {time.strftime('%Y-%m-%d')}
setup: fwsim (PC: firmware C code in a DLL + rpi5/plant_step.py), NOT hardware
firmware:
  esp32: {json.dumps(b.get('esp32'))}
  hil_framework: {json.dumps(b.get('hil_framework'))}
  compiler: "{b.get('compiler')}"
  ctrl_mode: {fw.ctrl_mode}
config: {json.dumps(args_dict)}
plant: {plant_meta(params)}
libraries: {json.dumps(lib_versions())}
files:
  - log.csv: "100 Hz firmware ticks: setpoint, true body velocity (plant body state), firmware's encoder velocity, duty (rpwm-lpwm), pwm, wheel speed, pose, EN, IMU fusion / heading columns (imu_fusion.c, heading.c), r_true (wz from wheels - body wz), inj (method C window)"
  - metrics.json: "RMS body-velocity error per axis vs setpoint (true and encoder), saturation fraction, duty total variation"
""")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--traj', default='steps', choices=['steps', 'line', 'circle', 'figure8', 'idle'])
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--radius', type=float, default=0.5)
    ap.add_argument('--period', type=float, default=8.0)
    ap.add_argument('--duration', type=float, default=None)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--sp-rate', type=float, default=50.0)
    ap.add_argument('--pcnt-mode', default='idf', choices=list(PCNT_MODES))
    ap.add_argument('--io-delay-ms', type=int, default=0)
    ap.add_argument('--mode', choices=['PID', 'ADRC'], default=None, help='default: firmware CTRL_MODE')
    add_plant_imu_args(ap)
    ap.add_argument('--out')
    a = ap.parse_args()
    sp = make_setpoint(a)
    duration = a.duration or sp.duration or 20.0
    fw = FirmwareSim()
    params = plant_params(a)
    t0 = time.time()
    imu = imu_config(a)
    log = simulate(fw, sp, duration, params, a.seed, a.sp_rate, a.pcnt_mode, a.io_delay_ms, mode=a.mode, imu=imu)
    met = metrics(log)
    print(f'{duration:.1f} s simulated in {time.time() - t0:.1f} s, controller {fw.ctrl_mode}')
    for k, v in met.items():
        print(f'  {k:18s} {v:.4g}')
    if a.out:
        write_run(a.out, log, met, fw, dict(vars(a), duration=duration), params)
        print(f'Saved to {a.out}')


if __name__ == '__main__':
    main()
