"""Tests for the firmware-in-the-loop PC simulation (fwsim.dll + rpi5 plant).
Run: python -m pytest fwsim/tests  (needs fwsim/build/fwsim.dll: python fwsim/build_fwsim.py)"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import fwsim  # noqa: E402
import ideal_params  # noqa: E402  (rpi5/, on the path through fwsim)

pytestmark = pytest.mark.skipif(not os.path.isfile(os.path.join(fwsim.HERE, 'build', 'fwsim.dll')),
                                reason='fwsim.dll not built')


@pytest.fixture(scope='module')
def fw():
    return fwsim.FirmwareSim()


def const(vx=0.0, vy=0.0, wz=0.0):
    return lambda t: (vx, vy, wz)


class _PerWheelParams(fwsim.MecanumParams):
    """L202 (Liam 06/12 khuya, plant: four wheels = mean of the per-wheel values): on the mean plant a straight line
    has no vy error at all, so the quantization check of test_s02_metrics_robust_to_dropped_lines has nothing to see.
    That test keeps the per-wheel motor values of S01 (the lists inside np.mean in rpi5/params.py, FL FR RL RR) as a
    deliberate wheel mismatch, default ground, thresholds unchanged (as _PerWheelRigidParams in test_fwsim_imu.py)."""
    def __init__(self):
        super().__init__()
        self.motor_K = np.array([0.30394, 0.32210, 0.30917, 0.28811])
        self.motor_R = np.array([3.31, 3.38, 3.73, 3.95])
        self.motor_u0 = np.array([0.05223, 0.03170, 0.03574, 0.06842])
        self.motor_Tc = np.array([0.02298, 0.02579, 0.02141, 0.02045])
        self.motor_Ts = np.array([0.05745, 0.06447, 0.05351, 0.05625])
        self.motor_knee_u = np.array([0.21, 0.21, 0.21, 0.30])
        self.motor_uz_pos = np.array([0.1510, 0.1405, 0.1155, 0.0080])
        self.motor_uz_neg = np.array([0.1135, 0.1210, 0.1205, 0.1075])
        self.motor_b = np.array([0.0005861, 0.0007324, 0.000644, 0.001416])
        self.J_wheels = np.array([0.002009, 0.002216, 0.001853, 0.001963])
        self.motor_brake_B = np.array([0.038845, 0.041574, 0.033550, 0.019861])
        self.motor_brake_c = np.array([0.024397, 0.023626, 0.019265, 0.000000])
        self._compute_kinematics()


def test_motor_set_duty_seen_by_h7(fw):
    """motor_dir = -1, inverted compare and pin swap in motor.c: a positive command
    gives a negative rpwm - lpwm, which the plant (motor_polarity = -1) turns forward."""
    fw.reset()
    duty, _, pwm, _, en = fw.tick(10_000, [0, 0, 0, 0], (0.3, 0.0, 0.0))
    assert en == 1
    assert np.all(pwm > 0)
    np.testing.assert_allclose(duty, -pwm / 1000.0)


def test_pid_defaults_match_pid_c(fw):
    fw.reset()
    assert fw.get_pid(0) == pytest.approx(dict(kp=1.5, ki=0.05, kd=0.0, int_limit=0.5, out_limit=1.5))
    assert fw.get_pid(2) == pytest.approx(dict(kp=1.0, ki=0.05, kd=0.0, int_limit=1.0, out_limit=2.0))


def test_forward_step_moves_forward(fw):
    # velocity loop alone (the position loop, on by default since 04/11, removes this error)
    # 03/12 (L194 follow-up, Liam at CODE): run on the IDEAL plant (rpi5/ideal_params.py), thresholds kept. Before: the
    # default plant; since the per-wheel refits of 03/12 it drifts sideways (|wz| 0.0315 > 0.02) and holds 0.245 m/s.
    # The real plant is recorded in test_forward_step_real_plant_recorded.
    log = fwsim.simulate(fw, const(vx=0.3), 4.0, ideal_params.ideal_params(), fw_params=fwsim.vel_loop_only(fw))
    late = log['t'] > 3.0
    # Default pid.c gains leave a steady error (ki = 0.05, motor dead zone): about 0.27 m/s here
    assert 0.25 < np.mean(log['v_true'][late, 0]) <= 0.3
    assert np.all(np.abs(log['v_true'][late, 1:]) < 0.02)
    # firmware's encoder estimate agrees with the plant on average
    assert np.mean(log['v_fw'][late, 0]) == pytest.approx(np.mean(log['v_true'][late, 0]), abs=0.005)


def test_reproducible(fw):
    a = fwsim.simulate(fw, const(vx=0.2, wz=0.5), 2.0, seed=3)
    b = fwsim.simulate(fw, const(vx=0.2, wz=0.5), 2.0, seed=3)
    np.testing.assert_array_equal(a['duty'], b['duty'])


def test_pid_gain_change_takes_effect(fw):
    a = fwsim.simulate(fw, const(vx=0.3), 1.0)
    b = fwsim.simulate(fw, const(vx=0.3), 1.0, pid={0: (4.0, 0.5, 0.0, 0.5, 1.5)})
    assert not np.allclose(a['duty'], b['duty'])
    fw.reset()
    assert fw.get_pid(0)['kp'] == pytest.approx(1.5)      # reset restores pid.c defaults


def test_pcnt_limit_no_spike(fw):
    """ESP-IDF PCNT resets to 0 at high/low limit. Before 21/10 encoder.c corrected
    as if it wrapped by 65536, so one tick read a huge speed (real log
    05_DATA/AGV_real_logs/2026-06-10/2026-06-10_210603_AGV_log.csv: count 32716 -> 41).
    Now accum_count + limit watch points: no spike in either direction."""
    for v in (1.0, -1.0):          # ~20.6 rad/s: 32767 counts after ~7.6 s
        log = fwsim.simulate(fw, const(vx=v), 9.0, pcnt_mode='idf')
        assert np.max(np.abs(log['v_fw'][100:, 0] - log['sp'][100:, 0])) < 0.5


def test_adrc_defaults_match_adrc_c(fw):
    fw.reset()
    assert fw.get_adrc(0) == pytest.approx(dict(omega_c=8.0, omega_o=30.0, b0=5.85, out_limit=1.6))
    assert fw.get_adrc(2) == pytest.approx(dict(omega_c=8.0, omega_o=30.0, b0=10.3, out_limit=6.5))


def _step_tau(params, v_cmd, axis, T=2.0):
    """Time to 63 % of the final |body velocity| for an open-loop step of the duty the firmware IK
    gives for body command v_cmd (pwm = w / W_MAX * PWM_MAX), plant from rest (adrc.c b0 method)."""
    from plant_step import plant_step
    duty = params.H_inv @ np.asarray(v_cmd, dtype=float) / params.omega_max * params.motor_polarity
    x, ys = np.zeros(10), []
    for _ in range(int(T / 0.001)):
        x = plant_step(x, duty, params, 0.001, np.random.default_rng(0))
        ys.append(abs(x[3 + axis]))
    ys = np.asarray(ys)
    return (np.argmax(ys >= 0.632 * ys[-200:].mean()) + 1) * 0.001


def test_adrc_b0_is_one_over_step_tau_of_the_plant(fw, capsys):
    """The DLL holds the firmware b0 of adrc.c (5.85 vx/vy, 10.3 wz); the gap between b0 and 1/tau of
    the open-loop step of the default plant is printed, not asserted.
    Liam 03/12 at CODE local_e0f35cf9 (box choice, verbatim): "Giữ b0 cũ (Recommended)". Reason: S02 on
    the car ran with this b0, the same firmware as the simulation; the S04 sensitivity covers b0 +-30 %.
    Before 03/12 this test asserted b0 = 1/tau within 2 % (Liam 09/11); the plant refit of 03/12 (J by
    wheel, knee, u0 by direction) changes tau. Commands stay above the low-duty knee (vx 0.5 / 0.7,
    wz 2.0 / 3.0; Liam 03/12 "Cho sửa (Recommended)"): below it the step measures the dead zone."""
    p = fwsim.MecanumParams()
    fw.reset()
    assert fw.get_adrc(0)['b0'] == pytest.approx(5.85) and fw.get_adrc(2)['b0'] == pytest.approx(10.3)
    with capsys.disabled():
        for axis, adrc_axis, cmds in ((0, 0, ([0.5, 0, 0], [0.7, 0, 0])), (2, 2, ([0, 0, 2.0], [0, 0, 3.0]))):
            b0 = fw.get_adrc(adrc_axis)['b0']
            for v in cmds:
                inv_tau = 1.0 / _step_tau(p, v, axis)
                print(f'\n[b0] axis {axis} cmd {v}: 1/tau {inv_tau:.3f} 1/s, b0 {b0}, '
                      f'b0 vs 1/tau {100 * (b0 - inv_tau) / inv_tau:+.1f} %')


def test_adrc_no_steady_error(fw):
    """LADRC (body-velocity level, b0 from S01) removes the steady error PID leaves at low speed.
    Velocity loop alone: with the position loop the car catches up the lag of the start, so the
    velocity overshoots (0.145 m/s on a 0.1 m/s step, fwsim 04/11)."""
    # 03/12 (L194 follow-up): IDEAL plant, thresholds kept. Before: the default plant; with lxy_eff 0.23363 the firmware
    # (0.24) reads wz 2.7 % low, so the true wz settles at 1.027 > 1.0 +- 0.02 (recorded in test_adrc_real_plant_recorded).
    for v in (0.1, 0.3):
        log = fwsim.simulate(fw, const(vx=v), 4.0, ideal_params.ideal_params(), mode='ADRC',
                             fw_params=fwsim.vel_loop_only(fw))
        late = log['t'] > 3.0
        assert np.mean(log['v_true'][late, 0]) == pytest.approx(v, abs=0.005)
        assert np.max(log['v_true'][:, 0]) < 1.1 * v
    log = fwsim.simulate(fw, const(wz=1.0), 4.0, ideal_params.ideal_params(), mode='ADRC')
    assert np.mean(log['v_true'][log['t'] > 3.0, 2]) == pytest.approx(1.0, abs=0.02)


def test_forward_step_real_plant_recorded(fw):
    """Behaviour of the DEFAULT (measured) plant in the scenario of test_forward_step_moves_forward, printed; only
    wide checks: it moves forward and does not overshoot (0.5 sp < v <= sp), the encoder estimate still agrees with
    the plant on average (the firmware and the plant read the same wheels), and the sideways drift stays under
    0.1 (m/s, rad/s), a third of the setpoint: the real car's wheels disagree by up to a few % of the path at low
    speed (zero mode, XE_THAT 2026-11-21_run01 b5), so a drift of a few % of 0.3 is expected, a third is not.
    03/12: v 0.245, |vy, wz| max 0.0315."""
    log = fwsim.simulate(fw, const(vx=0.3), 4.0, fw_params=fwsim.vel_loop_only(fw))
    late = log['t'] > 3.0
    v = float(np.mean(log['v_true'][late, 0]))
    side = float(np.abs(log['v_true'][late, 1:]).max())
    dfw = float(np.mean(log['v_fw'][late, 0]) - v)
    print(f'real plant forward step 0.3: v {v:.4f} m/s, |vy, wz| max {side:.4f}, v_fw - v_true {dfw:+.5f}')
    assert 0.15 < v <= 0.3
    assert side < 0.1
    assert abs(dfw) < 0.005


def test_adrc_real_plant_recorded(fw):
    """DEFAULT plant in the scenario of test_adrc_no_steady_error, printed. The velocity loop closes on the encoders,
    so vx holds the setpoint (+- 0.005 as on the ideal plant); the true wz is the setpoint times 0.24 / lxy_eff
    (firmware kinematics 0.24, plant 0.23363: 1.0273), checked to 1 %. 03/12: wz 1.0272."""
    p = fwsim.MecanumParams()
    for v in (0.1, 0.3):
        log = fwsim.simulate(fw, const(vx=v), 4.0, mode='ADRC', fw_params=fwsim.vel_loop_only(fw))
        late = log['t'] > 3.0
        m = float(np.mean(log['v_true'][late, 0]))
        print(f'real plant ADRC vx {v}: mean {m:.4f}, peak / sp {np.max(log["v_true"][:, 0]) / v:.4f}')
        assert m == pytest.approx(v, abs=0.005)
    log = fwsim.simulate(fw, const(wz=1.0), 4.0, mode='ADRC')
    wz = float(np.mean(log['v_true'][log['t'] > 3.0, 2]))
    print(f'real plant ADRC wz 1.0: mean true wz {wz:.4f}, expected 0.24 / lxy_eff = {0.24 / p.lxy_eff:.4f}')
    assert wz == pytest.approx(0.24 / p.lxy_eff, rel=0.01)


def test_mode_switch(fw):
    a = fwsim.simulate(fw, const(vx=0.3), 1.0, mode='PID')
    b = fwsim.simulate(fw, const(vx=0.3), 1.0, mode='ADRC')
    assert fw.ctrl_mode == 'ADRC'
    assert not np.allclose(a['duty'], b['duty'])


def test_s02_metrics_robust_to_dropped_lines(fw, tmp_path):
    """Spec S02: PWM metrics come from the firmware's cumulative counters, so
    dropping log lines changes missing_pct but not pwm_tv / sat_pct."""
    import csv
    sys.path.insert(0, os.path.join(fwsim.HERE, '..', 'tools'))
    import s02_groupA_sim as g
    import s02_metrics
    from trajectory_pub import GROUP_A, get_body_velocity
    spec = GROUP_A['A-L2']
    log = fwsim.simulate(fw, lambda t: get_body_velocity(t, spec) if t < spec.duration else (0, 0, 0),
                         spec.duration + 1.0, mode='ADRC', params=_PerWheelParams())
    rows = list(g.log_rows(log))
    paths = []
    for name, keep in (('full', rows), ('drop', [r for i, r in enumerate(rows) if i % 7 != 3])):
        p = tmp_path / f'{name}.csv'
        with open(p, 'w', newline='') as f:
            w = csv.writer(f); w.writerow(g.COLUMNS); w.writerows(keep)
        paths.append(p)
    full, drop = (s02_metrics.compute(s02_metrics.load_log(p), 'A-L2') for p in paths)
    assert full['missing_pct'] == pytest.approx(0.0)
    assert drop['missing_pct'] == pytest.approx(100 / 7, abs=0.5)
    assert drop['pwm_tv'] == pytest.approx(full['pwm_tv'], rel=0.02)
    assert full['e_vx'] < 0.02
    # quantization floor: one count on one wheel in a 10 ms window
    assert full['step_e_vx'] == pytest.approx(0.0485 / 4 * 2 * np.pi / 1320 / 0.01)
    assert full['step_e_wz'] == pytest.approx(full['step_e_vx'] / 0.24)
    # straight line: vy error is quantization only, so it sits near the theoretical qrms
    assert 0.7 < full['e_vy'] / full['qrms_e_vy'] < 1.6
