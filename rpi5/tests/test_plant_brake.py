"""Static brake at duty 0 (plant_step.brake_torque, params motor_brake_B / motor_brake_c; 03/12).

Checks: (1) duty != 0 is untouched by the brake parameters (drive tau / G unchanged);
(2) duty 0 on a lifted wheel follows -Bb w / (1 + cb |w|) - b w - Tc sign w over J;
(3) without the brake parameters the plant falls back to -K^2/R w (the plant before 03/12);
(4) _traction_step uses the same brake law as _dc_wheel_step (mu_hd = 0: no ground coupling);
(5) EN = 0 (motor_enable 0) is still a free coast, no brake torque.
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from params import MecanumParams          # noqa: E402
from plant_step import plant_step, brake_torque, _traction_step   # noqa: E402

W0 = np.array([20.0, -15.0, 10.0, -25.0])


def _lifted(brake=True):
    p = MecanumParams()
    if not brake:
        del p.motor_brake_B, p.motor_brake_c
    p.update_physical(wheels_lifted=True)
    return p


def _x(w):
    x = np.zeros(10)
    x[6:10] = w
    return x


def test_brake_params_present_and_stronger_than_drive_damping():
    p = MecanumParams()
    assert p.motor_brake_B.shape == (4,) and p.motor_brake_c.shape == (4,)
    # S01 run01: FL, FR, RL brake decays faster than the drive-mode damping K^2/R. RR (fit on run02, after
    # lubrication, L188) came out at 0.95 x K^2/R with cb 0: only positive is required there (03/12, run02 fit).
    assert np.all(p.motor_brake_B[:3] > (p.motor_K ** 2 / p.motor_R)[:3])
    assert p.motor_brake_B[3] > 0
    assert np.all(p.motor_brake_c >= 0)


def test_nonzero_duty_unchanged_by_brake_params():
    u = np.array([0.4, -0.3, 0.05, -0.8])
    a = plant_step(_x(W0), u, _lifted(True))
    b = plant_step(_x(W0), u, _lifted(False))
    assert np.array_equal(a, b)


def test_zero_duty_follows_brake_law():
    p = _lifted(True)
    x1 = plant_step(_x(W0), np.zeros(4), p, 0.001)
    tb = -p.motor_brake_B * W0 / (1 + p.motor_brake_c * np.abs(W0))
    expect = W0 + 0.001 * (tb - p.motor_b * W0 - p.motor_Tc * np.sign(W0)) / p.J_wheels
    assert x1[6:10] == pytest.approx(expect, rel=1e-12)


def test_fallback_without_brake_params_is_drive_damping():
    p = _lifted(False)
    assert brake_torque(W0, p) == pytest.approx(-p.motor_K ** 2 / p.motor_R * W0, rel=1e-12)
    x1 = plant_step(_x(W0), np.zeros(4), p, 0.001)
    tm = -p.motor_K ** 2 / p.motor_R * W0
    expect = W0 + 0.001 * (tm - p.motor_b * W0 - p.motor_Tc * np.sign(W0)) / p.J_wheels
    assert x1[6:10] == pytest.approx(expect, rel=1e-12)


def test_traction_step_brake_matches_dc_step():
    p = MecanumParams()
    p.mu_hd = np.zeros(4)           # no traction torque: the wheels see motor and friction only
    p.slip_nsub = 1
    # Floor load off (03/12, feat/plant-truot-cheo): it is 'traction'-only by design (absent lifted), and this test
    # compares the brake arithmetic of the two branches. Before: no such lines (no floor load existed).
    p.floor_Tc = np.zeros(4)
    p.floor_b = np.zeros(4)
    lifted = _lifted(True)
    u = np.array([0.0, 0.0, 0.0, 0.5])
    xt = _traction_step(_x(W0), u, p, 0.001)
    xd = plant_step(_x(W0), u, lifted, 0.001)
    assert xt[6:10] == pytest.approx(xd[6:10], rel=1e-12)


def test_motor_enable_zero_is_free_coast():
    p = _lifted(True)
    p.motor_enable = 0.0
    x1 = plant_step(_x(W0), np.zeros(4), p, 0.001)
    expect = W0 + 0.001 * (-p.motor_b * W0 - p.motor_Tc * np.sign(W0)) / p.J_wheels
    assert x1[6:10] == pytest.approx(expect, rel=1e-12)
