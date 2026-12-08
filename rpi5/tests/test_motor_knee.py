"""Low-duty knee and direction dead zone of the 'dc' model (since 03/12).
Checks the implementation (effective_duty, _ueff_scalar, both wheel steps), not the fit."""
import numpy as np

import plant_step as ps
from params import MecanumParams


def lifted(pol=None):
    p = MecanumParams()
    if pol is not None:
        p.motor_polarity = np.full(4, float(pol))
    p.update_physical(wheels_lifted=True)
    return p


def test_above_knee_is_the_old_map():
    p = MecanumParams()
    for a in (float(np.max(p.motor_knee_u)), 0.4, 0.6, 1.0):   # at or above every wheel's knee (RR 0.30)
        for s in (1.0, -1.0):
            u = np.full(4, s * a)
            old = np.sign(u) * np.maximum(np.abs(u) - p.motor_u0, 0.0)
            assert np.array_equal(ps.effective_duty(u, p), old)


def test_knee_continuous_and_zero_below_dead_zone():
    p = MecanumParams()
    ak = p.motor_knee_u
    for s, uz in ((1.0, p.motor_uz_pos), (-1.0, p.motor_uz_neg)):
        cmd = s * np.ones(4)                     # command sign before polarity
        u = lambda a: cmd * a * p.motor_polarity  # noqa: E731  (after polarity)
        below = np.abs(ps.effective_duty(u(ak - 1e-9), p))
        assert np.allclose(below, ak - p.motor_u0, atol=1e-6)
        assert np.all(ps.effective_duty(u(np.maximum(uz, 0.0)), p) == 0.0)
        mid = np.abs(ps.effective_duty(u((uz + ak) / 2), p))
        assert np.allclose(mid, (ak - p.motor_u0) / 2)


def test_direction_follows_command_before_polarity():
    p = MecanumParams()                          # motor_polarity -1
    a = 0.15
    pos = np.abs(ps.effective_duty(np.full(4, a) * p.motor_polarity, p))     # command +a
    neg = np.abs(ps.effective_duty(-np.full(4, a) * p.motor_polarity, p))    # command -a
    ak, u0 = p.motor_knee_u, p.motor_u0
    exp = lambda uz: np.maximum((ak - u0) * (a - uz) / (ak - uz), 0.0)       # noqa: E731
    assert np.allclose(pos, exp(p.motor_uz_pos)) and np.allclose(neg, exp(p.motor_uz_neg))
    assert not np.allclose(pos, neg)


def test_scalar_matches_vector():
    for pol in (1.0, -1.0):
        p = lifted(pol)
        for a in np.linspace(-1.0, 1.0, 801):
            u = np.full(4, a)
            vec = ps.effective_duty(u, p)
            sca = [ps._ueff_scalar(a, pol, p.motor_u0[i], p.motor_knee_u[i], p.motor_uz_pos[i], p.motor_uz_neg[i])
                   for i in range(4)]
            assert np.allclose(vec, sca, rtol=0, atol=1e-15)


def test_lifted_steady_speed_in_knee_matches_closed_form():
    p = lifted()                                 # polarity -1, as the S01 replay
    rng = np.random.default_rng(0)
    for cmd in (0.15, -0.15, 0.2, -0.2):
        x = np.zeros(10)
        for _ in range(3000):
            x = ps.plant_step(x, np.full(4, cmd), p, 0.001, rng)
        u = np.full(4, cmd) * p.motor_polarity
        tm0 = np.abs(ps.motor_torque(u, np.zeros(4), p))
        k_r = p.motor_K / p.motor_R
        w = (k_r * p.V_batt * np.abs(ps.effective_duty(u, p)) - p.motor_Tc) / (p.motor_b + k_r * p.motor_K)
        exp = np.where(tm0 > p.motor_Ts, np.maximum(w, 0.0), 0.0)
        assert np.allclose(np.abs(x[6:10]), exp, rtol=1e-3, atol=1e-6)
