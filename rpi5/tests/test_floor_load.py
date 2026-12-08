"""Floor load (params.floor_Tc, floor_b; plant_step._traction_step), 03/12/2026, PLANT_TRUOT_CHEO.

Checks the implementation, not the fit (the fit and its out-of-sample check are in
05_DATA/results/PLANT_TRUOT_CHEO/2026-12-03_run01):
- wheels lifted (S01 bench, the block table) and ground_model 'rigid' are bit-identical with and without the floor load;
- floor load zero is bit-identical to the plant without the floor_* attributes (the plant before 03/12);
- on the floor, straight driving with four equal wheels settles at the steady speed of the formula with the floor terms;
- the floor Coulomb term holds a wheel at rest below Ts + floor_Tc on the floor, not lifted.
"""
import numpy as np
import pytest

from params import MecanumParams
from plant_step import plant_step

DT = 0.001
U = np.array([0.35, -0.42, 0.28, -0.31])     # duty before polarity, four different wheels


def _run(p, u, n=600, x0=None):
    rng = np.random.default_rng(0)
    x = np.zeros(10) if x0 is None else np.array(x0, float)
    xs = []
    for k in range(n):
        x = plant_step(x, u if k < n // 2 else 0.4 * u, p, DT, rng)
        xs.append(x)
    return np.array(xs)


def _no_floor(p):
    del p.floor_Tc
    del p.floor_b
    return p


def test_defaults_valid():
    p = MecanumParams()
    for k in ('floor_Tc', 'floor_b'):
        v = np.asarray(getattr(p, k), float)
        assert v.shape == (4,)
        assert np.all(v >= 0.0)
    assert np.any(np.asarray(p.floor_Tc) > 0.0)


@pytest.mark.parametrize('model', ['lifted', 'rigid'])
def test_lifted_and_rigid_unchanged(model):
    a, b = MecanumParams(), _no_floor(MecanumParams())
    for p in (a, b):
        if model == 'lifted':
            p.wheels_lifted = True
            p._compute_kinematics()
        else:
            p.ground_model = 'rigid'
    x0 = np.zeros(10)
    x0[6:10] = [3.0, -2.0, 0.5, 0.0]
    np.testing.assert_array_equal(_run(a, U, x0=x0), _run(b, U, x0=x0))


def test_zero_floor_is_the_old_plant():
    a, b = MecanumParams(), _no_floor(MecanumParams())
    a.floor_Tc = np.zeros(4)
    a.floor_b = np.zeros(4)
    x0 = np.zeros(10)
    x0[6:10] = [3.0, -2.0, 0.5, 0.0]
    np.testing.assert_array_equal(_run(a, U, x0=x0), _run(b, U, x0=x0))


def test_floor_changes_traction():
    a, b = MecanumParams(), _no_floor(MecanumParams())
    assert not np.array_equal(_run(a, U), _run(b, U))


def _sym(p):
    """Four identical wheels (FL values) so straight driving needs no fight torque."""
    for k in ('motor_K', 'motor_R', 'motor_u0', 'motor_Tc', 'motor_Ts', 'motor_knee_u', 'motor_uz_pos',
              'motor_uz_neg', 'motor_b', 'J_wheels', 'floor_Tc', 'floor_b'):
        v = np.asarray(getattr(p, k), float)
        setattr(p, k, np.full(4, v[0]))
    p._compute_kinematics()
    return p


@pytest.mark.parametrize('duty', [0.3, 0.6])
def test_floor_steady_speed_formula(duty):
    p = _sym(MecanumParams())
    u = np.full(4, duty)
    rng = np.random.default_rng(0)
    x = np.zeros(10)
    for _ in range(4000):
        x = plant_step(x, u, p, DT, rng)
    w = x[6:10]
    ui = duty * p.motor_polarity[0]
    a = abs(ui)
    assert a >= p.motor_knee_u[0]
    ue = a - p.motor_u0[0]
    kr = p.motor_K[0] / p.motor_R[0]
    w_ss = (kr * p.V_batt * ue - p.motor_Tc[0] - p.floor_Tc[0]) / (kr * p.motor_K[0] + p.motor_b[0] + p.floor_b[0])
    assert np.all(np.abs(np.abs(w) - w_ss) < 1e-3 * w_ss), (w, w_ss)
    assert abs(x[5]) < 1e-9 and abs(x[4]) < 1e-6           # straight: no yaw, no side speed


def test_floor_coulomb_holds_at_rest():
    """Drive torque between Ts and Ts + floor_Tc: the wheel starts lifted, not on the floor (body at rest)."""
    def lin(p):                       # no knee in the way: u_eff = |u| - u0 from just above u0
        p = _sym(p)
        p.motor_uz_pos = p.motor_u0 + 0.001
        p.motor_uz_neg = p.motor_u0 + 0.001
        p.motor_knee_u = p.motor_u0 + 0.005
        return p
    p_floor = lin(MecanumParams())
    kr = p_floor.motor_K[0] / p_floor.motor_R[0]
    target = p_floor.motor_Ts[0] + 0.5 * p_floor.floor_Tc[0]          # wanted motor torque at rest
    duty = target / (kr * p_floor.V_batt) + p_floor.motor_u0[0]
    assert duty >= p_floor.motor_knee_u[0]
    u = np.full(4, duty * p_floor.motor_polarity[0])
    rng = np.random.default_rng(0)
    x = np.zeros(10)
    for _ in range(200):
        x = plant_step(x, u, p_floor, DT, rng)
    assert np.all(x[6:10] == 0.0) and np.all(x[3:6] == 0.0)
    p_l = lin(MecanumParams())
    p_l.wheels_lifted = True
    p_l._compute_kinematics()
    x = np.zeros(10)
    for _ in range(200):
        x = plant_step(x, u, p_l, DT, rng)
    assert np.all(np.abs(x[6:10]) > 0.0)
