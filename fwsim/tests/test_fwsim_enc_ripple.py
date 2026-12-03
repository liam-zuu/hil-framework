"""fwsim with the replayed encoder ripple (enc_ripple.EncoderRipple): the travel-indexed
offset added to the continuous wheel angle before the count quantization; off = the
behaviour before. Count bound uses range(e) (the offset is e - e[start], so its largest
magnitude is max(e) - min(e), which can exceed max|e|)."""
import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import fwsim  # noqa: E402
from enc_ripple import EncoderRipple, load_ripple_replay, DEFAULT  # noqa: E402

pytestmark = pytest.mark.skipif(not os.path.isfile(os.path.join(fwsim.HERE, 'build', 'fwsim.dll')),
                                reason='fwsim.dll not built')


@pytest.fixture(scope='module')
def fw():
    return fwsim.FirmwareSim()


def const(vx=0.0, vy=0.0, wz=0.0):
    return lambda t: (vx, vy, wz)


def _sha():
    return hashlib.sha256(open(DEFAULT, 'rb').read().replace(b'\r\n', b'\n')).hexdigest()


def _same_arrays(a, b):
    assert set(a) == set(b)
    for k in a:
        if k == 'enc_ripple':
            assert a[k] == b[k]
        else:
            assert np.array_equal(a[k], b[k]), k


def test_off_is_the_old_behaviour(fw):
    a = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID')
    b = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', enc_ripple=None)
    ns = argparse.Namespace(ground=None, mu=None, enc_ripple='off', enc_ripple_seed=0)
    c = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', params=fwsim.plant_params(ns))
    for log in (a, b, c):
        assert 'enc_ripple' not in log                      # the log holds arrays only, on or off
    on = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', enc_ripple={'seed': 0})
    assert 'enc_ripple' not in on and set(on) == set(a)
    assert not np.array_equal(on['count'], a['count'])
    _same_arrays(a, b)
    _same_arrays(a, c)


def test_on_reproducible_and_meta(fw):
    a = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', enc_ripple={'seed': 5})
    b = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', enc_ripple={'seed': 5})
    _same_arrays(a, b)
    e = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', enc_ripple={'seed': 6})
    assert not np.array_equal(a['count'], e['count'])       # the seed picks the start rows
    p = fwsim.MecanumParams()
    p.enc_ripple = {'seed': 5}
    c = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', params=p)
    _same_arrays(a, c)                                     # params path = argument path
    d = fwsim.simulate(fw, const(vx=0.3), 2.0, seed=0, mode='PID', enc_ripple=EncoderRipple(5))
    _same_arrays(a, d)                                     # an EncoderRipple is used as is


def _profile_step(state):
    """Deterministic plant_step replacement: wheel speeds follow a fixed profile
    (sign changes included) whatever the duty, so on/off runs share the trajectory."""
    def step(x, duty, p, dt, rng):
        t = state['k'] * dt
        state['k'] += 1
        x = np.asarray(x, dtype=float).copy()
        x[6:10] = [30 * np.sin(2 * np.pi * 1.7 * t), -25 * np.sin(2 * np.pi * 1.1 * t + 0.5),
                   28 * np.sin(2 * np.pi * 0.9 * t + 1.0), -20 * np.sin(2 * np.pi * 1.3 * t + 2.0)]
        return x
    return step


def test_count_bound(fw, monkeypatch):
    """Closed loop would let the trajectories diverge, so the plant is pinned to a fixed
    wheel-speed profile: |count_on - count_off| <= ceil(range(e)) + 1 on every tick."""
    monkeypatch.setattr(fwsim, 'plant_step', _profile_step({'k': 0}))
    off = fwsim.simulate(fw, const(vx=0.3), 3.0, seed=0, mode='PID')
    state = {'k': 0}
    monkeypatch.setattr(fwsim, 'plant_step', _profile_step(state))
    on = fwsim.simulate(fw, const(vx=0.3), 3.0, seed=0, mode='PID', enc_ripple={'seed': 9})
    e = load_ripple_replay().e
    bound = math.ceil(float(e.max() - e.min())) + 1        # |offset| <= range(e)
    d = np.abs(on['count'] - off['count'])
    assert d.max() <= bound
    assert np.any(d > 0)


def test_standstill_counts_equal(fw):
    """Setpoint 0, motor off: the wheels never turn, the offset stays 0."""
    off = fwsim.simulate(fw, const(), 2.0, seed=0, mode='PID', motor_on=False)
    on = fwsim.simulate(fw, const(), 2.0, seed=0, mode='PID', motor_on=False,
                        enc_ripple={'seed': 4})
    assert np.array_equal(on['count'], off['count'])
    assert np.all(off['count'] == 0)


def test_bad_enc_ripple_refused(fw):
    with pytest.raises(ValueError):
        fwsim.simulate(fw, const(), 0.5, seed=0, mode='PID', enc_ripple='replay')
    p = fwsim.MecanumParams()
    p.enc_ripple = 'replay'
    with pytest.raises(ValueError):
        fwsim.simulate(fw, const(), 0.5, seed=0, mode='PID', params=p)


def test_plant_params_and_plant_meta():
    ap = argparse.ArgumentParser()
    fwsim.add_plant_imu_args(ap)
    a = ap.parse_args(['--enc-ripple', 'replay', '--enc-ripple-seed', '7'])
    params = fwsim.plant_params(a)
    assert params.enc_ripple == {'seed': 7}
    m = json.loads(fwsim.plant_meta(params))
    assert m['enc_ripple']['seed'] == 7 and m['enc_ripple']['file_sha256'] == _sha()
    # EncoderRipple instance on params: described as is
    m2 = json.loads(fwsim.plant_meta(fwsim.plant_params(a)))
    p_inst = fwsim.MecanumParams()
    p_inst.enc_ripple = EncoderRipple(7)
    assert json.loads(fwsim.plant_meta(p_inst))['enc_ripple'] == m2['enc_ripple']
    # off: plant_meta as before (bare MecanumParams, no attribute)
    base = fwsim.plant_meta(fwsim.MecanumParams())
    assert 'enc_ripple' not in json.loads(base)
    assert fwsim.plant_meta(fwsim.plant_params(ap.parse_args(['--enc-ripple', 'off']))) == base


def test_default_on_seed_rule():
    """Liam 03/12 (L186, via CODE): the ripple is part of the plant, ON by default, also on the
    Namespace(ground=, mu=) path of s03_doe.py / s04_ga.py / o1_feas_search.py; seed None = the
    run seed of simulate(). --enc-ripple-seed only forces another one."""
    ap = argparse.ArgumentParser()
    fwsim.add_plant_imu_args(ap)
    for p in (fwsim.plant_params(ap.parse_args([])),
              fwsim.plant_params(argparse.Namespace(ground='traction', mu=0.5)),
              fwsim.plant_params(argparse.Namespace(ground=None, mu=None))):
        assert p.enc_ripple == {'seed': None}
        m = json.loads(fwsim.plant_meta(p))['enc_ripple']
        assert m['file_sha256'] == _sha() and m['seed'] == 'run seed (simulate seed=)'
    with pytest.raises(ValueError):
        fwsim.plant_params(argparse.Namespace(ground=None, mu=None, enc_ripple='on'))


def test_default_seed_is_run_seed(fw):
    for s in (1, 3):
        p = fwsim.plant_params(argparse.Namespace(ground='traction', mu=0.5))
        a = fwsim.simulate(fw, const(vx=0.3), 1.0, params=p, seed=s, mode='PID')
        b = fwsim.simulate(fw, const(vx=0.3), 1.0, params=fwsim.plant_params(
            argparse.Namespace(ground='traction', mu=0.5)), seed=s, mode='PID', enc_ripple={'seed': s})
        _same_arrays(a, b)                                  # ripple seed = run seed s
        o = fwsim.simulate(fw, const(vx=0.3), 1.0, params=fwsim.plant_params(
            argparse.Namespace(ground='traction', mu=0.5)), seed=s, mode='PID', enc_ripple={'seed': s + 10})
        assert not np.array_equal(a['count'], o['count'])
    # forced seed overrides the run seed
    ap = argparse.ArgumentParser()
    fwsim.add_plant_imu_args(ap)
    pf = fwsim.plant_params(ap.parse_args(['--enc-ripple-seed', '11']))
    c = fwsim.simulate(fw, const(vx=0.3), 1.0, params=pf, seed=3, mode='PID')
    d = fwsim.simulate(fw, const(vx=0.3), 1.0, params=fwsim.plant_params(ap.parse_args(['--enc-ripple', 'off'])),
                       seed=3, mode='PID', enc_ripple={'seed': 11})
    _same_arrays(c, d)
