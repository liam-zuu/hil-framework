"""fwsim.simulate(timing=...): replay of the HIL timing (fwsim/hil_timing.py, Liam 07/12/2026)."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import fwsim  # noqa: E402
import hil_timing  # noqa: E402

pytestmark = pytest.mark.skipif(not os.path.isfile(os.path.join(fwsim.HERE, 'build', 'fwsim.dll')),
                                reason='fwsim.dll not built')
IMU = dict(rate_hz=20.0, boot_reset=-1.0, noise='replay', noise_seed=1)


@pytest.fixture(scope='module')
def fw():
    return fwsim.FirmwareSim()


def sp(t):
    return (0.3, 0.0, 0.5) if t > 0.2 else (0.0, 0.0, 0.0)


def test_table_and_pick():
    runs, _ = hil_timing.load()
    assert set(runs) == {'O1-F02', 'O1-F05', 'O1-F08'}
    assert all(len(r) == 4 for r in runs.values())
    a, b = hil_timing.make({'seed': 1}, 0.8), hil_timing.make({'seed': 1}, 0.8)
    assert a.run == b.run and a.task == 'O1-F08'
    assert hil_timing.make({'run': a.run}, 0.8).ticks == a.ticks
    with pytest.raises(ValueError):
        hil_timing.make({'seed': 1}, 0.3)


def test_ticks_follow_the_trace(fw):
    tr = hil_timing.make({'seed': 1}, 0.8)
    log = fwsim.simulate(fw, sp, 3.0, fwsim.plant_params(fwsim.argparse.Namespace(ground='traction', mu=0.436)),
                         seed=1, mode='PID', imu=dict(IMU), timing=tr)
    ticks = sorted(k for k in tr.ticks if 0 < k <= 3000)
    assert np.array_equal(np.round(log['t'] * 1000).astype(int), ticks)
    assert np.any(np.abs(np.diff(log['t']) - 0.010) > 0.0005)          # irregular as on HIL


def test_report_age_and_lost_rv(fw):
    tr = hil_timing.make({'seed': 1}, 0.8)
    log = fwsim.simulate(fw, sp, 11.0, fwsim.plant_params(fwsim.argparse.Namespace(ground='traction', mu=0.436)),
                         seed=1, mode='PID', imu=dict(IMU), timing=tr)
    i = {n: j for j, n in enumerate(fwsim.IMU_COLS)}
    age_g = log['imu'][:, i['age_g_ms']]
    nominal = fwsim.simulate(fw, sp, 11.0, fwsim.plant_params(fwsim.argparse.Namespace(ground='traction', mu=0.436)),
                             seed=1, mode='PID', imu=dict(IMU))
    assert age_g[log['t'] > 1].mean() > nominal['imu'][nominal['t'] > 1, i['age_g_ms']].mean() + 3
    gyro_in = sum(1 for k in tr.gyro if k <= 11000)
    rv_in = sum(1 for k in tr.rv if k <= 11000)
    assert gyro_in >= rv_in


def test_trace_too_short(fw):
    tr = hil_timing.make({'seed': 1}, 0.8)
    with pytest.raises(ValueError):
        fwsim.simulate(fw, sp, tr.end_ms / 1000 + 1.0, seed=1, mode='PID', imu=dict(IMU), timing=tr)


def test_dict_refused(fw):
    with pytest.raises(ValueError):
        fwsim.simulate(fw, sp, 0.5, seed=1, mode='PID', imu=dict(IMU), timing={'seed': 1})
