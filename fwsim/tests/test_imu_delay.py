"""IMU delay of the plant (params imu_delay_ms, 07/12/2026; 05_DATA/results/PLANT_TRE_IMU/2026-12-07_run01 of the
thesis repo): an IMU report carries the body state imu_delay_ms before its time, in fwsim.simulate and on the HIL Pi
(hil_node._imu_sample), the same plant on both."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import fwsim  # noqa: E402
from params import MecanumParams, PARAMS  # noqa: E402

HAS_DLL = os.path.isfile(os.path.join(fwsim.HERE, 'build', 'fwsim.dll'))


def test_default_is_the_measured_26_ms():
    assert MecanumParams().imu_delay_ms == 26 and PARAMS.imu_delay_ms == 26


def _turn(t):
    return (0.0, 0.0, 0.8 if 0.5 <= t < 2.5 else 0.0)


def _run(fw, d):
    p = MecanumParams()
    p.imu_delay_ms = d
    seen = []

    def hook(t, kind, v):
        if kind == 'gyro':
            seen.append((t, v))
        return v
    log = fwsim.simulate(fw, _turn, 3.0, p, seed=0, mode='PID', imu=dict(rate_hz=20.0, hook=hook))
    return log, seen


@pytest.mark.skipif(not HAS_DLL, reason='fwsim.dll not built')
@pytest.mark.parametrize('d', [0, 20, 30])
def test_gyro_report_is_the_body_rate_d_ms_back(d):
    """Noise off: the gyro of a report at t equals the true body wz at the tick t - d (ticks every 10 ms)."""
    fw = fwsim.FirmwareSim()
    log, seen = _run(fw, d)
    t = np.round(np.asarray(log['t']) * 1000).astype(int)
    wz = np.asarray(log['v_true'])[:, 2]
    at = {int(k): float(w) for k, w in zip(t, wz)}
    n = 0
    for ts, g in seen:
        k = int(round(ts * 1000)) - d
        if k in at and k > 0:
            assert g == pytest.approx(at[k], abs=1e-12), (ts, d)
            n += 1
    assert n >= 40


@pytest.mark.skipif(not HAS_DLL, reason='fwsim.dll not built')
def test_delay_changes_the_closed_loop_and_zero_is_off():
    fw = fwsim.FirmwareSim()
    a, _ = _run(fw, 0)
    b, _ = _run(fw, 0)
    c, _ = _run(fw, 26)
    assert np.array_equal(np.asarray(a['duty']), np.asarray(b['duty']))
    assert not np.array_equal(np.asarray(a['duty']), np.asarray(c['duty']))
