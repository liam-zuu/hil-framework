"""HIL Pi side of the plant IMU delay (params imu_delay_ms, 07/12/2026): hil_node._imu_sample makes the IMU sample
from the plant state imu_delay_ms frames back, as fwsim.simulate does; the manifest records the delay."""
import pytest

from params import PARAMS
from mecanum_plant import MecanumPlant
from hil_node import HILNode, HILConfig
from imu_model import imu_from_plant


def _node(d):
    node = HILNode(MecanumPlant(PARAMS, dt=0.001), config=HILConfig(simulate_hw=True, max_steps=10, period_us=1_000))
    node._imu_delay_ms = d
    return node


def _states(n):
    # body wz (index 5) and yaw (index 2) change every frame so that each frame's sample is distinct
    return [[0.0, 0.0, 0.001 * k, 0.0, 0.0, 0.01 * k, 0.0, 0.0, 0.0, 0.0] for k in range(n)]


@pytest.mark.parametrize('d', [0, 1, 26])
def test_sample_is_d_frames_back(d):
    node = _node(d)
    st = _states(60)
    got = [node._imu_sample(s)[0] for s in st]
    dt = 1e-3
    for k in range(d + 1, 60):
        want = imu_from_plant(st[k - d], st[k - d - 1], dt, PARAMS.g)
        assert got[k] == pytest.approx(want, abs=1e-12), (k, d)


def test_default_delay_from_params():
    node = HILNode(MecanumPlant(PARAMS, dt=0.001), config=HILConfig(simulate_hw=True, max_steps=10, period_us=1_000))
    assert node._imu_delay_ms == PARAMS.imu_delay_ms == 26
