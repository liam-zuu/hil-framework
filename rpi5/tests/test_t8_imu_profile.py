"""t8_imu_profile.py (S06 T8 type I IMU ramps) and --imu-profile t8 through HILNode / run_hil.py (CODE_S06 04/12).
The HILNode and run_hil tests fail on hil 1be8624: 't8' was not a profile there (no IMU sent, manifest 'none',
argparse refuses the choice)."""
import json
import math
import multiprocessing as mp

import numpy as np
import pytest

import t8_imu_profile as p
from hil_node import HILConfig, HILNode
from plant_interface import MockPlant
from protocol import decode_imu, IMU_RANGES


def test_each_segment_is_strictly_monotonic_in_wz_and_ax():
    for n in range(3):
        ts = np.arange(n * p.SEG_S, (n + 1) * p.SEG_S, 0.001)
        s = np.array([p.sample(t) for t in ts])
        sign = 1 if n % 2 == 0 else -1
        assert np.all(sign * np.diff(s[:, 0]) > 0) and np.all(sign * np.diff(s[:, 1]) > 0)
        assert abs(abs(s[0, 0]) - p.WZ_PEAK) < 1e-9 and abs(abs(s[0, 1]) - p.AX_PEAK) < 1e-9


def test_rates_and_ranges():
    assert p.WZ_PEAK == 15.0 and p.AX_PEAK == 6.0
    a, b = p.sample(10.0), p.sample(11.0)
    assert abs((b[0] - a[0]) - p.WZ_RATE) < 1e-9 and abs((b[1] - a[1]) - p.AX_RATE) < 1e-9
    ts = np.arange(0, 3 * p.SEG_S, 0.01)
    s = np.array([p.sample(t) for t in ts])
    assert np.all(np.abs(s[:, 0]) <= p.WZ_PEAK + 1e-9) and p.WZ_PEAK < IMU_RANGES[0]
    assert np.all(np.abs(s[:, 1]) <= p.AX_PEAK + 1e-9) and p.AX_PEAK < IMU_RANGES[1]
    assert np.all(s[:, 2] == 0.0) and np.all(s[:, 3] == p.AZ)


def test_continuous_at_the_turns():
    for n in range(1, 4):
        t = n * p.SEG_S
        a, b = p.sample(t - 1e-6), p.sample(t)
        assert abs(a[0] - b[0]) < 1e-5 and abs(a[1] - b[1]) < 1e-5
        assert abs(((b[4] - a[4] + math.pi) % (2 * math.pi)) - math.pi) < p.WZ_PEAK * 1e-6 + 1e-9   # wz dt


def test_yaw_is_the_integral_of_wz():
    ts = np.arange(0, 2.5 * p.SEG_S, 0.001)
    s = np.array([p.sample(t) for t in ts])
    dyaw = np.array([(b - a + math.pi) % (2 * math.pi) - math.pi for a, b in zip(s[:-1, 4], s[1:, 4])])
    assert np.allclose(dyaw, 0.5 * (s[:-1, 0] + s[1:, 0]) * 0.001, atol=1e-9)
    assert np.all(np.abs(s[:, 4]) <= math.pi)


def test_hil_node_sends_the_t8_profile(tmp_path):
    log = str(tmp_path / 'f.npz')
    cfg = HILConfig(simulate_hw=True, max_steps=3000, period_us=1_000, imu_profile='t8', frame_log=log)
    HILNode(MockPlant(), config=cfg, shared_state=mp.Array('d', 10)).run()
    z = np.load(log)
    for k in (0, 1500, 2999):
        got = decode_imu(bytes(z['mosi'][k]))[:5]
        want = p.sample(k * 0.001)
        for g, w, rng in zip(got, want, IMU_RANGES):
            assert abs(g - w) <= rng / 32767 / 2 + 1e-12, (k, got, want)
    assert json.loads(str(z['manifest']))['imu_source'] == 't8'


def test_run_hil_accepts_imu_profile_t8(monkeypatch):
    import run_hil
    monkeypatch.setattr('sys.argv', ['run_hil.py', '--imu-profile', 't8'])
    assert run_hil._parse_args().imu_profile == 't8'
