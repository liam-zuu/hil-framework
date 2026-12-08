"""Plant part 4 (Liam 03/12 at THESIS "kêu nó làm đi"): gyro z noise with the motors turning on the
A-K tests (rpi5/imu_model_motor.py, fwsim/s02_groupA_sim.py --imu-motor-noise).

Checks: (1) the part-4 commits (300a118, bb00699) touch none of the locked sources of fwsim/s04_ga.py
(S03 <-> S04 fingerprint), the s03_* files, fwsim.py, imu_model.py, plant_step.py, params.py,
imu_noise_replay_*.csv (their own diffs, so the check still holds on the merge with the new plant);
(2) MotorImuNoise is ImuNoise outside the motors-turning stretches and changes only gz inside;
(3) motor_intervals follows |setpoint| > 0 on the 50 Hz grid plus the tail; (4) the replay file
holds only the CAR_LIFTED sources of 10, 14, 23/11 (no K session, no derived cut); (5) with the DLL,
the flag off and a MotorImuNoise without stretches give the old run bit for bit.
Run: python -m pytest fwsim/tests/test_imu_motor_noise.py"""
import glob
import json
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..'))
import fwsim  # noqa: E402
import s02_groupA_sim as s02  # noqa: E402
from imu_model import ImuNoise  # noqa: E402
from imu_model_motor import MotorImuNoise, load_motor_replay, motor_intervals  # noqa: E402

PART4_COMMITS = ('300a118', 'bb00699')        # feat/plant-imu-motor, from int/h7v6-rs4 72b19fe
PART4_FILES = {'tools/imu_noise_motor.py', 'rpi5/data/imu_noise_motor_replay_20hz.csv', 'rpi5/imu_model_motor.py',
               'fwsim/s02_groupA_sim.py', 'fwsim/tests/test_imu_motor_noise.py'}
HAVE_DLL = os.path.isfile(os.path.join(fwsim.HERE, 'build', 'fwsim.dll'))


def _git(*args):
    return subprocess.run(['git', '-C', REPO, *args], capture_output=True, text=True, timeout=30)


def _locked_files():
    import s04_ga
    names = set(s04_ga.LOCKED_SOURCES) | {'rpi5/plant_step.py', 'rpi5/params.py', 'fwsim/s04_ga.py',
                                          'fwsim/fwsim.py', 'rpi5/imu_model.py'}
    names |= {os.path.relpath(p, REPO).replace(os.sep, '/') for p in glob.glob(os.path.join(REPO, 'fwsim', 's03_*'))}
    names |= {os.path.relpath(p, REPO).replace(os.sep, '/')
              for p in glob.glob(os.path.join(REPO, 'rpi5', 'data', 'imu_noise_replay_*.csv'))}
    return sorted(names)


@pytest.mark.parametrize('commit', PART4_COMMITS)
def test_part4_commits_touch_no_locked_file(commit):
    """The part-4 commits change only their own files, none of the locked ones. Checked on the commits'
    own diffs (commit^..commit), not against fixed blobs: the plant batch merged with part 4 (GON, CHIEU,
    HAM) changes fwsim.py, plant_step.py, params.py on purpose (CODE 03/12). Evidence of the first form
    (every locked blob equal to 72b19fe on bb00699, pytest exit 0): commit message of this test's change."""
    if _git('cat-file', '-e', commit + '^{commit}').returncode != 0:
        pytest.skip(f'{commit} not in this clone')
    r = _git('diff', '--name-only', f'{commit}^', commit)
    assert r.returncode == 0, r.stderr
    touched = set(r.stdout.split())
    assert touched and touched <= PART4_FILES, sorted(touched - PART4_FILES)
    locked = set(_locked_files())
    assert 'rpi5/imu_model.py' in locked and 'fwsim/fwsim.py' in locked and len(locked) > 20
    assert touched.isdisjoint(locked)


def _intervals_ok(iv):
    return all(a < b for a, b in iv) and all(iv[i][1] < iv[i + 1][0] for i in range(len(iv) - 1))


def test_motor_intervals_follow_the_setpoint_plus_tail():
    sp = lambda t: (0.3, 0.0, 0.0) if 3.0 <= t < 6.0 else ((0.0, 0.0, -0.5) if 6.5 <= t < 7.0 else (0.0, 0.0, 0.0))  # noqa: E731
    iv = motor_intervals(sp, 10.0, 1.0)
    assert iv == [(3.0, 8.0)]                       # 3..6 (+1 s) and 6.5..7 (+1 s) merge
    iv2 = motor_intervals(sp, 10.0, 0.2)
    assert iv2 == [(3.0, 6.2), (6.5, 7.2)] and _intervals_ok(iv2)
    assert motor_intervals(lambda t: (0.0, 0.0, 0.0), 5.0, 1.0) == []


def test_outside_the_stretches_it_is_the_static_replay_and_inside_only_gz_changes():
    m = MotorImuNoise(20.0, 3, [(1.0, 2.0)])
    s = ImuNoise(20.0, 3)
    sample = (0.1234, 0.5, -0.2, 9.81, 0.3)
    n_diff = 0
    for k in range(80):                             # 0..4 s, one report each 50 ms
        t_us = k * 50000
        a, b = m.apply(sample, t_us), s.apply(sample, t_us)
        if 1.0e6 <= t_us < 2.0e6:
            assert a[1:] == b[1:]                   # yaw, accel from ImuNoise
            k_gz = m.replay['k_gz'][m.row(t_us)]
            assert a[0] == pytest.approx(round(0.1234 / 2 ** -9) * 2 ** -9 + k_gz * 2 ** -9, abs=1e-12)
            n_diff += a[0] != b[0]
        else:
            assert a == b
    assert n_diff > 5                                # the replay is not all zero there
    assert MotorImuNoise(20.0, 3, [(1.0, 2.0)]).apply(sample, 1_500_000) == m.apply(sample, 1_500_000)
    assert m.start != MotorImuNoise(20.0, 4, []).start or m.static.start != ImuNoise(20.0, 4).start


def test_only_20_hz_and_describe_is_json():
    with pytest.raises(ValueError):
        MotorImuNoise(100.0, 1, [])
    d = MotorImuNoise(20.0, 2, [(3.0, 8.5)]).describe()
    json.dumps(d)
    assert d['motor']['intervals_s'] == [[3.0, 8.5]] and d['static']['seed'] == 2


def test_replay_file_sources():
    r = load_motor_replay()
    h = r['header']
    srcs = [v for k, v in h.items() if k.startswith('source_')]
    assert int(h['n_sources']) == len(srcs) == 32 and int(h['n']) == len(r['k_gz'])
    assert all('CAR_LIFTED/2026-11-10_run01' in s or 'CAR_LIFTED/2026-11-14_run01' in s
               or 'CAR_LIFTED/2026-11-23_run01' in s for s in srcs)
    assert not any('2026-12-01' in s or 'sau_boot' in s for s in srcs)
    assert sum(int(s.split('rows=')[1].split()[0]) for s in srcs) == len(r['k_gz'])
    assert 0.0021 < float(np.std(r['k_gz'] * 2.0 ** -9)) < 0.0030


def test_s02_meta_and_wrapper():
    assert s02.motor_meta({}, False) is None
    imu = dict(rate_hz=20.0, boot_reset=-1.0, noise='replay', noise_seed=0)
    imu_r = s02.rep_imu(imu, 2)
    sp = lambda t: (0.2, 0.0, 0.0) if 3.0 <= t < 5.0 else (0.0, 0.0, 0.0)  # noqa: E731
    w = s02.lifted_motor_imu(imu_r, sp, 7.0)
    assert imu_r == dict(imu, noise_seed=2) and isinstance(w['noise'], MotorImuNoise)
    assert w['noise'].intervals == [(3.0, 6.0)] and w['noise'].seed == 2
    meta = s02.motor_meta({'A-K1_PID_r2': w['noise'].describe()}, True)
    assert json.loads(json.dumps(meta))['tail_s'] == s02.STOP_TAIL_S
    with pytest.raises(ValueError):
        s02.lifted_motor_imu(dict(rate_hz=20.0, boot_reset=-1.0), sp, 7.0)


@pytest.mark.skipif(not HAVE_DLL, reason='fwsim.dll not built')
def test_no_stretch_is_the_old_run_bit_for_bit_and_a_stretch_changes_gz():
    fw = fwsim.FirmwareSim()
    imu = dict(rate_hz=20.0, boot_reset=-1.0, noise='replay', noise_seed=1)
    sp = lambda t: (0.0, 0.0, 0.0)  # noqa: E731
    params = fwsim.MecanumParams()
    params.update_physical(wheels_lifted=True)

    def run(noise_obj):
        fw.reset()
        cfg = dict(imu) if noise_obj is None else dict(imu, noise=noise_obj)
        log = fwsim.simulate(fw, sp, 4.0, params, seed=1, mode='PID', imu=cfg)
        return np.asarray(log['imu'])

    old = run(None)
    same = run(MotorImuNoise(20.0, 1, []))
    moved = run(MotorImuNoise(20.0, 1, [(1.0, 3.0)]))
    assert np.array_equal(old, same)
    g = fwsim.IMU_COLS.index('gz')
    assert not np.array_equal(old[:, g], moved[:, g])
    n = len(old)
    assert np.array_equal(old[: n // 5, g], moved[: n // 5, g])   # first 0.8 s: before the stretch
