"""
imu_model_motor.py: gyro z noise with the motors turning, wheels lifted (plant part 4).

Liam 03/12/2026 at THESIS, "kêu nó làm đi" (HANDOFF_THESIS.md, history_THESIS "Liam chốt làm phần 4";
task from CODE local_e0f35cf9 to CODE_KIEMCLIP): on the lifted-wheel tests the real gyro z is noisier
while the motors turn (CAR_LIFTED logs: median std per file 0.0025 rad/s turning, 0.0012 off, against
0.00057 of the static replay; 05_DATA/results/IMU_NOISE_MOTOR/2026-12-03_run01). The SIM of the A-K
tests (fwsim/s02_groupA_sim.py --imu-motor-noise) uses MotorImuNoise in place of imu_model.ImuNoise:

  - outside the "motors turning" stretches: exactly imu_model.ImuNoise(rate_hz, seed) (same rows,
    same output);
  - inside: gz = round(gz_true to 2^-9) + k_gz * 2^-9 with k_gz replayed from
    rpi5/data/imu_noise_motor_replay_20hz.csv (tools/imu_noise_motor.py; header: sources, SHA-256,
    cut); yaw and accelerometer stay from ImuNoise (only gz was fitted, Liam's scope).

"Motors turning" = |setpoint| > 0 on any axis, plus a tail (fwsim/s02_groupA_sim.py STOP_TAIL_S),
built from the test's setpoint function by motor_intervals() on the 50 Hz publisher grid of
fwsim.simulate. Start row of the motor replay: numpy default_rng([seed, 1]).integers(n) (a stream
apart from ImuNoise's default_rng(seed)); report m uses row (start + m) mod n, m = t_us // period_us,
as ImuNoise. Same (seed, intervals, t_us) -> same output.

This file is new on purpose: imu_model.py, fwsim.py and rpi5/data/imu_noise_replay_*.csv are in the
locked sources of fwsim/s04_ga.py (SOURCES / LOCKED_SOURCES) and stay byte for byte as 72b19fe.
Limits: 20 Hz only (the car's IMU_REPORT_PERIOD_US 50000; 100 Hz with motors turning was not
measured); not used by the HIL Pi (rpi5/run_hil.py unchanged); the floor tests keep ImuNoise.
"""
from __future__ import annotations

import hashlib
import math
import os
from typing import Callable, Sequence

import numpy as np

from imu_model import DATA_DIR, GYRO_STEP_RADPS, ImuNoise, _round_to

MOTOR_REPLAY_FILE = 'imu_noise_motor_replay_20hz.csv'
MOTOR_RATE_HZ = 20.0
SP_PERIOD_S = 0.02            # fwsim.simulate trajectory publisher (sp_rate_hz 50)

_CACHE: dict = {}


def load_motor_replay(path: str | None = None) -> dict:
    path = path or os.path.join(DATA_DIR, MOTOR_REPLAY_FILE)
    if path not in _CACHE:
        raw = open(path, 'rb').read()
        header, k = {}, []
        for line in raw.decode('utf-8').splitlines():
            if line.startswith('#'):
                key, _, v = line[1:].partition(':')
                header.setdefault(key.strip(), v.strip())
            elif line and not line.startswith('i,'):
                i, g = line.split(',')
                if int(i) != len(k):
                    raise ValueError(f'{path}: row index {i} out of order')
                k.append(int(g))
        if int(header.get('n', -1)) != len(k) or float(header.get('rate_hz', 0)) != MOTOR_RATE_HZ:
            raise ValueError(f'{path}: header n/rate_hz do not match the rows')
        _CACHE[path] = dict(k_gz=np.asarray(k, dtype=np.int64), path=path, header=header,
                            sha256=hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest())
    return _CACHE[path]


def motor_intervals(setpoint: Callable[[float], Sequence[float]], duration: float, tail_s: float,
                    period_s: float = SP_PERIOD_S) -> list:
    """[(t0, t1), ...] in seconds where the motors are taken as turning: the setpoint published at
    t_k = k * period_s (held until t_k + period_s) is non-zero on some axis, each stretch extended by
    tail_s after its last non-zero hold; overlapping stretches merged."""
    out = []
    n = int(math.floor(duration / period_s + 1e-9)) + 1
    for k in range(n):
        t = k * period_s
        if any(abs(float(v)) > 0.0 for v in setpoint(t)):
            t1 = t + period_s + tail_s
            if out and t <= out[-1][1]:
                out[-1] = (out[-1][0], max(out[-1][1], t1))
            else:
                out.append((t, t1))
    return [(round(a, 6), round(b, 6)) for a, b in out]


class MotorImuNoise:
    """imu_model.ImuNoise plus the replayed gyro z of the motors-turning stretches; .apply(sample, t_us)
    returns the same tuple (gz, ax, ay, az, yaw) as ImuNoise.apply."""

    def __init__(self, rate_hz: float, seed: int, intervals: Sequence[tuple], replay_path: str | None = None):
        if abs(rate_hz - MOTOR_RATE_HZ) > 1e-6:
            raise ValueError(f'motor gyro noise measured only at {MOTOR_RATE_HZ:g} Hz, not {rate_hz} Hz')
        self.static = ImuNoise(rate_hz, seed)
        self.replay = load_motor_replay(replay_path)
        self.seed = int(seed)
        self.period_us = self.static.period_us
        self.intervals = [(float(a), float(b)) for a, b in intervals]
        self._us = [(int(round(a * 1e6)), int(round(b * 1e6))) for a, b in self.intervals]
        n = len(self.replay['k_gz'])
        self.start = int(np.random.default_rng([self.seed, 1]).integers(n))

    def motor_on(self, t_us: int) -> bool:
        return any(a <= t_us < b for a, b in self._us)

    def row(self, t_us: int) -> int:
        return (self.start + int(t_us) // self.period_us) % len(self.replay['k_gz'])

    def apply(self, sample: Sequence[float], t_us: int) -> tuple:
        out = self.static.apply(sample, t_us)
        if not self.motor_on(t_us):
            return out
        gz = _round_to(float(sample[0]), GYRO_STEP_RADPS) + float(self.replay['k_gz'][self.row(t_us)]) * GYRO_STEP_RADPS
        return (gz,) + tuple(out[1:])

    def describe(self) -> dict:
        return dict(model='replay+motor_gz', static=self.static.describe(),
                    motor=dict(file=os.path.basename(self.replay['path']), file_sha256=self.replay['sha256'],
                               n_rows=len(self.replay['k_gz']), start_row=self.start,
                               start_rule='default_rng([seed, 1]).integers(n_rows)',
                               intervals_s=[list(iv) for iv in self.intervals]))
