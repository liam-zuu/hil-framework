"""
Encoder speed ripple, replayed (measured; shared by the HIL Pi and fwsim,
as imu_model.ImuNoise is for the IMU).

Source: the S01 open-loop step runs (05_DATA/results/S01/2026-10-20_run01),
the wheel-angle residual after the encoder's own count quantization, kept per
wheel on a 4-count travel grid; rpi5/data/enc_ripple_replay.csv is written by
tools/make_enc_ripple_replay.py (the header holds the source path and its
SHA-256).

The replay is indexed by travel (sum of |delta wheel angle| in counts), not by
time, and wraps round at the end of the record; each wheel starts at a row
chosen by the run seed. The offset is added to the continuous wheel angle
before the plant's own count quantization: fwsim calls offset_counts(theta_c)
inside simulate(), the HIL Pi calls omega_out(omega, dt) on the wheel speeds
sent to the H7 every frame. Off = no object (the runs are then as before).
"""
from __future__ import annotations

import hashlib
import os
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

COUNTS_PER_REV = 1320    # H7 ENC_PPR 330 x 4 (same as fwsim.COUNTS_PER_REV)
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')
DEFAULT = os.path.join(DATA_DIR, 'enc_ripple_replay.csv')


@dataclass(frozen=True)
class RippleReplay:
    e: np.ndarray        # (N, 4) ripple offset [counts], wheels FL FR RL RR (file values / 1000)
    grid_counts: float   # encoder counts of travel per replay row (header grid_counts)
    path: str
    sha256: str          # of the replay file with LF line ends (same on Windows and the Pi)
    header: dict         # '# key: value' lines of the file (source, source_sha256, ...)


_REPLAY_CACHE: dict = {}


def load_ripple_replay(path: str = DEFAULT) -> RippleReplay:
    """The measured replay record (cached per absolute path)."""
    key = os.path.abspath(path)
    if key not in _REPLAY_CACHE:
        raw = open(key, 'rb').read()
        header, rows, columns = {}, [], False
        for line in raw.decode('utf-8').splitlines():
            if line.startswith('#'):
                k, _, v = line[1:].partition(':')
                header[k.strip()] = v.strip()
            elif line.startswith('i,'):
                if line != 'i,FL,FR,RL,RR':
                    raise ValueError(f'{path}: column line {line!r} != i,FL,FR,RL,RR')
                columns = True
            elif line:
                vals = line.split(',')
                if len(vals) != 5:
                    raise ValueError(f'{path}: row {len(rows)} has {len(vals) - 1} values, not 4')
                if int(vals[0]) != len(rows):
                    raise ValueError(f'{path}: row index {vals[0]} out of order')
                rows.append(tuple(int(v) for v in vals[1:]))
        if not columns or int(header.get('n', -1)) != len(rows):
            raise ValueError(f'{path}: header n does not match the rows')
        _REPLAY_CACHE[key] = RippleReplay(np.asarray(rows, dtype=float) / 1000.0,
                                          float(header['grid_counts']), key,
                                          hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest(), header)
    return _REPLAY_CACHE[key]


class EncoderRipple:
    """
    Replays the measured encoder ripple of one run. One instance per run
    (stateful: the travel and the last offset accumulate); start rows = numpy
    default_rng([seed, 0xE1C]).integers(N, size=4), an own stream independent
    of ImuNoise's.

    offset_counts(theta_counts): ripple offset [counts] at the continuous
    wheel angles theta_counts [counts]. The first call only registers the
    angle and returns zeros; later calls advance the travel by |delta theta|
    (reversals keep advancing it; at standstill the offset is constant).
    omega_out(omega, dt): the same for the HIL Pi, which holds the wheel
    speeds only: self.theta (counts, public) integrates them, and the offset
    difference is played back on the speed so that
    sum(omega_out * dt) * COUNTS_PER_REV / (2 pi) == self.theta + self.offset
    (self.offset: last offset returned, public).
    """

    def __init__(self, seed: int, replay: Optional[RippleReplay] = None):
        self.replay = replay or load_ripple_replay()
        self._n = len(self.replay.e)
        self.seed = int(seed)
        self.start = np.random.default_rng([self.seed, 0xE1C]).integers(self._n, size=4)
        self.theta = np.zeros(4)          # integrated wheel angle [counts] (omega_out path)
        self.offset = np.zeros(4)         # last offset returned [counts]
        self._travel = np.zeros(4)        # sum of |delta theta| [counts]
        self._last: Optional[np.ndarray] = None
        self._off0: Optional[np.ndarray] = None
        self._off_prev: Optional[np.ndarray] = None

    def _value(self, travel: np.ndarray) -> np.ndarray:
        """Replay value per wheel at a travel [counts], linear between rows, wrapping at N."""
        u = self.start + np.asarray(travel, dtype=float) / self.replay.grid_counts
        i0 = np.floor(u).astype(np.int64)
        f = u - i0
        w = np.arange(4)
        return self.replay.e[i0 % self._n, w] * (1 - f) + self.replay.e[(i0 + 1) % self._n, w] * f

    def offset_counts(self, theta_counts: Sequence[float]) -> np.ndarray:
        """Ripple offset [counts] at the continuous wheel angle [counts] (zeros the first call)."""
        th = np.asarray(theta_counts, dtype=float)
        if self._last is None:
            self._last = th.copy()
            self._off0 = self._value(np.zeros(4))
            self.offset = np.zeros(4)
            return self.offset
        self._travel += np.abs(th - self._last)
        self._last = th.copy()           # th may be self.theta (omega_out), mutated in place
        self.offset = self._value(self._travel) - self._off0
        return self.offset

    def omega_out(self, omega: Sequence[float], dt: float) -> np.ndarray:
        """Wheel speed [rad/s] with the ripple of offset_counts played back on it (HIL Pi)."""
        om = np.asarray(omega, dtype=float)
        self.theta += om * dt * COUNTS_PER_REV / (2 * np.pi)
        off = self.offset_counts(self.theta)
        prev = self._off_prev if self._off_prev is not None else np.zeros(4)
        self._off_prev = off
        return om + (off - prev) * 2 * np.pi / COUNTS_PER_REV / dt

    def describe(self) -> dict:
        return dict(describe_replay(self.replay), seed=self.seed, start_rows=[int(v) for v in self.start])


def describe_replay(replay: Optional[RippleReplay] = None) -> dict:
    """The replay file part of EncoderRipple.describe() (no seed): for a meta that holds the
    seed rule instead of one seed (fwsim.plant_meta: seed = the run seed of simulate())."""
    r = replay or load_ripple_replay()
    h = r.header
    return dict(model='enc_ripple_replay', n_rows=len(r.e), grid_counts=r.grid_counts,
                file=os.path.basename(r.path), file_sha256=r.sha256,
                source=h.get('source'), source_sha256=h.get('source_sha256'), source_rr=h.get('source_rr'),
                band_hz=h.get('band_hz'), excluded_runs=h.get('excluded_runs'))
