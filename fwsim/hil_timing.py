"""
hil_timing.py: replay of the measured HIL timing in fwsim (simulate(timing=...)).

Liam 07/12/2026 (CODE local_822e6023): fwsim gets a timing model taken from the HIL logs (IMU report age,
irregular control ticks, lost game-RV reports), seeded, shared by S04 (03_CODE/docs/2026-12-07_Phan_tich_lech_G5_
fwsim_HIL/bao_cao.md: with the HIL timing replayed, fwsim reproduced 60-72 % of the G5 gap of HIL B 07/12).

The table (tools/hil_timing_trace.py; default DEFAULT_FILE) holds, per HIL run of task O1-F02 / F05 / F08, the
control tick times and the gyro and RV report arrival times at the firmware, t = 0 at the run_active edge, Pi clock.
A replay picks one run of the task whose speed the simulation runs (the trace is as long as that schedule):
  - by name (run=...), or by seed: run index numpy default_rng(seed).integers(n_runs of the task), the runs of a
    task sorted by name (the IMU noise replay picks its start row the same way).
  - events are put on the 1 ms plant grid at ceil(t) (a report or tick in (k-1, k] ms happens at step k; on one
    step the reports go before the tick, as in simulate);
  - a report carries the plant state LAT_MS steps before its arrival (Pi -> H7 -> ESP32: 0.65-0.95 ms mean,
    bao_cao.md 2.4), the noise row of that sample time;
  - accel goes with each gyro report; a lost RV report stays lost.
The simulation must not run past the trace end (ValueError).
"""
from __future__ import annotations

import csv
import hashlib
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_FILE = os.path.join(HERE, 'data', 'hil_timing_2026-12-07.csv')
LAT_MS = 1
SPEED_TASK = {0.2: 'O1-F02', 0.5: 'O1-F05', 0.8: 'O1-F08'}    # rpi5/o1_tasks.FIG8
_CACHE = {}


def _sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        h.update(f.read())
    return h.hexdigest()


def load(path=DEFAULT_FILE):
    """{task: {run: {'tick': [us], 'gyro': [us], 'rv': [us]}}}, sha256 of the file (cached)."""
    path = os.path.abspath(path)
    if path not in _CACHE:
        runs = {}
        with open(path, newline='', encoding='utf-8') as f:
            for r in csv.DictReader(f):
                ev = runs.setdefault(r['task'], {}).setdefault(r['run'], dict(tick=[], gyro=[], rv=[]))
                ev[r['kind']].append(int(r['t_us']))
        _CACHE[path] = (runs, _sha256(path))
    return _CACHE[path]


def task_of_speed(v):
    for s, task in SPEED_TASK.items():
        if abs(float(v) - s) < 1e-9:
            return task
    raise ValueError(f'speed {v}: no HIL timing task (O1 speeds {sorted(SPEED_TASK)})')


class TimingReplay:
    """One run of the table on the 1 ms grid: sets of step indices for ticks, gyro and RV reports."""

    def __init__(self, task, seed=None, run=None, path=DEFAULT_FILE, lat_ms=LAT_MS):
        runs, self.sha256 = load(path)
        if task not in runs:
            raise ValueError(f'{path}: no run of task {task}')
        names = sorted(runs[task])
        if run is None:
            if seed is None:
                raise ValueError('TimingReplay: a seed or a run name')
            run = names[int(np.random.default_rng(int(seed)).integers(len(names)))]
        elif run not in runs[task]:
            raise ValueError(f'{path}: task {task} has no run {run}')
        ev = runs[task][run]
        self.path, self.task, self.run, self.seed, self.lat_ms = os.path.abspath(path), task, run, seed, int(lat_ms)
        step = lambda us: int(math.ceil(us / 1000.0 - 1e-9))     # noqa: E731
        self.ticks = {step(u) for u in ev['tick']}
        self.gyro = {step(u) for u in ev['gyro']}
        self.rv = {step(u) for u in ev['rv']}
        if len(self.ticks) != len(ev['tick']):
            raise ValueError(f'{run}: two ticks on one 1 ms step')
        self.end_ms = max(ev['tick'][-1] // 1000, 0)

    def check_duration(self, n_plant):
        if n_plant > self.end_ms:
            raise ValueError(f'HIL timing {self.run}: trace ends at {self.end_ms} ms, the simulation runs '
                             f'{n_plant} ms')

    def describe(self):
        return dict(model='hil_replay', file=os.path.relpath(self.path, os.path.join(HERE, '..')).replace('\\', '/'),
                    sha256=self.sha256, task=self.task, run=self.run, seed=self.seed, lat_ms=self.lat_ms,
                    grid='ceil to 1 ms', n_ticks=len(self.ticks), n_gyro=len(self.gyro), n_rv=len(self.rv))


def make(timing, speed=None):
    """A TimingReplay from the JSON form {'seed': s} / {'run': name} (+ optional 'task', 'file', 'lat_ms'), the
    task from the speed when not given; a TimingReplay is returned as is; None -> None."""
    if timing is None or isinstance(timing, TimingReplay):
        return timing
    task = timing.get('task') or task_of_speed(speed)
    return TimingReplay(task, seed=timing.get('seed'), run=timing.get('run'),
                        path=timing.get('file') or DEFAULT_FILE, lat_ms=timing.get('lat_ms', LAT_MS))
