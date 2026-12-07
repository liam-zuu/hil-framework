"""
hil_timing_trace.py: the timing pattern of HIL runs (ESP32 control ticks, gyro and game-RV report arrivals) as
seen by the firmware, written as a replay table for fwsim (fwsim/hil_timing.py, simulate(timing=...)).

Why (Liam 07/12/2026, CODE local_822e6023, "Sửa s04_ga.py đi" after "sửa fwsim và chạy lại S04"): HIL B 07/12
gave G5 7.64-8.73 at O1-F08 for gains with fwsim G5 7.11-7.19; fwsim delivers the 20 Hz IMU reports on the
control tick with no delay, ticks every 10 ms and loses no report, while on HIL the gyro is ~27 ms old at the
tick, 32-40 % of the ticks are off 10 ms and 10 of 12 runs lose 1-6 RV reports
(03_CODE/docs/2026-12-07_Phan_tich_lech_G5_fwsim_HIL/bao_cao.md).

Per run (one O1-F0x run folder of a HIL session: pi/f0x.csv, score.json with edge_map):
  t = 0 is the run_active rising edge of the ESP32 log (edge_map.edge_timestamp_us), the same t = 0 the HIL scorer
  and fwsim use; ESP32 time is divided by (1 + esp_pi_ppm 1e-6) to the Pi (plant) clock (esp_pi_ppm = f_ESP/f_Pi - 1).
  tick  every logged control tick in (0, t_end] (100 Hz lines of the logger); a tick whose logger line was lost
        (log_seq and tick skip together) is placed by linear interpolation and counted (ticks_interpolated)
  gyro  arrival = tick time - age_g_ms of the first tick that sees a new gyro_n (gyro_n steps by one, else refused)
  rv    arrival = tick time - age_r_ms of the first tick that sees a new rv_n (lost reports stay lost)
Times are written in integer us. Duplicate logger lines (marked in .segments.csv, or equal lines) are dropped.

  python tools/hil_timing_trace.py --out fwsim/data/hil_timing_2026-12-07.csv <run folder> [<run folder> ...]
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import re
import sys

import numpy as np

COLS = ['task', 'run', 'kind', 't_us']
NEED = ('log_seq', 'timestamp_us', 'tick', 'gyro_n', 'rv_n', 'age_g_ms', 'age_r_ms')
T_AFTER_S = 0.05            # s kept after the end of the schedule (Tcmd + T_LATE)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def read_log(path):
    """Rows of the ESP32 CSV (columns NEED as float), logger duplicates dropped, sorted by log_seq."""
    with open(path, newline='', encoding='utf-8') as f:
        rows = list(csv.reader(f))
    head, body = rows[0], rows[1:]
    idx = [head.index(c) for c in NEED]
    seg = path + '.segments.csv'
    drop = set()
    if os.path.isfile(seg):
        with open(seg, newline='', encoding='utf-8') as f:
            marks = list(csv.reader(f))[1:]
        if len(marks) != len(body):
            raise ValueError(f'{seg}: row count does not match {path}')
        drop = {i for i, m in enumerate(marks) if m[4] == 'duplicate'}
        if any(m[4] in ('conflict', 'ambiguous') for m in marks):
            raise ValueError(f'{seg}: conflict / ambiguous lines')
    seen, keep = set(), []
    for i, r in enumerate(body):
        if i in drop or tuple(r) in seen:
            continue
        seen.add(tuple(r))
        keep.append([float(r[j]) for j in idx])
    a = np.array(keep)
    a = a[np.argsort(a[:, 0], kind='stable')]
    if len(np.unique(a[:, 0])) != len(a):
        raise ValueError(f'{path}: two different lines with one log_seq')
    return {c: a[:, i] for i, c in enumerate(NEED)}


def arrivals(t_ms, n, age_ms, name):
    """Arrival times [ms] of the reports first seen at each tick where the counter n steps."""
    d = np.diff(n)
    if np.any(d < 0) or np.any(d > 1):
        raise ValueError(f'{name}: the counter steps by {sorted(set(d.tolist()))} between two ticks (one report '
                         'per tick at most expected)')
    i = np.nonzero(d == 1)[0] + 1
    return t_ms[i] - age_ms[i]


def trace(run_dir):
    """(task, run, events): events = [(kind, t_us)] of one HIL run folder."""
    from o1_tasks import FIG8           # rpi5/
    from o1_feasibility import Schedule, T_LATE   # fwsim/
    name = os.path.basename(os.path.normpath(run_dir))
    m = re.search(r'(O1-F0[258])$', name)
    if not m:
        raise ValueError(f'{run_dir}: not an O1-F0x run folder')
    task = m.group(1)
    t_end = Schedule(FIG8[task]).Tcmd + T_LATE
    csvs = [f for f in os.listdir(os.path.join(run_dir, 'pi')) if re.fullmatch(r'f0[258]\.csv', f)]
    if len(csvs) != 1:
        raise ValueError(f'{run_dir}/pi: {csvs}')
    log_path = os.path.join(run_dir, 'pi', csvs[0])
    score_path = os.path.join(run_dir, 'score.json')
    with open(score_path, encoding='utf-8') as f:
        em = json.load(f)['edge_map']
    if not em.get('ok'):
        raise ValueError(f'{score_path}: edge map not ok')
    L = read_log(log_path)
    # esp_pi_ppm = f_ESP / f_Pi - 1 (hil_edge_map.esp_clock_ppm): ESP32 durations / (1 + ppm 1e-6) = Pi time
    # (Sol SOL-LE-1); report ages are ESP32 time too, subtracted before the conversion
    scale = 1.0 / (1.0 + float(em['esp_pi_ppm']) * 1e-6)
    t_esp_ms = (L['timestamp_us'] - float(em['edge_timestamp_us'])) * 1e-3
    t_ms = t_esp_ms * scale
    w = (t_ms > -200.0) & (t_ms <= (t_end + T_AFTER_S) * 1e3)
    t, tick, seq, t_esp = t_ms[w], L['tick'][w], L['log_seq'][w], t_esp_ms[w]
    dt, ds = np.diff(tick), np.diff(seq)
    if np.any(dt < 1) or np.any(dt != ds):
        raise ValueError(f'{log_path}: tick steps {sorted(set(dt.tolist()))} that are not lost logger lines '
                         f'(log_seq steps {sorted(set(ds.tolist()))})')
    # a lost logger line (log_seq and tick skip together) is a tick that ran: its time is interpolated
    gaps = [(t[i], t[i + 1], int(dt[i])) for i in np.nonzero(dt > 1)[0]]
    lost = [a + (b - a) * j / n for a, b, n in gaps for j in range(1, n)]
    if t[-1] < t_end * 1e3:
        raise ValueError(f'{log_path}: the log ends at {t[-1]:.1f} ms, before {t_end * 1e3:.1f} ms')
    ev = [('tick', v) for v in sorted(list(t) + lost) if v > 0.0]
    for kind, n, age in (('gyro', 'gyro_n', 'age_g_ms'), ('rv', 'rv_n', 'age_r_ms')):
        ev += [(kind, v * scale) for v in arrivals(t_esp, L[n][w], L[age][w], f'{log_path} {n}') if v * scale > 0.0]
    ev = sorted(((k, int(round(v * 1e3))) for k, v in ev), key=lambda e: (e[1], e[0]))
    src = dict(run=name, task=task, log=log_path, log_sha256=sha256(log_path), score=score_path,
               score_sha256=sha256(score_path), edge_timestamp_us=em['edge_timestamp_us'],
               esp_pi_ppm=em['esp_pi_ppm'], t_end_s=t_end, ticks_interpolated=len(lost),
               n=dict((k, sum(e[0] == k for e in ev)) for k in ('tick', 'gyro', 'rv')))
    return task, name, ev, src


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, os.path.join(here, '..', 'rpi5'))
    sys.path.insert(0, os.path.join(here, '..', 'fwsim'))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='+', help='O1-F0x run folders of HIL sessions')
    ap.add_argument('--out', required=True, help='replay CSV (a .json with the sources is written beside it)')
    a = ap.parse_args(argv)
    rows, sources = [], []
    for d in sorted(a.runs, key=lambda p: os.path.basename(os.path.normpath(p))):
        task, name, ev, src = trace(d)
        rows += [dict(task=task, run=name, kind=k, t_us=t) for k, t in ev]
        sources.append(src)
        print(f'{name}: {src["n"]}')
    with open(a.out, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, COLS, lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    with open(os.path.splitext(a.out)[0] + '.json', 'w', encoding='utf-8') as f:
        json.dump(dict(tool='tools/hil_timing_trace.py', csv=os.path.basename(a.out), csv_sha256=sha256(a.out),
                       sources=sources), f, indent=1)
    print(f'#ket_qua,ma=0,{a.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
