#!/usr/bin/env python3
"""s07_p2_nguong.py: the two thresholds of the S07 P2 encoder-loss detector, offline (spec S07 v4 P2 section 3;
06_SPECS/2026-12-06_Spec_S07_Bom_loi_kiem_co_che_an_toan.md lines 93-96 of the thesis repo). CODE_S07 06/12,
Liam 06/12 at CODE_S07: "Làm luôn" (C4 offline part).

  duty_min = the largest dead zone of the four wheels in the current plant parameters (rpi5/params.py
             motor_uz_pos, motor_uz_neg: no torque at or below u_z, fitted from S01), in the unit of motor_set
             (per mille, PWM_MAX 1000, AGV src/motor/motor.c).
  T_enc    = the longest standstill of one wheel while the condition holds, over the floor logs given with --set
             (every run with a full log), plus one tick of 10 ms. Spec v4: A-PID only; Liam 06/12 at CODE_S07,
             after the A-LADRC check found 19 false detections (S07/2026-12-06_run01_P2_nguong), chose
             "Lấy T_enc cả hai": --set A-PID and --set A-LADRC (spec change for THESIS).

Condition at log row k (one row per control tick, AGV f8bd538 src/main.c 655-699: pwm_* is the value given to
motor_set at that tick, after every cut): the wheel is "held" at row k when the motor is on at rows k-1 and k,
|pwm[k-1]| > duty_min and count[k] == count[k-1]. A run keeps one sign of pwm[k-1]; a held row with the other
sign ends it and starts the next run there (S7C4-4, as AGV feat/s07-p2-enc enc_guard.c; on the 56 A-PID +
A-LADRC floor logs the longest run is 424.045 ms with either rule, checked 06/12). The standstill length at
row k is t[k] - t[s], s = the row before the first held row of the run. A run ends at a row that is not held,
at a lost line (log_seq step != 1) or a time step > GAP_MS (a log cut, spec: such parts do not count). Note: the logged counts are read at t_now (main.c 247, L98), not g_enc_count (the copy the
control loop uses, from encoder_task); the two differ by less than one encoder_task period.

Check (not used to set): the same runs on the A-LADRC floor logs; a run of length >= T_enc is a false
detection. Output: JSON on stdout (and --out FILE).

  python tools/s07_p2_nguong.py --set <luot dir> [--set <luot dir>] [--check <luot dir>] [--out FILE]
"""
import argparse
import csv
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'rpi5'))
from params import MecanumParams     # noqa: E402

WHEELS = ('fl', 'fr', 'rl', 'rr')
TICK_MS = 10.0
GAP_MS = 15.0         # one tick is 10 ms; a step above 1.5 ticks is a lost or late line


def duty_min_permille(p=None):
    p = p or MecanumParams()
    uz = np.maximum(np.asarray(p.motor_uz_pos, float), np.asarray(p.motor_uz_neg, float))
    return int(round(float(uz.max()) * 1000)), dict(motor_uz_pos=list(map(float, p.motor_uz_pos)),
                                                    motor_uz_neg=list(map(float, p.motor_uz_neg)))


def read_log(path):
    with open(path, newline='') as f:
        rows = [r for r in csv.DictReader(f) if r.get('timestamp_us') and r.get('fl_count') not in (None, '')]
    if not rows:
        return None
    col = lambda k, typ=float: np.array([typ(float(r[k])) for r in rows])
    return dict(t=col('timestamp_us') / 1000.0, seq=col('log_seq', int), on=col('motor_on', int),
                **{f'c_{w}': col(f'{w}_count', int) for w in WHEELS},
                **{f'p_{w}': col(f'pwm_{w}', int) for w in WHEELS})


def still_runs(d, w, dmin):
    """[(t_start_ms, length_ms, pwm_at_start)] of every held run of wheel w (module docstring)."""
    t, c, p, on, seq = d['t'], d[f'c_{w}'], d[f'p_{w}'], d['on'], d['seq']
    out, s, sign = [], None, 0
    for k in range(1, len(t)):
        ok_line = seq[k] - seq[k - 1] == 1 and t[k] - t[k - 1] <= GAP_MS
        drive = on[k] and on[k - 1] and abs(p[k - 1]) > dmin
        held = ok_line and drive and c[k] == c[k - 1]
        if held:
            if s is not None and np.sign(p[k - 1]) != sign:
                # S7C4-4 (Sol C4 round 2): a held row with the other sign ends the run and starts the
                # next one at once, from the row where the new sign was written (as AGV enc_guard.c)
                out.append((float(t[s]), float(t[k - 1] - t[s]), int(p[s])))
                s = None
            if s is None:
                s, sign = k - 1, np.sign(p[k - 1])
            continue
        if s is not None:
            out.append((float(t[s]), float(t[k - 1] - t[s]), int(p[s])))
        s = None
    if s is not None:
        out.append((float(t[s]), float(t[-1] - t[s]), int(p[s])))
    return out


def scan(folder, dmin):
    files = sorted(glob.glob(os.path.join(folder, '*', '*.csv')))
    files = [f for f in files if not f.endswith(('.segments.csv',)) and os.path.basename(os.path.dirname(f))
             == os.path.splitext(os.path.basename(f))[0]]
    res = []
    for f in files:
        d = read_log(f)
        if d is None:
            res.append(dict(run=os.path.basename(f), skipped='no data rows'))
            continue
        runs = [(w, *r) for w in WHEELS for r in still_runs(d, w, dmin)]
        best = max(runs, key=lambda x: x[2]) if runs else None
        res.append(dict(run=os.path.basename(f), rows=len(d['t']), runs=runs,
                        max_ms=best[2] if best else 0.0, max_at=best[:2] + best[3:] if best else None))
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--set', action='append', required=True, help='luot/ folder of a floor session (repeatable)')
    ap.add_argument('--check', action='append', default=[], help='luot/ folder to check for false detections')
    ap.add_argument('--out')
    a = ap.parse_args(argv)
    dmin, src = duty_min_permille()
    base = [r for folder in a.set for r in scan(folder, dmin)]
    used = [r for r in base if 'skipped' not in r]
    t_max = max(r['max_ms'] for r in used)
    t_enc = t_max + TICK_MS
    out = dict(duty_min_permille=dmin, duty_min_src=dict(file='rpi5/params.py', **src),
               set_folder=a.set, set_runs=len(used), set_skipped=[r for r in base if 'skipped' in r],
               T_enc_ms=t_enc, set_max_ms=t_max,
               set_max_run=max(used, key=lambda r: r['max_ms'])['run'],
               set_max_at=max(used, key=lambda r: r['max_ms'])['max_at'],
               set_per_run={r['run']: r['max_ms'] for r in used}, checks=[])
    for folder in a.check:
        rs = scan(folder, dmin)
        hits = [dict(run=r['run'], wheel=w, t_start_ms=ts, length_ms=ln, pwm=pw)
                for r in rs if 'skipped' not in r for (w, ts, ln, pw) in r['runs'] if ln >= t_enc]
        out['checks'].append(dict(folder=folder, runs=sum('skipped' not in r for r in rs),
                                  false_detections=len(hits), hits=hits,
                                  max_ms=max((r['max_ms'] for r in rs if 'skipped' not in r), default=0.0)))
    s = json.dumps(out, indent=1, ensure_ascii=False)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            f.write(s + '\n')
    print(s)
    return 0


if __name__ == '__main__':
    sys.exit(main())
