"""
s01_refit_rr.py: RR wheel parameters from the re-measurement after RR lubrication (L188, Liam 03/12):
05_DATA/results/S01/2026-12-03_run02_RR_sau_boi_tron (same S01 plan, RR only, firmware 58b08be).

SIGN: run02 firmware has motor_dir = -1 (run01 61fce0f: +1), so run02 'pos' is the physical
direction of run01 'neg' and vice versa (run02 meta.yaml pwm_sign). Everything below is in the
run01 / plant convention: 'pos' = driver duty > 0 = plant u_cmd > 0 (motor_uz_pos).

K, R, J stay those of S01 run01 (rpi5/params.py). Refitted, same steps as S01:
  b, Tc     coast runs (EN 0): least squares of -sign(w) dw/dt = (b/J)|w| + Tc/J on |w| > 1 rad/s,
            dw/dt = 50 ms difference of the logged omega. The same code on run01 RR gives
            b 0.00162, Tc 0.02495 (rpi5/params.py, from s01_identify.m: 0.00175, 0.02433).
  u0        as matlab/identification/s01_derive_plant_params.py: x-intercept of the linear
            omega_ss(u) on levels >= 400, mean of both directions, minus Tc R / (K V).
  knee      as s01_fit_knee.py on levels 50-200 (both directions), RR alone: a_k, rho = Ts / Tc,
            u_z per direction, grid search on ((w_model - mean) / s_used)^2.

  python matlab/identification/s01_refit_rr.py --out <dir> [--run02 <dir>]
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'tools'))
import s02_holdout as H   # noqa: E402

RUN02 = os.path.join(os.path.dirname(H.MEAS), '2026-12-03_run02_RR_sau_boi_tron')
FLIP = {'pos': 'neg', 'neg': 'pos'}             # run02 label -> physical (run01) label
K, R, J = 0.28811, 3.95, 0.00249                 # S01 run01 RR (rpi5/params.py)
LOW = [50, 75, 100, 125, 150, 200]
AK_GRID = np.round(np.arange(0.19, 0.3001, 0.01), 2)   # same grid as s01_fit_knee.py: the knee stays below mid PWM
RHO_GRID = np.round(np.arange(1.0, 5.01, 0.25), 2)
UZ_GRID = np.round(np.arange(-0.10, 0.25, 0.0005), 4)


def coast_fit(runs):
    X, Y = [], []
    for r in runs:
        w, t = r['w'][1530:], r['t'][1530:]        # coast segment: 1500 ms drive, then EN 0 (+30 ms)
        k = 25
        dw = (w[2 * k:] - w[:-2 * k]) / (t[2 * k:] - t[:-2 * k])
        wm = w[k:-k]
        m = np.abs(wm) > 1.0
        X.append(np.abs(wm[m]))
        Y.append(-np.sign(wm[m]) * dw[m])
    X, Y = np.concatenate(X), np.concatenate(Y)
    (bj, tcj), *_ = np.linalg.lstsq(np.vstack([X, np.ones_like(X)]).T, Y, rcond=None)
    return bj * J, tcj * J, X.size


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--run02', default=RUN02)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    import csv
    runs = [r for r in H.load_runs(a.run02) if r['wheel'] == 'RR']
    for r in runs:
        r['phys'] = FLIP[r['direction']]
    with open(os.path.join(a.run02, 'runs.csv'), newline='') as f:
        rr = list(csv.DictReader(f))
    V = float(np.mean([(float(x['v_batt_start']) + float(x['v_batt_end'])) / 2 for x in rr]))

    b, Tc, n_coast = coast_fit([r for r in runs if r['scenario'] == 'coast'])
    lines = [f'RR refit from {os.path.basename(a.run02)} (physical directions, run01 convention), V = {V:.4f} V',
             f'coast: b = {b:.5f} N.m.s/rad, Tc = {Tc:.5f} N.m ({n_coast} points)']
    u_int = []
    for d in ('pos', 'neg'):
        pts = [(r['level'] / 1000, H.steady_omega(r)) for r in runs
               if r['scenario'] == 'step' and r['phys'] == d and r['level'] >= 400]
        u, y = np.array(pts).T
        s, c = np.polyfit(u, y, 1)
        u_int.append(-c / s)
        lines.append(f'steady line >= 400, {d}: slope {s:.2f} rad/s per duty, x-intercept {-c / s:.4f}')
    u0 = float(np.mean(u_int)) - Tc * R / (K * V)
    lines.append(f'u0 = mean x-intercept {np.mean(u_int):.4f} - Tc R / (K V) = {u0:.5f}')

    g, damp, gam = K / (R * J), K * K / (R * J) + b / J, Tc / J
    M = {}
    for d in ('pos', 'neg'):
        for lv in LOW:
            ys = [H.steady_omega(r) for r in runs if r['scenario'] == 'step' and r['phys'] == d and r['level'] == lv]
            m, sd, n = H.stats(ys)
            M[d, lv] = (m, max(sd, H.Q_W / math.sqrt(12)), float(np.mean([y > H.TURN_THRESH for y in ys])))

    def w_ss(x, uz, ak, rho):
        e = x - u0 if x >= ak else (0.0 if x <= uz else (ak - u0) * (x - uz) / (ak - uz))
        d0 = g * V * e
        return 0.0 if d0 <= rho * gam else max((d0 - gam) / damp, 0.0)

    best = None
    for ak in AK_GRID:
        for rho in RHO_GRID:
            tot, sol = 0.0, {}
            for d in ('pos', 'neg'):
                c = [sum(((w_ss(lv / 1000, uz, ak, rho) - M[d, lv][0]) / M[d, lv][1]) ** 2 for lv in LOW)
                     for uz in UZ_GRID]
                j = int(np.argmin(c))
                tot += c[j]
                sol[d] = float(UZ_GRID[j])
            if best is None or tot < best[0]:
                best = (tot, float(ak), float(rho), sol)
    cost, ak, rho, sol = best
    lines.append(f'knee: a_k = {ak:.2f}, rho = {rho:.2f} (Ts = {rho * Tc:.5f} N.m), u_z pos {sol["pos"]:.4f}, '
                 f'neg {sol["neg"]:.4f}, cost {cost:.2f}')
    npass = 0
    for d in ('pos', 'neg'):
        for lv in LOW + [400, 600, 800, 1000]:
            if (d, lv) not in M:
                ys = [H.steady_omega(r) for r in runs if r['scenario'] == 'step' and r['phys'] == d and r['level'] == lv]
                m, sd, n = H.stats(ys)
                M[d, lv] = (m, max(sd, H.Q_W / math.sqrt(12)), 1.0)
            m, su, tf = M[d, lv]
            mod = w_ss(lv / 1000, sol[d], ak, rho)
            ok = abs(mod - m) <= H.K * su
            npass += ok if lv in (125, 150, 200) else 0
            lines.append(f'  {d} {lv:4d}: meas {m:6.2f} (s_used {su:.2f}) model {mod:6.2f} {"ok" if ok else "X"}')
    lines.append(f'omega_ss rows at 125/150/200 within k s_used (in sample): {npass}/6')
    lines.append(f'PARAMS RR: motor_b {b:.5f}, motor_Tc {Tc:.5f}, motor_u0 {u0:.5f}, motor_Ts {rho * Tc:.5f}, '
                 f'motor_knee_u {ak:.2f}, motor_uz_pos {sol["pos"]:.4f}, motor_uz_neg {sol["neg"]:.4f}')
    txt = '\n'.join(lines) + '\n'
    open(os.path.join(a.out, 'rr_refit_summary.txt'), 'w', encoding='utf-8').write(txt)
    print(txt)


if __name__ == '__main__':
    main()
