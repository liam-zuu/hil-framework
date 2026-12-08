"""
s01_fit_dir.py: per-wheel 'dc' plant with the duty offset u0 by direction (form C, CODE 03/12 after
L187), and optionally J refitted (C+J). Sources: FL, FR, RL from S01 run01 (2026-10-20); RR from the
re-measurement after lubrication S01/2026-12-03_run02_RR_sau_boi_tron (firmware 58b08be, motor_dir
-1: run02 'pos' = run01 'neg' physically; mapped here, everything in the run01 / plant convention).

K, R from rpi5/params.py (S01). Per wheel:
  coast      (EN 0) least squares -sign(w) dw/dt = beta |w| + gamma, |w| > 1 rad/s, dw/dt over 50 ms:
             b = beta J, Tc = gamma J (b, Tc follow J).
  u0_d       --u0 xint (S01 method) per direction: x-intercept of the free line omega_ss(u) on levels
             >= 400, minus Tc R / (K V); --u0 ls: least squares of the model steady speed (its slope
             fixed by K, R, b) on the same levels.
  J          variant C: J of rpi5/params.py (S01). Variant C+J: J minimising the squared error of t63
             (time from the step command to 63 % of the mean |omega| of the last 0.5 s) of the steps at
             levels >= 400, both directions, mean of the reps; the model step is the single lifted
             wheel from rest, 1 ms Euler, with b, Tc, u0_d recomputed for each J.
  knee       a_k, rho = Ts / Tc shared by the four wheels, u_z per wheel x direction, on the steady
             speeds of levels 50-200 (as s01_fit_knee.py), grid search.
Out-of-sample here: leave one level (125, 150, 200) out of the knee fit, predict it (H3 rows).

  python matlab/identification/s01_fit_dir.py --out <dir> [--results <05_DATA/results>]
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'tools'))
import s02_holdout as H   # noqa: E402

RES = os.path.dirname(os.path.dirname(H.MEAS))
RUN01 = H.MEAS
RUN02 = os.path.join(RES, 'S01', '2026-12-03_run02_RR_sau_boi_tron')
WHEELS = ['FL', 'FR', 'RL', 'RR']
K = [0.30394, 0.32210, 0.30917, 0.28811]
R = [3.31, 3.38, 3.73, 3.95]
J_OLD = [0.00209, 0.00236, 0.00204, 0.00249]
LOW = [50, 75, 100, 125, 150, 200]
HIGH = [400, 600, 800, 1000]
AK_GRID = np.round(np.arange(0.15, 0.3001, 0.01), 2)
RHO_GRID = np.round(np.arange(1.0, 5.01, 0.25), 2)
UZ_GRID = np.round(np.arange(-0.10, 0.25, 0.0005), 4)


def load(w):
    if w == 'RR':
        runs = [r for r in H.load_runs(RUN02) if r['wheel'] == w]
        for r in runs:
            r['phys'] = {'pos': 'neg', 'neg': 'pos'}[r['direction']]
        src = RUN02
    else:
        runs = [r for r in H.load_runs(RUN01) if r['wheel'] == w]
        for r in runs:
            r['phys'] = r['direction']
        src = RUN01
    with open(os.path.join(src, 'runs.csv'), newline='') as f:
        V = float(np.mean([(float(x['v_batt_start']) + float(x['v_batt_end'])) / 2 for x in csv.DictReader(f)]))
    return runs, V, src


def coast(runs):
    X, Y = [], []
    for r in runs:
        if r['scenario'] != 'coast':
            continue
        w, t = r['w'][1530:], r['t'][1530:]
        k = 25
        dw = (w[2 * k:] - w[:-2 * k]) / (t[2 * k:] - t[:-2 * k])
        wm = w[k:-k]
        m = np.abs(wm) > 1.0
        X.append(np.abs(wm[m]))
        Y.append(-np.sign(wm[m]) * dw[m])
    X, Y = np.concatenate(X), np.concatenate(Y)
    (beta, gamma), *_ = np.linalg.lstsq(np.vstack([X, np.ones_like(X)]).T, Y, rcond=None)
    return float(beta), float(gamma)


def t63_meas(r):
    lvl = r['level'] * (1 if r['direction'] == 'pos' else -1)
    idx = np.flatnonzero(r['pwm'] == lvl)
    w = np.abs(r['w'][idx[0]:idx[-1] + 1])
    return float(np.argmax(w >= 0.632 * w[-500:].mean())) * 1e-3


def steady(runs, d, lv):
    ys = [H.steady_omega(r) for r in runs if r['scenario'] == 'step' and r['phys'] == d and r['level'] == lv]
    m, sd, n = H.stats(ys)
    return m, (max(sd, H.Q_W / math.sqrt(12)) if not np.isnan(sd) else H.Q_W / math.sqrt(12)), \
        float(np.mean([y > H.TURN_THRESH for y in ys]))


U0_METHOD = 'xint'


def u0_dir(runs, k, rr, V, Tc, J=None, b=None):
    """'xint' (S01 method): x-intercept of the free line minus Tc R/(K V). 'ls': least squares of the
    model steady speed (slope fixed by K, R, b) on the same points: u0 = mean(a - (w + gam/damp) / G)."""
    out, lines = {}, {}
    for d in ('pos', 'neg'):
        pts = [(r['level'] / 1000, H.steady_omega(r)) for r in runs
               if r['scenario'] == 'step' and r['phys'] == d and r['level'] >= 400]
        u, y = np.array(pts).T
        s, c = np.polyfit(u, y, 1)
        if U0_METHOD == 'xint':
            out[d] = -c / s - Tc * rr / (k * V)
        elif U0_METHOD == 'line':                         # form C2: gain by direction = data slope / G
            G = (k * V / rr) / (k * k / rr + b)
            out['g_' + d] = float(s / G)
            out[d] = -c / s - Tc * rr / (k * V * out['g_' + d])
        else:
            G = (k * V / rr) / (k * k / rr + b)
            off = Tc / (k * k / rr + b)                  # gam / damp in rad/s
            out[d] = float(np.mean(u - (y + off) / G))
        lines[d] = (float(s), float(-c / s))
    return out, lines


def t63_model(k, rr, J, b, Tc, u0, V, a, T=3.0, gd=1.0):
    """Lifted wheel from rest, duty a >= 0.4 (above any knee), 1 ms Euler; Ts irrelevant at a >= 0.4."""
    w, ws = 0.0, []
    for _ in range(int(T / 0.001)):
        tm = k / rr * (V * gd * (a - u0) - k * w)
        w = w + (tm - b * w - Tc) / J * 0.001
        ws.append(w)
    ws = np.asarray(ws)
    return float(np.argmax(ws >= 0.632 * ws[-500:].mean()) + 1) * 1e-3


def wheel_fit(i, runs, V, fit_J):
    k, rr = K[i], R[i]
    beta, gamma = coast(runs)
    meas_t63 = {(d, lv): float(np.mean([t63_meas(r) for r in runs if r['scenario'] == 'step'
                                         and r['phys'] == d and r['level'] == lv])) for d in ('pos', 'neg') for lv in HIGH}

    def build(J):
        b, Tc = beta * J, gamma * J
        u0, lines = u0_dir(runs, k, rr, V, Tc, J, b)
        return dict(J=J, b=b, Tc=Tc, u0_pos=u0['pos'], u0_neg=u0['neg'], g_pos=u0.get('g_pos', 1.0),
                    g_neg=u0.get('g_neg', 1.0), lines=lines)

    def t63_err(J):
        p = build(J)
        return sum((t63_model(k, rr, J, p['b'], p['Tc'], p['u0_' + d], V, lv / 1000, gd=p['g_' + d]) - m) ** 2
                   for (d, lv), m in meas_t63.items())

    if fit_J:
        grid = np.linspace(0.6, 1.3, 15) * J_OLD[i]
        e = [t63_err(J) for J in grid]
        j = int(np.argmin(e))
        lo, hi = grid[max(j - 1, 0)], grid[min(j + 1, len(grid) - 1)]
        for _ in range(12):                               # golden-section refine
            m1, m2 = lo + 0.382 * (hi - lo), lo + 0.618 * (hi - lo)
            if t63_err(m1) < t63_err(m2):
                hi = m2
            else:
                lo = m1
        J = (lo + hi) / 2
    else:
        J = J_OLD[i]
    p = build(J)
    p['t63_meas'] = {f'{d}{lv}': v for (d, lv), v in meas_t63.items()}
    p['t63_model'] = {f'{d}{lv}': t63_model(k, rr, J, p['b'], p['Tc'], p['u0_' + d], V, lv / 1000, gd=p['g_' + d])
                      for (d, lv) in meas_t63}
    p['tau'] = J / (k * k / rr + p['b'])
    p['G'] = (k * V / rr) / (k * k / rr + p['b'])     # d omega_ss / d duty above the knee [rad/s per duty]
    p['beta'], p['gamma'], p['V'] = beta, gamma, V
    return p


def knee_fit(P, M, levels):
    best = None
    for ak in AK_GRID:
        for rho in RHO_GRID:
            tot, sol = 0.0, {}
            for i, w in enumerate(WHEELS):
                p = P[w]
                g, damp, gam = K[i] / (R[i] * p['J']), K[i] ** 2 / (R[i] * p['J']) + p['b'] / p['J'], p['Tc'] / p['J']
                for d in ('pos', 'neg'):
                    u0 = p['u0_' + d]
                    if ak <= u0:
                        tot = np.inf
                        break
                    uz = UZ_GRID
                    c = np.zeros(uz.size)
                    for lv in levels:
                        a = lv / 1000
                        if a >= ak:
                            ue = np.full(uz.size, a - u0)
                        else:
                            with np.errstate(divide='ignore', invalid='ignore'):
                                ue = np.where(a <= uz, 0.0, (ak - u0) * (a - uz) / (ak - uz))
                        d0 = g * p['g_' + d] * p['V'] * ue
                        ws = np.where(d0 <= rho * gam, 0.0, np.maximum((d0 - gam) / damp, 0.0))
                        c += ((ws - M[w, d, lv][0]) / M[w, d, lv][1]) ** 2
                    c[uz >= ak] = np.inf                  # u_z must lie below the knee
                    j = int(np.argmin(c))
                    tot += c[j]
                    sol[w, d] = float(UZ_GRID[j])
            if best is None or tot < best[0]:
                best = (tot, float(ak), float(rho), sol)
    return best


def w_model(P, i, w, d, lv, ak, rho, uz):
    p = P[w]
    g, damp, gam = K[i] / (R[i] * p['J']), K[i] ** 2 / (R[i] * p['J']) + p['b'] / p['J'], p['Tc'] / p['J']
    a, u0 = lv / 1000, p['u0_' + d]
    ue = a - u0 if a >= ak else (0.0 if a <= uz else (ak - u0) * (a - uz) / (ak - uz))
    d0 = g * p['g_' + d] * p['V'] * ue
    return 0.0 if d0 <= rho * gam else max((d0 - gam) / damp, 0.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--u0', choices=['xint', 'ls', 'line'], default='xint', help="u0 by direction: S01 x-intercept or least squares with the plant slope")
    ap.add_argument('--results', default=RES, help='05_DATA/results (default: next to 03_CODE)')
    a = ap.parse_args()
    global RUN01, RUN02, U0_METHOD
    U0_METHOD = a.u0
    RUN01 = os.path.join(a.results, 'S01', '2026-10-20_run01')
    RUN02 = os.path.join(a.results, 'S01', '2026-12-03_run02_RR_sau_boi_tron')
    os.makedirs(a.out, exist_ok=True)
    data = {w: load(w) for w in WHEELS}
    M = {(w, d, lv): steady(data[w][0], d, lv) for w in WHEELS for d in ('pos', 'neg') for lv in LOW + HIGH}
    result, lines = {}, []
    for variant, fit_J in (('C', False), ('CJ', True)):
        P = {w: wheel_fit(i, data[w][0], data[w][1], fit_J) for i, w in enumerate(WHEELS)}
        cost, ak, rho, sol = knee_fit(P, M, LOW)
        lolo = {}
        for out in (125, 150, 200):
            c2, ak2, rho2, sol2 = knee_fit(P, M, [lv for lv in LOW if lv != out])
            for i, w in enumerate(WHEELS):
                for d in ('pos', 'neg'):
                    m, su, tf = M[w, d, out]
                    mod = w_model(P, i, w, d, out, ak2, rho2, sol2[w, d])
                    lolo[f'{w}_{d}_{out}'] = dict(meas=m, s_used=su, model=mod, omega_ok=bool(abs(mod - m) <= H.K * su),
                                                  turns_ok=bool((tf > 0.5) == (mod > H.TURN_THRESH)), ak=ak2, rho=rho2)
        insample = {f'{w}_{d}_{lv}': dict(meas=M[w, d, lv][0], model=w_model(P, i, w, d, lv, ak, rho, sol[w, d]))
                    for i, w in enumerate(WHEELS) for d in ('pos', 'neg') for lv in LOW + HIGH}
        result[variant] = dict(knee_u=ak, rho=rho, cost=cost, wheels={
            w: dict(K=K[i], R=R[i], J=P[w]['J'], b=P[w]['b'], Tc=P[w]['Tc'], Ts=rho * P[w]['Tc'], u0_pos=P[w]['u0_pos'],
                    u0_neg=P[w]['u0_neg'], g_pos=P[w]['g_pos'], g_neg=P[w]['g_neg'], uz_pos=sol[w, 'pos'], uz_neg=sol[w, 'neg'], tau=P[w]['tau'], G=P[w]['G'],
                    V=P[w]['V'], lines_ge400=P[w]['lines'], t63_meas=P[w]['t63_meas'], t63_model=P[w]['t63_model'],
                    source=data[w][2]) for i, w in enumerate(WHEELS)}, lolo=lolo, insample=insample)
        n_w = sum(v['omega_ok'] for v in lolo.values())
        n_t = sum(v['turns_ok'] for v in lolo.values())
        lines.append(f'== {variant}: knee_u {ak:.2f}, rho {rho:.2f}, cost {cost:.2f}; leave-one-level-out H3 '
                     f'{n_w + n_t}/48 (omega {n_w}/24, turns {n_t}/24)')
        for w in WHEELS:
            x = result[variant]['wheels'][w]
            lines.append(f'  {w}: J {x["J"]:.5f} b {x["b"]:.5f} Tc {x["Tc"]:.5f} Ts {x["Ts"]:.5f} u0 pos {x["u0_pos"]:.5f} '
                         f'neg {x["u0_neg"]:.5f} g pos {x["g_pos"]:.4f} neg {x["g_neg"]:.4f} u_z pos {x["uz_pos"]:.4f} neg {x["uz_neg"]:.4f} | tau {1000 * x["tau"]:.1f} ms, '
                         f'G {x["G"]:.2f} rad/s/duty | t63 meas/model [ms] ' + ' '.join(
                             f'{k_}:{1000 * x["t63_meas"][k_]:.0f}/{1000 * x["t63_model"][k_]:.0f}' for k_ in x['t63_meas']))
    json.dump(result, open(os.path.join(a.out, 'fit_dir.json'), 'w'), indent=1)
    txt = '\n'.join(lines) + '\n'
    open(os.path.join(a.out, 'fit_dir_summary.txt'), 'w', encoding='utf-8').write(txt)
    print(txt)


if __name__ == '__main__':
    main()
