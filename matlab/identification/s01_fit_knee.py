"""
s01_fit_knee.py: low-duty knee and direction dead zone of the 'dc' plant, fitted on S01 run01 only.

Form (rpi5/plant_step.effective_duty), per wheel, a = |duty|, direction d = sign of the
command (S01 'pos' = PWM > 0 = u_cmd > 0, before motor_polarity):
    u_eff = a - u0                                   a >= a_k     (unchanged: tau, G at mid/high PWM)
    u_eff = (a_k - u0) (a - u_z,d) / (a_k - u_z,d)   u_z,d < a < a_k   (straight knee line)
    u_eff = 0                                        a <= u_z,d
and the static breakaway Ts = rho * Tc. K, R, J, b, Tc, u0 stay as in rpi5/params.py, so the
time constant and the gain above a_k do not change.

Data: the step tests at PWM 50, 75, 100, 125, 150, 200 (both directions, 5 reps) of
05_DATA/results/S01/2026-10-20_run01; steady speed = tools/s02_holdout.steady_omega (mean of
the last 0.5 s of the hold). Fit: grid search, a_k and rho shared by all wheels, u_z per wheel
and direction, minimising sum((w_model - mean) / s_used)^2, s_used = max(sd, q_w / sqrt(12))
as spec S02 P1-3. The steady speed of the model is closed form: from rest the wheel breaks
away when g V u_eff > rho Tc / J, then w = (g V u_eff - Tc/J) / (K^2/(R J) + b/J).

Also writes a leave-one-level-out check (each of 125, 150, 200 predicted by a fit without it).

  python matlab/identification/s01_fit_knee.py --out <dir> [--meas <S01 run01 dir>]
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'tools'))
sys.path.insert(0, os.path.join(REPO, 'rpi5'))
import s02_holdout as H            # noqa: E402
from params import MecanumParams   # noqa: E402

WHEELS = ['FL', 'FR', 'RL', 'RR']
LOW = [50, 75, 100, 125, 150, 200]
V_RUN = 12.435
AK_GRID = np.round(np.arange(0.19, 0.3001, 0.01), 2)
RHO_GRID = (1.5, 2.0, 2.25, 2.5, 2.75, 3.0, 3.5, 4.0, 5.0)
UZ_GRID = np.round(np.arange(-0.10, 0.20, 0.0005), 4)


def lumped(p, i):
    K, R, J = p.motor_K[i], p.motor_R[i], p.J_wheels[i]
    return dict(g=K / (R * J), damp=K * K / (R * J) + p.motor_b[i] / J, gam=p.motor_Tc[i] / J, u0=p.motor_u0[i])


def ueff(a, u0, uz, ak):
    if a >= ak:
        return a - u0
    if a <= uz:
        return 0.0
    return (ak - u0) * (a - uz) / (ak - uz)


def w_ss(L, a, uz, ak, rho):
    d0 = L['g'] * V_RUN * ueff(a, L['u0'], uz, ak)
    if d0 <= rho * L['gam']:
        return 0.0
    return max((d0 - L['gam']) / L['damp'], 0.0)


def fit(Ls, M, levels):
    best = None
    for ak in AK_GRID:
        for rho in RHO_GRID:
            tot, sol = 0.0, {}
            for i, w in enumerate(WHEELS):
                for d in ('pos', 'neg'):
                    c = [sum(((w_ss(Ls[i], lv / 1000, uz, ak, rho) - M[w, d, lv][0]) / M[w, d, lv][1]) ** 2
                             for lv in levels) for uz in UZ_GRID]
                    j = int(np.argmin(c))
                    tot += c[j]
                    sol[w, d] = float(UZ_GRID[j])
            if best is None or tot < best[0]:
                best = (tot, float(ak), float(rho), sol)
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--meas', default=H.MEAS, help='S01 run01 folder (default: next to 03_CODE)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = H.load_runs(a.meas)
    p = MecanumParams()
    Ls = [lumped(p, i) for i in range(4)]
    M = {}
    for w in WHEELS:
        for d in ('pos', 'neg'):
            for lv in LOW:
                ys = [H.steady_omega(r) for r in runs
                      if r['wheel'] == w and r['scenario'] == 'step' and r['direction'] == d and r['level'] == lv]
                m, sd, n = H.stats(ys)
                s_used = max(sd, H.Q_W / math.sqrt(12)) if not np.isnan(sd) else H.Q_W / math.sqrt(12)
                M[w, d, lv] = (m, s_used, float(np.mean([y > H.TURN_THRESH for y in ys])), n)

    cost, ak, rho, sol = fit(Ls, M, LOW)
    lines = [f'S01 run01 knee fit: a_k = {ak:.2f}, rho = Ts/Tc = {rho:.2f}, cost = {cost:.2f}', '']
    with open(os.path.join(a.out, 'knee_fit.csv'), 'w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['wheel', 'direction', 'u_z', 'a_k', 'rho', 'Ts_new_Nm', 'pwm_level', 'meas_mean', 's_used',
                     'model', 'pass_k304'])
        for i, w in enumerate(WHEELS):
            for d in ('pos', 'neg'):
                for lv in LOW:
                    m, su, tf, n = M[w, d, lv]
                    mod = w_ss(Ls[i], lv / 1000, sol[w, d], ak, rho)
                    wr.writerow([w, d, f'{sol[w, d]:.4f}', f'{ak:.2f}', f'{rho:.2f}', f'{rho * p.motor_Tc[i]:.5f}',
                                 lv, f'{m:.4f}', f'{su:.4f}', f'{mod:.4f}', abs(mod - m) <= H.K * su])
                lines.append(f'{w} {d}: u_z = {sol[w, d]:.4f}; ' + ', '.join(
                    f'{lv}: meas {M[w, d, lv][0]:.2f} model {w_ss(Ls[i], lv / 1000, sol[w, d], ak, rho):.2f}'
                    for lv in LOW[3:]))
    lines += ['', 'Ts_new = rho * Tc [N.m]: ' + ', '.join(f'{w} {rho * p.motor_Tc[i]:.5f}' for i, w in enumerate(WHEELS)),
              '', 'Leave one level out (H3 rows: turns by majority of reps, omega_ss by k * s_used):']
    tot = 0
    for out in (125, 150, 200):
        c2, ak2, rho2, sol2 = fit(Ls, M, [lv for lv in LOW if lv != out])
        ok_w = ok_t = 0
        for i, w in enumerate(WHEELS):
            for d in ('pos', 'neg'):
                m, su, tf, n = M[w, d, out]
                mod = w_ss(Ls[i], out / 1000, sol2[w, d], ak2, rho2)
                ok_w += abs(mod - m) <= H.K * su
                ok_t += (tf > 0.5) == (mod > H.TURN_THRESH)
        tot += ok_w + ok_t
        lines.append(f'  without {out}: a_k = {ak2:.2f}, rho = {rho2:.2f}; at {out}: turns {ok_t}/8, omega_ss {ok_w}/8')
    lines.append(f'  total {tot}/48')
    txt = '\n'.join(lines) + '\n'
    with open(os.path.join(a.out, 'knee_fit_summary.txt'), 'w', encoding='utf-8') as f:
        f.write(txt)
    print(txt)


if __name__ == '__main__':
    main()
