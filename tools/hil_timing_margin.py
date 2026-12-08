# G5 margin of retry_hil (s04_ga.RETRY_G5_MARGIN_DEG) from HIL B 07/12, Liam 07/12 (CODE local_91e14c3f,
# phuong an C of the Fable review; "lề riêng, giữ leo đồi theo bạn"). With the project timing replay
# (fwsim.simulate(timing=...), fwsim/hil_timing.py, table fwsim/data/hil_timing_2026-12-07.csv), at O1-F08
# (v 0.8, mu 0.436 as on HIL B, seed s03_doe.SEED):
#   rise[ctrl]  = max over the candidates of ctrl sent to HIL B 07/12 and over the 12 HIL timing traces of
#                 G5(replay) - G5(nominal fwsim)
#   resid       = max over the 4 HIL F08 runs of G5(HIL) - G5(replay of the run's own trace), same gains
#   margin[ctrl]= rise[ctrl] + resid, rounded up to 0.05 deg
# Also: every HIL run of the 12 with nominal / own-trace G5 (the residual table of all three tasks).
# Writes fwsim/data/hil_timing_2026-12-07_margin.json (not with --check-gains).
#   python tools/hil_timing_margin.py [--s05 <folder holding B-*_HIL/2026-12-07_h1>] [--check-gains <gain json> ...]
import argparse
import glob
import json
import math
import os
import sys

sys.dont_write_bytecode = True
WT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(WT, 'fwsim'))
import s04_ga as s4            # noqa: E402
import hil_timing as ht        # noqa: E402
s3, o1, oge, fwsim = s4.s3, s4.o1, s4.oge, s4.fwsim
DLL = os.path.join(WT, 'fwsim', 'build', 'fwsim.dll')   # the S03 run05 DLL (sha256 b1fb5b2d...)
Q = ('e_theta_cmd_max_deg', 'e_perp_max', 'e_trk_max', 'e_bao_max')
SPEED = {'O1-F02': 0.2, 'O1-F05': 0.5, 'O1-F08': 0.8}
MU_HIL = 0.436
N_RUNS = 12


def run(fw, path, ctrl, g, v, mu, timing):
    sch = o1.Schedule(v)
    p = fwsim.plant_params(argparse.Namespace(ground='traction', mu=mu))
    log = fwsim.simulate(fw, sch.setpoint, sch.Tcmd + o1.T_LATE, p, seed=s3.SEED, mode=ctrl, imu=dict(s3.IMU),
                         io_delay_ms=s4.GA_IO_DELAY_MS, timing=ht.make(timing, v), **s3.sim_kwargs(fw, ctrl, g))
    res, _, _ = oge.evaluate_fig8(log, path, sch, lsum=p.lx + p.ly)
    return {k: float(res[k]) for k in Q}


def traces():
    runs, sha = ht.load()
    return [(task, name) for task in sorted(runs) for name in sorted(runs[task])], sha


def under_traces(fw, path, ctrl, g):
    """G5 at O1-F08 under nominal fwsim and under each of the 12 traces."""
    nom = run(fw, path, ctrl, g, 0.8, MU_HIL, None)['e_theta_cmd_max_deg']
    each = {name: run(fw, path, ctrl, g, 0.8, MU_HIL, dict(task=task, run=name))['e_theta_cmd_max_deg']
            for task, name in traces()[0]}
    return nom, each


def main(argv=None):
    ap = argparse.ArgumentParser()
    # HIL B 07/12 13h, in the internal area since 07/12 (Liam: not reported, kept as the margin source)
    ap.add_argument('--s05', default=r'D:\CLAUDE_THESIS\05_DATA\_NOI_BO\2026-12-07_phat_trien_B\S05')
    ap.add_argument('--check-gains', nargs='*', default=[], help='gain JSON files to show under the 12 traces')
    a = ap.parse_args(argv)
    fw, path = fwsim.FirmwareSim(DLL), o1.Path8()
    runs = sorted(glob.glob(os.path.join(a.s05, 'B-*_HIL', '2026-12-07_h1', 'B-*_O1-F0?')))
    if len(runs) != N_RUNS:
        sys.exit(f'{len(runs)} HIL runs found, {N_RUNS} expected')
    rows, cands = [], {}
    for d in runs:
        name = os.path.basename(d)
        cand = name.split('_l')[0]
        gf = os.path.join(os.path.dirname(os.path.dirname(d)), 'gain', f'gain_{cand}.json')
        j = json.load(open(gf, encoding='utf-8'))
        ctrl, g = j['ctrl'], j['gains']
        cands[cand] = (ctrl, g, gf)
        task = name[-6:]
        hil = json.load(open(os.path.join(d, 'score.json'), encoding='utf-8'))
        r = dict(run=name, cand=cand, ctrl=ctrl, task=task, hil={k: float(hil[k]) for k in Q},
                 nominal=run(fw, path, ctrl, g, SPEED[task], MU_HIL, None),
                 own=run(fw, path, ctrl, g, SPEED[task], MU_HIL, dict(task=task, run=name)))
        r['resid_own'] = r['hil']['e_theta_cmd_max_deg'] - r['own']['e_theta_cmd_max_deg']
        rows.append(r)
        print(f"{name:24s} HIL {r['hil']['e_theta_cmd_max_deg']:.3f} nominal {r['nominal']['e_theta_cmd_max_deg']:.3f} "
              f"own replay {r['own']['e_theta_cmd_max_deg']:.3f} resid {r['resid_own']:+.3f}", flush=True)
    resid = max((r['resid_own'], r['run']) for r in rows if r['task'] == 'O1-F08')
    rise, spread = {}, {}
    for cand, (ctrl, g, gf) in sorted(cands.items()):
        nom, each = under_traces(fw, path, ctrl, g)
        spread[cand] = dict(ctrl=ctrl, gain_file=gf, nominal=nom, traces=each)
        best = max((v - nom, k) for k, v in each.items())
        if ctrl not in rise or best[0] > rise[ctrl][0]:
            rise[ctrl] = (best[0], cand, best[1])
        print(f'{cand} ({ctrl}) F08 nominal {nom:.3f}; 12 traces {min(each.values()):.3f}..{max(each.values()):.3f}; '
              f'max rise {best[0]:+.3f} ({best[1]})', flush=True)
    margin = {c: round(math.ceil((rise[c][0] + resid[0]) / 0.05 - 1e-9) * 0.05, 2) for c in rise}
    checks = {}
    for gf in a.check_gains:
        j = json.load(open(gf, encoding='utf-8'))
        nom, each = under_traces(fw, path, j['ctrl'], j['gains'])
        checks[gf] = dict(ctrl=j['ctrl'], nominal=nom, traces=each, max_plus_resid=max(each.values()) + resid[0])
        print(f'check {gf}: nominal {nom:.3f}; 12 traces {min(each.values()):.3f}..{max(each.values()):.3f}; '
              f'max + resid {max(each.values()) + resid[0]:.3f}', flush=True)
    _, sha = traces()
    out = dict(tool='tools/hil_timing_margin.py', table_sha256=sha, mu=MU_HIL, seed=s3.SEED, runs=rows,
               resid_f08=dict(value=resid[0], run=resid[1]),
               rise={c: dict(value=v[0], cand=v[1], trace=v[2]) for c, v in rise.items()},
               margin_deg=margin, spread=spread, checks=checks)
    if not a.check_gains:
        with open(os.path.join(WT, 'fwsim', 'data', 'hil_timing_2026-12-07_margin.json'), 'w', encoding='utf-8') as f:
            json.dump(out, f, indent=1)
    print(f'resid F08 {resid[0]:+.3f} ({resid[1]}); rise {rise}; margin {margin}')
    print(f'#ket_qua,ma=0,margin={json.dumps(margin)}')
    return out


if __name__ == '__main__':
    main()
