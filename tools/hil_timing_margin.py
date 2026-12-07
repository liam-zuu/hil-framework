# fwsim with / without the HIL timing replay on the gains and tasks of the 12 HIL B runs of 07/12; G5 residual
# (Liam 07/12: GA margin = the largest HIL - fwsim G5 left; s04_ga.GA_G5_MARGIN_DEG). Writes
# fwsim/data/hil_timing_2026-12-07_margin.json.
import sys, os, json, glob, argparse
sys.dont_write_bytecode = True
WT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(WT, 'fwsim'))
import numpy as np
import s04_ga as s4
s3, o1, oge, fwsim = s4.s3, s4.o1, s4.oge, s4.fwsim
import hil_timing as ht
R = r'D:\CLAUDE_THESIS\05_DATA\results\S05'
DLL = os.path.join(WT, 'fwsim', 'build', 'fwsim.dll')   # the S03 run05 DLL (sha256 b1fb5b2d...)
Q = ('e_theta_cmd_max_deg', 'e_perp_max', 'e_trk_max', 'e_bao_max')

def run(fw, path, ctrl, g, v, mu, timing):
    sch = o1.Schedule(v)
    p = fwsim.plant_params(argparse.Namespace(ground='traction', mu=mu))
    tr = ht.make(timing, v)
    log = fwsim.simulate(fw, sch.setpoint, sch.Tcmd + o1.T_LATE, p, seed=s3.SEED, mode=ctrl, imu=dict(s3.IMU),
                         io_delay_ms=s4.GA_IO_DELAY_MS, timing=tr, **s3.sim_kwargs(fw, ctrl, g))
    res, _, _ = oge.evaluate_fig8(log, path, sch, lsum=p.lx + p.ly)
    return {k: float(res[k]) for k in Q}

if __name__ == '__main__':
    fw, path = fwsim.FirmwareSim(DLL), o1.Path8()
    out = []
    runs = sorted(glob.glob(R + r'\B-*_HIL\2026-12-07_h1\B-*_O1-F0?'))
    names = [os.path.basename(d) for d in runs]
    for d in runs:
        name = os.path.basename(d)
        cand = name.split('_l')[0]                      # B-LADRC_GA1
        gf = glob.glob(os.path.join(os.path.dirname(os.path.dirname(d)), 'gain', f'gain_{cand}.json'))[0]
        j = json.load(open(gf, encoding='utf-8')); ctrl, g = j['ctrl'], j['gains']
        task = name[-6:]; v = {'O1-F02': 0.2, 'O1-F05': 0.5, 'O1-F08': 0.8}[task]
        hil = json.load(open(os.path.join(d, 'score.json'), encoding='utf-8'))
        r = dict(run=name, ctrl=ctrl, v=v, hil={k: hil[k] for k in Q}, nominal=run(fw, path, ctrl, g, v, 0.436, None),
                 own=run(fw, path, ctrl, g, v, 0.436, {'run': name}))
        others = [n for n in names if n.endswith(task)]
        r['each'] = {n: run(fw, path, ctrl, g, v, 0.436, {'run': n})['e_theta_cmd_max_deg'] for n in others}
        r['seed1_run'] = ht.make({'seed': 1}, v).run
        out.append(r)
        print(f"{name:24s} HIL {r['hil']['e_theta_cmd_max_deg']:.2f} nom {r['nominal']['e_theta_cmd_max_deg']:.2f} own {r['own']['e_theta_cmd_max_deg']:.2f} "
              f"each {[round(x, 2) for x in r['each'].values()]}", flush=True)
    json.dump(out, open(os.path.join(WT, 'fwsim', 'data', 'hil_timing_2026-12-07_margin.json'), 'w'), indent=1)
