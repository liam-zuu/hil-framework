"""
s02_plant_mc.py: spec S02 P2-2b on HIL, the plant state brought onto the ESP32 clock by an ESTIMATED map for the runs
the certified set of tools/s02_plant_ticks.py leaves too wide (CODE_S02 09/12/2026, Liam 09/12 at CODE_S02: "lam het
di, sua tang ca R va E ... cu sua di"). NOT a proof: the result is labelled method 'mc_envelope', estimated true.

Why. s02_plant_ticks widens every simulated edge by the worst case of every retime inside an apply window and adds them
up, so past 0.1-3.6 s from the start the edge intervals are wider than the edge spacing (S02 2026-12-02_run05: 51 ms
after 5 s, A-L1_LADRC_r1 wheel 0) and long runs are refused (spread > 2 ms). The H7 code itself (encoder_gen.c on the
PC, tools/tests/encgen_oracle.py) run with the true apply instant drawn inside each apply window gives edge times that
differ by 12-670 us up to 10 s and ~1.4 ms at 15 s across draws (same run): the worst case is far wider than what the
windows actually do.

Method. K realisations of encoder_gen.c (realisation 0: every frame at the start of its window; the others: uniform
in [apply, apply + width], numpy default_rng(MC_SEED)). For each wheel, its longest moving stretch (one direction, as
the frames' omega above OMEGA_MIN) is used, where the count sequence is the same in every realisation (checked; the
part where they differ is dropped). The count offset of that stretch (observed - simulated) is read at its start, inside
the certified part of the s02_plant_ticks set (spread at the start <= OFFSET_SPREAD_US): one value on at least
OFFSET_AGREE of those lines, else the wheel is not used. A line with count n inside the stretch is read after the edge
that brought n and before the next one: H7 time in [min_r t_r(i) - READ_US - m_i, max_r t_r(i+1) + m_i] with m_i the
MARGIN_FACTOR x the spread of that edge over the realisations plus MARGIN_ADD_US (for draws not taken; synthetic check
with a known map, 6 runs: largest |truth - midpoint| 42.3 us against a half spread of 42.6 us at factor 1, so widened).
These rows with the shared rows of the certified set (s02_plant_ticks.certify MapSet: start and rest bounds, rate
bound, end bound; they stay valid) give a polygon of maps; empty -> 'inconsistent'. The certified per-line count rows
are not added (they only narrow further). Same output and same 2 ms rule as s02_plant_ticks (spread at both ends
of [t0, t0 + T_cmd], sender spread), map_json method 'mc_envelope', estimated true, K, seed, rows used.

    python tools/s02_plant_mc.py --frame-log <run.npz> --esp-log <run.csv> --test A-L1 --out <run>_plant.csv [--k 32]
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, '..', 'rpi5'), HERE, os.path.join(HERE, 'tests')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import hil_edge_map as EM  # noqa: E402
import s02_cmd_path  # noqa: E402
import s02_plant_ticks as P  # noqa: E402

K_DEFAULT = 32
MC_SEED = 20261209
OFFSET_SPREAD_US = 400.0      # lines whose certified spread is at most this read the stretch offset
OFFSET_LINES = 30              # at most this many lines read the offset
OFFSET_AGREE = 0.9
MARGIN_FACTOR = 2.0
MARGIN_ADD_US = 50.0
DBG = {}                       # per wheel: rows of the last run (inspection only)


def realisations(apply_us, width_us, om32, k, seed=MC_SEED):
    import encgen_oracle as O
    rng = np.random.default_rng(seed)
    out = []
    for i in range(k):
        t = apply_us + (rng.random(len(apply_us)) * width_us if i else 0.0)
        ticks = np.maximum.accumulate(np.round(t).astype(np.int64))
        out.append(O.run(ticks, om32))
    return out


def longest_stretch(om_w, apply_us):
    """(i0, i1, dir) frames of the first run of one direction (|omega| > OMEGA_MIN) at least half as long as the
    longest (the earliest: the certified set is narrowest there, for the offset), None when none."""
    d = np.where(om_w > np.float32(P.OMEGA_MIN), 1, np.where(om_w < -np.float32(P.OMEGA_MIN), -1, 0))
    runs, i = [], 0
    while i < len(d):
        if d[i] == 0:
            i += 1
            continue
        j = i
        while j + 1 < len(d) and d[j + 1] == d[i]:
            j += 1
        runs.append((i, j, int(d[i])))
        i = j + 1
    if not runs:
        return None
    dur = [apply_us[j] - apply_us[i] for i, j, _ in runs]
    return next(r for r, x in zip(runs, dur) if x >= 0.5 * max(dur))


def wheel_rows(ms, reals, w, stretch, apply_us, width_us, te, obs, ext_fn, notes):
    """Rows of one wheel (or None), notes filled."""
    i0, i1, d = stretch
    s_lo, s_hi = apply_us[i0] + width_us[i0], apply_us[i1]          # the stretch holds after its start window
    E = []
    for r in reals:
        t, c = r.t[w], r.c[w]
        m = (t >= apply_us[i0]) & (t <= apply_us[i1] + width_us[i1])
        E.append((t[m].astype(float), c[m]))
    L = min(len(e[0]) for e in E)
    if L < 10:
        notes['why'] = 'few edges'
        return None
    C = np.array([e[1][:L] for e in E])
    C = C - C[:, :1]                     # a start can shift the whole stretch by a constant (forced-low pins): the
    same = np.all(C == C[0], axis=0)     # stretch offset below takes it
    L = int(np.argmin(same)) if not same.all() else L                # drop from the first difference on
    if L < 10:
        notes['why'] = 'count sequences differ'
        return None
    Tm = np.array([e[0][:L] for e in E])
    c = C[0, :L]
    lo_e, hi_e = Tm.min(0), Tm.max(0)
    m_e = MARGIN_FACTOR * (hi_e - lo_e) + MARGIN_ADD_US
    # stretch offset at its start, where the certified set is narrow
    cand, j_first = [], None
    for j in range(len(te)):
        if not math.isfinite(obs[j]):
            continue
        e = ext_fn(te[j])
        if e is None or not all(map(math.isfinite, e)) or e[1] - e[0] > OFFSET_SPREAD_US:
            continue
        if not (e[0] >= s_lo and e[1] + P.READ_US <= s_hi):
            continue
        sm = 0.5 * (e[0] + e[1])
        k = np.searchsorted(Tm[0], sm, side='right') - 1
        if k < 0:
            continue
        cand.append(obs[j] - c[k])
        j_first = j if j_first is None else j_first
        if len(cand) >= OFFSET_LINES:
            break
    if len(cand) < 5:
        notes['why'] = f'offset: {len(cand)} lines in the narrow start'
        return None
    v, n = np.unique(np.array(cand), return_counts=True)
    if n.max() < OFFSET_AGREE * len(cand):
        notes['why'] = f'offset not unique {dict(zip(v.tolist(), n.tolist()))}'
        return None
    off = float(v[np.argmax(n)])
    notes['offset'] = off
    # lines inside the stretch: from the first offset line on, in log order, while the count goes the stretch's way
    # (never back) and stays inside the simulated part; count n = obs - off is c[i] for one i
    rows_u, rows_lo, rows_hi = [], [], []
    last = None
    for j in range(j_first, len(te)):
        if not math.isfinite(obs[j]):
            continue
        nn = obs[j] - off
        if last is not None and (nn - last) * d < 0:
            break
        if not (min(c[0], c[L - 1]) <= nn <= max(c[0], c[L - 1])):
            if last is not None:
                break
            continue
        last = nn
        i = np.flatnonzero(c == nn)
        if i.size != 1 or i[0] + 1 >= L:
            continue
        i = int(i[0])
        rows_u.append(te[j])
        rows_lo.append(lo_e[i] - m_e[i] - P.READ_US)
        # the next edge bounds the read only if it surely comes before the stretch ends (a stop or reversal at the
        # next frames can cut it: then the count stays n after it)
        rows_hi.append(hi_e[i + 1] + m_e[i + 1] if hi_e[i + 1] + m_e[i + 1] < apply_us[i1] else math.inf)
    if not rows_u:
        notes['why'] = 'no line inside the stretch'
        return None
    u = np.array(rows_u)
    hi_a = np.array(rows_hi)
    DBG[w] = (u, np.array(rows_lo), hi_a, Tm, c, off, j_first)
    A1, b1 = ms.rows_ge(u, np.array(rows_lo))
    f = np.isfinite(hi_a)
    A2, b2 = ms.rows_le(u[f], hi_a[f])
    notes.update(n_lines=len(rows_u), edges_used=int(L), env_us_max=float(m_e.max()))
    return np.vstack([A1, A2]), np.concatenate([b1, b2])


def mc_run(frame_log, esp_log, test_id, k=K_DEFAULT):
    """(result dict, plant rows): as s02_plant_ticks.map_run, method mc_envelope."""
    import hil_o1_score as H
    import s02_metrics
    frames = EM.load_frames(frame_log)
    with np.load(frame_log, allow_pickle=False) as z:
        t_recv = np.array(z['t_recv_ns']) if 't_recv_ns' in z.files else None
        manifest = json.loads(str(z['manifest'])) if 'manifest' in z.files else {}
    log = s02_metrics.load_log(esp_log)['_all']
    on = log['motor_on'] == 1
    te = log['timestamp_us'][on].astype(float)
    counts = np.stack([log[w] for w in P.WHEELS], axis=1)[on].astype(float)
    counts[counts == EM.LOG_CNT_INVALID] = np.nan
    empty = [[int(t)] + [''] * (len(P.PLANT_COLUMNS) - 1) for t in te]
    res = dict(test=test_id, frame_log=os.path.basename(frame_log), esp_log=os.path.basename(esp_log),
               method='mc_envelope', estimated=True, k=k, mc_seed=MC_SEED, ok=False, reason='', t0_ok=False)
    # the certified map first, once (all its refusals but 'spread' stand); keep its MapSet and its certify result
    holder = {}
    orig_ms, orig_cert = P.MapSet, P.certify

    class Keep(orig_ms):
        def __init__(s, *a):
            super().__init__(*a)
            holder['ms'] = s

    def keep_cert(*a, **kw):
        r = orig_cert(*a, **kw)
        holder['cert'] = r
        return r
    P.MapSet, P.certify = Keep, keep_cert
    try:
        cres, _ = P.map_run(frame_log, esp_log, test_id)
    finally:
        P.MapSet, P.certify = orig_ms, orig_cert
    res['certified'] = {x: cres.get(x) for x in ('ok', 'reason', 'spread_us', 'sender_spread_us', 't0_ok')}
    cert = holder.get('cert')
    if cert is None or cert.get('a') is None or 'ms' not in holder:
        res['reason'] = f"certified map has no set: {cres.get('reason')}"
        return res, empty
    ms = holder['ms']
    mosi, miso = frames['mosi'], frames['miso']
    n = len(mosi)
    h7 = EM.h7_apply(frames, 0, n - EM.LAG_MAX)
    applied = h7['applied']
    om32 = EM.h7_omega32(mosi)[applied]
    ap, wd = h7['apply_us'][applied].astype(float), h7['width_us'][applied].astype(float)
    state, ref, _, _ = H.decode_frames(mosi, miso)
    _, k_a, _ = s02_cmd_path.schedule(test_id)
    g, dt_us = P.sender_frame(ref, frames['t_send_ns'], k_a)
    send = P.sender_interval(g, dt_us, h7, frames['t_send_ns'], t_recv)
    s0, send_w = 0.5 * (send[0] + send[1]), send[1] - send[0]
    T_us = s02_cmd_path.GROUP_A[test_id].duration * 1e6
    eb = cres.get('end_bound')
    cb = [tuple(x) for x in (cert.get('offsets') or [])]
    reals = realisations(ap, wd, om32, k)
    extra, wheels = [], []
    for w in range(4):
        notes = dict(wheel=w)
        st = longest_stretch(om32[:, w], ap)
        if st is None:
            notes['why'] = 'never moves'
        else:
            c = counts[:, w]
            c0 = c[np.isfinite(c)][0]
            r = wheel_rows(ms, reals, w, st, ap, wd, te, c - c0, cert['ext'], notes)
            if r is not None:
                notes['feasible_alone'] = bool(ms.feasible([r]))
                if notes['feasible_alone']:
                    extra.append(r)
                else:
                    notes['why'] = 'rows do not meet the certified rows (wheel left out)'
        wheels.append(notes)
    res['wheels'] = wheels
    if not extra:
        res['reason'] = 'no wheel gave rows'
        return res, empty
    res['certified_offsets'] = [list(x) for x in cb]

    def E(u):
        # the certified polygon's own rows (start, rest, rate, end bound) plus the estimated rows of every wheel
        return ms.extent(u, extra)
    e_mid = E(te[len(te) // 2])
    if e_mid is None:
        res['reason'] = 'inconsistent (the estimated rows and the certified set do not meet)'
        return res, empty
    u0 = (s0 - cert['a']) / cert['b']
    for _ in range(3):
        e0, e1 = E(u0), E(u0 + T_us)
        if e0 is None or e1 is None or not all(map(math.isfinite, e0 + e1)):
            res['reason'] = 'unbounded or empty at the window'
            return res, empty
        m0, m1 = 0.5 * (e0[0] + e0[1]), 0.5 * (e1[0] + e1[1])
        b = (m1 - m0) / T_us
        a = m0 - b * u0
        u0 = (s0 - a) / b
    e0, e1 = E(u0), E(u0 + T_us)
    res.update(a=float(a), b=float(b), spread_us=[float(e0[1] - e0[0]), float(e1[1] - e1[0])],
               window_u=[float(u0), float(u0 + T_us)], sender_t0_us=float(u0), sender_frame=g,
               sender_spread_us=float(e0[1] - e0[0]) + float(send_w), end_bound=eb)
    # self-check against the certified set (sound; holds the true map): the estimate's midpoint at both window ends
    # must lie inside the certified range there (with TOL_US); recorded, and a miss refuses the run
    chk = []
    for uu in (u0, u0 + T_us):
        cr = cert['ext'](uu)
        mid = a + b * uu
        chk.append(dict(u=float(uu), mc_mid=float(mid), cert=[float(cr[0]), float(cr[1])] if cr else None,
                        inside=bool(cr is not None and cr[0] - P.TOL_US <= mid <= cr[1] + P.TOL_US)))
    res['check_vs_certified'] = chk
    if not all(x['inside'] for x in chk):
        res['reason'] = 'estimate outside the certified set'
        return res, empty
    res['t0_ok'] = res['sender_spread_us'] <= P.SPREAD_MAX_US
    if max(res['spread_us']) > P.SPREAD_MAX_US:
        res['reason'] = f"spread {max(res['spread_us']):.0f} us > {P.SPREAD_MAX_US:.0f} us"
        return res, empty
    if not res['t0_ok']:
        res['reason'] = f"sender spread {res['sender_spread_us']:.0f} us > {P.SPREAD_MAX_US:.0f} us"
        return res, empty
    steps, n_gap = P.plant_steps(a + b * te, h7['anchor_k'], h7['anchor_us'])
    res['n_gap_rows'] = n_gap
    res['ok'] = True
    return res, P.plant_rows(te, steps, state)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--frame-log', required=True)
    ap.add_argument('--esp-log', required=True)
    ap.add_argument('--test', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--k', type=int, default=K_DEFAULT)
    a = ap.parse_args(argv)
    if os.path.exists(a.out):
        print(f'{a.out} exists'); return 2
    res, rows = mc_run(a.frame_log, a.esp_log, a.test, a.k)
    with open(a.out, 'x', newline='', encoding='utf-8') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(P.PLANT_COLUMNS)
        w.writerows(rows)
    mp = os.path.splitext(a.out)[0] + '_map.json'
    with open(mp, 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1, default=float)
    print(json.dumps({x: res.get(x) for x in ('ok', 'reason', 'spread_us', 'sender_spread_us', 't0_ok')}))
    print(f"#ket_qua,ma={0 if res['ok'] else 1}")
    return 0 if res['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
