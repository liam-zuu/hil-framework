"""
s02_plant_ticks.py: spec S02 Viec CODE 3 on HIL: the plant state of the Pi frame log brought onto the ESP32 clock
(every metric tick), and the sender t = 0 of the run on the ESP32 clock (spec S02 v1.13 P2-2b, design Q8 (a)),
CERTIFIED by the set of every ESP32 -> H7 time map that agrees with every logged encoder count.

Design: 03_CODE/docs/2026-11-15_Thiet_ke_CODE_S02_v1.md (repo luan van) section 28 (Liam 16/11 CODE_S02
local_95df9cdf, "Tap kha di (Recommended)", "Dung so de xuat (Recommended)"); replaces the least-squares map of
sections 10.2, 25 that Codex Sol round 3 left open (S2P3-1, -2, -3, -7) and the lock CERTIFIED = False.

    python tools/s02_plant_ticks.py --frame-log <run.npz> --esp-log <run.csv> --test A-L2 --out <run>_plant.csv
    -> <run>_plant.csv (PLANT_COLUMNS of fwsim/s02_groupA_sim.py, one row per motor-on ESP32 line; empty where the
       map does not reach) and <run>_plant_map.json; last line '#ket_qua,ma=0 | 1 (not mapped) | 2 (error)'

Time axes. Everything is placed on the H7 clock (as tools/hil_edge_map.py, L100, RS-4 P1; only imported): the H7
apply window of every frame (MISO v5: the speeds of frame k took effect inside [apply_k, apply_k + width_k]) and
its receive stamp (anchors) come from hil_edge_map.h7_apply, which also refuses frame logs it cannot read (48-byte
frames, run_id, reply count, CYCCNT unwrap). The plant step of an H7 time is hil_edge_map.h7_to_steps (between
the receives of answered frames); the Pi clock is not a time axis. The unknown is the map s = a + b u from the
ESP32 tick time u (timestamp_us) to the H7 time s, |b - 1| <= RHO_PPM (ESP32 vs H7 rate, hil_edge_map.RHO_MAX_PPM,
Liam 13/11 L100).

Count model (S2P3-7). The H7 EncoderGen is simulated edge by edge (simulate_edges: encoder_gen.c _start_wheel,
_retime, callbacks adding the current half period, _stop at |omega| <= 0.3 rad/s, the half period in float32 as the
H7, hil_edge_map.h7_half_period) with every frame applied at the start of its window. Each edge time carries an
interval [lo, hi] for what the window widths can change: a start or a re-anchoring retime inside its window; a
callback whose time may fall on either side of a speed change (the old or the new half period); a half period the
PC float may round the other way. A start forces both pins low: the ESP32 may count up to one edge per pin that was
high (|o| <= 2 at the first start of the log, the pin levels after that are known from the toggles); an edge that
may come either side of a stop makes the count after it uncertain by one. Checked against the unchanged
encoder_gen.c on the PC (tools/tests/encgen_oracle.py) in tools/tests/test_s02_plant_ticks.py.

Set of maps (S2P3-1, -2: no grid, no "best minimum"). The ESP32 reads its counts within READ_US of t_now (AGV
16702ff / 5bde4c5, hil_edge_map.FW_COUNTS_AT_TICK; other firmware refused). For a line j on wheel w with count c and
the count c0 the wheel had at rest, the number of edges the H7 made before the read must be c - c0 - O (O the start
offsets): inside one segment of one direction that holds for the read time in one interval [edge_k + lo, edge_k+1 +
hi), a linear constraint on (a, b). Absolute bound (S2P3-3, independent of the command anchors): every wheel must be
at rest (no edge, constant count) for at least STILL_MIN_S before its first start on both sides; the last line
before the count first changes is read before that change, the first changed line after the start window begins.
The first-segment offset O of each wheel is tried at every value it may take; later segments widen it by what each
start or stop may add. A line is used once the current set puts its read time inside one segment (repeated as the
set shrinks). The set is a convex polygon in (s at u_A, s at u_B), handled by linear programming
(scipy.optimize.linprog, HiGHS): empty -> 'inconsistent' (the model or the data is wrong: not mapped). Several
offset choices left -> the union is kept.
Certified (map ok) when the spread of s (largest minus smallest over the set) is <= SPREAD_MAX_US [ĐỀ XUẤT 2 ms,
Liam 16/11] at both ends of [t0, t0 + T_cmd] (t0 = sender t = 0 on the ESP32 clock; the spread is convex in u, so
the ends bound it inside). The map given is the midpoint line of the two end ranges: its error is at most half the
spread inside the window, if the model holds.

Sender t = 0 (Q8 (a)). The first frame with a non-zero command carries the schedule sample k_a; the frame sent k_a x
20 ms of Pi time earlier (t_send_ns) is the sample 0 frame. Its Pi send on the H7 clock is only known in an interval
(sender_interval, S2M1-4, -5): the H7 receive stamp lies between the Pi t_send and t_recv of the transfer, and a frame
the H7 did not answer has its receive between the answered frames around it. The middle of that interval, mapped to
the ESP32 clock by the midpoint map, is sender_t0_us; sender_spread_us = the spread of the map there + the interval
width; certified only when it is <= SPREAD_MAX_US too.
Plant at a tick: frame state interpolated at the fractional plant step of s (theta unwrapped, wrapped back to
(-pi, pi]); across frames the H7 did not answer the step is only known in [a, b]: the row is left empty (n_gap_rows,
S2M1-5). Outside the frame log: empty (no extrapolation, P2-3).
Counts the edge model cannot place (S2M1-2): past the first untrusted edge of a wheel, the number of true edges is not
known either; lines whose count lies beyond the trusted prefix of that segment, and every later segment of the wheel,
bound nothing. The rest bound (S2M1-3) uses edge m + 1 of the first start (m pins that may be high), since a negative
forced-low step can be undone by the first edges.
Not mapped either (S2M4-1): a run with a frame whose apply window is wider than a quarter of the half period in
effect around it (wide_windows: the edge model's one-callback-per-window assumption). Not mapped either: a frame log
with mosi_true (a run with --faults, O-3), a run whose '#us_end' reports cut ticks
(us_cut, S2P2-2), a wheel that never starts, a log without STILL_MIN_S of rest before the start.
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, '..', 'rpi5'), HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import hil_edge_map as EM  # noqa: E402
import s02_cmd_path  # noqa: E402

WHEELS = ('fl_count', 'fr_count', 'rl_count', 'rr_count')
SIGN = (1, -1, 1, -1)                 # encoder_gen.c ENC_DIR_SIGN
OMEGA_MIN = EM.OMEGA_MIN              # 0.3 rad/s
RETIME_MARGIN = 3                     # encoder_gen.c ENC_RETIME_MARGIN
READ_US = EM.J_READ_US                # AGV LOG_CNT_WIN_US: counts read within this of t_now
RHO_PPM = EM.RHO_MAX_PPM              # ESP32 vs H7 clock rate bound (L100)
RHO_PI_PPM = 1000.0                   # [ĐỀ XUẤT] Pi vs H7 clock rate bound, same number as L100 (Liam 17/11
                                      # CODE_S02 "1000 ppm nhu ESP32 (Recommended)"; not measured)
STILL_MIN_S = 1.0                     # [ĐỀ XUẤT] Liam 16/11 CODE_S02 "Dung so de xuat"
SPREAD_MAX_US = 2000.0                # [ĐỀ XUẤT] Liam 16/11 CODE_S02 "Dung so de xuat"
O_FIRST = 2                           # a start forces two pins low: at most 2 counts
MAX_COMBOS = 25                       # offset combinations kept across wheels
TRUST_FRAC = 0.25                     # an edge interval wider than this x the edge spacing ends the trusted edges
TOL_US = 2.0                          # timer tick (1 us: the H7 compare fires within the tick) and rounding
MAX_ITER = 30
END_MARGIN_US = 1_000_000.0           # [ĐỀ XUẤT] end bound (CODE_S02 09/12, Liam 09/12 "lam het di ... cu sua di"):
                                      # the last motor-on ESP32 line is read before the last applied frame + this.
                                      # The DUT turns its motors off on SWA off (iBUS from the H7), which the Pi sends
                                      # in the tail frames of the run (manifest swa_tail_complete); measured on the 34
                                      # runs certified without it (S02 2026-12-02_run05): 10.5-28.5 ms before the last
                                      # frame, so 1 s is ~35 x the largest seen
PLANT_COLUMNS = ['timestamp_us', 'x', 'y', 'theta', 'vx_w', 'vy_w', 'vx_b', 'vy_b', 'wz', 'w1', 'w2', 'w3', 'w4']


# ---------------------------------------------------------------------------------------------------------------
# EncoderGen, edge by edge (encoder_gen.c)

def simulate_edges(apply_us, width_us, om32):
    """Edges of the four wheels for frames applied at apply_us (H7 us, increasing; the true apply lies in
    [apply, apply + width_us]) with the H7 float32 wheel speeds om32 (n, 4). One dict per wheel:
      t, lo, hi   simulated edge times and the interval of (true time - t)
      seg         segment of each edge; segment 0 is the rest before the first start, a new segment begins at
                  every start and every stop
      segs        per segment: t0, w0 (its boundary's apply window), kind ('rest', 'start', 'stop'), dir,
                  o_lo, o_hi (count the boundary itself may add: forced-low pins at a start, |o| <= pins high;
                  edges that may fall either side of a stop), n_before (simulated signed count before it),
                  first_edge (index of its first edge), n_edges; open_hi (moving segment only, S2M5-1): a pending
                  edge may truly come before its end, so the segment may hold more true edges than n_edges
      t_end       last apply time (edges are simulated up to it)."""
    apply_us = np.asarray(apply_us, dtype=float)
    width_us = np.asarray(width_us, dtype=float)
    hp_all, amb_all = EM.h7_half_period(om32)
    out = []
    for w in range(4):
        om = om32[:, w]
        d_all = np.where(om > np.float32(OMEGA_MIN), 1, np.where(om < -np.float32(OMEGA_MIN), -1, 0))
        t_l, lo_l, hi_l, sg_l = [], [], [], []
        segs = [dict(t0=-math.inf, w0=0.0, kind='rest', dir=0, o_lo=0, o_hi=0, n_before=0, first_edge=0)]
        st = dict(dir=0, hp=0.0, amb=False, ncount=0, last=None)   # last: (T, W, hp_old, hp_new) of the last retime
        nxt = [math.inf, math.inf]           # pending edge of A, B
        err = [[0.0, 0.0], [0.0, 0.0]]
        own = [[0.0, 0.0], [0.0, 0.0]]       # part of err added by each channel's own callbacks since the last
                                             # start or retime (the rest is common to A and B)
        level = [None, None]                 # pin levels; None: unknown (before the first start of the log)

        def emit_until(T):
            """Edges up to apply time T; each callback adds the current half period (encoder_gen.c callback)."""
            while st['dir'] != 0:
                ch = 0 if nxt[0] <= nxt[1] else 1
                e = nxt[ch]
                if e > T:
                    break
                lo, hi = err[ch]
                t_l.append(e); lo_l.append(lo); hi_l.append(hi); sg_l.append(len(segs) - 1)
                st['ncount'] += st['dir']
                if level[ch] is not None:
                    level[ch] ^= 1
                hp = st['hp']
                d_lo, d_hi = (-1.0, 1.0) if st['amb'] else (0.0, 0.0)
                nxt[ch] = e + hp
                err[ch] = [lo + d_lo, hi + d_hi]
                own[ch] = [own[ch][0] + d_lo, own[ch][1] + d_hi]
                lr = st['last']
                if lr is not None and e + lo <= lr['T'] + lr['W']:
                    # this callback may have come before the true apply of the last retime: it then added the old half
                    # period and the retime (after it) took the other channel first, which kept its old pending edge
                    # y_old; this one follows at y_old + hp_new / 2. Both channels move by
                    # delta = (y_old - e) - hp_new / 2 (common; (hp_old - hp_new) / 2 when A and B were half a period
                    # apart). Not the first callback of the retime's leader: the whole hp change.
                    if ch == lr['lead'] and not lr['used']:
                        dl = (lr['y_old'] - e) - lr['hp_new'] / 2.0
                        lo_d, hi_d = min(0.0, dl), max(0.0, dl)
                    else:
                        dh = lr['hp_old'] - lr['hp_new']
                        lo_d, hi_d = min(0.0, dh), max(0.0, dh)
                    lr['used'] = True
                    for c2 in (0, 1):
                        err[c2] = [err[c2][0] + lo_d, err[c2][1] + hi_d]

        def earliest(ch):
            """Earliest true time of the pending edge of channel ch (inf when none)."""
            if not math.isfinite(nxt[ch]):
                return math.inf
            first = nxt[ch] + err[ch][0]
            lr = st['last']
            if lr is not None and first <= lr['T'] + lr['W']:
                # a callback inside the last retime's window may still take the other half period
                first -= abs(lr['hp_old'] - lr['hp_new']) + lr['hp_new']
            return first

        def close_open(T):
            # S2M5-1 (Codex round 5 of v3): a pending edge whose simulated time is past the end T of the moving
            # segment (stop, reversal, end of the log) but whose true time may come before it (a callback in a retime
            # window, the other channel then first: _retime) is a true edge of this segment the model never emits, so
            # counts above the segment's simulated edges bind nothing there (_Wheel.bounds), as past an untrusted edge
            if st['dir'] != 0 and min(earliest(0), earliest(1)) <= T + TOL_US:
                segs[-1]['open_hi'] = True

        def stop_boundary(T, W):
            # emitted edges whose true time may be after the true stop (every edge of the segment with t + hi > T),
            # and edges that may come before it: the true stop is anywhere in [T, T + W], so each channel may go on
            # with its callbacks (+ hp each, - 1 us with float ambiguity) up to T + W; with a window wider than half a
            # period that is many edges, not one per channel (S2M3-1, Codex round 3 of v3)
            close_open(T)
            k0 = segs[-1]['first_edge']
            late = sum(1 for k in range(k0, len(t_l)) if t_l[k] + hi_l[k] > T)
            step = max(st['hp'] - (1.0 if st['amb'] else 0.0), 1.0)
            early = 0
            for ch in (0, 1):
                first = earliest(ch)
                if first <= T + W:
                    early += int(math.floor((T + W - first) / step)) + 1
            d = st['dir']
            o_lo, o_hi = (-late, early) if d > 0 else (-early, late)
            segs.append(dict(t0=T, w0=W, kind='stop', dir=0, o_lo=o_lo, o_hi=o_hi, n_before=st['ncount'],
                             first_edge=len(t_l)))
            if late or early:
                level[0] = level[1] = None
            st['dir'], st['last'] = 0, None
            nxt[0] = nxt[1] = math.inf

        for f in range(len(apply_us)):
            T, W = float(apply_us[f]), float(width_us[f])
            emit_until(T)
            new_dir, hpn, ambn = int(d_all[f]), float(hp_all[f, w]), bool(amb_all[f, w])
            if new_dir == 0:
                if st['dir'] != 0:
                    stop_boundary(T, W)
                continue
            if st['dir'] == 0 or new_dir != st['dir']:
                if st['dir'] != 0:                    # reversal: _stop, then _start_wheel
                    stop_boundary(T, W)
                m = 2 if None in level else int(level[0]) + int(level[1])
                segs.append(dict(t0=T, w0=W, kind='start', dir=new_dir, o_lo=-m, o_hi=m, n_before=st['ncount'],
                                 first_edge=len(t_l), hp_min=hpn))
                level[0] = level[1] = 0
                st.update(dir=new_dir, hp=hpn, amb=ambn, last=None)
                h2 = float(int(hpn) >> 1)
                a_off, b_off = (hpn, hpn + h2) if new_dir * SIGN[w] > 0 else (hpn + h2, hpn)
                a1 = 1.0 if ambn else 0.0
                nxt[0], nxt[1] = T + a_off, T + b_off
                err[0], err[1] = [-a1, W + a1], [-a1, W + a1]
                own[0], own[1] = [0.0, 0.0], [0.0, 0.0]
                continue
            segs[-1]['hp_min'] = min(segs[-1]['hp_min'], hpn)
            if hpn != st['hp']:
                # an edge just before T whose true time may be after the true apply: its callback then added the new
                # half period and this retime saw the other channel first (the mirror case of emit_until)
                pre = [k for k in range(max(0, len(t_l) - 2), len(t_l))
                       if sg_l[k] == len(segs) - 1 and t_l[k] + hi_l[k] >= T]
                hp_old = st['hp']
                ch_pre = None
                if pre:
                    k = pre[-1]                        # its channel: the one now pending at t + hp_old
                    ch_pre = 0 if abs(nxt[0] - (t_l[k] + hp_old)) <= abs(nxt[1] - (t_l[k] + hp_old)) else 1
                lead, y_old = _retime(nxt, err, own, T, W, hpn, new_dir * SIGN[w], ambn)
                if pre:
                    e = t_l[pre[-1]]
                    if ch_pre is not None and ch_pre != lead:
                        # the true callback came after the true apply: that channel was first (pending e), kept e,
                        # the other followed at e + hp_new / 2, then the callback added hp_new: both channels move
                        # by delta = e + hp_new / 2 - (new simulated leader edge)
                        dl = e + hpn / 2.0 - nxt[lead]
                        lo_d, hi_d = min(0.0, dl), max(0.0, dl)
                    else:
                        dh = hp_old - hpn
                        lo_d, hi_d = min(0.0, -dh), max(0.0, -dh)
                    for c2 in (0, 1):
                        err[c2] = [err[c2][0] + lo_d, err[c2][1] + hi_d]
                st['last'] = dict(T=T, W=W, hp_old=hp_old, hp_new=hpn, lead=lead, y_old=y_old, used=False)
                st.update(hp=hpn, amb=ambn)
            else:
                st['amb'] = st['amb'] or ambn
        if len(apply_us):
            close_open(float(apply_us[-1]))           # lines are placed up to the last apply only (segment_of)
        ed = dict(t=np.array(t_l), lo=np.array(lo_l), hi=np.array(hi_l), seg=np.array(sg_l, dtype=np.int64),
                  segs=segs, t_end=float(apply_us[-1]) if len(apply_us) else -math.inf)
        cnt = np.bincount(ed['seg'], minlength=len(segs)) if len(t_l) else np.zeros(len(segs), dtype=np.int64)
        for k, s in enumerate(segs):
            s['n_edges'] = int(cnt[k])
        out.append(ed)
    return out


def _retime(nxt, err, own, T, W, hpn, phase, amb):
    """encoder_gen.c _retime at apply T (true apply A in [T, T + W]): the channel whose edge comes first keeps it, or
    takes T + hp if that is sooner; the other follows it by hp / 2. The true new edge is min(old + err, A + hp). The
    two pending edges share the error common to both channels; only their own callback terms (own) can swap their
    order: when they can, the true first channel may be the other one and both are widened by hp / 2."""
    d1, d2 = nxt[0] - T, nxt[1] - T
    ch = 0 if ((d1 < d2) if d1 != d2 else (phase > 0)) else 1
    old = nxt[ch]
    lo_o, hi_o = err[ch]
    sim = old if ((old - T) <= hpn or hpn < RETIME_MARGIN) else T + hpn
    a1 = 1.0 if amb else 0.0
    new = [min(old + lo_o, T + hpn) - sim - a1, min(old + hi_o, T + W + hpn) - sim + a1]
    o = 1 - ch
    gap = nxt[o] - nxt[ch]                         # >= 0: o comes second in simulation
    if gap <= own[ch][1] - own[o][0]:
        new = [new[0] - hpn / 2.0, new[1] + hpn / 2.0]
    y_old = nxt[o]
    nxt[ch], nxt[o] = sim, sim + float(int(hpn) >> 1)
    err[ch], err[o] = list(new), list(new)
    own[0], own[1] = [0.0, 0.0], [0.0, 0.0]
    return ch, y_old


# ---------------------------------------------------------------------------------------------------------------
# The set of maps

class _Wheel:
    """Count lookups of one wheel's simulated edges."""

    def __init__(self, ed):
        self.t, self.lo, self.hi = ed['t'], ed['lo'], ed['hi']
        self.segs = ed['segs']
        self.t_end = ed['t_end']
        self.s_from = np.array([s['t0'] + s['w0'] for s in self.segs])      # a segment holds after its window
        self.s_to = np.array([s['t0'] for s in self.segs[1:]] + [math.inf])
        self.dir = np.array([s['dir'] for s in self.segs])
        self.n0 = np.array([s['n_before'] for s in self.segs], dtype=float)
        self.e0 = np.array([s['first_edge'] for s in self.segs], dtype=np.int64)
        self.m = np.array([s['n_edges'] for s in self.segs], dtype=np.int64)
        self.open_hi = np.array([bool(s.get('open_hi', False)) for s in self.segs])
        # offset of segment s >= 1 is O (first start) + what boundaries 2..s may add
        add_lo = np.zeros(len(self.segs))
        add_hi = np.zeros(len(self.segs))
        for k in range(2, len(self.segs)):
            add_lo[k] = add_lo[k - 1] + self.segs[k]['o_lo']
            add_hi[k] = add_hi[k - 1] + self.segs[k]['o_hi']
        self.add_lo, self.add_hi = add_lo, add_hi
        self.first_m = int(self.segs[1]['o_hi']) if len(self.segs) > 1 else 0
        # trusted edges: inside each segment, up to the first edge whose interval is wider than TRUST_FRAC of the
        # spacing to its neighbours (past it, which simulated edge is which true edge is not certain; checked against
        # encoder_gen.c in the tests); an untrusted edge bounds nothing
        self.trusted = np.zeros(len(self.t), bool)
        seg = ed['seg']
        self.seg = seg
        # S2M1-2 (Codex round 1 of v3): past the first untrusted edge of a wheel the number of true edges is not known
        # either (an apply inside its window can add or drop edges at every retime: 1730 true counts against 1484
        # simulated in the Codex case, checked with encoder_gen.c), so counts beyond the trusted prefix of that segment
        # and every later segment of the wheel bound nothing and refuse nothing (use_until)
        self.broken_seg, self.n_trust = len(self.segs), 0
        for k, sg in enumerate(self.segs):
            i = np.flatnonzero(seg == k)
            if i.size == 0:
                continue
            tt = self.t[i]
            gap = np.minimum(np.r_[np.diff(tt), np.inf], np.r_[np.inf, np.diff(tt)])
            wide = np.flatnonzero(self.hi[i] - self.lo[i] > TRUST_FRAC * gap)
            self.trusted[i[:wide[0] if wide.size else i.size]] = True
            if wide.size and k < self.broken_seg:
                self.broken_seg, self.n_trust = k, int(wide[0])

    def segment_of(self, r_lo, r_hi):
        """Segment index holding the whole read interval [r_lo, r_hi] (arrays), -1 where none."""
        s = np.searchsorted(self.s_from, r_lo, side='right') - 1
        ok = (s >= 0) & (r_hi < self.s_to[np.clip(s, 0, None)]) & (r_hi <= self.t_end)
        return np.where(ok, s, -1)

    def bounds(self, s, n_obs, O):
        """Arrays (t_min, t_max, ok, use) of the true read time for lines on segments s with counts n_obs (relative
        to the rest count) and first-segment offset O: the read comes at or after edge k1 and before edge k2 + 1 of
        the segment (k edges since its start); -inf / +inf when no edge bounds it; ok False when no count fits; use
        False for a line the edge model cannot place (S2M1-2: a segment after the wheel's first untrusted edge, or
        a count beyond the trusted prefix of that segment): no bound, no refusal."""
        s = np.asarray(s, dtype=np.int64)
        n_obs = np.asarray(n_obs, dtype=float)
        first = s >= 1
        o_lo = np.where(first, O + self.add_lo[s], 0.0)
        o_hi = np.where(first, O + self.add_hi[s], 0.0)
        v_lo, v_hi = n_obs - o_hi, n_obs - o_lo
        d = self.dir[s]
        n0 = self.n0[s]
        rest = d == 0
        ka, kb = (v_lo - n0) * d, (v_hi - n0) * d
        k1 = np.ceil(np.minimum(ka, kb) - 1e-9)
        k2 = np.floor(np.maximum(ka, kb) + 1e-9)
        m = self.m[s]
        bseg = s == self.broken_seg
        use = (s < self.broken_seg) | (bseg & (k1 <= self.n_trust))
        use &= ~(self.open_hi[s] & (k1 > m))            # S2M5-1: more true edges than simulated may come before its end
        ok = np.where(rest, (v_lo <= n0) & (n0 <= v_hi), (k2 >= 0) & (k1 <= m) & (k1 <= k2))
        k1c = np.clip(k1, 0, None).astype(np.int64)
        k2c = np.clip(k2, None, m).astype(np.int64)
        i_lo = np.clip(self.e0[s] + k1c - 1, 0, max(len(self.t) - 1, 0))
        i_hi = np.clip(self.e0[s] + k2c, 0, max(len(self.t) - 1, 0))
        if len(self.t):
            t_min = np.where(~rest & (k1c >= 1) & self.trusted[i_lo], self.t[i_lo] + self.lo[i_lo] - TOL_US, -np.inf)
            t_max = np.where(~rest & (k2c < m) & self.trusted[i_hi], self.t[i_hi] + self.hi[i_hi] + TOL_US, np.inf)
        else:
            t_min, t_max = np.full(len(s), -np.inf), np.full(len(s), np.inf)
        return t_min, t_max, ok | ~use, use


class MapSet:
    """Maps s(u) = u + off + (1 - l) xA + l xB, l = (u - uA) / (uB - uA): x = (xA, xB) the H7 time at uA, uB minus
    (u + off), in us. Rows A x <= b; the rate bound |(s(uB) - s(uA)) / (uB - uA) - 1| <= RHO_PPM."""

    def __init__(self, uA, uB, off):
        self.uA, self.uB, self.off = float(uA), float(uB), float(off)
        L = self.uB - self.uA
        r = RHO_PPM * 1e-6 * L
        self.A = [np.array([[1.0, -1.0], [-1.0, 1.0]])]
        self.b = [np.array([r, r])]

    def lam(self, u):
        return (np.asarray(u, dtype=float) - self.uA) / (self.uB - self.uA)

    def rows_le(self, u, v):
        """Rows of s(u) <= v (arrays)."""
        l = self.lam(u)
        return np.column_stack([1.0 - l, l]), np.asarray(v, dtype=float) - np.asarray(u, dtype=float) - self.off

    def rows_ge(self, u, v):
        A, b = self.rows_le(u, v)
        return -A, -b

    def add(self, A, b):
        self.A.append(np.atleast_2d(A))
        self.b.append(np.atleast_1d(b))

    def _ab(self, extra):
        A = np.vstack(self.A + [e[0] for e in extra if len(e[1])])
        b = np.concatenate(self.b + [e[1] for e in extra if len(e[1])])
        return A, b

    def extent(self, u, extra=()):
        """(min, max) of s(u) over the polygon with the extra rows (H7 us), None if empty; -inf / +inf on a side
        the rows do not bound (an unbounded set is not an empty one)."""
        A, b = self._ab(extra)
        l = float(self.lam(u))
        c = np.array([1.0 - l, l])
        lo, hi = _lp(c, A, b), _lp(-c, A, b)
        if lo is None or hi is None:
            return None
        base = float(u) + self.off
        return (-math.inf if lo is UNBOUNDED else base + float(c @ lo),
                math.inf if hi is UNBOUNDED else base + float(c @ hi))

    def feasible(self, extra=()):
        A, b = self._ab(extra)
        return _lp(np.zeros(2), A, b) is not None


UNBOUNDED = object()


def _lp(c, A, b):
    """Minimiser of c x subject to A x <= b; None when infeasible; UNBOUNDED when c x has no lower bound (a set
    the counts do not bound on that side, e.g. no rest bound and no line yet: not 'inconsistent'). Any other
    solver status raises."""
    from scipy.optimize import linprog
    r = linprog(c, A_ub=A, b_ub=b, bounds=[(None, None), (None, None)], method='highs')
    if r.status == 0:
        return r.x
    if r.status == 3:
        return UNBOUNDED
    if r.status == 2:
        return None
    raise ValueError(f'linprog status {r.status}: {r.message}')


def _wheel_rows(ms, wheel, te, n_obs, seg_of_line, O):
    """(A, b) rows of the used lines of one wheel for first-segment offset O, or None when a line fits no count.
    The ESP32 reads its counts in [s(u), s(u) + READ_US]: read >= t_min needs s(u) >= t_min - READ_US, read < t_max
    needs s(u) < t_max."""
    j = np.flatnonzero(seg_of_line >= 0)
    if j.size == 0:
        return np.zeros((0, 2)), np.zeros(0)
    t_min, t_max, ok, use = wheel.bounds(seg_of_line[j], n_obs[j], O)
    if not np.all(ok):
        return None
    j, t_min, t_max = j[use], t_min[use], t_max[use]
    out_A, out_b = [], []
    m = np.isfinite(t_min)
    if m.any():
        A, b = ms.rows_ge(te[j][m], t_min[m] - READ_US)
        out_A.append(A); out_b.append(b)
    m = np.isfinite(t_max)
    if m.any():
        A, b = ms.rows_le(te[j][m], t_max[m])
        out_A.append(A); out_b.append(b)
    if not out_A:
        return np.zeros((0, 2)), np.zeros(0)
    return np.vstack(out_A), np.concatenate(out_b)


def _rest_bound(wheel, O):
    """Latest H7 time at which the count of a wheel can still read its rest count c0, for first-start offset O (the
    forced-low step of the first start; S2M1-3 per offset, Codex round 1 of v3). After the start the count is
    c0 + O + d k (k edges, d the direction): O = 0 leaves c0 at the first edge; O d > 0 leaves it at the start and
    never comes back; O d < 0 dips at the start and is back at c0 after |O| edges, leaving it at edge |O| + 1. The
    start window [S, S + W] is always allowed (the forced-low step itself may pass through c0). inf when the edge
    that ends it is not simulated or not trusted (no bound)."""
    s1 = wheel.segs[1]
    S, W, d = s1['t0'], s1['w0'], s1['dir']
    end = S + W + TOL_US
    if O * d > 0:
        return end
    k = abs(int(O))                                  # 0-based index of the edge that leaves c0
    i = s1['first_edge'] + k
    if not (s1['n_edges'] > k and i < wheel.t.size and bool(wheel.trusted[i])):
        return math.inf
    return max(float(wheel.t[i] + wheel.hi[i] + TOL_US), end)


def _rest_holds(wheel, O, n_j1):
    """S2M2-1 (Codex round 2 of v3): may the rest bound of first-start offset O be used? It places the last line at
    c0 (j0) before c0 is left in segment 1; that fails only if j0 is read after the next boundary of segment 1 (a stop
    or a reversal that cancels the ending edge, or brings the count back to c0 later). Then j1, the first changed
    line, is read after that boundary too, so its count n_j1 (relative to c0) must be one the wheel can show there.
    That range is built segment by segment (the count is monotonic inside a segment): the start offset O, each later
    boundary's o_lo..o_hi, and per moving segment its edge count, exact before the wheel's first untrusted edge; from
    the segment of that edge on, between the trusted edges certainly before the next boundary and an upper bound
    4 ceil(duration / hp_min) + 4 (each channel's edges are at least hp_min / 2 apart in encoder_gen.c); a moving
    last segment goes on past the frame log (no bound on that side). n_j1 outside the range: the bound holds. No
    later boundary: it holds."""
    segs = wheel.segs
    if len(segs) <= 2:
        return True
    v_lo = v_hi = float(O)
    h_lo, h_hi = math.inf, -math.inf
    for k in range(1, len(segs)):
        sg = segs[k]
        if k >= 2:
            h_lo, h_hi = min(h_lo, v_lo), max(h_hi, v_hi)          # the count at the boundary itself
            v_lo, v_hi = v_lo + sg['o_lo'], v_hi + sg['o_hi']
        d = sg['dir']
        if d != 0:
            last = k == len(segs) - 1
            if k < wheel.broken_seg:
                n_lo = n_hi = float(sg['n_edges'])
            else:
                if k == wheel.broken_seg:
                    i = np.arange(sg['first_edge'], sg['first_edge'] + sg['n_edges'])
                    nxt = segs[k + 1]['t0'] if not last else math.inf
                    n_lo = float(np.sum(wheel.trusted[i] & (wheel.t[i] + wheel.hi[i] < nxt)))
                else:
                    n_lo = 0.0
                if last:
                    n_hi = math.inf
                else:
                    dur = segs[k + 1]['t0'] + segs[k + 1]['w0'] - sg['t0']
                    n_hi = max(float(sg['n_edges']), 4.0 * math.ceil(dur / sg['hp_min']) + 4.0)
            if last and k < wheel.broken_seg:
                n_hi = math.inf                                     # it goes on past the frame log
            lo_n, hi_n = (n_lo, n_hi) if d > 0 else (-n_hi, -n_lo)
            if k >= 2:
                h_lo, h_hi = min(h_lo, v_lo, v_lo + lo_n), max(h_hi, v_hi, v_hi + hi_n)
            v_lo, v_hi = v_lo + lo_n, v_hi + hi_n
        elif k >= 2:
            h_lo, h_hi = min(h_lo, v_lo), max(h_hi, v_hi)
    h_lo, h_hi = min(h_lo, v_lo), max(h_hi, v_hi)
    return not (h_lo - 1e-9 <= float(n_j1) <= h_hi + 1e-9)


def _mix(l, x, y):
    """(1 - l) x + l y for l in [0, 1], with an infinite end weighted 0 (l = 0 or 1) taken as 0, not NaN (0 x inf);
    a lower end is never +inf nor an upper end -inf, so no inf - inf."""
    l = np.asarray(l, dtype=float)
    with np.errstate(invalid='ignore'):
        v = (1 - l) * x + l * y
    return np.where(l == 0, x, np.where(l == 1, y, v))


def wide_windows(width_us, om32):
    """S2M4-1 (Codex round 4 of v3; Liam 17/11 CODE_S02 "Tu choi luot cua so rong (Recommended)"): (frame, wheel,
    window, limit) of the frames whose apply window is wider than TRUST_FRAC x half of the smaller half period in
    effect around it (the previous frame's or its own, moving wheels only). The edge model assumes at most one
    callback per channel inside one window (a retime or a stop keeps the old half period until its true apply);
    a wider window can hide many edges (Codex rounds 3, 4: windows of 2 ms). CLOSED_LOOP/2026-11-14_run01: the
    largest window over that limit's base is 0.08-0.10, i.e. a third of it."""
    hp, _ = EM.h7_half_period(om32)
    moving = np.abs(np.asarray(om32)) > np.float32(OMEGA_MIN)
    hpm = np.where(moving, hp, np.inf)
    prev = np.vstack([np.full((1, hpm.shape[1]), np.inf), hpm[:-1]])
    lim = TRUST_FRAC * np.minimum(hpm, prev) / 2.0
    w = np.asarray(width_us, dtype=float)[:, None]
    f, wh = np.nonzero(w > lim)
    return [(int(a), int(b), float(w[a, 0]), float(lim[a, b])) for a, b in zip(f, wh)]


def certify(te_us, counts, apply_us, width_us, om32, t_window=None, end_bound=None):
    """The set of maps s = a + b u (H7 us of an ESP32 time u in us) that agree with every count (module docstring).
    te_us (m,), counts (m, 4) of the motor-on ESP32 lines (NaN: not used); apply_us, width_us, om32 of the applied
    frames. t_window(a, b) -> (u0, u1): ESP32 times whose spread certifies (default the first and last line).
    end_bound (u, s_max) or None: one more row, s(u) <= s_max (map_run: the last motor-on line, END_MARGIN_US).
    Returns dict ok, reason, a, b, spread_us, offsets (kept first-start offsets per wheel combination), n_rows,
    n_lines, n_iter, ext (u -> (min, max) of s over the set)."""
    te = np.asarray(te_us, dtype=float)
    counts = np.asarray(counts, dtype=float)
    res = dict(ok=False, reason='', a=None, b=None, spread_us=None, offsets=None, n_rows=0, n_iter=0)
    if len(te) < 2:
        res['reason'] = 'fewer than two ESP32 lines'
        return res
    wide = wide_windows(width_us, om32)
    if wide:
        f, w, wd, lim = wide[0]
        res['reason'] = (f'apply_window_too_wide ({len(wide)} frame-wheels; first: frame {f}, wheel {w}: '
                         f'{wd:.0f} us > {lim:.0f} us)')
        return res
    wh = [_Wheel(e) for e in simulate_edges(apply_us, width_us, om32)]
    starts = []
    for w in range(4):
        if len(wh[w].segs) < 2:
            res['reason'] = f'wheel {w} never starts in the frame log'
            return res
        S, W = wh[w].segs[1]['t0'], wh[w].segs[1]['w0']
        if S - float(apply_us[0]) < STILL_MIN_S * 1e6:
            res['reason'] = f'no_standstill_start (wheel {w}: {(S - apply_us[0]) * 1e-6:.3f} s of frames at rest)'
            return res
        c = counts[:, w]
        idx = np.flatnonzero(np.isfinite(c))
        if idx.size == 0:
            res['reason'] = f'wheel {w}: no count'
            return res
        c0 = c[idx[0]]
        ch = idx[c[idx] != c0]
        if ch.size == 0:
            res['reason'] = f'wheel {w}: the count never changes'
            return res
        j1 = int(ch[0])
        j0 = int(idx[idx < j1][-1])
        if te[j0] - te[idx[0]] < STILL_MIN_S * 1e6:
            res['reason'] = (f'no_standstill_start (wheel {w}: {(te[j0] - te[idx[0]]) * 1e-6:.3f} s of ESP32 lines at '
                             'rest)')
            return res
        # S2M1-3 (Codex round 1 of v3): the forced-low step of the start can be -1 or -2 and the first edges bring the
        # count back to c0, so the count can still read c0 until edge m + 1 (m = pins that may be high, <= 2), not
        # only until the first edge; no trusted edge there: no bound
        mf = wh[w].first_m
        i1 = wh[w].segs[1]['first_edge'] + mf
        ok1 = (wh[w].segs[1]['n_edges'] > mf and i1 < wh[w].t.size and bool(wh[w].trusted[i1]))
        e1 = wh[w].t[i1] + wh[w].hi[i1] + TOL_US if ok1 else math.inf
        # S2M2-1 (Codex round 2 of v3): the bound needs the last line at c0 to be read in segment 1 (_rest_holds)
        hold = all(_rest_holds(wh[w], O, c[j1] - c0) for O in range(-mf, mf + 1))
        starts.append(dict(c0=c0, j0=j0, j1=j1, S=S, W=W, first_change_max=max(e1, S + W) if hold else math.inf))
    uA, uB = te[0], te[-1]
    ms = MapSet(uA, uB, starts[0]['S'] - te[starts[0]['j1']])
    if end_bound is not None:                     # (u, s_max): line read at ESP32 time u before H7 time s_max
        ms.add(*ms.rows_le(np.array([float(end_bound[0])]), [float(end_bound[1])]))
    for st in starts:
        ms.add(*ms.rows_ge(te[[st['j1']]], [st['S'] - READ_US]))          # first changed line: read >= the start
        if math.isfinite(st['first_change_max']):
            ms.add(*ms.rows_le(te[[st['j0']]], [st['first_change_max']]))  # last unchanged: read before the change
    n_obs = [counts[:, w] - starts[w]['c0'] for w in range(4)]
    seg_of = [np.full(len(te), -1, dtype=np.int64) for _ in range(4)]
    O_set = [list(range(-wh[w].first_m, wh[w].first_m + 1)) for w in range(4)]
    rows = {}                                     # (w, O) -> rows
    combos = [None]
    box_prev = None
    n_iter = 0

    def combo_rows(cb):
        return [rows[(w, cb[w])] for w in range(4)]

    def ext(u, cbs):
        lo, hi = math.inf, -math.inf
        for cb in cbs:
            e = ms.extent(u, () if cb is None else combo_rows(cb))
            if e is not None:
                lo, hi = min(lo, e[0]), max(hi, e[1])
        return None if lo == math.inf else (lo, hi)

    while True:
        n_iter += 1
        eA, eB = ext(uA, combos), ext(uB, combos)
        if eA is None or eB is None:
            res.update(reason='inconsistent (no map agrees with every count)', n_iter=n_iter)
            return res
        # localise lines: their read interval inside one segment of the wheel
        l = ms.lam(te)
        s_lo = np.minimum(_mix(l, eA[0], eB[0]), _mix(l, eA[1], eB[1]))
        s_hi = np.maximum(_mix(l, eA[0], eB[0]), _mix(l, eA[1], eB[1]))
        # (1 - l) eA + l eB is the extent of s at u only between uA and uB: there l is in [0, 1]
        added = 0
        for w in range(4):
            free = (seg_of[w] < 0) & np.isfinite(counts[:, w])
            if not free.any():
                continue
            sg = wh[w].segment_of(s_lo, s_hi + READ_US)
            new = free & (sg >= 0)
            seg_of[w][new] = sg[new]
            added += int(new.sum())
        keep = []
        for w in range(4):
            ok_O = []
            for O in O_set[w]:
                r = _wheel_rows(ms, wh[w], te, n_obs[w], seg_of[w], O)
                rb = _rest_bound(wh[w], O) if _rest_holds(wh[w], O, n_obs[w][starts[w]['j1']]) else math.inf
                if r is not None and math.isfinite(rb):      # last line at c0: read before c0 is left for this O
                    A1, b1 = ms.rows_le(te[[starts[w]['j0']]], [rb])
                    r = (np.vstack([r[0], A1]), np.concatenate([r[1], b1]))
                if r is not None and ms.feasible([r]):
                    rows[(w, O)] = r
                    ok_O.append(O)
            if not ok_O:
                res.update(reason=f'inconsistent (wheel {w}: no first-start offset fits the counts)', n_iter=n_iter)
                return res
            keep.append(ok_O)
        O_set = keep
        n_cb = int(np.prod([len(x) for x in O_set]))
        if n_cb > MAX_COMBOS:
            res.update(reason=f'offsets ambiguous ({[len(x) for x in O_set]} choices per wheel)', n_iter=n_iter)
            return res
        import itertools
        combos = [cb for cb in itertools.product(*O_set) if ms.feasible(combo_rows(cb))]
        if not combos:
            res.update(reason='inconsistent (no map agrees with every count)', n_iter=n_iter)
            return res
        box = (ext(uA, combos), ext(uB, combos))
        if added == 0 and box_prev is not None and all(x == y or abs(x - y) <= 0.5 for p, q in zip(box, box_prev)
                                                        for x, y in zip(p, q)):
            break
        box_prev = box
        if n_iter >= MAX_ITER:
            res.update(reason=f'set did not settle in {MAX_ITER} passes', n_iter=n_iter)
            return res
    res['n_iter'] = n_iter
    res['offsets'] = [list(cb) for cb in combos]
    res['n_lines'] = [int((seg_of[w] >= 0).sum()) for w in range(4)]
    res['n_rows'] = int(sum(len(ms.b[i]) for i in range(len(ms.b)))
                        + max(sum(len(rows[(w, cb[w])][1]) for w in range(4)) for cb in combos))
    E = lambda u: ext(u, combos)                     # noqa: E731
    u0, u1 = uA, uB

    def mid_line(u0, u1):
        e0, e1 = E(u0), E(u1)
        m0, m1 = 0.5 * (e0[0] + e0[1]), 0.5 * (e1[0] + e1[1])
        b = (m1 - m0) / (u1 - u0)
        return m0 - b * u0, b, e0, e1
    e0, e1 = E(u0), E(u1)
    if not all(math.isfinite(x) for x in e0 + e1):
        res.update(reason='unbounded (the counts do not bound the map on one side)', ext=E,
                   spread_us=[float(e0[1] - e0[0]), float(e1[1] - e1[0])])
        return res
    a, b, e0, e1 = mid_line(u0, u1)
    if t_window is not None:
        for _ in range(2):                           # the window depends on the map: twice is enough (b ~ 1)
            u0, u1 = t_window(a, b)
            a, b, e0, e1 = mid_line(u0, u1)
        res['window_u'] = [float(u0), float(u1)]
    res['spread_us'] = [float(e0[1] - e0[0]), float(e1[1] - e1[0])]
    res['a'], res['b'] = float(a), float(b)
    res['ext'] = E
    if max(res['spread_us']) > SPREAD_MAX_US:
        res['reason'] = f'spread {max(res["spread_us"]):.0f} us > {SPREAD_MAX_US:.0f} us'
        return res
    res['ok'] = True
    return res


# ---------------------------------------------------------------------------------------------------------------
# Plant rows, sender t = 0, run

def plant_rows(te_us, steps, state):
    """Rows of PLANT_COLUMNS at the ESP32 times te_us from fractional plant steps (NaN: empty row)."""
    th = np.unwrap(state[:, 6])
    n = len(state)
    rows = []
    for t, k in zip(te_us, steps):
        if not (math.isfinite(k) and 0 <= k <= n - 1):
            rows.append([int(t)] + [''] * (len(PLANT_COLUMNS) - 1))
            continue
        v = [float(np.interp(k, np.arange(n), state[:, i])) for i in range(10)]
        theta = float(np.interp(k, np.arange(n), th))
        c, s = math.cos(theta), math.sin(theta)
        vxw, vyw, wz = v[7], v[8], v[9]
        vxb, vyb = c * vxw + s * vyw, -s * vxw + c * vyw
        rows.append([int(t)] + [f'{x:.6f}' for x in (v[4], v[5], math.atan2(s, c), vxw, vyw, vxb, vyb, wz)]
                    + [f'{x:.5f}' for x in v[0:4]])
    return rows


def sender_frame(ref, t_send_ns, k_a):
    """(frame g whose send time is the sample-0 time, Pi offset us from it): the first frame with a non-zero command
    carries sample k_a; sample 0 was emitted k_a x 20 ms earlier on the Pi clock. None when no non-zero command."""
    nz = np.flatnonzero(np.any(np.abs(ref) > 0, axis=1))
    if nz.size == 0:
        return None
    f = int(nz[0])
    ts = np.asarray(t_send_ns, dtype=np.int64)
    target = ts[f] - int(round(k_a * 1e9 / s02_cmd_path.SEND_HZ))
    g = int(np.argmin(np.abs(ts - target)))
    return g, (target - ts[g]) * 1e-3


def sender_interval(g, dt_us, h7, t_send_ns, t_recv_ns):
    """[lo, hi] on the H7 clock of the Pi send of the sample-0 time (S2M1-4, -5, Codex round 1 of v3), or the reason
    it is not known. The Pi takes t_send just before the SPI transfer and t_recv just after it (rpi5/hil_node.py
    _tick); the H7 receive stamp of the frame (MISO RX CYCCNT) lies between the two, so the send is in
    [rx - (t_recv - t_send), rx] (the bus time, 48 bytes at the SPI clock, is not subtracted: run_hil.py --spi-speed
    is not in the manifest). Both Pi durations (t_recv - t_send, dt_us) are widened by RHO_PI_PPM on the H7 clock
    (S2M2-2). A frame the H7 did not answer has its receive between the receives of the answered
    frames around it (hil_edge_map.h7_to_steps). dt_us: Pi time from the frame's send to the sample-0 time."""
    if t_recv_ns is None:
        return 'frame log without t_recv_ns: the send of the sender frame is not bounded on the H7 clock'
    ak, au = h7['anchor_k'], h7['anchor_us']
    if not ak[0] <= g <= ak[-1]:
        return 'sender frame outside the H7 answers'
    i = int(np.searchsorted(ak, g))
    if ak[i] == g:
        r_lo = r_hi = float(au[i])
    else:
        r_lo, r_hi = float(au[i - 1]), float(au[i])
    d = (int(t_recv_ns[g]) - int(t_send_ns[g])) * 1e-3
    if not d > 0:
        return f'frame {g}: t_recv - t_send = {d:.1f} us is not positive'
    # S2M2-2 (Codex round 2 of v3): d and dt_us are Pi durations; on the H7 clock each is within +-RHO_PI_PPM
    r = RHO_PI_PPM * 1e-6
    return r_lo - d * (1.0 + r) + dt_us - r * abs(dt_us), r_hi + dt_us + r * abs(dt_us)


def plant_steps(s_us, anchor_k, anchor_us):
    """(fractional plant step per H7 time, number of times left empty): on an answered frame's receive its step;
    between two consecutive answered frames the interpolated step; across frames the H7 did not answer the step is
    only known in [a, b] (hil_edge_map.h7_to_steps): empty (S2M1-5); outside the answered frames: empty (P2-3)."""
    steps = np.full(len(s_us), np.nan)
    n_gap = 0
    for i, x in enumerate(s_us):
        if not anchor_us[0] <= x <= anchor_us[-1]:
            continue
        j = int(np.searchsorted(anchor_us, x))
        if anchor_us[j] == x:
            steps[i] = float(anchor_k[j])
            continue
        lo, hi = EM.h7_to_steps(x, anchor_k, anchor_us)
        if hi != lo:
            n_gap += 1
            continue
        steps[i] = lo
    return steps, n_gap


def map_run(frame_log, esp_log, test_id):
    """(result dict, plant rows) of one HIL run (module docstring)."""
    import hil_o1_score as H
    import s02_metrics
    frames = EM.load_frames(frame_log)
    with np.load(frame_log, allow_pickle=False) as z:
        has_true = 'mosi_true' in z.files
        t_recv = np.array(z['t_recv_ns']) if 't_recv_ns' in z.files else None
        try:
            manifest = json.loads(str(z['manifest'])) if 'manifest' in z.files else {}
        except ValueError:
            manifest = {}
    log = s02_metrics.load_log(esp_log)['_all']
    on = log['motor_on'] == 1
    # end bound (END_MARGIN_US) only when the run ends with SWA off sent in full and the ESP32 log shows the motors off
    # after its last motor-on line
    ev = manifest.get('swa_events') or []
    off_after = bool(on.any()) and bool(np.any(log['motor_on'][int(np.flatnonzero(on)[-1]) + 1:] == 0))
    use_end = (manifest.get('swa_tail_complete') is True and bool(ev) and int(ev[-1][1]) == 0 and off_after)
    te_us = log['timestamp_us'][on]
    counts = np.stack([log[w] for w in WHEELS], axis=1)[on].astype(float)
    counts[counts == EM.LOG_CNT_INVALID] = np.nan
    empty = [[int(t)] + [''] * (len(PLANT_COLUMNS) - 1) for t in te_us]
    res = dict(test=test_id, frame_log=os.path.basename(frame_log), esp_log=os.path.basename(esp_log),
               method='set_of_maps_h7_clock', ok=False, reason='')
    us_cut = s02_cmd_path.us_cut_ticks(esp_log + '.events.txt')
    res['us_cut_ticks'] = us_cut
    if us_cut is not None and us_cut > 0:
        res['reason'] = 'us_cut'                     # Liam 15/11 CODE_S02: no t = 0, no family R
        return res, empty
    if has_true:
        res['reason'] = 'faults_not_supported'       # O-3: the H7 got patched frames
        return res, empty
    fwr = EM.fw_check(EM.read_fw(esp_log + '.events.txt') if os.path.isfile(esp_log + '.events.txt') else None)
    if fwr:
        res['reason'] = f'firmware: {fwr}'
        return res, empty
    mosi, miso = frames['mosi'], frames['miso']
    if mosi is None or miso is None:
        res['reason'] = 'frame log without mosi / miso'
        return res, empty
    n = len(mosi)
    h7 = EM.h7_apply(frames, 0, n - EM.LAG_MAX)
    if not h7.get('ok'):
        res['reason'] = f"h7_apply: {h7.get('reason')}"
        return res, empty
    applied = h7['applied']
    om32 = EM.h7_omega32(mosi)[applied]
    state, ref, _, _ = H.decode_frames(mosi, miso)
    K, k_a, _ = s02_cmd_path.schedule(test_id)
    sf = sender_frame(ref, frames['t_send_ns'], k_a)
    if sf is None:
        res['reason'] = 'no_sender_frame'
        return res, empty
    g, dt_us = sf
    send = sender_interval(g, dt_us, h7, frames['t_send_ns'], t_recv)
    if isinstance(send, str):
        res['reason'] = send
        return res, empty
    s0, send_w = 0.5 * (send[0] + send[1]), send[1] - send[0]
    res['sender_h7_us'] = [float(send[0]), float(send[1])]
    T_us = s02_cmd_path.GROUP_A[test_id].duration * 1e6

    def window(a, b):
        u0 = (s0 - a) / b
        return u0, u0 + T_us
    ap_us = h7['apply_us'][applied]
    end_bound = (float(te_us[-1]), float(ap_us[-1]) + END_MARGIN_US) if use_end and len(ap_us) else None
    res['end_bound'] = None if end_bound is None else dict(u=end_bound[0], s_max=end_bound[1], margin_us=END_MARGIN_US)
    cert = certify(te_us, counts, ap_us, h7['width_us'][applied], om32, window, end_bound)
    for k in ('reason', 'a', 'b', 'spread_us', 'offsets', 'n_rows', 'n_lines', 'n_iter', 'window_u'):
        if k in cert:
            res[k] = cert[k]
    res['h7_window_us'] = h7['window_us']
    res['n_not_applied'] = h7['n_not_applied']
    res['t0_ok'] = False
    if cert['a'] is not None:
        a, b = cert['a'], cert['b']
        u0 = (s0 - a) / b
        e = cert['ext'](u0)
        res['sender_t0_us'] = float(u0)
        # the spread of the map at t0 plus the send-time interval (S2M1-4, -5)
        res['sender_spread_us'] = float(e[1] - e[0]) + float(send_w)
        res['sender_frame'] = g
        # t = 0 certified on its own (CODE_S02 09/12, Liam "lam het di"): it needs the map only at t0, so it holds when
        # the spread there plus the send interval is <= SPREAD_MAX_US, even if the map is wider later in the window
        # (family E then has its window; family R still needs ok)
        res['t0_ok'] = bool(math.isfinite(res['sender_spread_us']) and res['sender_spread_us'] <= SPREAD_MAX_US)
    if not cert['ok']:
        return res, empty
    if res['sender_spread_us'] > SPREAD_MAX_US:
        res['reason'] = f"sender spread {res['sender_spread_us']:.0f} us > {SPREAD_MAX_US:.0f} us"
        return res, empty
    steps, n_gap = plant_steps(cert['a'] + cert['b'] * te_us, h7['anchor_k'], h7['anchor_us'])
    res['n_gap_rows'] = n_gap
    res['ok'] = True
    return res, plant_rows(te_us, steps, state)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--frame-log', required=True)
    ap.add_argument('--esp-log', required=True)
    ap.add_argument('--test', required=True, choices=sorted(s02_cmd_path.GROUP_A))
    ap.add_argument('--out', required=True, help='<run>_plant.csv (new file); the map goes to <run>_plant_map.json')
    a = ap.parse_args(argv)
    js = os.path.splitext(a.out)[0] + '_map.json'
    for p in (a.out, js):
        if os.path.exists(p):
            print(f'{p} already exists: outputs are not overwritten')
            print('#ket_qua,ma=2')
            return 2
    try:
        res, rows = map_run(a.frame_log, a.esp_log, a.test)
    except (OSError, ValueError, KeyError) as exc:
        print(f'error: {exc}')
        print('#ket_qua,ma=2')
        return 2
    with open(a.out, 'x', newline='') as f:
        w = csv.writer(f)
        w.writerow(PLANT_COLUMNS)
        w.writerows(rows)
    with open(js, 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1, default=float)
    print(json.dumps({k: res.get(k) for k in ('ok', 'reason', 'spread_us', 'sender_spread_us', 'offsets')},
                     default=float))
    code = 0 if res.get('ok') else 1
    print(f'#ket_qua,ma={code}')
    return code


if __name__ == '__main__':
    raise SystemExit(main())
