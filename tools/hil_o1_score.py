"""
hil_o1_score.py: score one O1 run on the HIL bench from the Pi frame log (run_hil.py --frame-log),
on the TRUE plant state the Pi sent to the H7. CODE session local_7787e22f, 11/11/2026 (Liam:
"Duyệt, làm theo thứ tự"; EA-13 of the B8 early review: no HIL scorer existed).

S05 v3.7 section 4.6 (EA-13): a HIL run (candidate check 4.5 step 2, final check on HIL) is scored
with evaluate_v7 by the S03 section 4 rule; the re-search of the window and the backward flag of
O1 3.3 are for the camera only. So:
  figure 8 (O1-F02/F05/F08)  fwsim/o1_feasibility.evaluate_v7 unchanged (imported, its blob kept:
                             it is in the S04 SIM_SOURCES lock)
  K1, K2 (O1-K1/K2)          tools/o1_lanes.evaluate_k (same rule, lane of O1 3.7)

Frame k of the log holds the plant state at step k before the step (MOSI bytes 0-19:
omega 1-4, x, y, theta, vx, vy, wz, int16, protocol.STATE_RANGES; x, y step 5/32767 m = 0.15 mm)
and the duty the H7 measured (MISO bytes 0-7, duty x 32767, the 'torque' slots the Pi plant reads with
protocol.decode_torques; MISO v4 bytes 8-9 are the CRC: this scorer read bytes 8-15 until 11/11/2026,
so its duty, sat_frac and tv_duty of runs scored before were wrong; pose fields were not affected).
tv_duty here is the H7-measured duty at 1 kHz (written as tv_duty_h7_1khz): capture noise makes it
larger than the S05 4.7 / S03 Y3 tv_duty, which comes from the ESP32 counters (s05_final_table.py).
The plant starts at (0, 0, 0)
held through ARM; t = 0 (command start) is the first RUN step of the lifecycle in the manifest
(the publisher starts its trajectory clock when it sees RUN: trajectory_pub, polled every 2 ms),
else the first frame whose trajectory part is VALID and non-zero (t0_src says which).
t of frame k = (k - k0) x period: the plant time (fixed 1 ms step), not the Pi clock.
[CÁCH HIỂU] pwm for the saturation share = duty x 1000 (firmware PWM scale of fwsim).
Log too short (L85 Q1, Liam 11/11 CODE local_821ee4dc; Fable O1/C6 F-1b): when the last frame comes
before t_deadline - one period and the evaluator says completed 'false', the result is
'inconclusive' (completed_raw keeps 'false'); log_end_t, log_covers_deadline are always written.
run_hil.py --o1 --finite-run keeps the zeros and the log to T_cmd + o1_tasks.O1_TAIL_S (2.5 s).

Gate v3.2 (13/11/2026, Liam CODE local_db99d287 "Làm rs4 + g4 đi", local_7f7b0ef4 "Duyệt gộp luôn
lo/hi"): scored with fwsim/o1_gate_eval.py (evaluate_v7 / evaluate_k unchanged, plus G4 and the per-frame
values) and fwsim/o1_gate.gate (G1-G5, per-frame lo / hi / n_undef), block 'gate_v3' of the output.
RS-4: with --esp-log (the agv_logger CSV of the same run), t = 0 is the ESP32 run_active rising edge
mapped to the plant step (tools/hil_edge_map.py): t of frame k = (k - a) x period, frames k >= a scored,
U_t = the mapping bound, all five conditions decide; t0_src 'esp32_run_active_edge', edge_map block
with offset_ms = edge - RUN step (the "chênh" of O1 3.4). Without --esp-log, or when the mapping is
refused: t = 0 at the RUN step as before, U_t unknown, G3, G5 inconclusive, G4 reported (decide G1, G2;
O1 v11.9 3.5). The mapping (L98, L99) brackets the edge from the encoder counts read within 50 us of t_now
(AGV firmware in FW_COUNTS_AT_TICK; others refused) and the H7 apply times read from the MISO answers; the PWM
side is a cross-check.
Validity (CODE L50, STATUS_CODE CG4) is NOT decided here: the manifest counts (MISO CRC bad,
empty frames) are copied out; the run rule is tools/s06_frames_decode.py on the same log. One exception
(O1 v11.15 3.5, B81-15; Liam 14/11 THESIS_B8 "duyệt cả", "Giữ U_p = 0, ghi giới hạn"): a plant state field that
is NaN / inf, or x, y at the +-5 m encoding bound, is a HIL tool error and the run is refused here (tool_error, exit 2).

B81-3 (S05 v3.20; the gate JSON format of CODE_R134, tools/rq3_log.py at hil 4f1a0ef: gate_g1_fields,
_common_block; Liam 14/11 CODE_RS4 "Làm sau khi phần A gộp (Recommended)"; design RS-4 section 18.1): the
gate_v3 block also holds
  g1.t_deadline, g1.t_done ([t_end] when completed 'true', [null] otherwise: one way of using the frames on HIL),
  g1.t1 (first tracking-error frame, null when none), and with t1 g1.prog_before_t1 (progress reached S - D_d at a
  frame before t1) and g1.cond25_before_deadline (a frame before the deadline with conditions 2-5 met); without t1
  both null. O1 v11.22 3.5, last block: the evaluators already compute them (t_first_track_err, t_progress,
  cond2_5_ever of evaluate_v7 / evaluate_k, the same comparisons that give 'completed'); they are copied here.
  g2..g5 'chung' {q, lo, hi, n_undef}: the common frame domain, equal to the union one on HIL (one way, O1 3.3).
  G1 is recomputed from these fields (as rq3_log.gate_g1_state) and must agree with g1.state, else exit 2.
  Times are written >= 0: a time within G1_T_NEG_STEPS x period below 0 (the first scored frame after the
  mapped edge, rounding of the k0 choice) is written 0.0, one further below is an error (Codex B813-R1-1, R2-1).
  Short log (L85 Q1 turned 'false' into 'inconclusive'): the fields cannot say "not known", so none is written
  (all null, g1_fields_note says why; G1 stays chua_ket_luan from q; Liam 15/11 CODE_RS4 local_3b1a170b,
  "Không ghi số chi tiết (Recommended)").

O1 v11.33 (CODE_GATE 17/11/2026, design CLAUDE_THESIS 03_CODE/docs/2026-11-17_Thiet_ke_CODE_GATE_v1.md sections 3, 4;
Liam 17/11 at CODE_GATE "Duyệt, gửi CODE luôn (Recommended)"): with the edge mapped (U_t known) G3, G5 get the per-frame
bounds U_t V_k, U_t W_k (o1_gate.cmd_rate_frames on the task's command; gate_v3.3, u_mode 'khung'). --gate-file C8
gate file (tools/gate_c8.py) with --stage, --campaign of the run: the report-only conditions of the level that apply
to it (the HIL candidate check of procedure B, stage hil_check, campaign B-PID / B-LADRC: Liam 17/11 THESIS "HIL dùng
cùng mặt nạ (Recommended)"; any other run: none) go to the gate with the level and the file's SHA-256; they are still
computed and stored. Without --gate-file the run is scored with all five as before.

pi_period_ppm (S05 v3.29 4.7 (i), B81b-3, B81bR2-2, B81c-4; Liam 15/11 CODE_RS4 local_3b1a170b "Trong hil_o1_score
(Recommended)", "Ghi null + lý do (Recommended)"; design RS-4 section 18.8): the Pi send period against the nominal on
the steps of T, from the frame log t_send_ns at its two ends only (no fit over the run):
  pi_period_ppm = ((t_send_ns[k_last] - t_send_ns[k_first]) / ((k_last - k_first) x period_us x 1000) - 1) x 1e6
k_first = k0 (the frame at t = 0), k_last = the frame at t_end of the evaluator. Written with pi_period_steps
[k_first, k_last], pi_period_n (= k_last - k_first) and pi_period_note; null with the reason in the note when the log
has no t_send_ns, a step is outside it, an end is <= 0 or the two do not increase, t_end is not finite, or there is no
interval. s05_final_table.py reads it (null: the 100 ppm bound).

  python tools/hil_o1_score.py --frame-log <run>.npz --task O1-F05 [--esp-log <run>.csv] [--out score.json]
      [--gate-file gate_c8.json --stage hil_check --campaign B-PID]
  (K1, K2 need --allow-final-set: O1 3.7, final test set only)
Last line: #ket_qua,ma=0 scored / 2 error.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, '..', 'rpi5'), os.path.join(HERE, '..', 'fwsim'), HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import protocol as P                                                     # noqa: E402
import o1_lanes                                                          # noqa: E402
import o1_gate                                                           # noqa: E402
import o1_gate_eval                                                      # noqa: E402
import hil_edge_map                                                      # noqa: E402
from o1_feasibility import Path8, Schedule                               # noqa: E402
from o1_tasks import FIG8, FINAL_SET                                     # noqa: E402
import o1_tasks                                                          # noqa: E402
import gate_c8                                                           # noqa: E402


def _int16(a, ofs, n):
    """Big-endian int16 columns [ofs, ofs + 2n) of a (frames, 40) uint8 array."""
    b = np.ascontiguousarray(a[:, ofs:ofs + 2 * n])
    return b.view('>i2').astype(np.float64).reshape(len(a), n)


def decode_frames(mosi, miso):
    """(state (n, 10) [omega1-4, x, y, theta, vx, vy, wz], traj_ref (n, 3), traj_flags (n,), duty (n, 4))."""
    state = _int16(mosi, 0, 10) / 32767.0 * np.asarray(P.STATE_RANGES)
    ref = _int16(mosi, P.OFS_TRAJ_REF, 3) / 32767.0 * np.asarray(P.REF_RANGES)
    flags = np.asarray(mosi[:, P.OFS_TRAJ_FLAGS], dtype=np.uint8)
    duty = _int16(miso, 0, 4) / 32767.0 * P.TORQUE_RANGE                # = protocol.decode_torques
    return state, ref, flags, duty


def command_start(manifest, ref, flags):
    """(k0, source): first RUN step of the lifecycle, else first VALID non-zero trajectory frame."""
    lc = manifest.get('lifecycle') or {}
    for tr in lc.get('transitions', []):
        if tr.get('phase') == 'RUN':
            return int(tr['step']), 'lifecycle_RUN'
    on = np.nonzero((flags & P.TRAJ_VALID).astype(bool) & np.any(np.abs(ref) > 0, axis=1))[0]
    if len(on):
        return int(on[0]), 'first_valid_ref'
    raise ValueError('no RUN step in the manifest and no VALID non-zero trajectory frame')


def load(path):
    z = np.load(path, allow_pickle=False)
    manifest = json.loads(str(z['manifest']))
    return manifest, z['mosi'], z['miso']


def log_coverage(out, t_log_end, period):
    """L85 Q1 (Fable O1/C6 F-1b), in place on an evaluator summary: the evaluators score frames
    t < t_deadline, so a log whose last frame is before t_deadline - period cannot say 'false' (the
    completion window may lie after its end): 'false' -> 'inconclusive', completed_raw keeps it."""
    covers = t_log_end >= float(out['t_deadline']) - period - 1e-9
    out.update(log_end_t=float(t_log_end), log_covers_deadline=bool(covers))
    if not covers and out.get('completed') == 'false':
        out.update(completed='inconclusive', completed_raw='false',
                   completed_note=f'log ends at t = {t_log_end:.3f} s, before t_deadline = '
                                  f'{float(out["t_deadline"]):.3f} s; every measure is on [0, log end] only')
    return out


def tool_error(manifest, mosi, allow_pre_b81_15=False):
    """O1 v11.15 3.5 (B81-15): a plant state field that is NaN / inf, or x, y at the +-5 m encoding bound, is a
    HIL tool error (the run is redone), refused here (ValueError, exit 2). The evidence is the Pi's check before
    encoding (manifest key state_out_of_range, rpi5/protocol.state_out_of_range): with the key, only the key
    decides (a position within 76 um of the bound rounds to +-32767 without reaching it, Codex B8C-R1-3).
    Without the key (a log from before the check) the MOSI cannot show a NaN / inf of omega, theta or v (they
    land on in-range codes), so the run is refused as not enough evidence (B8C-R1-4), unless allow_pre_b81_15
    (development logs only, --pre-b81-15): then x or y at +-32767 still refuses. Returns how the check was made.
    U_p = U_psi = 0 on HIL (v11.15); theta is wrapped to [-pi, pi) by the plant (B81-8)."""
    if 'state_out_of_range' in manifest:
        bad = manifest['state_out_of_range']
        if bad:
            raise ValueError(f'HIL tool error (O1 3.5): plant state field {bad.get("field")} = {bad.get("value")} '
                             f'at step {bad.get("step")} not finite or position at the +-5 m bound: run to be redone')
        return 'manifest'
    if not allow_pre_b81_15:
        raise ValueError('frame log without state_out_of_range (before the B81-15 check on the Pi): not enough '
                         'evidence that the plant state was finite and inside the encoding range (O1 3.5); '
                         '--pre-b81-15 scores a development log anyway')
    raw = np.abs(_int16(mosi, 0, 10).astype(np.int64))[:, list(P.POS_INDEX)]
    hit = np.argwhere(raw >= 32767)
    if len(hit):
        k, i = int(hit[0][0]), P.POS_INDEX[int(hit[0][1])]
        raise ValueError(f'HIL tool error (O1 3.5): MOSI state field {i} at the int16 bound at frame {k} (a clamp, '
                         'NaN or inf of the position): run to be redone')
    return 'pre_b81_15: x, y codes only (development log)'


G1_FIELDS = ('t_done', 't_deadline', 't1', 'prog_before_t1', 'cond25_before_deadline')   # B81-3, one way (HIL)


G1_T_NEG_STEPS = 2e-9                  # steps: k0 = ceil(a - 1e-9) puts the first frame >= -1e-9 step before t = 0;
                                       # twice that covers float rounding (Codex B813-R1-1, R2-1)


def _opt_time(x):
    """A finite time, else None (the evaluators write NaN for 'none')."""
    return float(x) if x is not None and not isinstance(x, bool) and math.isfinite(float(x)) else None


def _g1_time(t, period_s):
    """A time written in a B81-3 field (rq3_log wants >= 0). With the edge mapped, k0 = ceil(a - 1e-9) so the
    first scored frame has t = (k0 - a) x period >= -1e-9 x period (about -1e-12 s at 1 ms), plus float rounding:
    a time within G1_T_NEG_STEPS x period below 0 is that frame at t = 0 and is written 0.0 (Codex B813-R1-1,
    R2-1); a time further below 0 is an error. None stays None."""
    if t is None or t >= 0.0:
        return t
    if t >= -G1_T_NEG_STEPS * float(period_s):
        return 0.0
    raise ValueError(f'B81-3: time {t!r} s below 0 (more than the rounding of the k0 choice, '
                     f'{G1_T_NEG_STEPS:g} step x {period_s!r} s)')


def g1_state_from_fields(g1):
    """G1 from its B81-3 fields, one way of using the frames (O1 3.3, 3.5 last block; rq3_log.gate_g1_state)."""
    done = g1['t_done'][0] is not None
    if g1['t1'] is None or g1['prog_before_t1']:          # no tracking error, or progress reached before t1
        return 'dat' if done else 'khong_dat'
    return 'chua_ket_luan' if g1['cond25_before_deadline'] else 'khong_dat'


def add_b81_3(gate, out, period_s=1e-3):
    """In place on the gate_v3 block (module docstring, B81-3): the common domain of g2..g5 and the G1 fields
    from the evaluator summary out (period_s: the plant step of the run, for _g1_time). Raises ValueError when G1
    from the fields differs from g1.state."""
    for c in o1_gate.MEASURED:
        gate[c]['chung'] = {k: gate[c][k] for k in ('q', 'lo', 'hi', 'n_undef')}
    g1 = gate['g1']
    if not out.get('log_covers_deadline', True) and out.get('completed_raw') == 'false':
        g1.update(dict.fromkeys(G1_FIELDS))
        gate['g1_fields_note'] = ('short log (L85 Q1): completed false turned inconclusive; t_done, t1 and the flags '
                                  'cannot say "not known", so none is written (B81-3)')
        return gate
    t1 = _opt_time(out.get('t_first_track_err'))
    t_prog = _opt_time(out.get('t_progress'))
    g1.update(t_deadline=_g1_time(float(out['t_deadline']), period_s),
              t_done=[_g1_time(float(out['t_end']), period_s) if out.get('completed') == 'true' else None],
              t1=_g1_time(t1, period_s),
              prog_before_t1=None if t1 is None else bool(t_prog is not None and t_prog < t1),   # evaluator times
              cond25_before_deadline=None if t1 is None else bool(out['cond2_5_ever']))
    st = g1_state_from_fields(g1)
    if st != g1['state']:
        raise ValueError(f'B81-3: G1 from t_done, t1 and the flags is {st!r}, the gate says {g1["state"]!r} '
                         f'(completed {out.get("completed")!r})')
    gate['g1_fields_note'] = ''
    return gate


def pi_period(t_send_ns, k_first, k_last, period_us):
    """pi_period_ppm on the steps [k_first, k_last] of T (module docstring): dict(pi_period_ppm, pi_period_steps,
    pi_period_n, pi_period_note); pi_period_ppm None with the reason when it cannot be computed."""
    out = dict(pi_period_ppm=None, pi_period_steps=[k_first, k_last], pi_period_n=None, pi_period_note='')
    if t_send_ns is None:
        out['pi_period_note'] = 'frame log without t_send_ns'
        return out
    if k_first is None or k_last is None:
        out['pi_period_note'] = 'no last step of T (t_end not finite)'
        return out
    n = int(k_last) - int(k_first)
    if n <= 0:
        out['pi_period_note'] = f'no step interval in T (k_first {k_first}, k_last {k_last})'
        return out
    if not (0 <= k_first < len(t_send_ns) and 0 <= k_last < len(t_send_ns)):
        out['pi_period_note'] = f'step {k_first} or {k_last} outside the frame log ({len(t_send_ns)} frames)'
        return out
    t0, t1 = int(t_send_ns[k_first]), int(t_send_ns[k_last])
    if t0 <= 0 or t1 <= 0 or t1 <= t0:
        out['pi_period_note'] = f't_send_ns at the ends of T not usable ({t0}, {t1})'
        return out
    out.update(pi_period_ppm=((t1 - t0) / (n * float(period_us) * 1000.0) - 1.0) * 1e6, pi_period_n=n)
    return out


def perp_window(frames, a, period, k_lo, k_hi):
    """S07 v5 P2 section 2 (iii): e_perp of the evaluator frames split at plant step k_lo (the first fault step) and
    taken up to plant step k_hi (exclusive, the end of RUN). Frame time t is (k - a) x period (score), so the frame's
    plant step is a + t / period. Times are in ms from step k_lo. rows_cover_end: the evaluator rows reach step
    k_hi - 1; a completed run closes at its t_end (>= T_cmd), rows_end_gap_ms is the part of [k_lo, k_hi) after it."""
    k = a + np.asarray(frames['t'], dtype=float) / period
    e = np.asarray(frames['e_perp'], dtype=float)
    eps = 1e-6
    before, after = k < k_lo - eps, (k >= k_lo - eps) & (k < k_hi - eps)
    over = np.flatnonzero(after & (e > o1_gate.D))
    return dict(k_lo=int(k_lo), k_hi=int(k_hi), d_m=o1_gate.D,
                pre_max_m=float(e[before].max()) if before.any() else None,
                post_max_m=float(e[after].max()) if after.any() else None,
                first_over_d_ms=float((k[over[0]] - k_lo) * period * 1e3) if len(over) else None,
                crossing='vượt' if len(over) else ('không vượt' if after.any() else 'không có frame'),
                n_after=int(after.sum()), rows_cover_end=bool(len(k) and k[-1] >= k_hi - 1 - eps),
                rows_end_gap_ms=float(max(0.0, (k_hi - 1 - k[-1]) * period * 1e3)) if len(k) else None)


def score(path, task, allow_final_set=False, esp_log=None, allow_pre_b81_15=False, gate_file=None, stage='',
          campaign='', gate_file_fake=False, truth_lag_ms=None, perp_steps=None):
    if task not in FIG8 and task not in FINAL_SET:
        raise ValueError(f'task {task!r}: one of {tuple(FIG8) + FINAL_SET}')
    if task in FINAL_SET and not allow_final_set:
        raise ValueError(f'{task} is the final test set (O1 3.7): only with --allow-final-set')
    manifest, mosi, miso = load(path)
    b81_15 = tool_error(manifest, mosi, allow_pre_b81_15)
    state, ref, flags, duty = decode_frames(mosi, miso)
    k_run, run_src = command_start(manifest, ref, flags)
    period = float(manifest.get('period_us', 1000)) * 1e-6
    # RS-4: t = 0 at the ESP32 run_active edge mapped to the plant step, when the ESP32 log maps
    em = dict(ok=False, reason='no --esp-log')
    if esp_log:
        em = hil_edge_map.map_edge(duty, k_run, hil_edge_map.read_esp_log(esp_log), period,
                                   hil_edge_map.load_frames(path))
        em['esp_log'] = os.path.basename(esp_log)
    if em['ok']:
        a = float(em['edge_step'])
        k0, t0_src, u_t, decide = int(math.ceil(a - 1e-9)), 'esp32_run_active_edge', float(em['u_t_s']), o1_gate.DECIDE_ALL
        note = (f'HIL: t = 0 at the ESP32 run_active edge, plant step {a:.2f} ({em["offset_ms"]:+.2f} ms from the RUN '
                f'step); U_t = {u_t * 1e3:.2f} ms from the mapping (RS-4)')
    else:
        a, k0, t0_src, u_t, decide = float(k_run), k_run, run_src, None, o1_gate.DECIDE_HIL
        note = (f'HIL: t = 0 at the plant RUN step, run_active edge not mapped ({em["reason"]}): U_t not known, '
                'G3, G5, G4 report only (G1, G2 decide, O1 3.5)')
    sl = slice(k0, len(state))
    # Truth lag (CODE 09/12). Default 0: the gate scores the true pose at the same instant as the floor camera does
    # (Liam 09/12 at THESIS: pass/fail gates on HIL, floor and final check use one G5 definition, no lag). The option
    # truth_lag_ms > 0, or 'imu' for imu_delay_ms of the manifest, takes pose and v_true that many ms earlier
    # (n = round(delay / period) plant steps; the first n steps repeat step 0): analysis only, not a gate.
    if truth_lag_ms == 'imu':
        lag_ms = float(manifest.get('imu_delay_ms', 0) or 0)
    else:
        lag_ms = float(truth_lag_ms or 0)
    n_lag = int(round(lag_ms * 1e-3 / period))
    truth = state[:, 4:10]
    if n_lag > 0:
        truth = np.vstack([np.repeat(truth[:1], n_lag, axis=0), truth[:-n_lag]])
    log = dict(t=(np.arange(len(state))[sl] - a) * period, pose=truth[sl, 0:3], v_true=truth[sl, 3:6],
               duty=duty[sl], pwm=np.round(duty[sl] * 1000.0))
    if task in FIG8:
        out, _, frames = o1_gate_eval.evaluate_fig8(log, Path8(), Schedule(FIG8[task]))
        out['task'] = task
    else:
        out, _, frames = o1_gate_eval.evaluate_k(log, task)
    out['tv_duty_h7_1khz'] = out.pop('tv_duty')                          # not the S05 4.7 tv_duty (docstring)
    out.update(truth_lag_ms=lag_ms, truth_lag_steps=n_lag)
    # pi_period_ppm on the steps of T (module docstring): k_last is the frame at t_end, t of frame k = (k - a) x period
    t_end = out.get('t_end')
    k_last = (int(k0 + round((float(t_end) - (k0 - a) * period) / period))
              if t_end is not None and math.isfinite(float(t_end)) else None)
    with np.load(path, allow_pickle=False) as z:
        t_send = np.array(z['t_send_ns']) if 't_send_ns' in z.files else None
    out.update(pi_period(t_send, k0, k_last, float(manifest.get('period_us', 1000))))
    log_coverage(out, float(log['t'][-1]) if len(log['t']) else -1.0, period)
    # gate v3.2 (o1_gate.py): U_p = U_psi = 0 on HIL (O1 v11.15 3.5: the int16 MOSI quantisation, <= 0.11 mm and
    # 4.8e-5 rad, is a stated limit, not added to U; Liam 14/11 THESIS_B8 "Giữ U_p = 0, ghi giới hạn")
    if task in FIG8:
        v_max, wz_max = o1_gate.fig8_cmd_max(Schedule(FIG8[task]))
    else:
        v_max, wz_max = o1_gate.k_cmd_max(o1_lanes.KSchedule(task))
    # O1 v11.33 (CODE_GATE design sections 3, 4): per-frame G3, G5 bounds when U_t is known. With --gate-file, the
    # so_do conditions of the C8 gate file at this level (the HIL candidate check of procedure B only,
    # gate_c8.mask_applies; none otherwise) decide by q (CODE 23/11, Liam "duyệt bảng luật mới"; report only before):
    # a gate_v3.4 block with the file's SHA either way
    extra = {}
    if u_t is not None:
        t_cmd, f_cmd = o1_tasks.task(task, allow_final_set=True)
        extra['v_k'], extra['w_k'] = o1_gate.cmd_rate_frames(f_cmd, t_cmd, frames['t'], u_t, turn=task in FIG8,
                                                             v_cap=v_max, wz_cap=wz_max)
    gf = None
    if gate_file:
        gf = gate_c8.read_gate_c8(gate_file)
        if (gf.fake or gf.fake_sign) and not (gf.fake and gate_file_fake):      # GC6-14 (round 4): as rq3_log reads it
            raise ValueError(f'--gate-file {gate_file!r}: a FAKE content or FAKE marks (tests, demo), not a C8 gate')
        out['gate_file'] = os.path.basename(gate_file)
    out['gate_v3'] = o1_gate.gate(frames, out['completed'], v_cmd_max=v_max, wz_cmd_max=wz_max, u_t=u_t,
                                  decide=decide, status=out.get('status', ''), note=note, **extra)
    add_b81_3(out['gate_v3'], out, period)                               # B81-3 (module docstring)
    if perp_steps is not None:                                           # S07 P2 (perp_window)
        out['e_perp_window'] = perp_window(frames, a, period, *perp_steps)
    if gf is not None:
        out['gate_v3'] = gate_c8.apply_so_do(out['gate_v3'], gf.run_so_do(task, 'HIL', stage, campaign), task,
                                             gf.sha256)
    mc = manifest.get('miso_check') or {}
    out.update(frame_log=os.path.basename(path), k0=k0, k_run=k_run, t0_step=a, t0_src=t0_src,
               frames_scored=int(len(state) - k0), edge_map=em,
               start_pose=[float(v) for v in state[k0, 4:7]], plant=manifest.get('plant'),
               plant_src=manifest.get('plant_src'), imu_noise=manifest.get('imu_noise'),
               lifecycle_outcome=(manifest.get('lifecycle') or {}).get('outcome'),
               miso_crc_bad=mc.get('crc_bad'), miso_empty=mc.get('empty'), b81_15_check=b81_15,
               validity='see tools/s06_frames_decode.py (L50)',
               rule='S05 v3.7 4.6: evaluate_v7, S03 section 4; gate v3.2: o1_gate_eval + o1_gate')
    return out


def _json_safe(o):
    if isinstance(o, dict):
        return {k: _json_safe(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_json_safe(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return None if math.isnan(float(o)) else float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--frame-log', required=True)
    ap.add_argument('--task', required=True)
    ap.add_argument('--allow-final-set', action='store_true')
    ap.add_argument('--esp-log', default='', help='agv_logger CSV of the run: t = 0 at the run_active edge (RS-4)')
    ap.add_argument('--out', default='')
    ap.add_argument('--gate-file', default='', help='C8 gate file (gate_c8_v1, tools/gate_c8.py): report-only '
                    'conditions of the level (HIL candidate check of B: --stage hil_check --campaign B-PID / B-LADRC)')
    ap.add_argument('--stage', default='', help='rq3_log stage of the run (with --gate-file)')
    ap.add_argument('--campaign', default='', help='rq3_log campaign of the run (with --gate-file)')
    ap.add_argument('--gate-file-fake', action='store_true', help='accept a wholly FAKE gate file (tests, demo; GC6-14)')
    ap.add_argument('--pre-b81-15', action='store_true',
                    help='score a frame log from before the Pi plant-state check (development only, O1 3.5)')
    ap.add_argument('--truth-lag-ms', default='0',
                    help="lag of the scored truth (pose, v_true) in ms, or 'imu' for imu_delay_ms of the frame-log "
                         "manifest; default 0 (gate definition, same instant as the floor camera; analysis only otherwise)")
    a = ap.parse_args(argv)
    try:
        if (a.stage or a.campaign) and not a.gate_file:
            raise ValueError('--stage / --campaign only with --gate-file')
        out = _json_safe(score(a.frame_log, a.task, a.allow_final_set, a.esp_log or None, a.pre_b81_15,
                               a.gate_file or None, a.stage, a.campaign, a.gate_file_fake, a.truth_lag_ms))
    except (ValueError, KeyError, OSError) as exc:
        print('hil_o1_score:', exc, file=sys.stderr)
        print('#ket_qua,ma=2')
        return 2
    text = json.dumps(out, indent=1, ensure_ascii=False)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            f.write(text + '\n')
    print(text)
    print('#ket_qua,ma=0')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
