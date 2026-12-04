#!/usr/bin/env python3
"""
s02_video_metrics.py: the car's true pose on the floor for the S02 family R (Viec CODE 5; design
CLAUDE_THESIS 03_CODE/docs/2026-11-15_Thiet_ke_CODE_S02_v1.md section 34; Liam 17/11 CODE_S02 local_bc2d1c16,
selection boxes: "Toc do, gyro kiem cheo (Recommended)", "0,68 s nhu O1 (Recommended)", "Giong file plant
(Recommended)", "Chi ghi so (Recommended)"). Spec S02 P2-3 (CLAUDE_THESIS 06_SPECS/2026-10-21_Spec_S02_...md
lines 135, 148-157, 170).

Inputs: frames.csv of tools/c7_measure.py track (t_s on the video clock, valid) and the ESP32 log of the run
(agv_logger CSV; the master clock is timestamp_us). When the track is the C8 camera chain (c7_measure track without
--tag-offset; track.json tag_offset 0), x, y are the TAG centre and psi the TAG heading, not the wheel centre.

1. Clock: o1_time_sync.sync on the speed channel (camera speed of the valid frames against hypot(vx, vy) of the
   log), window from the log as the figure-8 scorer (c7_score.clock_match: o1_time_sync.log_window and its checks)
   but started at the run's first non-zero command (s02_window, run_commands: from the run_active edge, motor on;
   the zero commands of the S02 preparation). Not ok -> no pose, reason clock_sync_failed: the o1_time_sync result
   not ok (correlation below MIN_CORR, |D - mean(start, end)| over SPLIT_TOL_S, no fit); the start and end thirds
   more than SPLIT_TOL_S (50 ms) apart (S2V1-1: spec P2-3 line 137); a gap over t_gap (t_trong_s of the C8
   constants file, --hang-so, read by c7_score.load_hang_so; O1 O-3) between valid frames within [-0.2 s, +1.0 s] of the run's first or last non-zero command
   (S2V1-2, Liam 17/11 "Doi camera phu hai canh (Recommended)": the start and the stop carry the timing; without
   them a short window fits a wrong D with a high correlation). The gyro channel (camera wz against gz_fused) is
   fitted too and only reported (cross-check, Liam "gyro kiem cheo").
2. Pose on the log grid (P2-3 line 135): for every data line of the log (byte-for-byte duplicates dropped, sorted
   by timestamp_us), the camera pose at t_cam = t_log - D, linear between the two valid frames around it, psi
   unwrapped over the valid frames first; never extrapolated. Two valid frames more than t_miss apart
   (t_mat_s of the C8 constants file, O1 3.3; Liam 17/11 "0,68 s nhu O1": the O1 number, locked at C8), or a line
   more than t_miss before the first or after the
   last valid frame (S2V1-7): no pose and cam_lost = 1 (P2-5 line 170: the measuring system failed, group 1);
   s02_metrics refuses the family R of a run with such a line inside its metric window (camera_lost). Lines just
   outside the camera span: no pose, cam_lost empty.
3. Vehicle pose, when --truc-xe, --xoay and --a6 are given (spec S02 v1.21 P2-3 line 170; request CLAUDE_THESIS
   03_CODE/docs/2026-11-29_Yeu_cau_code_S02_tu_the_xe_ho_R_v1.md): per frame c7_chuoi_khung.chuoi_khung (A6 of C8B:
   psi' = psi_ma - dpsi_A6; then centre = tag centre - R(psi') q, q of the F4 xoay_v1 place goc), then
   psi_xe = psi' - a, a = a_k_deg of the F7 truc_xe_v1 (place goc, HC 12b of the same session; c8_hc_a:
   a_l = arg E - arg C). The F7 is refused by place (truc_xe_sai_cho), missing a, another session or another A6
   (no_truc_xe); no frame with a vehicle pose is no_tu_the_xe. An F7 that is not khoa is used but labelled
   chan_doan. The plant rows then hold the vehicle pose and the extra column a6_lost: 1 when the camera sees the
   car (cam_lost 0) but the vehicle pose cannot be interpolated because the frames with a vehicle pose are too far
   apart or absent. The json carries the SHA-256 of truc_xe, xoay and a6. Without the new files, a track that does
   not declare tag_offset 0 is used as before (x, y, psi of frames.csv as they are); one that declares it is a tag
   pose and is refused as no_truc_xe, never silently a = 0.
4. Outputs, never overwritten: <run>_plant.csv with the columns of a plant file (PLANT_COLUMNS of s02_plant_ticks;
   only timestamp_us, x, y, theta filled) and cam_lost (plus a6_lost in vehicle mode), so s02_metrics.score_run
   reads it as for SIM and HIL; <run>_plant_cam.csv, the frames with a pose on the log clock (timestamp_us, x, y,
   theta unwrapped as in the plant rows); <run>_plant_video.json (ok, reason, the fit, the edge gaps, the gyro
   cross-check, the largest gap between valid frames, counts, SHA-256 of the inputs (the constants file too, with
   its version and trang_thai) and of the two files, S2V1-3: s02_metrics checks them).

The rest pose p(0), psi(0) (mean camera pose over the 0.5 s before t = 0, P2-3 line 155, Liam 17/11 "0,5 s truoc
t = 0", "Tinh tren khung camera (Recommended)") is taken by s02_metrics on the frames of <run>_plant_cam.csv: only
score_run knows t = 0 (the two command anchors). No measurement uncertainty label (P2-3 line 157: the sign of a
family-R difference on the car is read only once the C8b model is locked; Liam "Chi ghi so").

  python tools/s02_video_metrics.py --frames <frames.csv> --log <esp32 log csv> --hang-so <hang_so.json>
                                    --out <run>_plant.csv [--truc-xe <truc_xe_v1.json> --xoay <xoay_v1.json>
                                    --a6 <c8b_a6_v2.json>]
The thresholds t_mat_s, t_trong_s come only from the C8 constants file (fix/s02-video-hang-so, CODE 17/11: the
c7_score constants T_MISS, T_GAP were removed when the figure-8 scorer moved them into that file).
Last line: #ket_qua,ma=0 pose written / 1 not ok (clock or vehicle pose) / 2 error.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, '..', 'rpi5'), os.path.join(HERE, '..', 'fwsim'), HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import c7_measure                                                        # noqa: E402
import c7_chuoi_khung as ck                                              # noqa: E402
import s02_metrics                                                       # noqa: E402
import o1_time_sync                                                      # noqa: E402
import c7_score                                                          # noqa: E402
from s02_plant_ticks import PLANT_COLUMNS                                # noqa: E402

COLUMNS = list(PLANT_COLUMNS) + ['cam_lost']
XE_COLUMNS = COLUMNS + ['a6_lost']        # <run>_plant.csv of a run mapped to the VEHICLE pose
TRUC_XE_SCHEMA, TRUC_XE_CHO, CHAN_DOAN = 'truc_xe_v1', 'goc', 'chan_doan'
CAM_COLUMNS = ['timestamp_us', 'x', 'y', 'theta']    # <run>_plant_cam.csv: the valid frames on the log clock
EDGE_BEFORE_S, EDGE_AFTER_S = 0.2, 1.0               # S2V1-2: span around the first and last non-zero command
NAN = float('nan')


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def read_log_rows(path):
    """Data lines of the ESP32 log as dicts of text, in the order s02_metrics.load_log uses (S2V1-5, S2V2-3, Codex
    rounds 1, 2: the same DUT checks as the scorer): a logger header (s02_metrics.HEADS); a DUT log (log_seq,
    motor_on) through s02_metrics.dut_rows (duplicates dropped, log_seq order, the logger segment or the sample-time
    rule against a restart or conflicting lines); an older log without log_seq: byte-for-byte duplicates dropped,
    sorted by timestamp_us. timestamp_us must then increase strictly. path may be a pathlib.Path (S2V3-2)."""
    path = os.fspath(path)
    with open(path, newline='', encoding='utf-8') as f:
        rows = [r for r in csv.reader(f) if r and not r[0].startswith('#')]
    if not rows:
        raise ValueError(f'{path}: empty')
    head, body = rows[0], rows[1:]
    if head not in s02_metrics.HEADS:
        raise ValueError(f'{path}: header is not a logger format')
    if any(len(r) != len(head) for r in body):
        raise ValueError(f'{path}: a line does not have {len(head)} columns')
    if 'log_seq' in head and 'motor_on' in head:
        s, mo = head.index('log_seq'), head.index('motor_on')
        kinds = {r[s] != '' and r[mo] != '' for r in body}
        if len(kinds) > 1:
            raise ValueError(f'{path}: lines with and without log_seq / motor_on')
        if kinds == {True}:
            body, _ = s02_metrics.dut_rows(body, path)
    if 'log_seq' not in head or not body or body[0][head.index('log_seq')] == '':
        uniq = list(dict.fromkeys(tuple(r) for r in body))
        body = sorted(uniq, key=lambda r: float(r[head.index('timestamp_us')]))
    out = [dict(zip(head, r)) for r in body]
    t = np.array([float(r['timestamp_us']) for r in out])
    if not out or np.any(np.diff(t) <= 0):
        raise ValueError(f'{path}: no data line, or timestamp_us does not increase')
    return out


def camera_series(frames):
    """(t, x, y, psi) of the valid frames with a finite pose, psi unwrapped over them (P2-3: angles unwrapped before
    interpolation)."""
    t = np.array([f['t_s'] for f in frames], dtype=float)
    x = np.array([f['x'] for f in frames], dtype=float)
    y = np.array([f['y'] for f in frames], dtype=float)
    psi = np.array([f['psi'] for f in frames], dtype=float)
    ok = np.array([bool(f['valid']) for f in frames]) & np.isfinite(t) & np.isfinite(x) & np.isfinite(y) & \
        np.isfinite(psi)
    t, x, y, psi = t[ok], x[ok], y[ok], psi[ok]
    if np.any(np.diff(t) <= 0):
        raise ValueError('frame times t_s do not increase')
    return t, x, y, np.unwrap(psi)


def pose_at(tq, t, x, y, psi, t_miss):
    """Camera pose at the query times tq (camera clock): (x, y, psi, lost). Linear between the two valid frames
    around a query (a query on a frame takes it); none between two frames more than t_miss apart (lost 1); none
    outside [t[0], t[-1]] (never extrapolated): lost 1 when the nearest valid frame is more than t_miss away
    (S2V1-7, Codex round 1: a video that starts late or ends early is a camera loss too), else NaN."""
    tq = np.asarray(tq, dtype=float)
    n = len(tq)
    X, Y, P, L = (np.full(n, NAN) for _ in range(4))
    if t.size == 0:
        return X, Y, P, L
    inside = (tq >= t[0]) & (tq <= t[-1])
    L[~inside & s02_metrics.too_wide(np.maximum(t[0] - tq, tq - t[-1]), t_miss)] = 1.0
    j = np.clip(np.searchsorted(t, tq, side='right') - 1, 0, max(t.size - 2, 0))
    if t.size == 1:
        on = inside                                        # tq == t[0]
        X[on], Y[on], P[on], L[on] = x[0], y[0], psi[0], 0.0
        return X, Y, P, L
    t0, t1 = t[j], t[j + 1]
    gap = t1 - t0
    lost = inside & s02_metrics.too_wide(gap, t_miss) & (tq != t0) & (tq != t1)
    good = inside & ~lost
    w = np.where(good, (tq - t0) / np.where(gap > 0, gap, 1.0), 0.0)
    for out, v in ((X, x), (Y, y), (P, psi)):
        out[good] = (v[j] + w * (v[j + 1] - v[j]))[good]
    L[inside] = 0.0
    L[lost] = 1.0
    return X, Y, P, L


def _sync_dict(r):
    if r is None:
        return None
    return dict(offset_s=r.offset_s, corr=r.corr, offset_start_s=r.offset_start_s, offset_end_s=r.offset_end_s,
                start_end_diff_s=r.start_end_diff_s, short=bool(r.short), window_cam_s=list(r.window_cam_s),
                n_cam=int(r.n_cam), window_src=r.window_src, channel=r.channel, ok=bool(r.ok), why=r.why)


def run_commands(rows):
    """Times (s, log clock) of the run's lines with a non-zero command (sp_vx, sp_vy, sp_wz): from the run_active
    rising edge on (one edge, else ValueError as o1_time_sync.log_window), motor_on = 1 when logged, as the command
    anchors of s02_cmd_path (S2V1-6, Codex round 1: a stray command before the run is not the run)."""
    i0 = 0
    if 'run_active' in rows[0]:
        ra = [r['run_active'] == '1' for r in rows]
        rises = [i for i in range(1, len(ra)) if ra[i] and not ra[i - 1]]
        if len(rises) != 1:
            raise ValueError(f'{len(rises)} run_active rising edges in the log (one file = one run, F-5)')
        i0 = rises[0]
    mo = 'motor_on' in rows[0]
    t = [float(rows[i]['timestamp_us']) / 1e6 for i in range(i0, len(rows))
         if (not mo or float(rows[i]['motor_on'] or 0.0) == 1.0)
         and any(abs(float(rows[i].get(c) or 0.0)) > 0 for c in ('sp_vx', 'sp_vy', 'sp_wz'))]
    if not t:
        raise ValueError('no non-zero command in the run')
    return t


def s02_window(rows, margin=o1_time_sync.LOG_MARGIN_S):
    """(t_a, t_b) of the fit on the log clock: o1_time_sync.log_window (its checks: one run_active rising edge, F-5;
    log_seq continuous, F-11), started at the run's first non-zero command - margin instead of the rising edge: an
    S02 run sends zero commands through its preparation (spec P2-2b) with run_active up, so a window from the edge
    holds seconds of rest and its first third cannot be fitted."""
    w = o1_time_sync.log_window(rows, margin)
    cmd = run_commands(rows)
    t_a, t_b = cmd[0] - margin, cmd[-1] + margin
    return (t_a, t_b) if w is None else (max(w[0], t_a), w[1])


def edge_gaps(t_valid, D, rows):
    """S2V1-2 (Codex round 1; Liam 17/11 "Doi camera phu hai canh (Recommended)"): the largest gap between valid
    frames (camera clock t_valid) over [edge - EDGE_BEFORE_S, edge + EDGE_AFTER_S] around the run's first and last
    non-zero command (the start and the stop carry the timing of the fit; a gap there lets a high correlation sit at
    a wrong D), between real frames only (s02_metrics.largest_gap; S2V2-2: a gap across the span ends counts whole):
    {'start': s, 'stop': s}."""
    cmd = run_commands(rows)
    return {name: s02_metrics.largest_gap(t_valid, e - D - EDGE_BEFORE_S, e - D + EDGE_AFTER_S)
            for name, e in (('start', cmd[0]), ('stop', cmd[-1]))}


def clock(frames, rows):
    """(speed fit or None, gyro fit or None, reason) on the camera frames and the log rows (module docstring 1)."""
    t_cam = np.array([f['t_s'] for f in frames], dtype=float)
    val = np.array([bool(f['valid']) for f in frames])
    sp = np.where(val, [f['speed'] for f in frames], np.nan)
    coarse = dict(coarse_cam=(t_cam, sp), coarse_log=o1_time_sync.log_speed(rows))
    try:
        win = s02_window(rows)
        tl, vl = o1_time_sync.log_channel(rows, 'speed')
        r = o1_time_sync.sync(t_cam, sp, tl, vl, window_log=win, channel='speed', **coarse)
    except ValueError as exc:
        return None, None, f'clock_sync_failed ({exc})'
    g = None
    if 'gz_fused' in rows[0]:
        try:
            wz = np.where(val, [f['wz'] for f in frames], np.nan)
            tg, gz = o1_time_sync.log_channel(rows, 'gyro')
            g = o1_time_sync.sync(t_cam, wz, tg, gz, window_log=win, channel='gyro', **coarse)
        except ValueError:
            g = None
    if not r.ok:
        return r, g, f'clock_sync_failed ({r.why})'
    # S2V1-1 (Codex round 1): spec S02 P2-3 line 137 refuses a start/end difference over 50 ms (o1_time_sync checks
    # |D - mean(start, end)|, another number); a short window has none (S2V1-2 covers it)
    if not r.short and math.isfinite(r.start_end_diff_s) and abs(r.start_end_diff_s) > o1_time_sync.SPLIT_TOL_S:
        return r, g, (f'clock_sync_failed (start/end {r.start_end_diff_s * 1000:.0f} ms > '
                      f'{o1_time_sync.SPLIT_TOL_S * 1000:.0f} ms)')
    return r, g, ''


def doc_truc_xe(path, session_luot, a6_sha256):
    """The F7 truc_xe_v1 (c8_hc_a tinh) checked for the vehicle pose of a run (module docstring 3), in this order:
    place goc (cho and mien_hieu_luc.cho, else truc_xe_sai_cho); a finite a_k_deg; the same session: session_luot
    (session_sha256 of the run's track.json) among the camera sessions the F7 names (session_sha256, the values of
    session_sha256_luot, its sources with vai_tro 'session': the files of tinh --session); the same A6: its only
    source with vai_tro 'c8b_a6_v2' is a6_sha256 (a is the angle to psi' after THAT A6). Returns path, sha256, cho,
    trang_thai, a_k_deg, a_rad, r_nhan ('' for an F7 'khoa', else chan_doan), do_tan_deg, the sessions and A6 named,
    and reason: '' or the first check that failed. ValueError for a file that is not a truc_xe_v1."""
    with open(path, encoding='utf-8') as f:
        d = json.load(f)
    if not isinstance(d, dict) or d.get('schema') != TRUC_XE_SCHEMA:
        raise ValueError(f'{path}: not a truc_xe_v1 file')
    mh = d.get('mien_hieu_luc') if isinstance(d.get('mien_hieu_luc'), dict) else {}
    cho = sorted({v for v in (d.get('cho'), mh.get('cho')) if v is not None})
    st = d.get('trang_thai')
    av = d.get('a_k_deg')
    ok_a = isinstance(av, (int, float)) and not isinstance(av, bool) and math.isfinite(float(av))
    nguon = [n for n in (d.get('nguon') or []) if isinstance(n, dict)]
    sessions = {x for x in [d.get('session_sha256')] if isinstance(x, str) and x}
    sl = d.get('session_sha256_luot')
    if isinstance(sl, dict):
        sessions |= {x for x in sl.values() if isinstance(x, str) and x}
    sessions |= {n['sha256'] for n in nguon if n.get('vai_tro') == 'session'
                 and isinstance(n.get('sha256'), str) and n.get('sha256')}
    a6s = [n.get('sha256') for n in nguon if n.get('vai_tro') == 'c8b_a6_v2']
    reason = ''
    if cho != [TRUC_XE_CHO]:
        reason = f'truc_xe_sai_cho (F7 cho {cho}, can {TRUC_XE_CHO})'
    elif not ok_a:
        reason = f"no_truc_xe (truc_xe_khong_co_a_k_deg, trang_thai {st!r})"
    elif not (isinstance(session_luot, str) and session_luot):
        reason = 'no_truc_xe (khong_xac_minh_cung_buoi: track.json cua luot khong co session_sha256)'
    elif session_luot not in sessions:
        reason = (f'no_truc_xe (truc_xe_khac_buoi: session cua luot {session_luot[:12]} khong thuoc cac session '
                  'cua F7)')
    elif a6s != [a6_sha256]:
        reason = (f'no_truc_xe (truc_xe_khac_a6: F7 dung A6 {[str(s)[:12] for s in a6s]}, luot dung '
                  f'{str(a6_sha256)[:12]})')
    out = dict(path=os.path.abspath(path), sha256=sha256(path), cho=cho, trang_thai=st,
               a_k_deg=float(av) if ok_a else None, a_rad=math.radians(float(av)) if ok_a else None,
               r_nhan='' if st == 'khoa' else CHAN_DOAN, do_tan_deg=d.get('do_tan_deg'),
               session_sha256=sorted(sessions), a6_sha256=list(a6s), reason=reason)
    return out


def tu_the_xe(frames, a6, xoay, a_rad, track=None):
    """(vehicle pose rows, statistics) of the camera frames: the common chain c7_chuoi_khung (A6 then q; nothing of
    it is computed again here) gives the rotation centre and the tag heading psi' after A6; the vehicle heading is
    psi' - a (c8_hc_a: a_l = arg E - arg C, E in the body frame, C in the frame turning with psi'). a6: ck.doc_a6
    result, its tam_id taken as the plate on the car (as c8_hc_a.frames_chain, HCV3-1); xoay: path, dict or
    ck.doc_xoay result (place goc); track: track.json (path or dict) for the tag heading check of the chain. A frame
    has a vehicle pose when it is valid and its chain row is 'khoa' (gate, A6 and q hold); rows: idx, t_s, x, y, psi,
    valid (= has a vehicle pose). Statistics: frame counts, the chain reasons of the valid frames without one, the
    range of dpsi_A6, q and the plate used."""
    xo = xoay if (isinstance(xoay, dict) and 'ok' in xoay and 'q' in xoay) else ck.doc_xoay(xoay, TRUC_XE_CHO)
    chain = ck.chuoi_khung(frames, a6, xo, track=track, cho=TRUC_XE_CHO, tam_id=a6['obj'].get('tam_id'))
    xe = []
    ly_do = {}
    dpsi = []
    n_valid = 0
    for fr, ch in zip(frames, chain):
        fv = bool(fr['valid'])
        n_valid += int(fv)
        locked = fv and ch['trang_thai'] == 'khoa'
        if locked:
            x, y = float(ch['p_x']), float(ch['p_y'])
            psi = float(ck.wrap(ch['psi_ma_p'] - a_rad))
            dpsi.append(math.degrees(float(ch['dpsi_a6'])))
        else:
            x = y = psi = NAN
            if fv:
                why = ch.get('ly_do') or 'khong_ro'
                ly_do[why] = ly_do.get(why, 0) + 1
        xe.append(dict(idx=fr['idx'], t_s=fr['t_s'], x=x, y=y, psi=psi, valid=locked))
    tk = dict(n_valid_frames=n_valid, n_xe_frames=sum(bool(r['valid']) for r in xe), ly_do_khung=ly_do,
              dpsi_a6_deg=[min(dpsi), max(dpsi)] if dpsi else None, q_tag_m=xo['q'], u_q_m=xo['u_q'],
              xoay_sha256=xo.get('sha256'), tam_id=a6['obj'].get('tam_id'))
    return xe, tk


def map_video(frames, rows, t_miss, t_gap, xe=None, xe_why=''):
    """(info, plant rows, camera rows) of one run (module docstring); t_miss, t_gap: t_mat_s, t_trong_s of the C8
    constants file. xe: vehicle pose rows of tu_the_xe (the plant rows are then the vehicle pose, XE_COLUMNS);
    xe_why: why the vehicle pose is absent (the clock is still fitted and reported). Without xe the legacy rows are
    unchanged."""
    info = dict(ok=False, reason='', t_miss_s=t_miss, t_gap_s=t_gap, offset_s=None, sync=None, gyro=None,
                gyro_minus_speed_s=None, edge_gaps_s=None)
    r, g, why = clock(frames, rows)
    info['sync'], info['gyro'] = _sync_dict(r), _sync_dict(g)
    if r is not None and g is not None and math.isfinite(g.offset_s):
        info['gyro_minus_speed_s'] = g.offset_s - r.offset_s
    if why:
        info['reason'] = f'{why}; {xe_why}' if xe_why else why
        return info, [], []
    D = float(r.offset_s)
    t, x, y, psi = camera_series(frames)
    eg = edge_gaps(t, D, rows)
    info['edge_gaps_s'] = eg
    bad = [f'{k} {v:.2f} s' for k, v in eg.items() if s02_metrics.too_wide(v, t_gap)]
    if bad:
        why = f'clock_sync_failed (edges_not_covered: {", ".join(bad)} > {t_gap:.2f} s)'
        info['reason'] = f'{why}; {xe_why}' if xe_why else why
        return info, [], []
    info['offset_s'] = D
    if xe_why:
        info['reason'] = xe_why
        return info, [], []
    ts = np.array([int(float(q['timestamp_us'])) for q in rows], dtype=np.int64)
    X, Y, P, L = pose_at(ts * 1e-6 - D, t, x, y, psi, t_miss)
    gaps = np.diff(t)
    A = None
    if xe is not None:
        tv, xv, yv, pv = camera_series(xe)
        X, Y, P, _ = pose_at(ts * 1e-6 - D, tv, xv, yv, pv, t_miss)
        A = np.where(L == 0, np.where(np.isfinite(X), 0.0, 1.0), np.nan)
    info.update(ok=True, n_rows=int(ts.size), n_pose=int(np.sum(np.isfinite(X))), n_lost=int(np.sum(L == 1)),
                n_outside=int(np.sum(np.isnan(L))), n_valid_frames=int(t.size),
                largest_gap_s=float(gaps.max()) if gaps.size else None,
                cam_span_s=[float(t[0]), float(t[-1])] if t.size else None)
    if xe is not None:
        info.update(n_xe_frames=int(tv.size), n_a6_lost=int(np.sum(A == 1)))
    cols = COLUMNS if xe is None else XE_COLUMNS
    out = []
    for k in range(ts.size):
        row = {c: '' for c in cols}
        row['timestamp_us'] = int(ts[k])
        if math.isfinite(X[k]):
            row['x'], row['y'], row['theta'] = f'{X[k]:.6f}', f'{Y[k]:.6f}', f'{P[k]:.6f}'
        if math.isfinite(L[k]):
            row['cam_lost'] = int(L[k])
        if A is not None and math.isfinite(A[k]):
            row['a6_lost'] = int(A[k])
        out.append([row[c] for c in cols])
    if xe is None:
        cam = [[f'{(t[k] + D) * 1e6:.1f}', f'{x[k]:.6f}', f'{y[k]:.6f}', f'{psi[k]:.6f}'] for k in range(t.size)]
    else:
        cam = [[f'{(tv[k] + D) * 1e6:.1f}', f'{xv[k]:.6f}', f'{yv[k]:.6f}', f'{pv[k]:.6f}'] for k in range(tv.size)]
    return info, out, cam


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--frames', required=True, help='frames.csv of tools/c7_measure.py track')
    ap.add_argument('--log', required=True, help='ESP32 log of the run (agv_logger CSV)')
    ap.add_argument('--out', required=True, help='<run>_plant.csv (new file); the camera frames go to '
                    '<run>_plant_cam.csv, the info to <run>_plant_video.json')
    ap.add_argument('--hang-so', required=True, help='the C8 constants file (c7_hang_so_v1, as tools/c7_score.py): '
                    't_mat_s (camera loss) and t_trong_s (edge coverage)')
    ap.add_argument('--truc-xe', help='F7 truc_xe_v1 of the HC 12b of the SAME session, place goc')
    ap.add_argument('--xoay', help='F4 xoay_v1')
    ap.add_argument('--a6', help='the c8b_a6_v2 file the F7 was computed with')
    a = ap.parse_args(argv)
    js = os.path.splitext(a.out)[0] + '_video.json'
    cp = os.path.splitext(a.out)[0] + '_cam.csv'
    for p in (a.out, cp, js):
        if os.path.exists(p):
            print(f'{p} already exists: outputs are not overwritten')
            print('#ket_qua,ma=2')
            return 2
    try:
        frames = c7_measure.read_frames(a.frames)
        rows = read_log_rows(a.log)
        try:
            hs = c7_score.load_hang_so(a.hang_so)
        except Exception as exc:                        # noqa: BLE001  S2H1-1, S2H2-1 (Codex rounds 1, 2): any failure of
            # the loader on the file (wrong structure, an integer too large for a float, ...) is an error of the file
            raise ValueError(f'{a.hang_so}: not a c7_hang_so_v1 constants file ({type(exc).__name__}: {exc})') from exc
        tj = os.path.join(os.path.dirname(os.path.abspath(a.frames)), 'track.json')
        track = None
        if os.path.isfile(tj):
            with open(tj, encoding='utf-8') as f:
                track = json.load(f)
            if not isinstance(track, dict):
                raise ValueError(f'{tj}: not a JSON object')
            fs = track.get('frames_sha256')
            if isinstance(fs, str) and fs and fs != sha256(a.frames):
                raise ValueError(f'{tj}: frames_sha256 is not the one of {a.frames}')
        off = track.get('tag_offset') if isinstance(track, dict) else None
        tag0 = isinstance(off, (list, tuple)) and len(off) == 3 and all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and float(v) == 0.0 for v in off)
        vehicle = bool(a.truc_xe or a.xoay or a.a6 or tag0)
        if not vehicle:
            info, out, cam = map_video(frames, rows, hs['t_mat_s'], hs['t_trong_s'])
            cols = COLUMNS
            info['tu_the_xe'] = None
        else:
            tx, xe = None, None
            if not a.truc_xe:
                why = ('no_truc_xe (khong co --truc-xe; frames.csv la tu the ma: track.json tag_offset 0)'
                       if tag0 else 'no_truc_xe (khong co --truc-xe)')
                tx = dict(reason=why)
            else:
                if not (a.xoay and a.a6):
                    raise ValueError('--truc-xe needs --xoay and --a6 (vehicle pose = A6, then q, then a)')
                try:
                    a6 = ck.doc_a6(a.a6)
                except Exception as exc:                    # noqa: BLE001  same pattern as the hang_so loader
                    raise ValueError(f'{a.a6}: not a usable c8b_a6_v2 file ({type(exc).__name__}: {exc})') from exc
                ses = track.get('session_sha256') if isinstance(track, dict) else None
                ses = ses if isinstance(ses, str) and ses else None
                f7 = doc_truc_xe(a.truc_xe, ses, a6['sha256'])
                tx = dict(cach='c7_chuoi_khung.chuoi_khung (A6, q) roi psi_xe = psi_ma_p - a',
                          chuoi_khung=ck.PHIEN_BAN, cho=TRUC_XE_CHO, a_k_deg=f7['a_k_deg'],
                          truc_xe_trang_thai=f7['trang_thai'], r_nhan=f7['r_nhan'],
                          truc_xe_sha256=f7['sha256'], do_tan_deg=f7['do_tan_deg'], session_sha256=ses,
                          truc_xe_session_sha256=f7['session_sha256'], reason=f7['reason'])
                if not f7['reason']:
                    try:
                        xe, tk = tu_the_xe(frames, a6, a.xoay, f7['a_rad'], track=track)
                    except Exception as exc:                # noqa: BLE001  the chain's failure is an input error here
                        raise ValueError(f'vehicle pose chain failed ({type(exc).__name__}: {exc})') from exc
                    tx.update(tk)
                    if tk['n_xe_frames'] == 0:
                        common = max(tk['ly_do_khung'], key=tk['ly_do_khung'].get) if tk['ly_do_khung'] else \
                            'khong co khung valid'
                        tx['reason'] = f'no_tu_the_xe ({common})'
                        xe = None
            info, out, cam = map_video(frames, rows, hs['t_mat_s'], hs['t_trong_s'], xe=xe, xe_why=tx['reason'])
            info['tu_the_xe'] = tx
            cols = XE_COLUMNS
    except (OSError, ValueError, KeyError) as exc:
        print(f'error: {exc}')
        print('#ket_qua,ma=2')
        return 2
    inputs = dict(frames=os.path.abspath(a.frames), frames_sha256=sha256(a.frames),
                  track_json_sha256=sha256(tj) if os.path.isfile(tj) else None,
                  log=os.path.abspath(a.log), log_sha256=sha256(a.log),
                  hang_so=os.path.abspath(a.hang_so), hang_so_sha256=hs['sha256'],
                  hang_so_version=hs['version'], hang_so_trang_thai=hs['trang_thai'])
    for key, path in (('truc_xe', a.truc_xe), ('xoay', a.xoay), ('a6', a.a6)):
        inputs[key] = os.path.abspath(path) if path else None
        inputs[key + '_sha256'] = sha256(path) if path else None
    info['inputs'] = inputs
    for path, header, data in ((a.out, cols, out), (cp, CAM_COLUMNS, cam)):
        with open(path, 'x', newline='') as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(data)
    # S2V1-3 (Codex round 1): the json binds the log and the two files it vouches for; s02_metrics checks them
    info['plant_sha256'], info['cam_sha256'] = sha256(a.out), sha256(cp)
    with open(js, 'x', encoding='utf-8') as f:
        json.dump(info, f, indent=1, default=float)
    print(json.dumps({k: info.get(k) for k in ('ok', 'reason', 'offset_s', 'n_lost', 'largest_gap_s')}, default=float))
    code = 0 if info['ok'] else 1
    print(f'#ket_qua,ma={code}')
    return code


if __name__ == '__main__':
    raise SystemExit(main())
