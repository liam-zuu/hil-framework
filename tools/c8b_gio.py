#!/usr/bin/env python3
"""
c8b_gio.py: clock interval of one O1 floor run between the camera (frames.csv of c7_measure.py) and the ESP32 log,
by two estimates on sample marks (C8b design v4 section 3, approved: Liam 17/11, CODE_C8B local_cccce6cb,
"Duyet (Recommended)"; CLAUDE_THESIS 03_CODE/docs/2026-11-17_Thiet_ke_C8b_v4.md sections 2, 3, 7). Written by
CODE_C8B local_21b7debc on feat/c8b-u. Writes the clock file c8b_gio_v1 that c8b_luoi.py (and the camera scorer,
per node) read.

Convention t_log = t_cam + D (o1_time_sync). Four channels, each matched to the camera by the Pearson correlation on
a 2 ms grid (the o1_time_sync method, re-implemented here so that NOTHING is bridged: no interpolation across a
lost or rejected camera frame, a log hole, a non-consecutive or invalid count pair, or an IMU report gap above
2 periods + 10 ms; section 7):
  speed_cnt  |v| from the wheel counts of two log lines consecutive by log_seq, both valid (not INT32_MIN), at the
             middle of the two timestamp_us (O1 v11.33 SC-12 OG3-1, OG3-2), fixed firmware kinematics
             (C8B4-2: AGV 5bde4c5 encoder.h PPR 1320, kinematics.h r 0.0485 m, lx + ly 0.24 m)
  wz_cnt     wz from the same counts
  gyro_rx    gz_fused of each gyro report at its ESP32 RECEIVE time timestamp_us - age_g_ms (design 2: OG3-3 of O1)
  rv_rx      yaw rate of consecutive game-rotation-vector reports (yaw_rad) at the middle of their receive times
The camera side is the frame speed / wz of frames.csv on the frame PTS.
Correlation that is JUDGED, turn channels (Liam 25/11/2026 at CODE local_c65e48c9, L157 question 1, box choice "Sua phep
kiem (Recommended)"; found on run06 C8-L-F02-2_lai1, 05_DATA/results/C8/2026-11-24_run06/c8b/
T5_gio_so_bo_cuoi_chan_doan/ket_luan.md, option B1): the wz column of frames.csv is a quadratic-fit derivative of the
heading over +-6 frames (c7_measure.sg_derivative, SG_HALF), the three log turn channels are not smoothed, so a real
heading oscillation of a few Hz (LADRC, about 4.7 Hz) that the camera column smooths away lowers the correlation
without any clock error. The check of MIN_CORR (whole window and each third) is therefore made on the log channel
brought to the camera band: the same derivative over the same time span applied to the angle of the channel (wheel
yaw from the counts, the gyro integrated by trapezoids, the RV yaw), within runs of samples without a break (nothing
bridged), at the D the unsmoothed channel gave for that window. The threshold is unchanged; D, D_start, D_end, the
rate, L, U~ and the nodes come from the unsmoothed channels exactly as before; corr, corr_start, corr_end keep the
unsmoothed values, corr_kiem, corr_kiem_start, corr_kiem_end are the judged ones. speed_cnt is judged as before,
and a channel that is not judged for the task (K) is matched and recorded as before (no corr_kiem).
Interval (section 3): L = larger D of the two encoder channels (assumption: the body does not lead the wheels);
U~ = smaller D of the two IMU channels (assumption: the IMU gives no apparent lead, F2). Centre (L + U~)/2,
half width LE x (U~ - L)/2 (LE = 1.25, author's convention). An estimate with assumptions, not a proven bound.
Grid nodes (F3; C8B4R2-1, -2): spacing <= 1 ms, both ends included; zero width (L = U~): one node (C8B4R5-2).

Checks that BLOCK (section 7, C8B4-13; O1 v11.34 3.5, Liam 17/11 at THESIS Q2 "Hong he do, chay lai <=3
(Recommended)"). Lost to the measurement system (ket_luan hong_he_do: run again with the same gains; the count of
reruns, at most 3 per gain set and level, is kept outside this script): fewer than PAIR_MIN (95 % [DE XUAT]) of the
consecutive line pairs of the log window valid, a log hole above LOG_HOLE_S (100 ms [DE XUAT]), and the per-run
checks of section 3: a channel fit not ok (correlation, start / end thirds, o1_time_sync limits), L > U~, the
start-up estimate not meeting the scoring interval (khong_nhat_quan: a D1 slip, kiem_gio_d1, M2R-7). With an explicit diagnostic lock the C8 width and gyro - RV
ranges also decide D1. Campaign runs record the two values (S05 C15). No finite clock
bound (ket_luan chua_ket_luan: G1-G5 not concluded; design 7): reset_n not constant (the IMU chip reset count,
AGV logger.c 147 / main.c 299, NOT a firmware boot: the IMU report counters restart; the scorer loses the run to the
command path, J v6 5 (1)), g_valid or r_valid 0 in the log
window, or an explicit lock without the range for the level (no negative age limit: J v6 J4-14, item 12(f); the ages
are recorded only). F11 (design C8B v7 section 7a): kiem_gio_d1 / cap_dem / ho_log split the lost-run reasons;
M2 (Liam 29/11, direction (i) + P-A; plan 03_CODE/docs/2026-11-29_Ke_hoach_sua_X3_M2_huong_i_v1.md): a failed D1
check counts (dem_truot_kiem_gio) only on a run without any operation (boot, khoa_sieu_am, loi_nap_gain); a run with a
boot ID change never counts (J5-9 exception dropped). The counters recompute the run with kiem_lai_luot from its own
capture (CSV + .events.txt + .raw.jsonl), frames and task and only compare the fields of the time file (doi_chieu).
Scope (Liam 29/11): the slip counter guards against a wrong file and tool faults (a thesis tool run by its author).
--score gives the scorer's operations, kept as a cross-check. Refused
(exit 2): duplicate log lines not marked by the logger segments file (a repeated log_seq, L92), a log_seq jump in the
run window (o1_time_sync.log_window), non-increasing times within a single clock.
Start-up check (F5; C8B4R2-3; a consistency check only, never narrows the interval): from standstill, over the
first STARTUP_S after the car leaves its place, a lower estimate from the wheel path (D >= t_enc(s_k) - t_cam,k:
the tag does not go farther than the wheels rolled) and an upper estimate from the RV yaw (D <= t_rv - t_cam(dpsi):
the IMU does not overshoot the true angle turned one way); each one only when its condition holds (path at least
STARTUP_MIN_S_M, yaw turned one way at least STARTUP_MIN_PSI_DEG), else 'khong_xac_dinh'. Brought to the matching
window by the drift rate x distance, then checked against the scoring interval.
Reported for the camera scorer: the matching window on the log clock (union of the channel windows), the largest
distance from it to the scoring domain [t0, t0 + t_deadline] (drift part of U_t: rate bound x this distance,
C8B4R2-4), the row / column span of the car tag in the matching window and the scoring domain (rolling shutter,
C8B4R2-6, -9), the frame period, the PTS interval spread (design 3: PTS assumed constant offset; uneven frame
intervals reported), and the drift rate of this run on the two bound channels (|D_end - D_start| / distance of the
third centres; the bound used is the largest over the C8 runs x 1.25, c8b_u.py).

  python tools/c8b_gio.py --frames <run>/frames.csv --esp32 <run>.csv --task O1-F08 --out gio.json \
      [--startup-s 0.5]
The campaign command omits --khoa (S05 C15). An explicit lock can supply the drift rate and pose errors, and applies the diagnostic range checks.
Last line: #ket_qua,ma=0,ok=1|0 written (ok = 0: written, the run has no finite clock bound) / 2 refused or error.
"""
from __future__ import annotations

import argparse
import base64
import csv
import hashlib
import io
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import NamedTuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, '..', 'rpi5'), os.path.join(HERE, '..', 'fwsim'), HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import c8_u_imu as cu                                                    # noqa: E402
import o1_time_sync as ts                                                # noqa: E402

FORMAT = 'c8b_gio_v1'
INT32_MIN = -2147483648
PPR = 1320.0               # counts per wheel turn, AGV 5bde4c5 src/encoder/encoder.h
R_W = 0.0485               # m, wheel radius, AGV 5bde4c5 kinematics.h
LXY = 0.24                 # m, lx + ly, AGV 5bde4c5 kinematics.h
IMU_P = 0.050              # s, IMU_REPORT_PERIOD_US 50000 (imu.h), campaign 20 Hz
IMU_GAP_S = 2 * IMU_P + 0.010   # section 7: no bridging across a larger IMU report gap
LOG_P = 0.010              # s, control / log tick of the campaign firmware (10 ms)
LOG_GAP_S = 2 * LOG_P + 0.010   # section 7: a count pair over a larger time gap is not used (C8BS-2), even with
                                # consecutive log_seq; the whole run is lost only above LOG_HOLE_S
PAIR_MIN = 0.95            # [DE XUAT] section 7
LOG_HOLE_S = 0.100         # [DE XUAT] section 7
LE = 1.25                  # half-width margin, author's convention (design 3, as U_IMU v11.26)
STEP_S = 0.001             # grid spacing (F3)
CAM_GAP_FACTOR = 1.5       # two valid frames further apart than 1.5 median frame periods: not bridged
STARTUP_S = 0.5            # F5: first 0.3-0.5 s after the car leaves its place (Fable)
STARTUP_LEAVE_M = 0.005    # [DE XUAT] the car has left when the tag is 5 mm from its standing place
STARTUP_MIN_S_M = 0.030    # [DE XUAT] lower estimate only with at least 30 mm of tag path in the window
STARTUP_USE_S_M = 0.010    # [DE XUAT] frames with less tag displacement are below the camera noise: not used
STARTUP_MIN_PSI_DEG = 1.0  # [DE XUAT] upper estimate only with at least 1 deg turned one way
STARTUP_E_P_M = 0.005      # S05 C15: 5 mm displacement
STARTUP_E_PSI_DEG = 0.5    # S05 C15: 0.5 degree angle change
PRE_S = (1.0, 0.1)         # s before t0: standing place from the frames in [t0 - 1.0, t0 - 0.1] (camera clock)
KIEM_SG_HALF = 6           # frames: c7_measure.SG_HALF, the half window of the camera wz column (design 3.8; a test
                           # holds the two equal). The judged correlation of the turn channels (L157)
KIEM_KENH = ('wz_cnt', 'gyro_rx', 'rv_rx')
KIEM_PAD_S = 10.0          # s around the log window where the smoothed channels are built (the search of D reaches
                           # SEARCH_S x 2^WIDEN = 8 s from the coarse guess)
CHANNELS = ('speed_cnt', 'wz_cnt', 'gyro_rx', 'rv_rx')
LOWER, UPPER = ('speed_cnt', 'wz_cnt'), ('gyro_rx', 'rv_rx')
# Channels judged per task, BY THE COMMAND OF THE TASK, not by the measured correlation (Liam 22/11 at CODE
# local_bc7135f2, box choice "Can rong tu luot F (Recommended)", contract C8 log 22/11 toi (b); Fable review
# 03_CODE/docs/review/2026-11-21_Fable_API_can_cu_nhom1/t5_c8/ket_luan_da_kiem.md (ii)(b) conditions 1-3): K1, K2
# have no turn command (J v6 line 53, W_k = 0), so the three turn channels are matched and recorded but NOT judged;
# L = D(speed_cnt). Fixed after seeing the T5 numbers of 22/11 (design v4 section 3 did not cover K).
KENH_KHONG_QUAY = ('O1-K1', 'O1-K2')


def kenh_theo_bai(task):
    """Channels judged for the task (by its command)."""
    return ('speed_cnt',) if task in KENH_KHONG_QUAY else CHANNELS


class GioError(Exception):
    pass


C8B_FILES = ('tools/c8b_gio.py', 'tools/c8b_luoi.py', 'tools/c8b_u.py', 'tools/c8b_3b.py', 'tools/c7_score.py',
             'tools/o1_time_sync.py', 'tools/c8_u_imu.py', 'tools/gate_c8.py', 'fwsim/o1_gate.py')


def repo_state(path_in_repo=None):
    """C8BS-16: commit of the repo of path_in_repo (default this file) and whether ANY file of the C8b chain
    (C8B_FILES: the C8b scripts, the scorer, the clock match, gate files) has a change not committed there."""
    here = os.path.dirname(os.path.abspath(path_in_repo or __file__))
    try:
        top = subprocess.run(['git', '-C', here, 'rev-parse', '--show-toplevel'], capture_output=True, text=True,
                             timeout=10).stdout.strip()
        c = subprocess.run(['git', '-C', top, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=10)
        s = subprocess.run(['git', '-C', top, 'status', '--porcelain', '--', *C8B_FILES], capture_output=True,
                           text=True, timeout=10)
        out = dict(commit=c.stdout.strip(), dirty=bool(s.stdout.strip()) or c.returncode != 0, luc_chay=cu.now_iso())
        if path_in_repo:
            # C8BS-16 round 4: the very file given (the scorer actually called): its path in the repo, tracked by git
            # and without a change not committed; else dirty
            try:
                rel = os.path.relpath(os.path.abspath(path_in_repo), top).replace(os.sep, '/')
            except ValueError:                        # another drive: not in this repo
                rel = None
            if rel is None or rel.startswith('..'):
                out.update(file=os.path.abspath(path_in_repo), tracked=False, dirty=True)
                return out
            tr = subprocess.run(['git', '-C', top, 'ls-files', '--error-unmatch', '--', rel], capture_output=True,
                                text=True, timeout=10)
            st = subprocess.run(['git', '-C', top, 'status', '--porcelain', '--', rel], capture_output=True, text=True,
                                timeout=10)
            tracked = tr.returncode == 0
            out.update(file=rel, tracked=tracked, dirty=out['dirty'] or not tracked or bool(st.stdout.strip()))
        return out
    except (OSError, subprocess.SubprocessError):
        return dict(commit='', dirty=None, luc_chay=cu.now_iso())


# ── log ──────────────────────────────────────────────────────────────────────────────────────

class BootBoundary(NamedTuple):
    row_count: int
    pi_upper_s: float | None
    hashes: dict
    old_id: int
    new_id: int


class EventTransition(NamedTuple):
    old_id: int
    new_event: str
    digest: str


def _boot_id(line):
    if not line.startswith('#') or line.startswith('#logger,'):
        return None
    fields = re.findall(r'(?:^#|[,\s])boot=([^,\s]*)', line)
    if len(fields) == 1 and re.fullmatch(r'[0-9A-Fa-f]{1,8}', fields[0]):
        return int(fields[0], 16)
    return None


def _event_transition(path):
    """First pair of different DUT boot IDs in the logger's timestamped event transcript."""
    if not path.is_file():
        return None
    data = path.read_bytes()
    old = None
    for line in data.decode('utf-8').splitlines():
        event = line.strip()
        if not event.startswith('#'):
            event = event.partition(' ')[2].lstrip()
        boot = _boot_id(event)
        if boot is not None:
            if old is not None and old != boot:
                return EventTransition(old, event, hashlib.sha256(data).hexdigest())
            old = boot
    return None


def _raw_packets(raw_path, raw):
    for index, record in enumerate(raw.splitlines(), 1):
        try:
            packet = json.loads(record)
            payload = base64.b64decode(packet['b64'], validate=True)
        except (ValueError, KeyError, TypeError) as exc:
            raise GioError(f'{raw_path}:{index}: invalid raw packet: {exc}') from exc
        try:
            line = payload.decode('utf-8-sig').rstrip('\r\n')
        except UnicodeDecodeError:
            continue  # agv_logger saved the rejected datagram only in raw
        if '\n' in line or '\r' in line:
            continue  # multi-line datagram rejected by agv_logger
        yield packet, line


def _check_query_boot(field, reply, proven):
    if reply is None or reply == '':
        return
    if not isinstance(reply, str) or not re.fullmatch(r'[0-9a-fA-F]{1,8}', reply) or int(reply, 16) != proven:
        raise GioError(f'{field} {reply!r} disagrees with capture boot ID {proven:08x}')


def _boot_boundary(path, rows, boot_queries=(None, None)):
    """Bind the old CSV prefix to the first changed DUT boot ID in raw receive order."""
    raw_path = Path(path + '.raw.jsonl')
    if not raw_path.is_file():
        return None  # events.txt alone has no interleaved data rows
    raw = raw_path.read_bytes()
    transcript = _event_transition(Path(path + '.events.txt'))
    count = 0
    mismatched_ips = set()
    data_ips = set()
    first_ids = {}
    offset_ns = None
    packets = _raw_packets(raw_path, raw)
    for packet, line in packets:
        ns = packet.get('t_mono_ns')
        ip = packet.get('ip')
        boot_id = _boot_id(line)
        if boot_id is not None:
            if data_ips and ip not in data_ips:
                continue
            first = first_ids.setdefault(ip, boot_id)
            hashes = {}
            if transcript and transcript.old_id != first:
                # Only the transcript has the earlier ID. Its first changed event must be locatable
                # at the first boot-bearing packet in raw, independent of any clock conversion.
                if transcript.new_event != line:
                    raise GioError(f'{raw_path}: first changed event disagrees with the event transcript')
                hashes['boot_events'] = transcript.digest
                first = transcript.old_id
            elif boot_id == first:
                continue
            elif transcript and _boot_id(transcript.new_event) != boot_id:
                raise GioError(f'{raw_path}: changed boot ID disagrees with the event transcript')
            if ip in mismatched_ips or len(data_ips) > 1:
                raise GioError(f'{raw_path}: pre-boot data packets do not match the ESP32 CSV in receive order')
            pi = (ns - offset_ns) / 1e9 if type(ns) is int and offset_ns is not None else None
            hashes['boot_raw'] = hashlib.sha256(raw).hexdigest()
            boundary = BootBoundary(count, pi, hashes, first, boot_id)
            before, after = boot_queries
            _check_query_boot('boot_before', before, boundary.old_id)
            if after is not None and after != '':
                final_id = boundary.new_id
                for later, payload in packets:
                    if later.get('ip') == ip:
                        later_id = _boot_id(payload)
                        if later_id is not None:
                            final_id = later_id
                _check_query_boot('boot_after', after, final_id)
            return boundary
        if line.split(',', 1)[0].isdigit():
            if count >= len(rows) or line.split(',') != list(rows[count].values()):
                mismatched_ips.add(ip)
                continue
            data_ips.add(ip)
            if type(ns) is int:
                offset = ns - int(rows[count]['timestamp_us']) * 1000
                offset_ns = offset if offset_ns is None else min(offset, offset_ns)
            count += 1

    return None


def read_log_evidence(path, *, scored_boot=False, expected_sha=None, allow_unlocated_reset=False,
                      boot_queries=(None, None)):
    """Return validated rows, the duplicate count and the boot boundary. A scored, unlocated clock reset
    can return an empty window to the generator when allow_unlocated_reset is set."""
    path = os.fspath(path)
    cu.check_path(path)
    data = Path(path).read_bytes()
    digest = hashlib.sha256(data).hexdigest() if scored_boot or expected_sha is not None else None
    if expected_sha is not None and digest != expected_sha:
        raise GioError(f'the time file does not name the ESP32 log of the run: {path}')
    with io.TextIOWrapper(io.BytesIO(data), encoding='utf-8-sig', newline='') as f:
        rows = [r for r in csv.DictReader(l for l in f if not l.startswith('#'))]
    rows = [r for r in rows if r.get('timestamp_us') not in (None, '')]
    if not rows:
        raise GioError(f'{path}: no data line')
    need = ('timestamp_us', 'log_seq', 'fl_count', 'fr_count', 'rl_count', 'rr_count', 'gz_fused', 'age_g_ms',
            'gyro_n', 'yaw_rad', 'age_r_ms', 'rv_n', 'reset_n', 'g_valid', 'r_valid', 'run_active',
            'sp_vx', 'sp_vy', 'sp_wz')
    miss = [c for c in need if c not in rows[0]]
    if miss:
        raise GioError(f'{path}: no column {miss}')
    boundary = _boot_boundary(path, rows, boot_queries) if scored_boot else None
    try:
        kept, n_dup = cu._drop_duplicates(path, rows)
    except cu.InputError as exc:
        raise GioError(str(exc))
    if boundary is not None:
        boundary.hashes['esp32'] = digest
        old = rows[:boundary.row_count]
        # _drop_duplicates returns the original kept rows. Post-boot duplicates cannot move the cut.
        kept_ids = {id(row) for row in kept}
        kept = [r for r in old if id(r) in kept_ids]
        n_dup = len(old) - len(kept)
        if old and old[-1]['timestamp_us'] != kept[-1]['timestamp_us']:
            raise GioError(f'{path}: timestamp_us does not increase up to the last old-boot packet')
    rows = kept
    t = np.array([float(r['timestamp_us']) for r in rows])
    dt = np.diff(t)
    if scored_boot and boundary is None and allow_unlocated_reset and np.all(np.isfinite(t)) and np.any(dt < 0):
        # Mixing two clocks cannot establish a D1 window. A timestamp reset alone cannot locate the boot.
        return [], int(n_dup or 0), None
    seq = [int(float(r['log_seq'])) for r in rows]
    if len(set(seq)) != len(seq):
        raise GioError(f'{path}: repeated log_seq without the logger segments file marking it (L92): run lost')
    if not np.all(np.isfinite(t)) or np.any(dt <= 0):
        raise GioError(f'{path}: timestamp_us does not increase')
    return rows, int(n_dup or 0), boundary


def read_log(path, thao_tac=()):
    """Read the run's old-boot rows with the logger's marked duplicates removed (L92)."""
    rows, dropped, _ = read_log_evidence(path, scored_boot='boot' in thao_tac)
    return rows, dropped


def check_capture_paths(log_path, root):
    folder = Path(root).resolve()
    for suffix in ('', '.events.txt', '.raw.jsonl', '.segments.csv'):
        if not Path(log_path + suffix).resolve().is_relative_to(folder):
            raise GioError(f'{log_path + suffix}: capture evidence outside the run folder')


def controller_of(log_path):
    """C8BS-14: the controller of the run from the '#gain ... ctrl=X' lines of the logger events file
    (<log>.events.txt); None when the file or the lines are missing or name more than one controller."""
    ev = log_path + '.events.txt'
    if not os.path.isfile(ev):
        return None, None
    found = set()
    with open(ev, encoding='utf-8', errors='replace') as f:
        for line in f:
            if '#gain,' in line:
                for part in line.strip().split(','):
                    if part.startswith('ctrl='):
                        found.add(part[5:])
    return (found.pop() if len(found) == 1 else None), ev


def _col(rows, c):
    return np.array([float(r[c]) if r[c] not in ('', None) else np.nan for r in rows])


def fk(rate_cps):
    """Counts/s (fl, fr, rl, rr) -> (vx, vy, wz): kinematics_forward of the firmware (fixed, C8B4-2)."""
    w = np.asarray(rate_cps, float) * 2.0 * math.pi / PPR
    fl, fr, rl, rr = w.T
    r4 = R_W / 4.0
    return np.column_stack([r4 * (fl + fr + rl + rr), r4 * (-fl + fr + rl - rr), r4 / LXY * (-fl + fr - rl + rr)])


def _gapped(t, v, breaks):
    """Series (t, v) with a NaN sample at the middle of every break (index i: between samples i and i+1), so that
    linear interpolation gives NaN across it (nothing bridged)."""
    t, v = np.asarray(t, float), np.asarray(v, float)
    b = np.flatnonzero(breaks)
    if not len(b):
        return t, v
    tn = 0.5 * (t[b] + t[b + 1])
    tt = np.insert(t, b + 1, tn)
    vv = np.insert(v, b + 1, np.nan)
    return tt, vv


def count_pairs(rows, tl):
    """Encoder pairs: lines consecutive by log_seq, both with four valid counts, at most LOG_GAP_S apart. Returns
    (mid times, rate (n, 4), breaks (bool, between pair k and k+1: not adjacent pairs), valid flags of every
    consecutive line pair, line index of each pair)."""
    seq = np.array([int(float(r['log_seq'])) for r in rows])
    C = np.array([[int(float(r[c])) for c in ('fl_count', 'fr_count', 'rl_count', 'rr_count')] for r in rows], float)
    good = np.all(C != INT32_MIN, axis=1)
    adj = np.diff(seq) == 1
    pair_ok = adj & good[1:] & good[:-1] & (np.diff(tl) <= LOG_GAP_S)
    i = np.flatnonzero(pair_ok)
    rate = (C[i + 1] - C[i]) / (tl[i + 1] - tl[i])[:, None]
    tm = 0.5 * (tl[i + 1] + tl[i])
    breaks = np.diff(i) != 1                        # pairs k, k+1 must share a line, else a break
    return tm, rate, breaks, pair_ok, i


def imu_reports(rows, tl, ncol, agecol, valcol):
    """One sample per report: the first line of each new count value with a finite age; receive time
    timestamp_us - age (negative ages are valid, design 2). Returns (t, value, ages of those lines [ms])."""
    n = _col(rows, ncol)
    age = _col(rows, agecol)
    val = _col(rows, valcol)
    idx, cur = [], None
    for k in range(len(n)):
        if not np.isfinite(n[k]) or n[k] <= 0:
            continue
        if n[k] != cur and np.isfinite(age[k]):
            idx.append(k)
            cur = n[k]
    idx = np.array(idx, int)
    tr = tl[idx] - age[idx] * 1e-3
    o = np.argsort(tr, kind='stable')
    tr, vr, ar = tr[o], val[idx][o], age[idx][o]
    keep = np.diff(tr, prepend=-np.inf) > 0
    return tr[keep], vr[keep], ar[keep]


# ── matching (o1_time_sync method, nothing bridged) ─────────────────────────────────────────────────

def _onset(t, v, thr=ts.MOVE_V, hold=0.2):
    fin = np.isfinite(v)
    t, v = t[fin], v[fin]
    above = v > thr
    for i in np.flatnonzero(above):
        j = np.searchsorted(t, t[i] + hold)
        if j >= len(t):
            break
        if above[i:j + 1].all():
            return float(t[i])
    raise GioError('the profile never stays above the moving threshold')


def cam_grid(t_cam, v_cam, valid, t0, t1, step=ts.GRID_DT):
    """Camera values on a grid over [t0, t1): linear between two valid frames that are next to each other in the
    file AND at most CAM_GAP_FACTOR frame periods apart; NaN elsewhere (no bridging over a rejected or lost frame)."""
    tg = np.arange(t0, t1, step)
    t_cam, v_cam = np.asarray(t_cam, float), np.asarray(v_cam, float)
    ok = np.asarray(valid, bool) & np.isfinite(v_cam)
    per = float(np.median(np.diff(t_cam)))
    seg_ok = ok[:-1] & ok[1:] & (np.diff(t_cam) <= CAM_GAP_FACTOR * per)
    j = np.searchsorted(t_cam, tg, side='right') - 1           # frame at or before
    inside = (j >= 0) & (j < len(t_cam) - 1)
    jj = np.clip(j, 0, len(t_cam) - 2)
    w = (tg - t_cam[jj]) / (t_cam[jj + 1] - t_cam[jj])
    vg = v_cam[jj] * (1 - w) + v_cam[jj + 1] * w
    exact = inside & (w == 0.0) & ok[jj]
    good = inside & (seg_ok[jj] | exact)
    vg = np.where(good, vg, np.nan)
    return tg, vg


def _corr_at(D, tg, vg, t_log, v_log):
    x = np.interp(tg + D, t_log, v_log, left=np.nan, right=np.nan)
    ok = np.isfinite(x) & np.isfinite(vg)
    if ok.sum() < ts.MIN_OVERLAP_S / ts.GRID_DT:
        return -np.inf
    a, b = vg[ok] - vg[ok].mean(), x[ok] - x[ok].mean()
    den = math.sqrt(float(a @ a) * float(b @ b))
    return float(a @ b) / den if den > 0 else -np.inf


def _fit(t_cam, v_cam, valid, t_log, v_log, t0, t1, guess, half=ts.SEARCH_S, widen=ts.WIDEN):
    tg, vg = cam_grid(t_cam, v_cam, valid, t0, t1)
    for n in range(widen + 1):
        Ds = guess + np.arange(-half, half + ts.GRID_DT / 2, ts.GRID_DT)
        cs = np.array([_corr_at(D, tg, vg, t_log, v_log) for D in Ds])
        k = int(np.argmax(cs))
        if not np.isfinite(cs[k]):
            raise GioError('no overlap between the camera window and the log')
        if 0 < k < len(cs) - 1:
            break
        guess, half = float(Ds[k]), 2.0 * half
    else:
        raise GioError(f'correlation peak on the edge of the search range after widening {widen} times')
    D = float(Ds[k])
    if np.all(np.isfinite(cs[k - 1:k + 2])):
        y0, y1, y2 = cs[k - 1], cs[k], cs[k + 1]
        den = y0 - 2.0 * y1 + y2
        if den < 0:
            D += 0.5 * (y0 - y2) / den * ts.GRID_DT
    return D, float(cs[k])


def dao_ham_muot(t, x, half):
    """Derivative by a quadratic fit over +-half samples on the real times, at least 5 samples (the very rule of
    c7_measure.sg_derivative; a test holds the two equal)."""
    t, x = np.asarray(t, float), np.asarray(x, float)
    n = len(t)
    v = np.full(n, np.nan)
    for k in range(n):
        a, b = max(0, k - half), min(n, k + half + 1)
        if b - a < 5:
            continue
        v[k] = np.polyfit(t[a:b] - t[k], x[a:b], 2)[1]
    return v


def _muot_theo_doan(t, goc, breaks, half, lo, hi):
    """Smoothed rate of an angle series (t, goc) per run of samples without a break (breaks[i]: between samples i
    and i+1), only for the runs touching [lo, hi] and only at samples whose whole window of +-half samples lies
    inside their run; a NaN sample between two runs (nothing bridged)."""
    t, goc = np.asarray(t, float), np.asarray(goc, float)
    edges = np.r_[0, np.flatnonzero(breaks) + 1, len(t)]
    tt, vv = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        if b - a < 2 * half + 1 or t[b - 1] < lo or t[a] > hi:
            continue
        i0 = max(a, int(np.searchsorted(t[a:b], lo)) + a - half)
        i1 = min(b, int(np.searchsorted(t[a:b], hi, side='right')) + a + half)
        if i1 - i0 < 2 * half + 1:
            continue
        d = dao_ham_muot(t[i0:i1], goc[i0:i1], half)
        d[:half] = np.nan                            # only samples whose whole window lies inside their run
        d[len(d) - half:] = np.nan
        if tt:
            tt.append(np.array([0.5 * (tt[-1][-1] + t[i0])]))
            vv.append(np.array([np.nan]))
        tt.append(t[i0:i1])
        vv.append(d)
    if not tt:
        return np.zeros(0), np.zeros(0)
    return np.concatenate(tt), np.concatenate(vv)


def kenh_kiem(tl, ip, rate, tg, gz, tr, yru, frame_s, win):
    """The three log turn channels brought to the band of the camera wz column (module text, L157): the camera
    derivative (quadratic fit over +-KIEM_SG_HALF frames = +-H seconds) applied to the angle of each channel over the
    same time span, per run of samples without a break. Returns ({channel: (t, v)}, description).
      wz_cnt   wheel yaw at the log lines of consecutive valid pairs: the sum of the pair turns (fk of the count step)
      gyro_rx  the gyro reports integrated by trapezoids (breaks: a report gap above IMU_GAP_S)
      rv_rx    the unwrapped RV yaw at the receive times (same breaks)"""
    H = KIEM_SG_HALF * float(frame_s)
    half_w, half_i = max(2, int(round(H / LOG_P))), max(2, int(round(H / IMU_P)))
    lo, hi = win[0] - KIEM_PAD_S, win[1] + KIEM_PAD_S
    out = {}
    if len(ip):
        # pair k joins lines ip[k], ip[k] + 1; a run of pairs = consecutive ip; its lines are ip[k0] .. ip[k1] + 1
        dth = fk(rate)[:, 2] * (tl[ip + 1] - tl[ip])
        runs = np.r_[0, np.flatnonzero(np.diff(ip) != 1) + 1, len(ip)]
        tt, gg, bb = [], [], []
        for a, b in zip(runs[:-1], runs[1:]):
            tt.append(tl[np.r_[ip[a:b], ip[b - 1] + 1]])
            gg.append(np.r_[0.0, np.cumsum(dth[a:b])])
            bb.append(np.r_[np.zeros(b - a, bool), True])
        t_w, g_w, b_w = np.concatenate(tt), np.concatenate(gg), np.concatenate(bb)[:-1]
        out['wz_cnt'] = _muot_theo_doan(t_w, g_w, b_w, half_w, lo, hi)
    else:
        out['wz_cnt'] = (np.zeros(0), np.zeros(0))
    bg = np.diff(tg) > IMU_GAP_S
    g_g = np.r_[0.0, np.cumsum(0.5 * (gz[1:] + gz[:-1]) * np.diff(tg))] if len(tg) else np.zeros(0)
    out['gyro_rx'] = _muot_theo_doan(tg, g_g, bg, half_i, lo, hi)
    out['rv_rx'] = _muot_theo_doan(tr, yru, np.diff(tr) > IMU_GAP_S, half_i, lo, hi)
    mo_ta = dict(cach='tuong quan duoc XET cua ba kenh quay lay tren kenh log da lam muot nhu cot wz cua camera '
                      '(dao ham khop bac hai tren goc, +-KIEM_SG_HALF khung), tai D cua kenh chua lam muot; nguong, '
                      'D, L, U, nut khong doi',
                 kenh=list(KIEM_KENH), sg_half_khung=KIEM_SG_HALF, nua_cua_so_s=H, nua_cua_so_mau_log=half_w,
                 nua_cua_so_mau_imu=half_i,
                 quyet='Liam 25/11/2026 phien CODE local_c65e48c9, L157 cau 1, hop chon "Sua phep kiem (Recommended)"')
    return out, mo_ta


def match(t_cam, v_cam, valid, t_log, v_log, window_log, coarse, kiem=None):
    """D (t_log = t_cam + D) over the window, the start and end thirds, ok by the o1_time_sync limits. kiem: (t, v)
    of the channel brought to the camera band (kenh_kiem): the correlations judged against MIN_CORR are then those of
    kiem at the D of the unsmoothed channel (corr_kiem, corr_kiem_start, corr_kiem_end); everything else as without
    it."""
    w0 = max(window_log[0] - coarse, float(t_cam[0]))
    w1 = min(window_log[1] - coarse, float(t_cam[-1]))
    if w1 - w0 < ts.MIN_OVERLAP_S:
        raise GioError(f'window {w1 - w0:.1f} s too short')
    D, c = _fit(t_cam, v_cam, valid, t_log, v_log, w0, w1, coarse)
    out = dict(D_s=D, corr=c, window_cam_s=[w0, w1], window_log_s=[w0 + D, w1 + D], short=False,
               D_start_s=None, D_end_s=None, corr_start=None, corr_end=None, rate=None, ok=True, why='')
    why = []

    def xet(D_, a, b, c_tho):
        """The correlation judged over the camera window [a, b): of kiem at D_ (L157), else the unsmoothed one."""
        if kiem is None:
            return c_tho
        if not len(kiem[0]):
            return -np.inf
        tg_, vg_ = cam_grid(t_cam, v_cam, valid, a, b)
        return _corr_at(D_, tg_, vg_, kiem[0], kiem[1])
    ten = ' (log smoothed as the camera)' if kiem is not None else ''
    cx = xet(D, w0, w1, c)
    if kiem is not None:
        out.update(corr_kiem=cx if np.isfinite(cx) else None, corr_kiem_start=None, corr_kiem_end=None)
    if w1 - w0 < 3 * ts.MIN_OVERLAP_S:
        out['short'] = True                           # design 7: short runs handled apart (no thirds, no rate)
    else:
        third = (w1 - w0) / 3.0
        try:
            Ds_, cs_ = _fit(t_cam, v_cam, valid, t_log, v_log, w0, w0 + third, D, min(ts.SEARCH_S, 0.5), widen=0)
            De_, ce_ = _fit(t_cam, v_cam, valid, t_log, v_log, w1 - third, w1, D, min(ts.SEARCH_S, 0.5), widen=0)
        except GioError as exc:
            out.update(ok=False, why=f'start/end third: {exc}')
            return out
        out.update(D_start_s=Ds_, D_end_s=De_, corr_start=cs_, corr_end=ce_,
                   rate=abs(De_ - Ds_) / (w1 - w0 - third))            # distance of the third centres
        if abs(D - 0.5 * (Ds_ + De_)) > ts.SPLIT_TOL_S:
            why.append(f'|D - mean(start, end)| > {ts.SPLIT_TOL_S * 1e3:.0f} ms')
        csx, cex = xet(Ds_, w0, w0 + third, cs_), xet(De_, w1 - third, w1, ce_)
        if kiem is not None:
            out.update(corr_kiem_start=csx if np.isfinite(csx) else None,
                       corr_kiem_end=cex if np.isfinite(cex) else None)
        for nm, cc in (('start', csx), ('end', cex)):         # design 7: each third well correlated (C8BS-1)
            if not np.isfinite(cc):
                why.append(f'{nm} third{ten}: no overlap between the camera window and the log')
            elif cc < ts.MIN_CORR:
                why.append(f'corr of the {nm} third{ten} {cc:.3f} < {ts.MIN_CORR}')
    if not np.isfinite(cx):
        why.append(f'whole window{ten}: no overlap between the camera window and the log')
    elif cx < ts.MIN_CORR:
        why.append(f'corr{ten} {cx:.3f} < {ts.MIN_CORR}')
    out.update(ok=not why, why='; '.join(why))
    return out


# ── frames ───────────────────────────────────────────────────────────────────────────────────

def read_frames(path, expected_sha=None):
    cu.check_path(path)
    data = Path(path).read_bytes()
    if expected_sha is not None and hashlib.sha256(data).hexdigest() != expected_sha:
        raise GioError('the frames differ from the SHA in the time file')
    with io.TextIOWrapper(io.BytesIO(data), newline='', encoding='utf-8') as f:
        fr = list(csv.DictReader(f))
    if not fr:
        raise GioError(f'{path}: no frame')
    need = ('t_s', 'valid', 'x', 'y', 'psi', 'speed', 'wz', 'row_px')
    miss = [c for c in need if c not in fr[0]]
    if miss:
        raise GioError(f'{path}: no column {miss}')

    def g(c):
        return np.array([float(r[c]) if r.get(c) not in ('', 'nan', None) else np.nan for r in fr])
    F = {c: g(c) for c in ('t_s', 'x', 'y', 'psi', 'speed', 'wz', 'row_px')}
    F['col_px'] = g('col_px') if 'col_px' in fr[0] else np.full(len(fr), np.nan)
    F['valid'] = np.array([r['valid'] == '1' for r in fr])
    if np.any(np.diff(F['t_s']) <= 0):
        raise GioError(f'{path}: t_s does not increase')
    for c in ('x', 'y', 'psi', 'speed', 'wz', 'row_px', 'col_px'):
        F[c] = np.where(F['valid'], F[c], np.nan)
    return F


def t_deadline(task):
    """t_deadline = T_cmd + T_LATE of the task (O1 3.4)."""
    from o1_feasibility import T_LATE, Schedule
    from o1_tasks import FIG8, FINAL_SET
    if task in FIG8:
        return Schedule(FIG8[task]).Tcmd + T_LATE
    if task in FINAL_SET:
        import o1_lanes
        return o1_lanes.KSchedule(task).Tcmd + T_LATE
    raise GioError(f'task {task!r}')


# ── start-up check (F5) ─────────────────────────────────────────────────────────────────────────

def startup(F, t0_log, D_guess, tm, vel, br, t_rv, yaw_rv, startup_s=STARTUP_S, e_p=STARTUP_E_P_M,
            e_psi=math.radians(STARTUP_E_PSI_DEG)):
    """Lower / upper estimate of D from the standstill start (see the module text). D_guess only places the
    standing-place window and the RV search window; the estimates do not use it otherwise.
    [CACH HIEU; O1 v11.36] the camera error is allowed for, so that the check only flags a real disagreement (trial
    16/11: camera and RV yaw differ by up to 0.2 deg at about 3 deg/s just after the start, which alone moves a yaw
    crossing by about 60 ms): lower D >= t_enc(d_k - e_p) - t_k (the true tag displacement is at least the measured
    one minus e_p); upper D <= t_rv - t_cam(a - e_psi) (the true camera angle change reaches a no earlier than the
    measured one reaches a - e_psi). e_p, e_psi bound the error of a DIFFERENCE of two camera poses (the standing place
    and the frame; C8BS-5): 5 mm, 0.5 deg on campaign runs (S05 C15); 2 U_p, 2 U_psi with explicit lock values.
    Nothing bridged (C8BS-3): the wheel path only over count pairs without a break from t0 - 0.5 s to the end of the
    window; the camera crossing only over valid frames next to each other; else 'khong_xac_dinh' for that side."""
    t = F['t_s']
    v = F['valid'] & np.isfinite(F['x']) & np.isfinite(F['y'])
    t0c = t0_log - D_guess
    pre = v & (t >= t0c - PRE_S[0]) & (t <= t0c - PRE_S[1])
    res = dict(lo_s=None, hi_s=None, lo_why='', hi_why='', t_start_log_s=None, e_p_m=e_p,
               e_psi_deg=math.degrees(e_psi))
    if pre.sum() < 5:
        res.update(lo_why='fewer than 5 standing frames before t0', hi_why='fewer than 5 standing frames before t0')
        return res
    x0, y0 = float(np.median(F['x'][pre])), float(np.median(F['y'][pre]))
    d = np.hypot(F['x'] - x0, F['y'] - y0)
    after = v & (t > t0c - PRE_S[1])
    left = np.flatnonzero(after & (d > STARTUP_LEAVE_M))
    if not len(left):
        res.update(lo_why='the car never leaves its place', hi_why='the car never leaves its place')
        return res
    tl0 = float(t[left[0]])
    win = v & (t >= tl0) & (t <= tl0 + startup_s)
    res['t_start_log_s'] = tl0 + D_guess
    # lower: wheel path length (sum of |FK translation| over the count pairs from standstill) against the tag chord
    vxy = np.hypot(vel[:, 0], vel[:, 1])
    k0 = int(np.searchsorted(tm, t0_log - 0.5))
    k1 = int(np.searchsorted(tm, tl0 + startup_s + D_guess + 0.2))
    tt, vv = tm[k0:k1 + 1], vxy[k0:k1 + 1]
    if len(tt) < 2:
        res['lo_why'] = 'no count pair after t0 - 0.5 s'
    elif np.any(br[k0:min(k1, len(br))]):
        res['lo_why'] = 'a break in the count pairs between t0 - 0.5 s and the end of the start-up window'
    else:
        s_enc = np.r_[0.0, np.cumsum(0.5 * (vv[1:] + vv[:-1]) * np.diff(tt))]
        dd = d - e_p
        use = win & (dd >= STARTUP_USE_S_M)
        if np.nanmax(d[win]) >= STARTUP_MIN_S_M and use.any():
            te = np.interp(dd[use], s_enc, tt, left=np.nan, right=np.nan)
            ok = np.isfinite(te)
            if ok.any():
                res['lo_s'] = float(np.max(te[ok] - t[use][ok]))
            else:
                res['lo_why'] = 'the wheel path does not reach the tag displacement'
        else:
            res['lo_why'] = (f'tag path below {STARTUP_MIN_S_M * 1e3:.0f} mm (or minus e_p below '
                             f'{STARTUP_USE_S_M * 1e3:.0f} mm) in the start-up window')
    # upper: the RV yaw change against the camera yaw change, one way only
    psi = F['psi']
    m = v & np.isfinite(psi)
    pu = np.full_like(psi, np.nan)
    pu[m] = np.unwrap(psi[m])
    psi0 = float(np.median(pu[pre & m])) if (pre & m).sum() >= 5 else None
    rv_pre = (t_rv >= t0_log - PRE_S[0]) & (t_rv <= t0_log - PRE_S[1])
    if psi0 is None or rv_pre.sum() < 3:
        res['hi_why'] = 'no standing yaw before t0 (camera or RV)'
        return res
    span = (t > t0c - PRE_S[1]) & (t <= tl0 + startup_s)          # every frame of the span, valid or not
    per = float(np.median(np.diff(t)))
    ts_ = t[span]
    if not np.all(m[span]) or (len(ts_) > 1 and np.max(np.diff(ts_)) > CAM_GAP_FACTOR * per):
        res['hi_why'] = 'a rejected or lost camera frame in the start-up span: no crossing time without bridging'
        return res
    yw = np.unwrap(yaw_rv)
    y0 = float(np.median(yw[rv_pre]))
    dc = pu - psi0
    wc = span
    lim = math.radians(STARTUP_MIN_PSI_DEG)
    if not (wc & win).any() or np.nanmax(np.abs(dc[wc & win])) < lim + e_psi:
        res['hi_why'] = f'camera yaw turns less than {STARTUP_MIN_PSI_DEG:g} deg + e_psi in the start-up window'
        return res
    sel = wc & win
    sgn = np.sign(dc[sel][np.argmax(np.abs(dc[sel]))])
    sc = sgn * dc[wc]
    tc = t[wc]
    if np.any(sc < -(lim + e_psi)):
        res['hi_why'] = 'camera yaw does not turn one way in the start-up window'
        return res
    reach = np.maximum.accumulate(sc)                       # first time the camera reaches a given angle
    rv_w = (t_rv >= tl0 + D_guess - 0.2) & (t_rv <= tl0 + startup_s + D_guess + 0.2)
    di = sgn * (yw[rv_w] - y0)
    tr = t_rv[rv_w]
    if np.any(di < -lim):
        res['hi_why'] = 'RV yaw does not turn one way in the start-up window'
        return res
    est = []
    for a, b in zip(di, tr):
        aa = a - e_psi
        if a < lim or aa > reach[-1] or reach[0] >= aa:     # camera already there at the first frame: no bound
            continue
        j = int(np.argmax(reach >= aa))
        tcam = tc[j - 1] + (aa - reach[j - 1]) / (reach[j] - reach[j - 1]) * (tc[j] - tc[j - 1])
        est.append(b - tcam)
    if est:
        res['hi_s'] = float(min(est))
    else:
        res['hi_why'] = 'no RV report between the angle limit and the camera range'
    return res


# ── one run ──────────────────────────────────────────────────────────────────────────────────

def nodes(c, h, step=STEP_S):
    if h <= 0.0:
        return [float(c)]
    k = max(1, int(math.ceil(2.0 * h / step - 1e-9)))
    while True:                                   # spacing never above step, even by rounding (CAM check, CODE 17/11)
        nd = np.linspace(c - h, c + h, k + 1)
        if np.max(np.diff(nd)) <= step:
            return [float(x) for x in nd]
        k += 1


def u_tu_luot_f(files, controller, *, expected_shas=None):
    """K upper bound from F runs of the SAME camera part (Liam 22/11, Fable (ii)(b) b3): the largest
    U~ - D(speed_cnt) over the given clock files, each a c8b_gio_v1 file with ket_luan ok of an F task and of the same
    controller as this run (the caller gives the F runs of the same part; the controller is the check of that).
    Returns (delta_s, sources). An estimate with an assumption, not a proven bound."""
    if not files:
        return None, []
    src = []
    for i, p in enumerate(files):
        cu.check_path(p)
        data = Path(p).read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        if expected_shas is not None and digest != expected_shas[i]:
            raise GioError(f'{p}: F clock SHA differs from the time file')
        g = json.loads(data)
        if (not isinstance(g, dict) or g.get('format') != FORMAT or g.get('ket_luan') != 'ok'
                or not str(g.get('task', '')).startswith('O1-F')):
            raise GioError(f'{p}: not a c8b_gio_v1 file of an F run with ket_luan ok (--u-tu-luot-F)')
        if g.get('controller') != controller:
            raise GioError(f'{p}: controller {g.get("controller")!r} is not {controller!r} of this run: not the same '
                           f'camera part (--u-tu-luot-F)')
        d = g['U_s'] - g['kenh']['speed_cnt']['D_s']
        src.append(dict(file=os.path.abspath(p), sha256=digest, task=g['task'], U_tru_D_speed_s=float(d)))
    return max(x['U_tru_D_speed_s'] for x in src), src


def analyse(frames_path, log_path, task, khoa=None, startup_s=STARTUP_S, thao_tac=(), u_tu_f=None, *,
            expected_sha=None, boot_queries=(None, None)):
    """u_tu_f: (delta_s, sources) of u_tu_luot_f, for a task without an IMU channel judged (K)."""
    F = read_frames(frames_path, expected_sha['frames'] if expected_sha is not None else None)
    scored_boot = 'boot' in thao_tac
    rows, n_dup, boundary = read_log_evidence(log_path, scored_boot=scored_boot,
                                             allow_unlocated_reset=True, boot_queries=boot_queries,
                                             expected_sha=expected_sha['esp32'] if expected_sha is not None else None)
    kiem = dict(n_dup_dropped=n_dup, t_boot_log_s=None)
    out = dict(format=FORMAT, task=task, kiem=kiem)
    if boundary is not None:
        kiem['t_boot_pi_tren_s'] = boundary.pi_upper_s
        out['sha256'] = boundary.hashes
    loai = dict(kiem_gio_d1=[], cap_dem=[], ho_log=[], khac=[])
    fails = []          # no finite clock bound
    hong = []           # run lost to the measurement system

    def missing_preboot_window(reason):
        channels = {ch: dict(D_s=None, ok=False, why=reason) for ch in CHANNELS}
        fails.append(reason)
        out.update(ok=False, ket_luan='hong_he_do' if hong else 'chua_ket_luan', ly_do=hong + fails,
                   ly_do_hong=hong, ly_do_chua=fails, nodes_s=[], kenh=channels, kenh_xet=list(kenh_theo_bai(task)),
                   cua_so_ghep_log_s=None)
        out.update(f11(out, channels, kiem, loai, fails, khoa, None, thao_tac))
        return out, F, None

    if not rows:
        if boundary is None:
            return missing_preboot_window('log clock restarted without a boot transition tied to the CSV rows')
        return missing_preboot_window('no data before the changed boot ID')
    tl = np.array([float(r['timestamp_us']) for r in rows]) * 1e-6
    try:
        win = ts.log_window(rows)
    except ValueError as exc:
        if scored_boot and (boundary is None or not any(a['run_active'] != '1' and b['run_active'] == '1'
                                                        for a, b in zip(rows, rows[1:]))):
            return missing_preboot_window(f'pre-boot log window: {exc}')
        raise GioError(f'log window: {exc}')
    if win is None:
        raise GioError('log without run_active')
    ra = [r['run_active'] == '1' for r in rows]
    i0 = [i for i in range(1, len(ra)) if ra[i] and not ra[i - 1]][0]
    t0 = float(tl[i0])
    inw = (tl >= win[0]) & (tl <= win[1])
    # section 7 checks on the log window
    rn = {rows[k]['reset_n'] for k in np.flatnonzero(inw)}
    kiem['reset_n_const'] = len(rn) == 1
    kiem['g_valid_all'] = all(rows[k]['g_valid'] == '1' for k in np.flatnonzero(inw))
    kiem['r_valid_all'] = all(rows[k]['r_valid'] == '1' for k in np.flatnonzero(inw))
    for k_, what in (('reset_n_const', 'reset_n (IMU chip resets) changes in the log window'),
                     ('g_valid_all', 'g_valid = 0 in the log window'), ('r_valid_all', 'r_valid = 0 in the log window')):
        if not kiem[k_]:
            fails.append(what)
    ag = np.r_[_col(rows, 'age_g_ms')[inw], _col(rows, 'age_r_ms')[inw]]
    ag = ag[np.isfinite(ag)]
    kiem['age_min_ms'] = float(ag.min()) if len(ag) else None
    kiem['n_age_neg'] = int(np.sum(ag < 0))
    # J v6 section 5 (J4-14, item 12(f)): no negative age limit any more; an invalid IMU sample is told by the flags of
    # the same row (r_valid, g_valid above), not by the age value. The ages are recorded only.
    tm, rate, br, pair_ok, ip = count_pairs(rows, tl)
    pw = inw[1:] & inw[:-1]
    kiem['pairs_window'] = int(pw.sum())
    kiem['pairs_valid_share'] = float(pair_ok[pw].mean()) if pw.any() else 0.0
    if kiem['pairs_valid_share'] < PAIR_MIN:
        hong.append(f'valid count pairs {kiem["pairs_valid_share"]:.3f} < {PAIR_MIN} in the log window')
        loai['cap_dem'].append(hong[-1])
    hole = float(np.max(np.diff(tl[inw]))) if inw.sum() > 1 else math.inf
    kiem['log_hole_max_s'] = hole
    if hole > LOG_HOLE_S:
        hong.append(f'log hole {hole * 1e3:.1f} ms > {LOG_HOLE_S * 1e3:.0f} ms in the log window')
        loai['ho_log'].append(hong[-1])
    vel = fk(rate)
    # channels
    tg, gz, _ = imu_reports(rows, tl, 'gyro_n', 'age_g_ms', 'gz_fused')
    tr, yr, _ = imu_reports(rows, tl, 'rv_n', 'age_r_ms', 'yaw_rad')
    gw = (tg >= win[0]) & (tg <= win[1])
    rw = (tr >= win[0]) & (tr <= win[1])
    kiem['gyro_gap_max_s'] = float(np.max(np.diff(tg[gw]))) if gw.sum() > 1 else math.inf
    kiem['rv_gap_max_s'] = float(np.max(np.diff(tr[rw]))) if rw.sum() > 1 else math.inf
    yru = np.unwrap(yr)
    rv_rate = np.diff(yru) / np.diff(tr)
    rv_t = 0.5 * (tr[1:] + tr[:-1])
    rv_brk_inner = np.diff(tr) > IMU_GAP_S                 # a rate over a gap is not used
    rv_rate = np.where(rv_brk_inner, np.nan, rv_rate)
    series = {
        'speed_cnt': _gapped(tm, np.hypot(vel[:, 0], vel[:, 1]), br),
        'wz_cnt': _gapped(tm, vel[:, 2], br),
        'gyro_rx': _gapped(tg, gz, np.diff(tg) > IMU_GAP_S),
        'rv_rx': _gapped(rv_t, rv_rate, np.r_[np.diff(rv_t) > IMU_GAP_S] if len(rv_t) > 1 else np.zeros(0, bool)),
    }
    cam = {'speed_cnt': F['speed'], 'wz_cnt': F['wz'], 'gyro_rx': F['wz'], 'rv_rx': F['wz']}
    # L157: the judged correlation of the turn channels on the log brought to the camera band (module text)
    kk, kk_mo_ta = kenh_kiem(tl, ip, rate, tg, gz, tr, yru, float(np.median(np.diff(F['t_s']))), win)
    try:
        start_log = _onset(tm, np.hypot(vel[:, 0], vel[:, 1]))
    except GioError as exc:
        if scored_boot:
            return missing_preboot_window(f'pre-boot log onset: {exc}')
        raise GioError(f'coarse guess: {exc}')
    try:
        coarse = start_log - _onset(F['t_s'], F['speed'])
    except GioError as exc:
        raise GioError(f'coarse guess: {exc}')
    kenh = {}
    xet = kenh_theo_bai(task)
    for ch in CHANNELS:
        try:
            if boundary is not None and not len(series[ch][0]):
                raise GioError(f'no pre-boot samples for {ch}')
            kenh[ch] = match(F['t_s'], cam[ch], F['valid'], series[ch][0], series[ch][1], win, coarse,
                             kiem=kk.get(ch) if ch in xet else None)     # a channel not judged: as before
        except GioError as exc:
            kenh[ch] = dict(D_s=None, ok=False, why=str(exc))
        kenh[ch]['xet'] = ch in xet
        if ch not in xet:
            kenh[ch]['khong_xet'] = 'bai khong co lenh kich thich kenh nay (J v6 dong 53, W_k = 0; Liam 22/11)'
            continue
        if not kenh[ch]['ok']:
            hong.append(f'{ch}: {kenh[ch]["why"]}')
            loai['kiem_gio_d1'].append(hong[-1])
    # S05 C15 / JK-11: campaign commands omit the lock. Keep the explicit-lock startup calibration for other callers.
    lock = khoa or {}
    e_p = 2.0 * lock['U_p_m'] if 'U_p_m' in lock else STARTUP_E_P_M
    e_psi_deg = 2.0 * lock['U_psi_deg'] if 'U_psi_deg' in lock else STARTUP_E_PSI_DEG
    out.update(t0_log_s=t0, window_log_s=list(win), coarse_s=coarse, kenh=kenh,
               moc_mau=True, step_s=STEP_S, le=LE, kenh_xet=list(xet), kiem_tuong_quan=kk_mo_ta,
               khoi_dong=dict(ket_qua='khong_xac_dinh', e_p_m=e_p, e_psi_deg=e_psi_deg))
    if any(kenh[c]['D_s'] is None for c in xet):
        out.update(ok=False, ly_do=hong + fails, ly_do_hong=hong, ly_do_chua=fails, nodes_s=[],
                   ket_luan='hong_he_do' if hong else 'chua_ket_luan')
        out.update(f11(out, kenh, kiem, loai, fails, khoa, None, thao_tac))
        return out, F, None
    L_ch = max([c for c in LOWER if c in xet], key=lambda c: kenh[c]['D_s'])
    up = [c for c in UPPER if c in xet]
    if up:
        U_ch = min(up, key=lambda c: kenh[c]['D_s'])
        U = kenh[U_ch]['D_s']
    elif u_tu_f is not None and u_tu_f[0] is not None:
        # Liam 22/11 (b): U~ of K = D(speed_cnt) + the largest U~ - D(speed_cnt) of the F runs of the same part
        # [estimate with an assumption: the body-wheel lag of K is not larger than in those F runs; not checked]
        U_ch = 'uoc_luong_F'
        U = kenh['speed_cnt']['D_s'] + u_tu_f[0]
        out['uoc_luong_gia_dinh'] = dict(
            dai_luong='U~ = D(speed_cnt) + max_F (U~ - D(speed_cnt)) cua cac luot F dat cung doan camera',
            delta_s=float(u_tu_f[0]), nguon=u_tu_f[1],
            gia_dinh='do tre than-banh o K khong lon hon o luot F cung doan (chua kiem, nhat la K1 chay ngang)',
            quyet='Liam 22/11 phien CODE local_bc7135f2, hop chon "Can rong tu luot F (Recommended)"; Fable (ii)(b) b3',
            gioi_han='U_t cua K o C8 la so chuyen tu bai khac; G1, G3 cua K co dieu kien')
    else:
        U_ch, U = None, None
        fails.append('no upper clock bound: the task has no turn command (no IMU channel judged) and no F runs of '
                     'the same part were given (--u-tu-luot-F)')
    L = kenh[L_ch]['D_s']
    if U is None:
        out.update(L_s=L, U_s=None, L_kenh=L_ch, U_kenh=None, width_s=None, center_s=None, half_s=None, h_s=None,
                   gyro_minus_rv_s=None, nodes_s=[], ok=False, ly_do=hong + fails, ly_do_hong=hong, ly_do_chua=fails,
                   ket_luan='hong_he_do' if hong else 'chua_ket_luan')
        out.update(f11(out, kenh, kiem, loai, fails, khoa, None, thao_tac))
        return out, F, None
    c, h = 0.5 * (L + U), LE * 0.5 * (U - L)
    out.update(L_s=L, U_s=U, L_kenh=L_ch, U_kenh=U_ch, width_s=U - L, center_s=c, half_s=h, h_s=h,
               gyro_minus_rv_s=(kenh['gyro_rx']['D_s'] - kenh['rv_rx']['D_s']) if up else None)
    if L > U:
        hong.append(f'L {L * 1e3:.1f} ms > U~ {U * 1e3:.1f} ms')
        loai['kiem_gio_d1'].append(hong[-1])
        out['nodes_s'] = []
    else:
        out['nodes_s'] = nodes(c, h)
    # matching window on the log clock: union over the four channels
    wl = [kenh[ch]['window_log_s'] for ch in xet]
    cw = [min(w[0] for w in wl), max(w[1] for w in wl)]
    td = t_deadline(task)
    out['t_deadline_s'] = td
    out['cua_so_ghep_log_s'] = cw
    out['troi_khoang_xa_s'] = max(abs(t0 + td - cw[0]), abs(cw[1] - t0))      # farthest pair of points
    rates = [kenh[ch]['rate'] for ch in (L_ch, U_ch) if ch in kenh]
    out['rate_luot'] = None if any(r is None for r in rates) else max(rates)
    # rolling shutter spans and frame period (camera clock: matching window and scoring domain, all nodes)
    nd = out['nodes_s'] or [c]
    a_cam = min(cw[0] - max(nd), t0 - max(nd))
    b_cam = max(cw[1] - min(nd), t0 + td - min(nd))
    sel = F['valid'] & (F['t_s'] >= a_cam) & (F['t_s'] <= b_cam)
    dts = np.diff(F['t_s'])
    per = float(np.median(dts))
    out['man_trap'] = dict(
        frame_s=per, cam_span_s=[a_cam, b_cam],
        row_px=[float(np.nanmin(F['row_px'][sel])), float(np.nanmax(F['row_px'][sel]))] if sel.any() else None,
        col_px=([float(np.nanmin(F['col_px'][sel])), float(np.nanmax(F['col_px'][sel]))]
                if sel.any() and np.isfinite(F['col_px'][sel]).any() else None))
    out['pts'] = dict(median_s=per, min_s=float(dts.min()), max_s=float(dts.max()),
                      n_over_1_5=int(np.sum(dts > 1.5 * per)), n_under_0_5=int(np.sum(dts < 0.5 * per)))
    # start-up check
    st = startup(F, t0, c, tm, vel, br, tr, yr, startup_s, e_p, math.radians(e_psi_deg))
    rate_b = (lock.get('troi_ppm') or 0.0) * 1e-6 or out['rate_luot'] or 0.0
    wid = 0.0
    if st['t_start_log_s'] is not None:
        mid = 0.5 * (cw[0] + cw[1])
        wid = rate_b * max(abs(st['t_start_log_s'] - cw[0]), abs(st['t_start_log_s'] - cw[1]), abs(st['t_start_log_s'] - mid))
    st['troi_s'] = wid
    # C8BS-4: one interval meeting the scoring interval AND both start-up bounds (a missing bound is unbounded)
    lo_b = -math.inf if st['lo_s'] is None else st['lo_s'] - wid
    hi_b = math.inf if st['hi_s'] is None else st['hi_s'] + wid
    if st['lo_s'] is None and st['hi_s'] is None:
        st['ket_qua'] = 'khong_xac_dinh'
    else:
        meet = max(c - h, lo_b) <= min(c + h, hi_b) + 1e-12
        st['ket_qua'] = 'nhat_quan' if meet else 'khong_nhat_quan'
        if not meet:
            # M2R-7 (THESIS F-M2-7, Liam 29/11): a start-up estimate that does not meet the scoring interval is a D1
            # slip (counted), not another loss; khong_xac_dinh stays a non-blocking result
            hong.append('start-up estimate does not meet the scoring interval')
            loai['kiem_gio_d1'].append(hong[-1])
    out['khoi_dong'] = st
    # The diagnostic lock checks the two ranges of this level.
    if khoa is not None:
        rg = (khoa.get('dai') or {}).get(task)
        if rg is None:
            fails.append(f'khoa file: no C8 range for {task}')
        else:
            for k_, v_ in (('width_s', out['width_s']), ('gyro_minus_rv_s', out['gyro_minus_rv_s'])):
                if v_ is None:
                    continue                       # K: no IMU channel judged (Liam 22/11); the c8b_u range: later (c)
                lo_, hi_ = rg[k_]
                inr = lo_ - 1e-12 <= v_ <= hi_ + 1e-12
                kiem[f'{k_}_in_c8_range'] = inr
                if not inr:
                    hong.append(f'{k_} {v_ * 1e3:.1f} ms outside the C8 range [{lo_ * 1e3:.1f}, {hi_ * 1e3:.1f}] ms')
                    loai['kiem_gio_d1'].append(hong[-1])
    else:
        kiem['c8_range'] = 'khong kiem (khong co dai cho muc nay)'
    out.update(ok=not (fails or hong), ly_do=hong + fails, ly_do_hong=hong, ly_do_chua=fails,
               ket_luan='hong_he_do' if hong else ('chua_ket_luan' if fails else 'ok'))
    out.update(f11(out, kenh, kiem, loai, fails, khoa, cw, thao_tac))
    return out, F, dict(tm=tm, vel=vel, tg=tg, gz=gz, tr=tr, yr=yr)


THAO_TAC = ('boot', 'khoa_sieu_am', 'loi_nap_gain')    # J v6 section 5: runs lost to an operation
GIOI_HAN_M2 = 'bo dem truot kiem gio chong nham file va loi cong cu (cong cu luan van, tac gia van hanh; Liam 29/11)'


def _raw_holds_csv(log_path):
    """X3V5-4: the first data line of the CSV is a packet of the raw file next to it (agv_logger writes every data
    datagram to both); False for the raw file of another run."""
    first = None
    with open(log_path, encoding='utf-8-sig', newline='') as f:
        header = None
        for line in f:
            if line.startswith('#'):
                continue
            if header is None:
                header = line
                continue
            first = line.rstrip('\r\n')
            break
    if first is None:
        return False
    raw_path = Path(log_path + '.raw.jsonl')
    return any(line == first for _, line in _raw_packets(raw_path, raw_path.read_bytes()))


def thao_tac_capture(log_path, boot_queries=None):
    """M2R-1, M2R-3 (Liam 29/11, direction (i)): (operations, reasons) of the run from its own capture, never from a
    self-declared field: c7_score.thao_tac_of on the CSV and its '#' events (boot, khoa_sieu_am, loi_nap_gain), plus a
    boot when the event transcript or the raw receive order shows a changed DUT boot ID. boot_queries (before, after),
    when given (the tuning log): a missing or differing answer is a boot (P-A: such a run never counts)."""
    import c7_score as cs
    import o1_cmd_path as ocp
    rows, ev_in, _, _ = cs.read_esp32(log_path)
    i_edge, _, _ = ocp.find_edge(rows)
    events = ev_in + ocp.read_events(log_path + '.events.txt')
    kinds, why = cs.thao_tac_of(rows, events, i_edge)
    kinds, why = set(kinds), list(why)
    if _event_transition(Path(log_path + '.events.txt')) is not None:
        kinds.add('boot')
        why.append('boot: doi ma boot trong .events.txt')
    try:
        _, _, boundary = read_log_evidence(log_path, scored_boot=True)
    except GioError as exc:
        raise GioError(f'M2: the capture cannot be read in raw receive order: {exc}') from exc
    if boundary is not None:
        kinds.add('boot')
        why.append('boot: doi ma boot trong .raw.jsonl')
    elif not _raw_holds_csv(log_path):
        raise GioError(f'X3V5-4: {log_path}.raw.jsonl does not hold the data lines of this CSV (the raw file of '
                       'another run?)')
    if boot_queries is not None:
        before, after = ((x or '').strip().lower() for x in boot_queries)
        ids = {b for b in (_boot_id(e) for e in events) if b is not None}
        if not before or not after:
            kinds.add('boot')
            why.append('boot: thieu cau truy van boot truoc hay sau luot (M2R-5)')
        elif before != after:
            kinds.add('boot')
            why.append(f'boot: truy van truoc {before} khac sau {after}')
        elif ids and int(before, 16) not in ids:
            # X3V5-5: the two answers of another run (another boot ID than the capture's)
            kinds.add('boot')
            why.append(f'boot: truy van {before} khong phai ma boot cua capture')
    return sorted(kinds), why


def kiem_lai_luot(clock, log_path, root, find_input, *, score_path=None, boot_queries=None, score_frames_sha=None):
    """M2 (Liam 29/11, direction (i)): the run recomputed from the hashed files of the run itself. The time file is
    used only for its pointers (sha256 of the ESP32 log and the frames, the F runs of a K task); the operations come
    from the capture (thao_tac_capture), the D1 check from analyse with no lock (S05 C15; M2R-9). Returns
    dict(trang_thai, dem, thao_tac, ly_do_thao_tac, out) where out is the recomputed time file; the counters take dem
    from here and compare the time file with doi_chieu. root: the run folder the capture must lie under (None: not
    checked). find_input(sha256) -> path of an input of that SHA (the caller's search, under its own folder).
    M2R-4: the capture needs its .events.txt and .raw.jsonl next to the CSV (a missing one is refused, never read as
    no boot). score_path: the scorer's score.json, cross-checked against the capture (M2R-3); its frames_sha256 (or
    score_frames_sha) must be the frames of the time file (X3V3-3: a time file made from other frames is a wrong file)."""
    if root is not None:
        check_capture_paths(log_path, root)
    for suffix in ('.events.txt', '.raw.jsonl'):
        if not os.path.isfile(log_path + suffix):
            raise GioError(f'M2R-4: {log_path + suffix} missing: a counted run needs the events and raw files of its '
                           'capture next to the ESP32 log (agv_logger writes both)')
    sh = clock.get('sha256') if isinstance(clock, dict) else None
    if not isinstance(sh, dict) or not all(isinstance(sh.get(k), str) and re.fullmatch(r'[0-9a-f]{64}', sh[k])
                                           for k in ('esp32', 'frames')):
        raise GioError('the time file names no sha256 {esp32, frames} of its run')
    esp = cu.sha256(log_path)
    if esp != sh['esp32']:
        raise GioError(f'{log_path}: not the ESP32 log the time file was made from (sha256.esp32)')
    ops, why = thao_tac_capture(log_path, boot_queries)
    if score_path is not None:
        sops, _ = score_thao_tac(score_path, log_path)
        if sorted(set(sops)) != ops:
            raise GioError(f'M2R-3: the score.json states the operations {sorted(set(sops))}, the capture gives {ops}')
        with open(score_path, encoding='utf-8') as f:
            score_frames_sha = json.load(f).get('frames_sha256') or ''
    if score_frames_sha is not None and not (isinstance(score_frames_sha, str)
                                             and re.fullmatch(r'[0-9a-f]{64}', score_frames_sha)):
        raise GioError('X3V5-3: the score.json names no frames_sha256: the frames of the run cannot be told')
    if score_frames_sha is not None and score_frames_sha != sh['frames']:
        raise GioError('X3V3-3: the frames of the time file are not the frames of the scoring source of the run '
                       '(score.json frames_sha256)')
    task = clock.get('task')
    u_tu_f = None
    if task in KENH_KHONG_QUAY:
        sources = (clock.get('uoc_luong_gia_dinh') or {}).get('nguon')
        if not isinstance(sources, list) or not sources:
            raise GioError(f'{task}: no F runs named for the upper clock bound (uoc_luong_gia_dinh.nguon)')
        shas = [ref['sha256'] for ref in sources]
        controller, _ = controller_of(log_path)
        u_tu_f = u_tu_luot_f([find_input(x) for x in shas], controller, expected_shas=shas)
    frames = find_input(sh['frames'])
    out, _, _ = analyse(frames, log_path, task, khoa=None, thao_tac=ops, u_tu_f=u_tu_f,
                        expected_sha=dict(esp32=esp, frames=sh['frames']),
                        boot_queries=tuple(boot_queries) if boot_queries is not None else (None, None))
    out = _clean(out)
    return dict(trang_thai=out['kiem_gio_d1']['trang_thai'], dem=out['dem_truot_kiem_gio'], thao_tac=ops,
                ly_do_thao_tac=why, out=out)


def doi_chieu(clock, res):
    """M2R-2: the time file agrees with the recomputed run res (kiem_lai_luot) on what decides the count: ok, ket_luan,
    D1 state and count flag, L and U~, the judged channels and their fit, the operations. Raises GioError."""
    out = res['out']

    def same(a, b):
        if a is None or b is None:
            return a is None and b is None
        return type(a) in (int, float) and type(b) in (int, float) and math.isclose(a, b, rel_tol=0, abs_tol=1e-9)

    k1 = clock.get('kiem_gio_d1') if isinstance(clock.get('kiem_gio_d1'), dict) else {}
    tb = k1.get('truoc_boot') if isinstance(k1.get('truoc_boot'), dict) else {}
    diff = [k for k in ('ok', 'ket_luan', 'dem_truot_kiem_gio') if clock.get(k) != out.get(k)]
    if k1.get('trang_thai') != out['kiem_gio_d1']['trang_thai']:
        diff.append('kiem_gio_d1.trang_thai')
    diff += [k for k in ('L_s', 'U_s') if not same(clock.get(k), out.get(k))]
    if clock.get('kenh_xet') != out.get('kenh_xet'):
        diff.append('kenh_xet')
    else:
        for ch in out.get('kenh_xet') or []:
            claim, fit = (clock.get('kenh') or {}).get(ch), out['kenh'][ch]
            if (not isinstance(claim, dict) or claim.get('ok') is not fit.get('ok')
                    or not same(claim.get('D_s'), fit.get('D_s'))):
                diff.append(f'kenh.{ch}')
    if sorted(set(tb.get('thao_tac') or [])) != res['thao_tac']:
        diff.append('kiem_gio_d1.truoc_boot.thao_tac')
    if diff:
        raise GioError(f'M2R-2: the time file differs from the run recomputed from its capture and frames in {diff} '
                       '(a time file of another run or of another version)')


def score_thao_tac(score_path, log_path):
    """The operator kinds of the run from the scorer's score.json (c7_score relative mode: thao_tac [kinds], absent
    when none; esp32_sha256 must be the log given). Returns (kinds, {file, sha256})."""
    cu.check_path(score_path)
    data = Path(score_path).read_bytes()
    sc = json.loads(data)
    if not isinstance(sc, dict):
        raise GioError(f'{score_path}: not a score.json')
    if sc.get('esp32_sha256') != cu.sha256(log_path):
        raise GioError(f'{score_path}: esp32_sha256 is not the log given: the score of another run')
    tt = sc.get('thao_tac')
    if tt is None:
        tt = []
    if not isinstance(tt, list) or any(x not in THAO_TAC for x in tt):
        raise GioError(f'{score_path}: thao_tac {tt!r}: kinds must be in {THAO_TAC} (CODE 19/11, CT3-6)')
    return tuple(tt), dict(file=os.path.abspath(score_path), sha256=hashlib.sha256(data).hexdigest())


def f11(out, kenh, kiem, loai, fails, khoa, cw, thao_tac=()):
    """c8b_gio_v1 F11 blocks (design C8B v7 section 7a). Campaign D1 checks L <= U~, every judged channel fit (S05 C15)
    and the start-up check (M2R-7). An explicit diagnostic lock adds the two ranges of the level.
    M2 (Liam 29/11, P-A; replaces J5-9): a run with any operation (boot included) never counts as a failed clock check."""
    xet = out.get('kenh_xet') or CHANNELS                 # the channels judged for the task (Liam 22/11)
    have_d = all(kenh[c].get('D_s') is not None for c in xet) and out.get('U_s', 0.0) is not None
    L, U = out.get('L_s'), out.get('U_s')
    l_le_u = None if L is None or U is None else bool(L <= U)
    ghep_ok = all(bool(kenh[c].get('ok')) for c in xet)
    keys = [k for k in ('width_s_in_c8_range', 'gyro_minus_rv_s_in_c8_range') if k in kiem]
    dai = None if khoa is None or len(keys) < 2 else all(kiem[k] for k in keys)
    khoi = (out.get('khoi_dong') or {}).get('ket_qua')
    if l_le_u is False or (have_d and not ghep_ok) or dai is False or khoi == 'khong_nhat_quan':
        st = 'truot'                    # the check ran and failed (a failure found is kept even if a part is missing)
    elif not have_d or (khoa is not None and dai is None):
        st = 'khong_kiem'               # no data to check, or a lock file without the C8 range of the level
    else:
        st = 'dat'
    tt = sorted(set(thao_tac))
    bad_tt = [x for x in tt if x not in THAO_TAC]
    if bad_tt:
        raise GioError(f'unknown operation {bad_tt}: one of {THAO_TAC}')
    co_boot = 'boot' in tt
    # truoc_boot kept for the c8b_gio_v1 format: the boot time and a pre-boot result are never used (P-A)
    truoc = dict(co_boot=co_boot, t_boot_log_s=None, du_cua_so=False, trang_thai=None, thao_tac=tt)
    if co_boot:
        truoc['ly_do'] = 'P-A (Liam 29/11): luot doi ma boot khong bao gio dem'
    dem = st == 'truot' and not tt
    return dict(
        kiem_gio_d1=dict(trang_thai=st, L_le_U=l_le_u, ghep_ok=ghep_ok, trong_dai_c8=dai, ly_do=list(loai['kiem_gio_d1']),
                         truoc_boot=truoc),
        cap_dem=dict(pairs_valid_share=kiem.get('pairs_valid_share'), nguong=PAIR_MIN, truot=bool(loai['cap_dem'])),
        ho_log=dict(log_hole_max_s=kiem.get('log_hole_max_s'), nguong_s=LOG_HOLE_S, truot=bool(loai['ho_log'])),
        ly_do_theo_loai=dict(kiem_gio_d1=list(loai['kiem_gio_d1']), cap_dem=list(loai['cap_dem']),
                             ho_log=list(loai['ho_log']), khac=list(loai['khac']), chua=list(fails)),
        dem_truot_kiem_gio=bool(dem))


def _clean(o):
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return float(o) if math.isfinite(float(o)) else None
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--frames', required=True)
    ap.add_argument('--esp32', required=True)
    ap.add_argument('--task', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--khoa', default=None, help='C8 lock file of c8b_u.py (drift rate, C8 ranges per level)')
    ap.add_argument('--startup-s', type=float, default=STARTUP_S)
    ap.add_argument('--u-tu-luot-F', action='append', default=[],
                    help='clock file (c8b_gio_v1, ket_luan ok) of an F run of the SAME camera part and controller: '
                         'for K (no turn command) U~ = D(speed_cnt) + the largest U~ - D(speed_cnt) of these '
                         '(Liam 22/11, estimate with an assumption)')
    ap.add_argument('--so-bo', default=None,
                    help='the preliminary clock file the reference window (cua_so_v1, F2) was built from; its SHA-256 is '
                         'written as luoi_so_bo_sha256 so that the window stays tied to this final file (CAM CT2-7)')
    ap.add_argument('--cua-so', default=None, help='cua_so_v1 file built from --so-bo (SHA-256 written as cua_so_v1_sha256)')
    ap.add_argument('--score', default=None,
                    help="the scorer's score.json of this run (any node; c7_score): its thao_tac is the one source of "
                         'the operator kinds (CODE 19/11, CT3-6); needed for the final file (--so-bo)')
    a = ap.parse_args(argv)
    try:
        khoa = None
        if a.khoa:
            with open(a.khoa, encoding='utf-8') as f:
                khoa = json.load(f)
        thao, tt_src = score_thao_tac(a.score, a.esp32) if a.score else ((), None)
        if all(os.path.isfile(a.esp32 + s) for s in ('.events.txt', '.raw.jsonl')):
            # X3V5-1: the operations the capture shows are always written (a boot never counts, P-A); a score.json
            # stating fewer is refused by the counters (M2R-3)
            try:
                thao = tuple(sorted(set(thao) | set(thao_tac_capture(a.esp32)[0])))
            except GioError:
                pass               # a capture not readable in receive order: the counters refuse it (kiem_lai_luot)
        if a.so_bo and not a.score:
            raise GioError('the final clock file (--so-bo) needs --score: the operator kinds of the run come from the '
                           "scorer's score.json only (CODE 19/11)")
        ctrl, ev = controller_of(a.esp32)
        if a.u_tu_luot_F and a.task not in KENH_KHONG_QUAY:
            raise GioError(f'--u-tu-luot-F is only for the tasks without a turn command {KENH_KHONG_QUAY}')
        u_tu_f = u_tu_luot_f(a.u_tu_luot_F, ctrl) if a.u_tu_luot_F else None
        out, _, _ = analyse(a.frames, a.esp32, a.task, khoa, a.startup_s, thao, u_tu_f)
        out['thao_tac_nguon'] = tt_src
        out['controller'] = ctrl
        # contract of c7_score --gio-c8b (CODE 17/11, VG1-1): the clock file names the log and frames of ITS run
        hashes = out.setdefault('sha256', {})
        if 'esp32' not in hashes:
            hashes['esp32'] = cu.sha256(a.esp32)
        hashes['frames'] = cu.sha256(a.frames)
        sources = [(a.frames, hashes['frames']), (a.esp32, hashes['esp32'])]
        if a.khoa:
            sources.append((a.khoa, cu.sha256(a.khoa)))
        if ev:
            sources.append((ev, hashes.get('boot_events') or cu.sha256(ev)))
        sources.extend((p, cu.sha256(p)) for p in a.u_tu_luot_F)
        if 'boot_raw' in hashes:
            sources.append((a.esp32 + '.raw.jsonl', hashes['boot_raw']))
        out['nguon'] = [dict(file=os.path.basename(p), sha256=digest) for p, digest in sources]
        # CAM CT2-7 (CODE 19/11): the final clock file names the preliminary grid and the window built from it
        out['luoi_so_bo_sha256'] = cu.sha256(a.so_bo) if a.so_bo else None
        out['cua_so_v1_sha256'] = cu.sha256(a.cua_so) if a.cua_so else None
        if a.cua_so and not a.so_bo:
            raise GioError('--cua-so needs --so-bo (the preliminary grid it was built from)')
        out['script'] = repo_state()
        cu.check_path(a.out)
        with open(a.out, 'x', encoding='utf-8') as f:
            f.write(json.dumps(_clean(out), indent=1, ensure_ascii=False, allow_nan=False))
    except (GioError, cu.InputError, OSError, ValueError, KeyError) as exc:
        print(f'c8b_gio: {exc}', file=sys.stderr)
        print('#ket_qua,ma=2')
        return 2
    lower, upper = (out[k] if out.get(k) is not None else math.nan for k in ('L_s', 'U_s'))
    print(f'L {lower * 1e3:.1f} ms ({out.get("L_kenh")}), '
          f'U~ {upper * 1e3:.1f} ms ({out.get("U_kenh")}), '
          f'{len(out["nodes_s"])} nut; ok {out["ok"]}; {"; ".join(out["ly_do"])}')
    print(f'#ket_qua,ma=0,ok={int(out["ok"])}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
