#!/usr/bin/env python3
"""
s06_z8_check.py — "đủ tải" của spec S06 v3.6 [Z8] theo cửa sổ: encoder 10 ms, PWM theo khoảng in `PWMdma` của
H7, relay 100 ms, IMU theo tiêu chí thông lượng T4 (2); cho khối tải nặng của T1, T2, T10 (`--test heavy`) và cho
"Kiểm đủ tải" của T3–T6 (`--test T3|T3b|T4|T5|T6`, tác vụ **nền** của phép đó theo ma trận dòng 79–85).
Một cửa sổ không đạt là lượt không đạt (spec Z8).

Written by Claude (CODE_S06, 29/11/2026; phiên CODE `local_54b58787` giao, C5 của hướng dẫn buổi bàn S06 nền).
Sửa sau Codex Sol vòng 1/2 (29/11, `03_CODE/docs/review/raw/2026-11-29_Sol_S06_go_chan_vong1/tra_loi.md`,
S6G-1…S6G-8, S6G-14): xem các gạch "[S6G-n]" dưới. Bổ sung cho `tools/s06_load_activity.py`, không thay nó.

Đầu vào: `frames.npz` (run_hil.py --frame-log, có manifest), `esp32_events.txt` (s06_logger.py: dòng E đọc count
4 bánh mỗi 1 ms, dòng P mỗi lần ghi compare, dòng S mỗi 1 s, dòng J mỗi report IMU ở cổng SPI, các mốc lượt),
`h7_serial.log` (tools/h7_serial_capture.py: `<t_pc_us>\\t<dòng>`), affine `--clock-affine OFFSET RATE` của
s06_clock_sync.py (t_pi_us = OFFSET + RATE·t_esp_us, cùng quy ước T3b, T6).

Điều kiện chung (mọi phép):
  * Lượt chọn qua `run_marks` (`--run`); thiếu `#run_start` hay `#run_end` (timestamp_us) → mã 3
    `khong_du_dieu_kien` (§4.3) [S6G-1].
  * Đủ luồng [S6G-2]: frame Pi đủ theo manifest (`s06_frames_decode.manifest_check`); mọi qseq (P, S, J, mốc) của lượt
    có đúng một dòng (`s06_stream.qseq_stream`); khi encoder là tác vụ chấm, luồng E đủ theo số đọc của producer
    (`s06_stream.enc_stream`: `#run_stats` enc_reads_run, `#run_end` enc_ovf_run, ev_qdrop_run). Mất → mã 1 (Z19);
    thiếu mốc producer → mã 3.
  * Phạm vi: `heavy` = khối `heavy_block` của manifest, 0 ≤ a < b ≤ số frame, và cả khối phải nằm trong
    [#run_start; #run_end] [S6G-1]; phép T3–T6 = giao của [#run_start; #run_end] với khoảng frame Pi (lượt mở ESP32
    trước plant thì đầu lượt chưa có tải, không chấm) [S6G-7]. Lưới cửa sổ luôn bắt đầu từ `#run_start`.
  * **Mỗi tác vụ chấm, mỗi bánh, phải có ít nhất một cửa sổ chấm được** [S6G-3]; không có → mã 3.

Tác vụ:
  * Encoder bánh i, cửa sổ 10 ms: hai đầu là lần đọc E đầu tiên có t_before ≥ đầu (cuối) cửa sổ và cách nó
    ≤ 2 ms (`s06_stream.READ_GAP_MAX_US`, nhịp đọc 1 ms) [S6G-4]; hai lần đọc phải khác nhau; MOSI phải phủ trọn khoảng
    giữa hai lần đọc. Δcount ≥ 0,9 · (1320/2π) · ∫|ω_eff,i| dt trên đúng khoảng đó; ω_eff = ω trong MOSI (sau lượng tử
    int16), 0 khi |ω| ≤ 0,3 rad/s (Z1); frame k có hiệu lực từ giờ gửi + `--delay-us` (chỉ encoder). Lần đổi ω_d của
    bánh có hiệu lực ở H7 trong [giờ gửi; giờ gửi + `--apply-max-us`] (mặc định 1 000 µs = d_max của H3,
    `rpi5/t3b_schedule.D_MAX_S`); cửa sổ giao khoảng đó → loại (đếm, báo) [S6G-4].
  * PWM bánh i, khoảng in [S6G-5]: H7 chụp bộ đếm cạnh khi khối debug tới hạn **và máy in rảnh**
    (`main.c` hil `f5b67e4` dòng 699: `_ds_step < 0`; e/s = số capture · 1000 / số ms từ lần chụp PWM trước, dòng
    705–716; thứ tự kênh RPWM FL FR RL RR, LPWM FL FR RL RR, dòng 256–259); `printf` chặn tới khi byte ra khỏi UART
    (`HAL_UART_Transmit`, `main.c` 98–102). Vì vậy lần chụp j−1 xảy ra sau khi dòng `PWMdma` j−2 đã in xong, và lần
    chụp j trước khi dòng j tới máy thu: khoảng của dòng j nằm trong **[t_pc(j−2) − ε; t_pc(j)]**, ε =
    `--deliver-us` (mặc định 100 000 µs [ĐỀ XUẤT CODE]: cận trễ từ lúc UART gửi xong tới lúc máy thu ghi giờ, qua
    ST-LINK VCP). Chỉ ghép trong một chuỗi dòng `PWMdma` liền nhau: hai dòng cách nhau ngoài [1,9; 3,9] s
    (khối 0,5 s, dòng PWM khi ≥ 2 000 ms) hay có `SPI link up` giữa chúng thì cắt chuỗi [S6G-6]. **Giờ máy thu phải là
    giờ Pi** [S6G-5]: dòng `SPI link up` đầu lượt phải tới trong 2 s quanh frame Pi đầu tiên, không thì mã 3.
    Tốc độ cạnh của bánh = e/s RPWM + e/s LPWM của bánh. Bao chứa lần đổi duty của bánh (khoảng
    [t_before; t_after + 50 µs] của dòng P) → loại; duty không biết (chưa có dòng P) → thiếu bằng chứng; bánh không
    băm (duty 0 hay ±1, biết từ dòng P) → loại. Ngưỡng ≥ 0,9 · 2 · f_PWM = 36 000 cạnh/s.
  * Relay: Pi có ≥ 1 frame cờ NEW trong mỗi cửa sổ 100 ms. **Kiểm thô** cho hai đầu còn lại (Liam 29/11, phiên
    CODE_S06, nguyên văn "chọn b"; chạy với `--accept-relay-coarse`): `sent` của H7 (dòng `Relay:` mỗi khối 0,5 s)
    tăng giữa mọi cặp dòng liền nhau, `relay_ok` của ESP32 (dòng S mỗi 1 s) cũng vậy; hai dòng liền nhau cách nhau
    quá 1,5 s (mất dòng log, khởi động lại) → mã 1; dòng S đủ theo qseq [S6G-6]. Không có cờ → mã 3.
  * IMU (tiêu chí thông lượng T4 (2), dòng 120) [S6G-8]: dòng J (cổng SPI) trong phạm vi; mỗi cửa sổ 1 s trọn
    trong phạm vi, cả ba loại (accel, gyro, game RV) có số report trong [f − 1; f + 1] với f = `--imu-hz`; khoảng cách
    lớn nhất giữa hai report gyro liên tiếp (kể cả report ngay trước và ngay sau phạm vi) ≤ T_age = 2,5 chu kỳ
    report (25 ms ở 100 Hz, 125 ms ở 20 Hz; `imu_fusion.h`).

Tác vụ chấm theo phép (ma trận dòng 79–85; tác vụ là đối tượng đo của phép thì không chấm ở đây) [S6G-7]:
  heavy: encoder, pwm, relay, imu · T3, T3b, T5: pwm, relay, imu · T4: encoder, pwm, relay · T6: encoder, relay, imu.

Usage:
  python tools/s06_z8_check.py <frames.npz> --esp32-events esp32_events.txt --h7-serial h7_serial.log
         --clock-affine OFFSET_US RATE --out <thư mục> --test heavy|T3|T3b|T4|T5|T6 --imu-hz 100
         --accept-relay-coarse [--run N] [--delay-us 0]
Mã thoát: 0 mọi cửa sổ đạt và đủ bằng chứng; 1 có cửa sổ không đạt hay mất dữ liệu; 3 thiếu bằng chứng hay không
đủ điều kiện; 2 lỗi đầu vào. Dòng cuối `#ket_qua` (CB2).
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_frames_decode as dec  # noqa: E402
import s06_stream as stm  # noqa: E402
import s06_t5_score as t5s  # noqa: E402
import s06_t6_check as t6  # noqa: E402

K = 1320.0 / (2.0 * np.pi)        # count / rad (330 lines × 4 edges)
OMEGA_LSB = 40.0 / 32767.0        # hil_protocol.h
ENC_MIN = 0.3                     # Z1
FRAC = 0.9                        # spec Z8: quy ước
ENC_WIN_US = 10_000.0
READ_TOL_US = stm.READ_GAP_MAX_US  # 2 ms: an edge read must sit within two read periods after the window edge
APPLY_MAX_US = 1000.0             # d_max of H3 (rpi5/t3b_schedule.D_MAX_S)
RELAY_WIN_US = 100_000.0
PWM_HZ = 20_000.0
EDGE_MIN = FRAC * 2.0 * PWM_HZ    # 36 000 cạnh/s
DELIVER_US = 100_000.0            # [ĐỀ XUẤT CODE] UART done -> line time stamped on the receiver
PWM_GAP_US = (1.9e6, 3.9e6)       # consecutive PWMdma lines; outside -> the chain is cut
RELAY_GAP_US = 1.5e6              # consecutive Relay: (0.5 s) / S (1 s) lines; more -> a line lost
CLOCK_CHECK_US = 2.0e6            # SPI link up near the first Pi frame
IMU_WIN_US = 1_000_000.0
IMU_KINDS = {1: 'accel', 2: 'gyro', 8: 'game_rv'}
T_AGE_PERIODS = 2.5               # imu_fusion.h (s06_esp32_check.T_AGE_PERIODS)
OFS_TRAJ_FLAGS, TRAJ_NEW = 30, 1 << 1
PWMDMA = re.compile(r'PWMdma: e/s=(\d+(?:,\d+){7})')
RELAY = re.compile(r'Relay: sent=(\d+) dropped=(\d+)')
LINK_UP = re.compile(r'SPI link up at t=(\d+) ms')
WHEELS = t6.WHEELS
TASKS = {'heavy': ('encoder', 'pwm', 'relay', 'imu'), 'T3': ('pwm', 'relay', 'imu'), 'T3b': ('pwm', 'relay', 'imu'),
         'T4': ('encoder', 'pwm', 'relay'), 'T5': ('pwm', 'relay', 'imu'), 'T6': ('encoder', 'relay', 'imu')}


def frame_omega_raw(mosi) -> np.ndarray:
    return np.frombuffer(np.asarray(mosi)[:, :8].tobytes(), dtype='>i2').reshape(-1, 4).astype(np.int64)


def omega_eff(raw: np.ndarray) -> np.ndarray:
    w = np.abs(raw) * OMEGA_LSB
    return np.where(w > ENC_MIN, w, 0.0)


def step_cum(t_edges: np.ndarray, vals: np.ndarray):
    """F(t) = ∫ from t_edges[0] to t of the step function vals[k] on [t_edges[k], t_edges[k+1])."""
    cum = np.concatenate([[0.0], np.cumsum(vals * np.diff(t_edges))])

    def F(t):
        t = np.asarray(t, dtype=float)
        i = np.clip(np.searchsorted(t_edges, t, side='right') - 1, 0, len(vals) - 1)
        return cum[i] + vals[i] * (t - t_edges[i])
    return F


def encoder_windows(reads, t_fr, t_chg, raw, grid0, lo, hi, apply_max_us=APPLY_MAX_US):
    """reads: t5s.Reads (ESP32 µs); t_fr: frame start times on the ESP32 clock (+ delay; len n+1); t_chg: the same
    without the delay (when the frame was sent); raw: int16 ω per frame (n, 4). Rows per (window, wheel)."""
    eff = omega_eff(raw)
    k0 = int(np.ceil((lo - grid0) / ENC_WIN_US))
    k1 = int(np.floor((hi - grid0) / ENC_WIN_US))
    ks = np.arange(k0, max(k1, k0))
    s = grid0 + ks * ENC_WIN_US
    n_r = len(reads.tb)
    ia = np.searchsorted(reads.tb, s, side='left')
    ib = np.searchsorted(reads.tb, s + ENC_WIN_US, side='left')
    ia_c, ib_c = np.minimum(ia, n_r - 1), np.minimum(ib, n_r - 1)
    ok = (ia < n_r) & (ib < n_r) & (ib_c > ia_c)
    ok &= (reads.tb[ia_c] - s <= READ_TOL_US) & (reads.tb[ib_c] - (s + ENC_WIN_US) <= READ_TOL_US)
    a, b = reads.tm[ia_c], reads.tm[ib_c]
    covered = (a >= t_fr[0]) & (b <= t_fr[-1])
    cols = {}
    for w in range(4):
        F = step_cum(t_fr, eff[:, w])
        exp = K * (F(b) - F(a)) * 1e-6
        n = reads.c[ib_c, w] - reads.c[ia_c, w]
        c = np.sort(t_chg[np.flatnonzero(np.diff(raw[:, w]) != 0) + 1])   # ω_d of this wheel changes (sent)
        # the change takes effect at the H7 in [c, c + apply_max]: a window overlapping that span is left out
        crosses = np.searchsorted(c, b, side='left') > np.searchsorted(c, a - apply_max_us, side='right')
        cols[w] = (exp, n, crosses)
    rows = []
    for j, k in enumerate(ks):
        for w in range(4):
            exp, n, crosses = cols[w]
            r = dict(window=int(k), wheel=WHEELS[w], t_start_us=float(s[j]), counts='', expected='',
                     min_counts='', verdict='missing')
            if ok[j] and covered[j]:
                if crosses[j]:
                    r['verdict'] = 'excluded_change'
                else:
                    r.update(counts=int(n[j]), expected=round(float(exp[j]), 3),
                             min_counts=round(FRAC * float(exp[j]), 3),
                             verdict='pass' if abs(int(n[j])) >= FRAC * exp[j] else 'fail')
            rows.append(r)
    return rows


def read_h7(path):
    pwm, relay, link = [], [], []
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            t, sep, line = raw.rstrip('\r\n').partition('\t')
            if not sep or not t.isdigit():
                continue
            m = PWMDMA.search(line)
            if m:
                pwm.append((int(t), [int(x) for x in m.group(1).split(',')]))
                continue
            m = RELAY.search(line)
            if m:
                relay.append((int(t), int(m.group(1))))
                continue
            if LINK_UP.search(line):
                link.append(int(t))
    return pwm, relay, link


def duty_changes(P):
    """wheel -> (t_before, t_after, duty after) of the compare writes that change the duty (ESP32 µs)."""
    out = {}
    for w, evs in P.items():
        rows, last = [], None
        for e in evs:
            d = t6.duty_ref(w, e['cmp'])
            if last is None or abs(d - last) > 1e-9:
                rows.append((float(e['t_before']), float(e['t_after']), d))
                last = d
        out[w] = rows
    return out


def pwm_chains(pwm, links):
    """Split the PWMdma lines into chains of consecutive lines (gap in PWM_GAP_US, no SPI link up between)."""
    chains, cur = [], []
    for t, es in pwm:
        if cur:
            gap = t - cur[-1][0]
            relink = any(cur[-1][0] < x < t for x in links)
            if not (PWM_GAP_US[0] <= gap <= PWM_GAP_US[1]) or relink:
                chains.append(cur)
                cur = []
        cur.append((t, es))
    if cur:
        chains.append(cur)
    return chains


def pwm_intervals(pwm, links, to_esp, lo, hi, changes, deliver_us=DELIVER_US):
    rows = []
    for ci, chain in enumerate(pwm_chains(pwm, links)):
        for j in range(2, len(chain)):
            a = float(to_esp(chain[j - 2][0] - deliver_us))
            b = float(to_esp(chain[j][0]))
            es = chain[j][1]
            for w in range(4):
                rate = es[w] + es[4 + w]
                r = dict(chain=ci, line=j, wheel=WHEELS[w], t_env_start_us=round(a), t_env_end_us=round(b),
                         edges_per_s=rate, verdict='')
                ch = changes.get(w, [])
                if a < lo or b > hi:
                    r['verdict'] = 'outside'
                elif any(tb < b and ta + 50.0 > a for tb, ta, _ in ch):
                    r['verdict'] = 'excluded_change'
                else:
                    before = [d for tb, ta, d in ch if ta + 50.0 <= a]
                    if not before:
                        r['verdict'] = 'unknown_duty'
                    elif not 0.0 < abs(before[-1]) < 1.0:
                        r['verdict'] = 'excluded_no_chop'
                    else:
                        r['verdict'] = 'pass' if rate >= EDGE_MIN else 'fail'
                rows.append(r)
    return rows


def counter_chain(points, lo, hi, max_gap_us=RELAY_GAP_US):
    """(t, value) in time order: pairs inside [lo, hi] (plus the point just before lo and just after hi), the
    pairs where the value did not grow, the gaps longer than max_gap_us, and whether both ends are covered."""
    pts = sorted(points)
    inside = [i for i, (t, _) in enumerate(pts) if lo <= t <= hi]
    if not inside:
        return dict(pairs=0, flat=0, gaps=0, covered=False)
    i0, i1 = max(inside[0] - 1, 0), min(inside[-1] + 1, len(pts) - 1)
    seg = pts[i0:i1 + 1]
    flat = sum(1 for (ta, va), (tb, vb) in zip(seg, seg[1:]) if vb <= va)
    gaps = sum(1 for (ta, _), (tb, _) in zip(seg, seg[1:]) if tb - ta > max_gap_us)
    covered = seg[0][0] <= lo and seg[-1][0] >= hi
    return dict(pairs=len(seg) - 1, flat=flat, gaps=gaps, covered=covered)


def read_s_j(path):
    s_rows, j_rows = [], []
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            _, sep, line = raw.rstrip('\n').partition('\t')
            p = line.split(',')
            if not sep:
                continue
            try:
                if p[0] == 'S' and len(p) >= 12:
                    s_rows.append((int(p[2]), int(p[10])))
                elif p[0] == 'J' and len(p) == 7:
                    j_rows.append((int(p[2]), int(p[3])))
            except ValueError:
                continue
    return s_rows, j_rows


def imu_check(j_rows, grid0, lo, hi, f_hz):
    """T4 (2) on the scope: per 1 s window every kind in [f-1, f+1]; gyro gap <= T_age (with the neighbours)."""
    k0 = int(np.ceil((lo - grid0) / IMU_WIN_US))
    k1 = int(np.floor((hi - grid0) / IMU_WIN_US))
    wins = list(range(k0, max(k1, k0)))
    bad, rows = 0, []
    for k in wins:
        s = grid0 + k * IMU_WIN_US
        cnt = {n: sum(1 for t, kd in j_rows if kd == kind and s <= t < s + IMU_WIN_US) for kind, n in IMU_KINDS.items()}
        ok = all(f_hz - 1 <= c <= f_hz + 1 for c in cnt.values())
        bad += int(not ok)
        rows.append(dict(window=k, t_start_us=s, **cnt, verdict='pass' if ok else 'fail'))
    g = sorted(t for t, kd in j_rows if kd == 2)
    inside = [i for i, t in enumerate(g) if lo <= t <= hi]
    gap_max, edges_known = None, False
    if inside:
        i0, i1 = max(inside[0] - 1, 0), min(inside[-1] + 1, len(g) - 1)
        seg = g[i0:i1 + 1]
        edges_known = seg[0] <= lo and seg[-1] >= hi
        gap_max = max((b - a for a, b in zip(seg, seg[1:])), default=None)
    t_age = T_AGE_PERIODS * 1e6 / f_hz
    return dict(windows=len(wins), windows_bad=bad, gyro_gap_max_us=gap_max, t_age_us=t_age,
                gyro_edges_known=edges_known, gap_ok=gap_max is not None and gap_max <= t_age), rows


def analyse(z, events, h7_log, affine, test='heavy', run=None, delay_us=0.0, apply_max_us=APPLY_MAX_US,
            deliver_us=DELIVER_US, imu_hz=None, accept_relay_coarse=False):
    tasks = TASKS[test]
    off, rate = affine
    to_esp = lambda t: (np.asarray(t, dtype=float) - off) / rate    # noqa: E731
    manifest = dec.load_manifest(z)
    if manifest is None:
        raise ValueError('frames.npz không có manifest')
    if 'imu' in tasks and not imu_hz:
        raise ValueError('phép này chấm IMU: cần --imu-hz (tần số report của cấu hình nghiệm thu)')
    marks = stm.run_marks(events, run)
    stm.require_run(marks)
    fails, missing, cond = [], [], []
    try:
        t_start = float(marks['run_start']['kv']['timestamp_us'])
        t_end = float(marks['run_end']['kv']['timestamp_us'])
    except (KeyError, ValueError):
        cond.append('thiếu #run_start hoặc #run_end (timestamp_us): không biết lượt (§4.3)')
        return dict(test=test, cond=cond, fails=fails, missing=missing, exit_code=3,
                    why='khong_du_dieu_kien'), [], [], []
    t_send_us = np.asarray(z['t_send_ns'], dtype=float) / 1000.0
    mosi, miso = np.asarray(z['mosi']), np.asarray(z['miso'])
    n = len(t_send_us)
    fails += dec.manifest_check(manifest, z['t_send_ns'], mosi, miso)
    qs = stm.qseq_stream(events, marks)
    if not qs['ok']:
        fails.append(f"luồng qseq ESP32: thiếu {qs['missing']}, trùng {qs['dups']}, ev_qdrop_run {qs['ev_qdrop_run']} (Z19)")
    elif not qs['known']:
        missing.append('luồng qseq ESP32 không chứng minh được (thiếu qseq của mốc hay ev_qdrop_run)')
    raw = frame_omega_raw(mosi)
    t_pi_edges = np.append(t_send_us, t_send_us[-1] + 1000.0)
    t_chg = to_esp(t_pi_edges)
    t_fr = to_esp(t_pi_edges + delay_us)
    if test == 'heavy':
        hb = manifest.get('heavy_block')
        if not hb:
            raise ValueError('manifest không có heavy_block: lượt không có khối tải nặng (dùng --test của phép)')
        s0 = int(manifest.get('step_first', 0))
        a, b = int(hb[0]) - s0, int(hb[1]) - s0
        if not 0 <= a < b <= n:
            raise ValueError(f'heavy_block {hb} ngoài log frame (0..{n})')
        lo, hi = float(t_chg[a]), float(t_chg[b])
        if lo < t_start or hi > t_end:
            cond.append(f'khối tải nặng [{lo:.0f}; {hi:.0f}] µs ESP32 không nằm trọn trong lượt '
                        f'[{t_start:.0f}; {t_end:.0f}]')
    else:
        lo, hi = max(t_start, float(t_chg[0])), min(t_end, float(t_chg[-1]))
    if hi <= lo:
        cond.append('phạm vi chấm rỗng')
    out = dict(test=test, tasks=list(tasks), scope_esp_us=[lo, hi], grid0_esp_us=t_start, delay_us=delay_us,
               apply_max_us=apply_max_us, deliver_us=deliver_us, qseq_stream=qs)
    enc_rows, pwm_rows, imu_rows = [], [], []
    per_wheel = {}
    if 'encoder' in tasks:
        reads, _, _ = t5s.load_esp32_events(events, marks=marks)
        es = stm.enc_stream(reads.eseq, reads.tb, lo, hi, marks)
        out['enc_stream'] = es
        if not es['ok']:
            fails += stm.stream_notes(es) or ['luồng đọc encoder mất dữ liệu (Z19)']
        elif not es['known']:
            missing.append('luồng E không chứng minh đủ (thiếu #run_stats enc_reads_run hay #run_end)')
        enc_rows = encoder_windows(reads, t_fr, t_chg, raw, t_start, lo, hi, apply_max_us)
    if 'pwm' in tasks or 'relay' in tasks:
        pwm, relay, links = read_h7(h7_log)
        near = [x for x in links if abs(x - t_send_us[0]) <= CLOCK_CHECK_US]
        out['h7_clock_check'] = dict(link_up_t_pc=near[:1], first_frame_t_pi=float(t_send_us[0]))
        if not near:
            missing.append('không xác minh được giờ của log H7 là giờ Pi (không có "SPI link up" trong 2 s quanh frame '
                           'Pi đầu tiên)')
    if 'pwm' in tasks:
        P, _, _ = t6.read_events(events, marks={}, run=marks.get('_run'))
        pwm_rows = pwm_intervals(pwm, links, to_esp, lo, hi, duty_changes(P), deliver_us)
    if 'relay' in tasks:
        new = (mosi[:, OFS_TRAJ_FLAGS] & TRAJ_NEW) != 0
        tn = t_chg[:-1][new]
        k0, k1 = int(np.ceil((lo - t_start) / RELAY_WIN_US)), int(np.floor((hi - t_start) / RELAY_WIN_US))
        nr = max(k1 - k0, 0)
        starts = t_start + np.arange(k0, k0 + nr) * RELAY_WIN_US
        cnt = np.searchsorted(tn, starts + RELAY_WIN_US, side='left') - np.searchsorted(tn, starts, side='left')
        empty = int(np.sum(cnt == 0))
        h7c = counter_chain([(float(to_esp(t)), v) for t, v in relay], lo, hi)
        s_rows, _ = read_s_j(events)
        espc = counter_chain(s_rows, lo, hi)
        out['relay'] = dict(windows_100ms=nr, windows_no_new=empty, h7=h7c, esp32=espc,
                            relay_100ms='tho_duoc_chap_nhan' if accept_relay_coarse else 'khong_du_du_lieu')
        if empty:
            fails.append(f'relay: {empty}/{nr} cửa sổ 100 ms không có frame NEW phía Pi')
        for name, c in (('H7 Relay:', h7c), ('ESP32 relay_ok', espc)):
            if c['flat'] or c['gaps']:
                fails.append(f"relay: {name} không tăng ở {c['flat']} cặp, hở {c['gaps']} lần > 1,5 s")
            if not c['covered'] or c['pairs'] == 0:
                missing.append(f'relay: dòng {name} không phủ hai đầu phạm vi')
        if nr == 0:
            missing.append('relay: không có cửa sổ 100 ms nào trong phạm vi')
        if not accept_relay_coarse:
            missing.append('relay: chưa chạy với --accept-relay-coarse (Liam 29/11 "chọn b"); 100 ms không kiểm được ở '
                           'hai bộ đếm')
    if 'imu' in tasks:
        _, j_rows = read_s_j(events)
        imu_sum, imu_rows = imu_check(j_rows, t_start, lo, hi, imu_hz)
        out['imu'] = imu_sum
        if imu_sum['windows_bad']:
            fails.append(f"IMU: {imu_sum['windows_bad']}/{imu_sum['windows']} cửa sổ 1 s ngoài [f − 1; f + 1]")
        if imu_sum['gyro_gap_max_us'] is not None and not imu_sum['gap_ok']:
            fails.append(f"IMU: hở gyro {imu_sum['gyro_gap_max_us']:.0f} µs > T_age {imu_sum['t_age_us']:.0f} µs")
        if imu_sum['windows'] == 0 or imu_sum['gyro_gap_max_us'] is None or not imu_sum['gyro_edges_known']:
            missing.append('IMU: không có cửa sổ 1 s, hay không có report gyro phủ hai đầu phạm vi')

    def tally(rows):
        t = {}
        for r in rows:
            t[r['verdict']] = t.get(r['verdict'], 0) + 1
        return t

    for task, rows in (('encoder', enc_rows), ('pwm', pwm_rows)):
        if task not in tasks:
            continue
        out[task] = tally(rows)
        if out[task].get('fail'):
            fails.append(f'{task}: {out[task]["fail"]} ô không đạt')
        if out[task].get('missing'):
            missing.append(f'{task}: {out[task]["missing"]} ô (cửa sổ × bánh) thiếu lần đọc hay thiếu MOSI')
        if out[task].get('unknown_duty'):
            missing.append(f'{task}: {out[task]["unknown_duty"]} khoảng in không biết duty (chưa có dòng P)')
        for w in WHEELS:
            scored = sum(1 for r in rows if r['wheel'] == w and r['verdict'] in ('pass', 'fail'))
            per_wheel.setdefault(task, {})[w] = scored
            if scored == 0:
                missing.append(f'{task}: bánh {w} không có cửa sổ nào chấm được (S6G-3)')
    out['scored_per_wheel'] = per_wheel
    code = 3 if cond else (1 if fails else (3 if missing else 0))
    why = 'khong_du_dieu_kien' if cond else 'thieu_bang_chung'
    out.update(cond=cond, fails=fails, missing=missing, exit_code=code, why=why)
    return out, enc_rows, pwm_rows, imu_rows


def write_csv(path, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description='S06 Z8: đủ tải theo cửa sổ (encoder 10 ms, PWM, relay 100 ms, IMU T4 (2))')
    ap.add_argument('frames')
    ap.add_argument('--esp32-events', required=True)
    ap.add_argument('--h7-serial', required=True)
    ap.add_argument('--clock-affine', nargs=2, type=float, default=None, metavar=('OFFSET_US', 'RATE'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--test', choices=sorted(TASKS), required=True)
    ap.add_argument('--run', type=int, default=None)
    ap.add_argument('--imu-hz', type=float, default=None)
    ap.add_argument('--delay-us', type=float, default=0.0, help='trễ frame Pi → ω ở H7 cho tích phân encoder')
    ap.add_argument('--apply-max-us', type=float, default=APPLY_MAX_US)
    ap.add_argument('--deliver-us', type=float, default=DELIVER_US)
    ap.add_argument('--accept-relay-coarse', action='store_true')
    a = ap.parse_args(argv)
    if a.clock_affine is None:
        print('thiếu --clock-affine (s06_clock_sync.py): không đặt được cửa sổ ESP32 lên frame Pi', file=sys.stderr)
        return stm.report_result(3, ['thieu_bang_chung'])
    try:
        z = np.load(a.frames, allow_pickle=False)
        summ, enc, pwm_rows, imu_rows = analyse(z, a.esp32_events, a.h7_serial, a.clock_affine, a.test, a.run,
                                                a.delay_us, a.apply_max_us, a.deliver_us, a.imu_hz,
                                                a.accept_relay_coarse)
    except stm.RunProblem as ex:
        return stm.report_run_problem(ex)
    except (OSError, KeyError, ValueError) as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return stm.report_result(2)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'z8_summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1, default=str)
    write_csv(os.path.join(a.out, 'z8_encoder.csv'), enc)
    write_csv(os.path.join(a.out, 'z8_pwm.csv'), pwm_rows)
    write_csv(os.path.join(a.out, 'z8_imu.csv'), imu_rows)
    for r in summ['cond'] + summ['fails'] + summ['missing']:
        print('  ' + r)
    return stm.report_result(summ['exit_code'], [summ['why']])


if __name__ == '__main__':
    raise SystemExit(main())
