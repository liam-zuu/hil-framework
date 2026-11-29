#!/usr/bin/env python3
"""
s06_z8_check.py — "đủ tải" của spec S06 v3.6 [Z8] theo cửa sổ: encoder 10 ms, PWM theo khoảng in `PWMdma` của
H7, relay 100 ms; cho khối tải nặng của T1, T2, T10 (`--scope heavy`) và cho "Kiểm đủ tải" của T3–T6 (`--scope run`).
Một cửa sổ không đạt là lượt không đạt (spec Z8).

Written by Claude (CODE_S06, 29/11/2026; phiên CODE `local_54b58787` giao, C5 của hướng dẫn buổi bàn S06 nền).
Bổ sung cho `tools/s06_load_activity.py` (kiểm lượt chạy đúng lịch, % hoạt động phía Pi), không thay nó.

Đầu vào: `frames.npz` (run_hil.py --frame-log, có manifest), `esp32_events.txt` (s06_logger.py: dòng E đọc count
4 bánh mỗi 1 ms, dòng P mỗi lần ghi compare, dòng S mỗi 1 s, #run_start/#run_end), `h7_serial.log`
(tools/h7_serial_capture.py: `<t_pc_us>\\t<dòng>`), affine đồng hồ `--clock-affine OFFSET RATE` của
s06_clock_sync.py (t_pi_us = OFFSET + RATE·t_esp_us, cùng quy ước T3b, T6).

Cửa sổ trên **đồng hồ ESP32**, lưới bắt đầu từ `timestamp_us` của `#run_start` (spec Z8, Q5). Phạm vi:
`heavy` = khối `heavy_block` của manifest (bước Pi → giờ Pi của frame → giờ ESP32 qua affine); `run` = cả lượt
[#run_start; #run_end]. Chỉ chấm cửa sổ nằm trọn trong phạm vi.

  * Encoder bánh i, cửa sổ 10 ms: hai đầu là lần đọc E đầu tiên có t_before ≥ đầu (cuối) cửa sổ, như T5;
    Δcount ≥ 0,9 · (1320/2π) · ∫|ω_eff,i| dt trên đúng khoảng giữa hai lần đọc đó. ω_eff = ω trong MOSI của
    frame (sau lượng tử int16), 0 khi |ω| ≤ 0,3 rad/s (Z1); frame k có hiệu lực từ giờ gửi của nó (+ `--delay-us`)
    tới frame sau, đổi sang giờ ESP32. Cửa sổ chứa một lần đổi ω_d của chính bánh đó → loại (đếm, báo).
    Không có lần đọc trong 100 ms sau một đầu cửa sổ → `missing` (mã 3); hở `eseq` trong phạm vi → mã 1.
  * PWM bánh i, khoảng in: H7 in `PWMdma: e/s=` khi ≥ 2 000 ms từ lần in trước (`main.c` hil `f5b67e4`
    dòng 705–716: e/s = số capture trong khoảng · 1000 / số ms của khoảng; thứ tự kênh RPWM FL FR RL RR, LPWM FL FR
    RL RR, dòng 256–259). Tốc độ cạnh của bánh = e/s kênh RPWM + e/s kênh LPWM của bánh (chân không băm không có
    cạnh). **Đặt khoảng in lên đồng hồ [ĐỀ XUẤT CODE, spec Z8 "CODE ghi ở thiết kế công cụ"]:** khoảng của dòng
    thứ j nằm trong [t_pc(j−1) − D; t_pc(j)], t_pc là giờ máy chạy h7_serial_capture.py nhận dòng (phải là Pi:
    cùng `time.monotonic` với t_send_ns), D = `--print-delay-us` (mặc định 500 000: một khối debug 0,5 s, cận trên
    của thời gian từ lúc chụp bộ đếm tới lúc dòng in xong). Chỉ chấm khoảng mà cả bao [t_pc(j−1) − D; t_pc(j)] nằm
    trong phạm vi, không chứa lần ghi compare đổi duty của bánh đó (dòng P), và bánh có băm (0 < |duty| < 1).
    Ngưỡng ≥ 0,9 · 2 · f_PWM = 36 000 cạnh/s. Dòng đầu (không có dòng trước) bị loại.
  * Relay, cửa sổ 100 ms: Pi có ≥ 1 frame cờ NEW trong mỗi cửa sổ (MOSI). **Dữ liệu hiện có không đủ cho phần còn
    lại của spec** ("`sent` của H7 và `ok` của ESP32 cùng tăng trong mỗi cửa sổ 100 ms"): H7 in `Relay: sent=` mỗi
    khối 0,5 s, ESP32 in `relay_ok` ở dòng S mỗi 1 s (AGV `b172222` `S06_STAT_US`). Công cụ kiểm hai bộ đếm đó tăng
    giữa mọi cặp dòng liền nhau trong phạm vi (độ phân giải 0,5 s và 1 s) và ghi `relay_100ms: khong_du_du_lieu`;
    kết luận tối đa mã 3, trừ khi có `--accept-relay-coarse` (CẦN QUYẾT: sửa firmware in theo 100 ms, hay spec nhận
    phép kiểm thô này).
  * IMU (tiêu chí thông lượng T4 (2)): không chấm ở đây; dùng công cụ T4 trên cùng phạm vi.

Usage:
  python tools/s06_z8_check.py <frames.npz> --esp32-events esp32_events.txt --h7-serial h7_serial.log
         --clock-affine OFFSET_US RATE --out <thư mục> [--scope heavy|run] [--run N] [--delay-us 0]
Mã thoát: 0 mọi cửa sổ đạt; 1 có cửa sổ không đạt, hay mất dòng E; 3 thiếu bằng chứng (không affine, không có
cửa sổ chấm được ở một tác vụ, `missing`, relay 100 ms chưa đủ dữ liệu); 2 lỗi đầu vào.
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
RELAY_WIN_US = 100_000.0
PWM_HZ = 20_000.0
EDGE_MIN = FRAC * 2.0 * PWM_HZ    # 36 000 cạnh/s
PRINT_DELAY_US = 500_000.0        # [ĐỀ XUẤT CODE] cận trên chụp bộ đếm → dòng in xong (một khối debug 0,5 s)
OFS_TRAJ_FLAGS, TRAJ_NEW = 30, 1 << 1
PWMDMA = re.compile(r'PWMdma: e/s=(\d+(?:,\d+){7})')
RELAY = re.compile(r'Relay: sent=(\d+) dropped=(\d+)')
WHEELS = t6.WHEELS


def frame_omega_raw(mosi) -> np.ndarray:
    return np.frombuffer(np.asarray(mosi)[:, :8].tobytes(), dtype='>i2').reshape(-1, 4).astype(np.int64)


def omega_eff(raw: np.ndarray) -> np.ndarray:
    w = np.abs(raw) * OMEGA_LSB
    return np.where(w > ENC_MIN, w, 0.0)


def step_cum(t_edges: np.ndarray, vals: np.ndarray):
    """F(t) = ∫ from t_edges[0] to t of the step function vals[k] on [t_edges[k], t_edges[k+1]) (0 outside)."""
    cum = np.concatenate([[0.0], np.cumsum(vals * np.diff(t_edges))])

    def F(t):
        t = np.clip(np.asarray(t, dtype=float), t_edges[0], t_edges[-1])
        i = np.clip(np.searchsorted(t_edges, t, side='right') - 1, 0, len(vals) - 1)
        return cum[i] + vals[i] * (t - t_edges[i])
    return F


def encoder_windows(reads, t_fr, raw, grid0, lo, hi):
    """reads: t5s.Reads (ESP32 µs); t_fr: frame start times on the ESP32 clock (len n+1, last = end of the last
    frame); raw: int16 ω per frame (n, 4). Rows per (window, wheel)."""
    eff = omega_eff(raw)
    k0 = int(np.ceil((lo - grid0) / ENC_WIN_US))
    k1 = int(np.floor((hi - grid0) / ENC_WIN_US))              # windows k0 .. k1-1 end at or before hi
    ks = np.arange(k0, max(k1, k0))
    s = grid0 + ks * ENC_WIN_US
    ia = np.searchsorted(reads.tb, s, side='left')
    ib = np.searchsorted(reads.tb, s + ENC_WIN_US, side='left')
    n_r = len(reads.tb)
    ok = (ia < n_r) & (ib < n_r)
    ia_c, ib_c = np.minimum(ia, n_r - 1), np.minimum(ib, n_r - 1)
    ok &= (reads.tb[ia_c] - s <= t5s.MAX_READ_GAP_US) & (reads.tb[ib_c] - (s + ENC_WIN_US) <= t5s.MAX_READ_GAP_US)
    a, b = reads.tm[ia_c], reads.tm[ib_c]
    rows = []
    cols = {}
    for w in range(4):
        F = step_cum(t_fr, eff[:, w])
        exp = K * (F(b) - F(a)) * 1e-6
        n = reads.c[ib_c, w] - reads.c[ia_c, w]
        c = np.sort(t_fr[np.flatnonzero(np.diff(raw[:, w]) != 0) + 1])   # ω_d of this wheel changes here
        crosses = np.searchsorted(c, b, side='left') > np.searchsorted(c, a, side='right')
        cols[w] = (exp, n, crosses)
    for j, k in enumerate(ks):
        for w in range(4):
            exp, n, crosses = cols[w]
            r = dict(window=int(k), wheel=WHEELS[w], t_start_us=float(s[j]), counts='', expected='',
                     min_counts='', verdict='missing')
            if ok[j]:
                if crosses[j]:
                    r['verdict'] = 'excluded_change'
                else:
                    r.update(counts=int(n[j]), expected=round(float(exp[j]), 3), min_counts=round(FRAC * float(exp[j]), 3),
                             verdict='pass' if abs(int(n[j])) >= FRAC * exp[j] else 'fail')
            rows.append(r)
    return rows


def read_h7(path):
    pwm, relay = [], []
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
    return pwm, relay


def duty_changes(P):
    """wheel -> sorted ESP32 times (t_before) of compare writes that change the duty; and duty after each."""
    out = {}
    for w, evs in P.items():
        ts, ds, last = [], [], None
        for e in evs:
            d = t6.duty_ref(w, e['cmp'])
            if last is None or abs(d - last) > 1e-9:
                ts.append(e['t_before'])
                ds.append(d)
                last = d
        out[w] = (np.array(ts, dtype=float), np.array(ds))
    return out


def pwm_intervals(pwm, to_esp, lo, hi, changes, delay_us=PRINT_DELAY_US):
    rows = []
    for j in range(1, len(pwm)):
        a = float(to_esp(pwm[j - 1][0] - delay_us))
        b = float(to_esp(pwm[j][0]))
        es = pwm[j][1]
        for w in range(4):
            rate = es[w] + es[4 + w]
            r = dict(line=j, wheel=WHEELS[w], t_env_start_us=round(a), t_env_end_us=round(b), edges_per_s=rate,
                     verdict='')
            ts, ds = changes.get(w, (np.array([]), np.array([])))
            if a < lo or b > hi:
                r['verdict'] = 'outside'
            elif np.any((ts > a) & (ts < b)):
                r['verdict'] = 'excluded_change'
            else:
                i = int(np.searchsorted(ts, a, side='right')) - 1
                d = ds[i] if i >= 0 else 0.0
                if not 0.0 < abs(d) < 1.0:
                    r['verdict'] = 'excluded_no_chop'
                else:
                    r['verdict'] = 'pass' if rate >= EDGE_MIN else 'fail'
            rows.append(r)
    return rows


def counter_steps(points, lo, hi):
    """(t, value) pairs inside [lo, hi]: number of consecutive pairs and of pairs where the value did not grow."""
    v = [x for t, x in points if lo <= t <= hi]
    n = max(len(v) - 1, 0)
    flat = sum(1 for i in range(n) if v[i + 1] <= v[i])
    return n, flat


def s_relay_ok(path, run_marks=None):
    out = []
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            _, sep, line = raw.rstrip('\n').partition('\t')
            p = line.split(',')
            if sep and p[0] == 'S' and len(p) >= 12:
                try:
                    out.append((int(p[2]), int(p[10])))
                except ValueError:
                    continue
    return out


def analyse(z, events, h7_log, affine, scope='heavy', run=None, delay_us=0.0, print_delay_us=PRINT_DELAY_US,
            accept_relay_coarse=False):
    off, rate = affine
    to_pi = lambda t: off + rate * np.asarray(t, dtype=float)       # noqa: E731
    to_esp = lambda t: (np.asarray(t, dtype=float) - off) / rate    # noqa: E731
    manifest = dec.load_manifest(z)
    if manifest is None:
        raise ValueError('frames.npz không có manifest')
    marks = stm.run_marks(events, run)
    stm.require_run(marks)
    t_start = float(marks['run_start']['kv']['timestamp_us'])
    t_end = float(marks['run_end']['kv']['timestamp_us']) if 'run_end' in marks else None
    reads, _, _ = t5s.load_esp32_events(events, marks=marks)
    P, _, _ = t6.read_events(events, marks={}, run=marks.get('_run'))
    t_send_us = np.asarray(z['t_send_ns'], dtype=float) / 1000.0
    mosi = np.asarray(z['mosi'])
    raw = frame_omega_raw(mosi)
    t_fr_pi = np.append(t_send_us, t_send_us[-1] + 1000.0) + delay_us
    t_fr = to_esp(t_fr_pi)
    reasons, missing = [], []
    if scope == 'heavy':
        hb = manifest.get('heavy_block')
        if not hb:
            raise ValueError('manifest không có heavy_block: lượt không có khối tải nặng (dùng --scope run)')
        s0 = int(manifest.get('step_first', 0))
        a, b = int(hb[0]) - s0, int(hb[1]) - s0
        if a < 0 or b > len(t_send_us):
            raise ValueError(f'heavy_block {hb} ngoài log frame')
        lo, hi = float(t_fr[a]), float(t_fr[b])
    else:
        if t_end is None:
            missing.append('thiếu #run_end: không biết cuối lượt')
            t_end = float(reads.tb[-1])
        lo, hi = t_start, t_end
    lo, hi = max(lo, t_start), hi
    enc = encoder_windows(reads, t_fr, raw, t_start, lo, hi)
    ins = (reads.tb >= lo) & (reads.tb <= hi)
    gaps = 0
    if reads.eseq is not None and ins.sum() > 1:
        d = np.diff(np.sort(reads.eseq[ins]))
        gaps = int(np.sum(d[d > 1] - 1))
    pwm, relay = read_h7(h7_log)
    pwm_rows = pwm_intervals(pwm, to_esp, lo, hi, duty_changes(P), print_delay_us)
    # relay, Pi side: NEW flag in every 100 ms window (ESP32 grid, frames mapped)
    new = (mosi[:, OFS_TRAJ_FLAGS] & TRAJ_NEW) != 0
    tn = t_fr[:-1][new]
    kr0, nr, empty = int(np.ceil((lo - t_start) / RELAY_WIN_US)), 0, 0
    k = kr0
    while t_start + (k + 1) * RELAY_WIN_US <= hi:
        s = t_start + k * RELAY_WIN_US
        nr += 1
        empty += int(not np.any((tn >= s) & (tn < s + RELAY_WIN_US)))
        k += 1
    h7_pairs, h7_flat = counter_steps([(float(to_esp(t)), v) for t, v in relay], lo, hi)
    esp_pairs, esp_flat = counter_steps(s_relay_ok(events), lo, hi)

    def tally(rows):
        out = {}
        for r in rows:
            out[r['verdict']] = out.get(r['verdict'], 0) + 1
        return out

    enc_t, pwm_t = tally(enc), tally(pwm_rows)
    fail = enc_t.get('fail', 0) > 0 or pwm_t.get('fail', 0) > 0 or gaps > 0 or empty > 0 or h7_flat > 0 or esp_flat > 0
    if enc_t.get('fail'):
        reasons.append(f'encoder: {enc_t["fail"]} cửa sổ 10 ms dưới 0,9 × count lý thuyết')
    if gaps:
        reasons.append(f'mất {gaps} dòng E trong phạm vi (Z19)')
    if pwm_t.get('fail'):
        reasons.append(f'PWM: {pwm_t["fail"]} khoảng in dưới {EDGE_MIN:.0f} cạnh/s')
    if empty:
        reasons.append(f'relay: {empty}/{nr} cửa sổ 100 ms không có frame NEW phía Pi')
    if h7_flat or esp_flat:
        reasons.append(f'relay: bộ đếm không tăng giữa hai dòng in (H7 {h7_flat}/{h7_pairs}, ESP32 {esp_flat}/{esp_pairs})')
    if enc_t.get('missing'):
        missing.append(f'encoder: {enc_t["missing"]} ô (cửa sổ × bánh) thiếu lần đọc')
    if not enc_t.get('pass'):
        missing.append('encoder: không có cửa sổ nào chấm được')
    if not pwm_t.get('pass') and not pwm_t.get('fail'):
        missing.append('PWM: không có khoảng in nào chấm được')
    if h7_pairs == 0 or esp_pairs == 0:
        missing.append('relay: thiếu dòng Relay: của H7 hoặc dòng S của ESP32 trong phạm vi')
    relay_100 = 'khong_du_du_lieu'
    if not accept_relay_coarse:
        missing.append('relay 100 ms: H7 in mỗi 0,5 s, ESP32 mỗi 1 s, không kiểm được theo 100 ms (CẦN QUYẾT)')
    else:
        relay_100 = 'tho_duoc_chap_nhan'
    code = 1 if fail else (3 if missing else 0)
    summ = dict(scope=scope, window_esp_us=[lo, hi], grid0_esp_us=t_start, delay_us=delay_us,
                print_delay_us=print_delay_us, encoder=enc_t, eseq_gaps=gaps, pwm=pwm_t,
                relay=dict(windows_100ms=nr, windows_no_new=empty, h7_pairs=h7_pairs, h7_flat=h7_flat,
                           esp32_pairs=esp_pairs, esp32_flat=esp_flat, relay_100ms=relay_100),
                imu='không chấm ở đây: tiêu chí T4 (2) trên cùng phạm vi', reasons=reasons, missing=missing,
                exit_code=code)
    return summ, enc, pwm_rows


def write_csv(path, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description='S06 Z8: đủ tải theo cửa sổ (encoder 10 ms, PWM, relay 100 ms)')
    ap.add_argument('frames')
    ap.add_argument('--esp32-events', required=True)
    ap.add_argument('--h7-serial', required=True)
    ap.add_argument('--clock-affine', nargs=2, type=float, default=None, metavar=('OFFSET_US', 'RATE'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--scope', choices=['heavy', 'run'], default='heavy')
    ap.add_argument('--run', type=int, default=None)
    ap.add_argument('--delay-us', type=float, default=0.0, help='trễ frame Pi → ω ở H7 (mặc định 0)')
    ap.add_argument('--print-delay-us', type=float, default=PRINT_DELAY_US)
    ap.add_argument('--accept-relay-coarse', action='store_true')
    a = ap.parse_args(argv)
    if a.clock_affine is None:
        print('thiếu --clock-affine (s06_clock_sync.py): không đặt được cửa sổ ESP32 lên frame Pi', file=sys.stderr)
        return stm.report_result(3, ['thieu_bang_chung'])
    try:
        z = np.load(a.frames, allow_pickle=False)
        summ, enc, pwm_rows = analyse(z, a.esp32_events, a.h7_serial, a.clock_affine, a.scope, a.run, a.delay_us,
                                      a.print_delay_us, a.accept_relay_coarse)
    except stm.RunProblem as ex:
        return stm.report_run_problem(ex)
    except (OSError, KeyError, ValueError) as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return 2
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'z8_summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1)
    write_csv(os.path.join(a.out, 'z8_encoder.csv'), enc)
    write_csv(os.path.join(a.out, 'z8_pwm.csv'), pwm_rows)
    for r in summ['reasons'] + summ['missing']:
        print('  ' + r)
    print(f"encoder {summ['encoder']}; pwm {summ['pwm']}; relay {summ['relay']}")
    return stm.report_result(summ['exit_code'], ['thieu_bang_chung'])


if __name__ == '__main__':
    raise SystemExit(main())
