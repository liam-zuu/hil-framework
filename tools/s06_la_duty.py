#!/usr/bin/env python3
"""
s06_la_duty.py — Z11 của spec S06 v3.6 (T6): đọc CSV xuất từ Saleae Logic 2 trên 8 đường PWM ESP32 → H7,
kiểm ánh xạ điện từng đường và tính bất định phía chuẩn `u_duty` cho `s06_t6_check.py --u-duty`.

Written by Claude (CODE_S06, 29/11/2026; phiên CODE `local_54b58787` giao, C7 của hướng dẫn buổi bàn S06 nền).
Sửa sau Codex Sol vòng 1/2 (29/11, `03_CODE/docs/review/raw/2026-11-29_Sol_S06_go_chan_vong1/tra_loi.md`,
S6G-9…S6G-13): xem các gạch "[S6G-n]" dưới.

Đầu vào:
  * CSV "Export Raw Data" kênh số của Logic 2: dòng đầu `Time [s],<tên kênh 1>,<tên kênh 2>,…`; mỗi dòng là
    một thời điểm có ít nhất một kênh đổi mức (không phải mọi mẫu); giá trị 0, 1, hoặc X (không có dữ liệu);
    hai dòng cuối có thể không đổi mức (Logic 2 luôn ghi một dòng ở mẫu cuối). Nguồn định dạng: trang Saleae
    "Binary and CSV Export Formats (2025 Update)" và "Exporting Data" (đọc 29/11/2026). Chưa có file xuất
    thật trong `05_DATA`: test dùng mẫu dựng theo tài liệu (`tools/tests/data/logic2_digital_mau_dung.csv`).
  * `esp32_events.txt` của chính lượt T6 (s06_logger.py, env `s06_load` hồ sơ `t6`): dòng P mỗi lần ghi
    compare, theo tên GPIO. Lượt chọn qua `s06_stream.run_marks` (`--run`; file nhiều lượt mà không chọn → mã 3,
    X18) [S6G-13].
  * Tên kênh → GPIO: tự nhận `GPIO<n>`, `<n>` hoặc tên chân của AGV motor.h (`FL_LPWM` …); tên khác
    (vd `Channel 0`) thì phải có `--map "Channel 0=3,Channel 1=8,…"`.
  * `--probe-at h7|esp32`: đầu dò đặt ở chân vào H7 hay ở chân ra ESP32 (spec Z11: chuẩn duty theo mức điện ở
    đúng chân H7 đọc). Dữ liệu không tự nói được điều này; `esp32` → kết luận tối đa mã 3 [S6G-11].

Cách tính:
  * Tỉ lệ mức cao mỗi chân trên các cửa sổ dài đúng một chu kỳ PWM, phủ tới chu kỳ đủ cuối cùng của lần chụp
    [S6G-12]. Chu kỳ đo từ dữ liệu: trung bình khoảng cách hai sườn lên liên tiếp quanh 1/`--pwm-hz` trên kênh
    nhiều sườn nhất; mọi kênh có băm phải cho cùng chu kỳ trong 0,1 %, không thì mã 3 [S6G-12]. Cửa sổ chạm X bị
    loại; một đoạn giữ mức không được nối qua X [S6G-12].
  * duty của bánh = mức cao ở GPIO nối vào LPWM của H7 − mức cao ở GPIO nối vào RPWM của H7 (`s06_t6_check.WIRING`,
    spec Z11), cùng công thức với `duty_ref`.
  * Mỗi bánh chia thành các đoạn giữ mức (đoạn ≥ `--min-plateau-s`, bỏ `--trim-ms` hai đầu). Dãy mức của
    Logic 2 phải chứa trọn dãy duty_ref của dòng P (bỏ lặp liền nhau) như một dãy con liên tiếp, từng cặp lệch
    ≤ `--match-tol`; không có, hoặc có nhiều cách ghép → lỗi ánh xạ (mã 1); lần chụp ngắn hơn 3 mức → mã 3.
    Mỗi chân cũng so với compare/1000 của chính GPIO đó (kiểm từng đường; GPIO46 có dòng ra riêng, motor.c 88–90).
  * **Một trục thời gian chung [S6G-11]:** thời điểm đầu mỗi đoạn (trừ đoạn đầu của mỗi bánh) ghép với
    `t_before` của dòng P tạo ra nó; mọi bánh cùng khớp một đường thẳng giờ Logic 2 = α + β·giờ ESP32; phần dư
    lớn nhất ≤ `--time-tol-ms` (mặc định 2 ms [ĐỀ XUẤT CODE]: ESP32 ghi 4 bánh trong < 1 ms, duty đổi ở chân trong
    ≤ 50 µs, đoạn bắt đầu ở cửa sổ đầu sau lần đổi), không thì mã 1. Lệch riêng một bánh 100 ms bị bắt.
  * **Phân biệt bánh [S6G-11]:** dòng P phải có mức W15 (mỗi bánh một duty khác nhau cùng lúc,
    `s06_t6_check.w15_rows_present`); thiếu → mã 3 (đổi nhãn hai đường của hai bánh khác nhau chỉ lộ ở mức này).
  * **u_duty [S6G-10]** = 2·t_s/T_PWM + sai lệch lớn nhất quan sát được (spec Z11), đọc trực tiếp: |duty_LA − duty_ref|
    lớn nhất trên **mọi chu kỳ hợp lệ** của các đoạn giữ mức (sau khi bỏ hai đầu). Sai lệch theo trung bình đoạn
    chỉ ghi làm chỉ báo (`dev_mean_max`, `u_duty_mean`). (Bản trước dùng trung bình đoạn [ĐỀ XUẤT], Sol S6G-10 chỉ ra
    nó che sai lệch từng chu kỳ.)
  * **t_s [S6G-9]:** `--sample-rate-hz` (tốc độ thực ghi cùng lượt) được kiểm trên **mọi** mốc thời gian: tồn tại
    pha chung φ sao cho mọi mốc cách lưới φ + k·t_s không quá 0,6 ns (lượng tử in 9 chữ số + sai số số học). Không
    có tốc độ khai báo thì vẫn suy từ dữ liệu để báo, nhưng **không cấp u_duty cho lượt chính**: mã tối đa 3.
  * Đủ mức Z11: mỗi bánh phải có các mức 0; ±0,03; ±0,5; ±0,97; ±1 trong phần đã ghép; thiếu → mã 3.
  * Dòng cuối `#ket_qua` theo `s06_stream.report_result` (CB2) [S6G-13].

Giới hạn: đầu dò ở phía ESP32 chỉ kiểm nhãn đầu dò và mức ra của ESP32, không kiểm dây tới đúng chân H7 (phần
đó T6 kiểm qua MISO và W15). Cả CSV và các mảng tích phân nằm trong RAM (36 MB CSV thử: khoảng 2 s).

Usage:
  python tools/s06_la_duty.py la_T6.csv --esp32-events esp32_events.txt --out cham/Z11 --probe-at h7
         --sample-rate-hz 24e6 [--run N] [--map "Channel 0=3,…"] [--pwm-hz 20000]
Mã thoát: 0 ánh xạ đúng, đủ mức, có u_duty; 1 lệch ánh xạ; 3 thiếu mức, không phủ cả lượt, thiếu W15, thiếu tốc
độ lấy mẫu khai báo, đầu dò phía ESP32, chu kỳ không thống nhất, lượt không chọn được; 2 lỗi đầu vào.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_stream as stm  # noqa: E402
import s06_t6_check as t6  # noqa: E402

# AGV motor.h names -> GPIO (s06_t6_check test MOTOR_CFG: FL {FL_LPWM 3, FL_RPWM 8}, …; spec: GPIO46 = RL_RPWM)
PIN_NAMES = {'FL_LPWM': 3, 'FL_RPWM': 8, 'FR_LPWM': 41, 'FR_RPWM': 40,
             'RL_LPWM': 9, 'RL_RPWM': 46, 'RR_LPWM': 21, 'RR_RPWM': 47}
Z11_LEVELS = (0.0, 0.03, -0.03, 0.5, -0.5, 0.97, -0.97, 1.0, -1.0)   # spec Z11, each direction
# Logic 2 sample rates in common use (Logic 8 / Pro 8 / Pro 16 and older units; the spec example is 24 MS/s)
RATES_HZ = (500e6, 250e6, 125e6, 100e6, 50e6, 25e6, 24e6, 20e6, 16e6, 12.5e6, 12e6, 10e6, 8e6, 6.25e6,
            6e6, 5e6, 4e6, 3.125e6, 2e6, 1.5625e6, 1e6, 500e3, 250e3)
GRID_TOL_S = 0.6e-9           # Logic 2 prints time with 9 decimals: 0.5 ns + float slack
PERIOD_AGREE = 1e-3           # every chopping channel gives the same PWM period within 0.1 %
TIME_TOL_MS = 2.0             # [ĐỀ XUẤT CODE] residual of the common time axis


def gpio_of(name, mapping):
    s = name.strip()
    if s in mapping:
        return mapping[s]
    if s.upper() in PIN_NAMES:
        return PIN_NAMES[s.upper()]
    m = re.fullmatch(r'(?:GPIO\s*)?(\d+)', s, flags=re.I)
    return int(m.group(1)) if m else None


def parse_map(text):
    out = {}
    for item in (text or '').split(','):
        if not item.strip():
            continue
        k, sep, v = item.rpartition('=')
        if not sep:
            raise ValueError(f'--map: "{item}" không có dạng tên=GPIO')
        out[k.strip()] = int(v)
    return out


def read_logic2(path, mapping=None):
    """Logic 2 digital CSV -> (t [s] float64, {gpio: states float array, NaN = X})."""
    df = pd.read_csv(path, na_values=['X', 'x'], keep_default_na=False, skipinitialspace=True)
    cols = list(df.columns)
    if not cols or str(cols[0]).strip() != 'Time [s]':
        raise ValueError(f'{path}: cột đầu phải là "Time [s]" (Logic 2 digital export, giây), có {cols[:1]}')
    t = pd.to_numeric(df[cols[0]], errors='raise').to_numpy(dtype=float)
    if len(t) < 2 or np.any(np.diff(t) < 0):
        raise ValueError(f'{path}: thời gian phải tăng dần, ít nhất hai dòng')
    ch = {}
    for c in cols[1:]:
        g = gpio_of(str(c), mapping or {})
        if g is None:
            raise ValueError(f'{path}: không biết kênh "{c}" là GPIO nào; dùng --map')
        if g in ch:
            raise ValueError(f'{path}: GPIO{g} xuất hiện hai lần')
        v = pd.to_numeric(df[c], errors='coerce').to_numpy(dtype=float)
        bad = ~(np.isnan(v) | (v == 0) | (v == 1)) | (np.isnan(v) & df[c].notna().to_numpy())
        if bad.any():
            raise ValueError(f'{path}: kênh "{c}" có giá trị khác 0/1/X: {df[c].iloc[int(np.argmax(bad))]!r}')
        ch[g] = v
    return t, ch


def grid_residual(t, ts):
    """Largest distance of the time stamps from the best common grid phi + k*ts (phi from the circular mean of
    t mod ts), over every row [S6G-9]."""
    ang = (2.0 * np.pi / ts) * np.mod(t, ts)
    phi = np.mod(np.angle(np.mean(np.exp(1j * ang))) * ts / (2.0 * np.pi), ts)
    u = (t - phi) / ts
    return float(np.max(np.abs(u - np.round(u)))) * ts


def sample_period(t, rate_hz=None):
    """(t_s, source). Given: checked on every row; else the coarsest common rate on whose grid every row sits."""
    if rate_hz:
        ts = 1.0 / rate_hz
        r = grid_residual(t, ts)
        if r > GRID_TOL_S:
            raise ValueError(f'mốc thời gian không nằm trên lưới {rate_hz:g} S/s (lệch {r * 1e9:.2f} ns): kiểm '
                             '--sample-rate-hz')
        return ts, 'sample_rate_hz'
    for rr in sorted(RATES_HZ):
        if grid_residual(t, 1.0 / rr) <= GRID_TOL_S:
            return 1.0 / rr, 'suy_tu_du_lieu'
    raise ValueError('không suy được tốc độ lấy mẫu từ dữ liệu: cho --sample-rate-hz')


def channel_period(t, s, nominal):
    up = t[1:][(s[:-1] == 0) & (s[1:] == 1)]
    iv = np.diff(up)
    iv = iv[np.abs(iv - nominal) <= 0.1 * nominal]
    return (float(np.mean(iv)), len(iv)) if len(iv) else (None, 0)


def pwm_period(t, ch, pwm_hz):
    """(period, intervals, gpio, {gpio: period}) from the channel with the most rising-edge intervals within 10 %
    of 1/pwm_hz; the others with edges are returned for the agreement check [S6G-12]."""
    nominal, per = 1.0 / pwm_hz, {}
    best = None
    for g, s in ch.items():
        p, n = channel_period(t, s, nominal)
        if n:
            per[g] = (p, n)
            if best is None or n > best[1]:
                best = (p, n, g)
    if best is None:
        return nominal, 0, None, per
    return best[0], best[1], best[2], per


def high_fraction(t, s, edges):
    """Fraction of time high over [edges[k], edges[k+1]); NaN when any part is X or outside the capture."""
    dt = np.diff(t)
    hi = np.nan_to_num(s[:-1], nan=0.0)
    ok = (~np.isnan(s[:-1])).astype(float)
    H = np.concatenate([[0.0], np.cumsum(hi * dt)])
    V = np.concatenate([[0.0], np.cumsum(ok * dt)])
    i = np.clip(np.searchsorted(t, edges, side='right') - 1, 0, len(t) - 1)
    last = np.minimum(i, len(t) - 2)
    frac = np.clip(edges - t[i], 0.0, None)
    he = H[i] + np.where(i < len(t) - 1, hi[last], 0.0) * frac
    ve = V[i] + np.where(i < len(t) - 1, ok[last], 0.0) * frac
    w = np.diff(edges)
    out = np.diff(he) / w
    valid = np.abs(np.diff(ve) - w) <= 1e-12 + 1e-9 * w
    out[~valid] = np.nan
    return out


def window_edges(t0, t1, T):
    """Edges of every whole period in [t0, t1], the last one included when it ends on t1 [S6G-12]."""
    n = int(np.floor((t1 - t0) / T + 1e-9))
    return t0 + T * np.arange(n + 1)


def plateaus(x, t0, w, min_len, trim, jump):
    """Runs of windows that hold one level: split where the window value jumps by > jump or is NaN; keep
    runs >= min_len windows, drop `trim` windows each end; merge neighbours whose means differ < jump only when
    the windows between them hold no X (NaN) and are at most 3 [S6G-12]."""
    n = len(x)
    if n == 0:
        return []
    cut = np.zeros(n, dtype=bool)
    cut[0] = True
    cut[1:] = np.isnan(x[1:]) | np.isnan(x[:-1]) | (np.abs(np.diff(x)) > jump)
    starts = np.flatnonzero(cut)
    ends = np.append(starts[1:], n)
    out = []
    for a, b in zip(starts, ends):
        if b - a < min_len or np.isnan(x[a]):
            continue
        core = x[a + trim:b - trim]
        if len(core) == 0:
            continue
        seg = dict(i0=int(a), i1=int(b), t0=t0 + a * w, t1=t0 + b * w, mean=float(np.mean(core)),
                   core=(a + trim, b - trim))
        if out and abs(out[-1]['mean'] - seg['mean']) < jump:
            prev = out[-1]
            between = x[prev['i1']:seg['i0']]
            if len(between) <= 3 and not np.isnan(between).any():
                a0, b0 = prev['core'][0], seg['core'][1]
                prev.update(i1=seg['i1'], t1=seg['t1'], core=(a0, b0), mean=float(np.nanmean(x[a0:b0])))
                continue
        out.append(seg)
    return out


def p_sequence(P_w, wheel):
    """Dòng P của một bánh → dãy (t_before, duty_ref, cmp) bỏ lần ghi lặp lại cùng duty (S22)."""
    seq = []
    for e in P_w:
        d = t6.duty_ref(wheel, e['cmp'])
        if seq and abs(seq[-1][1] - d) < 1e-9:
            continue
        seq.append((e['t_before'], d, e['cmp']))
    return seq


def align(la_means, p_duties, tol):
    """Offsets k with |la[k + i] - p[i]| <= tol for every i (P a contiguous run inside the Logic 2 list)."""
    n, m = len(la_means), len(p_duties)
    return [k for k in range(n - m + 1)
            if all(abs(la_means[k + i] - p_duties[i]) <= tol for i in range(m))]


def align_cut(la_means, p_duties, tol, min_overlap=3):
    """Capture cut short: the whole Logic 2 list is a contiguous run inside P (started late and/or stopped
    early). Offsets j (la[i] <-> p[j + i]) for la of length >= min_overlap."""
    n, m = len(la_means), len(p_duties)
    if n < min_overlap or n >= m:
        return []
    return [j for j in range(m - n + 1)
            if all(abs(la_means[i] - p_duties[j + i]) <= tol for i in range(n))]


def time_axis(pairs):
    """pairs: (t_esp_us, t_la_s) of every level change seen on the Logic 2 (all wheels). Least-squares line
    t_la = alpha + beta * t_esp. (fit dict, |residual| ms per pair) or (None, None) with fewer than 3 pairs."""
    if len(pairs) < 3:
        return None, None
    e = np.array([p[0] for p in pairs], dtype=float) * 1e-6
    la = np.array([p[1] for p in pairs], dtype=float)
    beta, a0 = np.polyfit(e - e[0], la, 1)
    res_ms = np.abs(la - (a0 + beta * (e - e[0]))) * 1e3
    return dict(alpha_s=float(a0 - beta * e[0]), beta=float(beta), ppm=float((beta - 1.0) * 1e6), n=len(pairs),
                resid_max_ms=float(res_ms.max())), res_ms


def analyse(t, ch, P, *, rate_hz=None, pwm_hz=20000.0, min_plateau_s=0.1, trim_ms=1.0, match_tol=0.01,
            time_tol_ms=TIME_TOL_MS, probe_at='h7', wiring=t6.WIRING):
    t_s, ts_src = sample_period(t, rate_hz)
    T, n_iv, g_T, per = pwm_period(t, ch, pwm_hz)
    need = sorted({g for w in wiring for g, _ in wiring[w]})
    absent = [g for g in need if g not in ch]
    if absent:
        raise ValueError(f'CSV thiếu kênh GPIO {absent} (cần đủ 8 đường của bảng nối dây)')
    reasons, missing = [], []
    off = {g: p for g, (p, n) in per.items() if g in need and abs(p / T - 1.0) > PERIOD_AGREE}
    if off:
        missing.append(f'chu kỳ PWM không thống nhất giữa các kênh: {sorted(off)} khác {T * 1e6:.4f} µs quá 0,1 %')
    if ts_src != 'sample_rate_hz':
        missing.append('thiếu --sample-rate-hz (tốc độ thực ghi cùng lượt): t_s chỉ suy từ dữ liệu, không cấp u_duty')
    if probe_at != 'h7':
        missing.append('đầu dò ở phía ESP32: chưa phải mức điện ở đúng chân H7 đọc (Z11)')
    edges = window_edges(t[0], t[-1], T)
    hf = {g: high_fraction(t, ch[g], edges) for g in need}
    min_len, trim = int(round(min_plateau_s / T)), int(round(trim_ms * 1e-3 / T))
    jump = max(match_tol, 6.0 * t_s / T)
    rows, wheels = [], {}
    dev_mean = dev_win = dev_pin = 0.0
    tpairs, segs_esp = [], {}
    for w in sorted(wiring):
        (gr, _), (gl, _) = wiring[w]
        x = hf[gl] - hf[gr]
        segs = plateaus(x, t[0], T, min_len, trim, jump)
        seq = p_sequence(P.get(w, []), w)
        segs_esp[w] = [(tb, d) for tb, d, _ in seq]
        name = t6.WHEELS[w]
        info = dict(n_plateau_la=len(segs), n_level_p=len(seq))
        wheels[name] = info
        if not seq:
            missing.append(f'{name}: không có dòng P')
            info['align'] = 'khong_co_P'
            continue
        means, duties = [s['mean'] for s in segs], [d for _, d, _ in seq]
        ks = align(means, duties, match_tol)
        first_change = 1
        if len(ks) == 1:
            info['align'] = 'ok'
            pairs = [(segs[ks[0] + i], seq[i]) for i in range(len(seq))]
            first_change = 1 if ks[0] == 0 else 0     # P[0] starts at a change seen on the LA when LA began earlier
        else:
            js = align_cut(means, duties, match_tol) if not ks else []
            if len(js) == 1:
                info['align'] = 'cat_ngan'
                missing.append(f'{name}: Logic 2 không phủ cả lượt (khớp mức {js[0]}…{js[0] + len(segs) - 1} '
                               f'trong {len(seq)} mức của dòng P)')
                pairs = [(segs[i], seq[js[0] + i]) for i in range(len(segs))]
            elif not ks and not js and len(segs) < 3:
                info['align'] = 'qua_ngan'
                missing.append(f'{name}: Logic 2 chỉ có {len(segs)} đoạn giữ mức, không đủ để ghép')
                continue
            else:
                info['align'] = 'nhieu_cach' if (ks or js) else 'khong_ghep'
                reasons.append(f'{name}: dãy mức Logic 2 không chứa đúng một lần dãy duty của dòng P ({info["align"]})')
                continue
        got = set()
        for i, (s, (tb, d, cmp)) in enumerate(pairs):
            if i >= first_change:
                tpairs.append((tb, s['t0'], name))
            a, b = s['core']
            core = x[a:b]
            dm = abs(s['mean'] - d)
            dw = float(np.nanmax(np.abs(core - d)))
            pins = {}
            for g in (gr, gl):
                hm = float(np.nanmean(hf[g][a:b]))
                pins[g] = hm
                dev_pin = max(dev_pin, abs(hm - cmp[g] / 1000.0))
                if abs(hm - cmp[g] / 1000.0) > match_tol:
                    reasons.append(f'{name} GPIO{g}: mức cao {hm:.4f}, compare {cmp[g]}/1000 (lệch đường)')
                    info['align'] = 'lech_duong'
            dev_mean, dev_win = max(dev_mean, dm), max(dev_win, dw)
            for lv in Z11_LEVELS:
                if abs(d - lv) < 1e-9:
                    got.add(lv)
            rows.append(dict(wheel=name, idx=i, t_esp_before_us=tb, duty_ref=round(d, 6),
                             t_la_start_s=round(s['t0'], 9), t_la_end_s=round(s['t1'], 9), n_windows=int(b - a),
                             duty_la=round(s['mean'], 6), dev_mean=round(dm, 6), dev_window_max=round(dw, 6),
                             **{f'hf_gpio{gr}': round(pins[gr], 6), f'hf_gpio{gl}': round(pins[gl], 6)}))
        miss = [lv for lv in Z11_LEVELS if lv not in got]
        info['z11_levels_missing'] = miss
        if miss:
            missing.append(f'{name}: thiếu mức Z11 {miss}')
    # [S6G-11] one time axis for all wheels, and W15 present so a wheel mix-up shows
    fit, res_ms = time_axis([(a, b) for a, b, _ in tpairs])
    if fit is None:
        missing.append('dưới 3 lần đổi mức ghép được: không dựng được trục thời gian chung Logic 2 ↔ ESP32')
    elif fit['resid_max_ms'] > time_tol_ms:
        bad_w = sorted({tpairs[i][2] for i in np.flatnonzero(res_ms > time_tol_ms)})
        reasons.append(f"trục thời gian chung: phần dư {fit['resid_max_ms']:.2f} ms > {time_tol_ms} ms (bánh "
                       f"{', '.join(bad_w)}): đoạn của bánh đó không cùng lúc với dòng P của nó")
    w15_missing = t6.w15_rows_present(segs_esp)
    if w15_missing:
        missing.append(f'dòng P thiếu mức W15 {w15_missing}: không phân biệt được bánh')
    mapping_bad = bool(reasons)
    code = 1 if mapping_bad else (3 if missing else 0)
    quant = 2.0 * t_s / T
    summ = dict(t_s=t_s, t_s_source=ts_src, sample_rate_hz=1.0 / t_s, pwm_period_s=T, pwm_period_intervals=n_iv,
                pwm_period_gpio=g_T, pwm_period_by_gpio={int(g): p for g, (p, n) in per.items()},
                quant_term=quant, dev_window_max=dev_win, dev_mean_max=dev_mean, dev_pin_max=dev_pin,
                u_duty=quant + dev_win if code == 0 else None, u_duty_mean=quant + dev_mean,
                u_rule='u_duty = 2·t_s/T_PWM + max trên mọi chu kỳ hợp lệ |duty_LA − duty_ref| (Z11, S6G-10)',
                time_axis=fit, probe_at=probe_at, wheels=wheels, reasons=reasons, missing=missing, exit_code=code)
    return summ, rows


def main(argv=None):
    ap = argparse.ArgumentParser(description='S06 Z11: Logic 2 CSV -> mapping check and u_duty for T6')
    ap.add_argument('csv')
    ap.add_argument('--esp32-events', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--probe-at', choices=['h7', 'esp32'], required=True)
    ap.add_argument('--run', type=int, default=None)
    ap.add_argument('--map', default='')
    ap.add_argument('--sample-rate-hz', type=float, default=None)
    ap.add_argument('--pwm-hz', type=float, default=1e6 / t6.PWM_PERIOD_US)
    ap.add_argument('--min-plateau-s', type=float, default=0.1)
    ap.add_argument('--trim-ms', type=float, default=1.0)
    ap.add_argument('--match-tol', type=float, default=0.01)
    ap.add_argument('--time-tol-ms', type=float, default=TIME_TOL_MS)
    a = ap.parse_args(argv)
    try:
        t, ch = read_logic2(a.csv, parse_map(a.map))
        P, _, _ = t6.read_events(a.esp32_events, marks={}, run=a.run)     # S6G-13: always pick the run
        summ, rows = analyse(t, ch, P, rate_hz=a.sample_rate_hz, pwm_hz=a.pwm_hz, min_plateau_s=a.min_plateau_s,
                             trim_ms=a.trim_ms, match_tol=a.match_tol, time_tol_ms=a.time_tol_ms,
                             probe_at=a.probe_at)
    except stm.RunProblem as ex:
        return stm.report_run_problem(ex)
    except (ValueError, OSError, KeyError) as ex:
        print(f'LỖI: {ex}', file=sys.stderr)
        return stm.report_result(2)
    summ.update(csv=os.path.abspath(a.csv), esp32_events=os.path.abspath(a.esp32_events), run=a.run)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'la_duty.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1)
    with open(os.path.join(a.out, 'la_levels.csv'), 'w', newline='', encoding='utf-8') as f:
        if rows:
            wr = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            wr.writeheader()
            wr.writerows(rows)
    for r in summ['reasons'] + summ['missing']:
        print('  ' + r)
    print(f't_s = {summ["t_s"] * 1e9:.3f} ns ({summ["t_s_source"]}), T_PWM = {summ["pwm_period_s"] * 1e6:.4f} µs')
    if summ['u_duty'] is not None:
        print(f'u_duty = {summ["u_duty"]:.6f}  (s06_t6_check.py --u-duty {summ["u_duty"]:.6f})')
    return stm.report_result(summ['exit_code'], ['thieu_bang_chung'])


if __name__ == '__main__':
    raise SystemExit(main())
