#!/usr/bin/env python3
"""
s06_la_duty.py — Z11 của spec S06 v3.6 (T6): đọc CSV xuất từ Saleae Logic 2 trên 8 đường PWM ESP32 → H7,
kiểm ánh xạ điện từng đường và tính bất định phía chuẩn `u_duty` cho `s06_t6_check.py --u-duty`.

Written by Claude (CODE_S06, 29/11/2026; phiên CODE `local_54b58787` giao, C7 của hướng dẫn buổi bàn S06 nền).
Sửa sau Codex Sol vòng 1/2 (29/11, `03_CODE/docs/review/raw/2026-11-29_Sol_S06_go_chan_vong1/tra_loi.md`,
S6G-9…S6G-13) và vòng 2/2 (`tra_loi_vong2.md`, cùng thư mục): các gạch "[S6G-n]" dưới; "[v2]" là phần sửa sau vòng 2;
"[v3]" là sửa hẹp sau vòng 3 (`tra_loi_vong3.md`; Liam 29/11 ~23:1x ở CODE: "sửa hẹp, không Sol vòng 4").

Đầu vào:
  * CSV "Export Raw Data" kênh số của Logic 2: dòng đầu `Time [s],<tên kênh 1>,<tên kênh 2>,…`; mỗi dòng là
    một thời điểm có ít nhất một kênh đổi mức (không phải mọi mẫu); giá trị 0, 1, hoặc X (không có dữ liệu);
    hai dòng cuối có thể không đổi mức (Logic 2 luôn ghi một dòng ở mẫu cuối). Nguồn định dạng: trang Saleae
    "Binary and CSV Export Formats (2025 Update)" và "Exporting Data" (đọc 29/11/2026). Chưa có file xuất
    thật trong `05_DATA`: test dùng mẫu dựng theo tài liệu (`tools/tests/data/logic2_digital_mau_dung.csv`).
  * `esp32_events.txt` của chính lượt T6 (s06_logger.py, env `s06_load` hồ sơ `t6`): dòng P mỗi lần ghi
    compare, theo tên GPIO. Lượt chọn qua `s06_stream.run_marks` (`--run`; file nhiều lượt mà không chọn → mã 3,
    X18) [S6G-13]. Lượt phải có `#run_start` và `#run_end`; thiếu → mã 3 `khong_du_dieu_kien`, không cấp u_duty
    [v2, S6G-13].
  * Tên kênh → GPIO: tự nhận `GPIO<n>`, `<n>` hoặc tên chân của AGV motor.h (`FL_LPWM` …); tên khác
    (vd `Channel 0`) thì phải có `--map "Channel 0=3,Channel 1=8,…"`.
  * `--probe-at h7|esp32`: đầu dò đặt ở chân vào H7 hay ở chân ra ESP32 (spec Z11: chuẩn duty theo mức điện ở
    đúng chân H7 đọc). Dữ liệu không tự nói được điều này; `esp32` → kết luận tối đa mã 3 [S6G-11].

Cách tính:
  * Tỉ lệ mức cao mỗi chân trên các cửa sổ dài đúng một chu kỳ PWM, phủ tới chu kỳ đủ cuối cùng của lần chụp
    [S6G-12]. Chu kỳ đo từ dữ liệu: trung bình khoảng cách hai sườn lên liên tiếp quanh 1/`--pwm-hz` trên kênh
    nhiều sườn nhất; mọi kênh có băm phải cho cùng chu kỳ trong 0,1 %, không thì mã 3 [S6G-12]. Cửa sổ chạm X không
    có giá trị. Để ghép dãy mức, hai đoạn cùng mức hai bên một lỗ X được nối thành một đoạn (đánh dấu); cửa sổ X trong
    một khoảng giữ mức (dưới) là chu kỳ không quan sát được → mã 3, không phải lỗi dây [v2, S6G-12]. Dãy mức của một
    bánh không ghép được mà đường của bánh đó có X bên trong lần chụp → mã 3, không mã 1 (X có thể che cả một mức)
    [v3, S6G-12].
  * duty của bánh = mức cao ở GPIO nối vào LPWM của H7 − mức cao ở GPIO nối vào RPWM của H7 (`s06_t6_check.WIRING`,
    spec Z11), cùng công thức với `duty_ref`.
  * Mỗi bánh chia thành các đoạn giữ mức (đoạn ≥ `--min-plateau-s`, bỏ `--trim-ms` hai đầu). Dãy mức của
    Logic 2 phải chứa trọn dãy duty_ref của dòng P (bỏ lặp liền nhau) như một dãy con liên tiếp, từng cặp lệch
    ≤ `--match-tol`; không có, hoặc có nhiều cách ghép → lỗi ánh xạ (mã 1); lần chụp ngắn hơn 3 mức → mã 3.
    Mỗi chân cũng so với compare/1000 của chính GPIO đó (kiểm từng đường; GPIO46 có dòng ra riêng, motor.c 88–90).
  * **Một trục thời gian chung [S6G-11; v2]:** chỉ các lần P đổi mức chắc chắn (chỉ số P ≥ 1, vì dãy P đã bỏ lặp
    nên P[i] khác P[i−1]; và đoạn LA ghép với nó không phải đoạn đầu của lần chụp) được ghép; lần P đầu của lượt không
    vào phép khớp (nó có thể ghi lại mức đã có, mức điện đổi trước đó) [v2]. Bước 1: đầu đoạn LA ↔ `t_before`; mọi
    bánh cùng khớp một đường thẳng giờ Logic 2 = α + β·giờ ESP32. Bước 2 [v2, S6G-10]: mỗi lần đổi, sườn thật là cửa
    sổ đầu tiên (quét từ trước điểm ước của bước 1 một khoảng `--time-tol-ms` + T) có giá trị gần mức mới hơn mức cũ;
    khớp lại trên các sườn đó; sườn có X đứng trước thì bỏ. Bước 1 chỉ để định vùng tìm; kết luận theo bước 2 [v3,
    S6G-11]. Ở bước 2, phần dư lớn nhất ≤ `--time-tol-ms` (mặc định 2 ms [ĐỀ XUẤT CODE]: ESP32
    ghi 4 bánh trong < 1 ms, duty đổi ở chân trong ≤ 50 µs) và |β − 1| ≤ 1 000 ppm [ĐỀ XUẤT CODE: thạch anh ESP32
    ±10 ppm theo E6; analyzer chưa rõ, ≪ 1 000 ppm], không thì mã 1. Lệch riêng một bánh, hay dãy P của lượt khác
    (β ≈ 2), bị bắt.
  * **Phân biệt bánh [S6G-11]:** dòng P phải có mức W15 (mỗi bánh một duty khác nhau cùng lúc,
    `s06_t6_check.w15_rows_present`); thiếu → mã 3 (đổi nhãn hai đường của hai bánh khác nhau chỉ lộ ở mức này).
  * **u_duty [S6G-10; v2]** = 2·t_s/T_PWM + sai lệch lớn nhất quan sát được (spec Z11), đọc trực tiếp: |duty_LA −
    duty_ref| lớn nhất trên **mọi chu kỳ PWM** của mọi **khoảng giữ mức dựng từ dòng P đã đồng bộ** (trục bước 2);
    chu kỳ là khoảng giữa hai sườn lên liên tiếp của chân đang băm, nên cửa sổ không cắt đôi một chu kỳ thật [v3,
    S6G-10]; mức không băm (0, ±1) dùng cửa sổ dài T_PWM:
    mức P[i] giữ trong [t̂(P[i]) + max(trim, g); t̂(P[i+1]) − g], mức cuối tới t̂(#run_end) − g, g = phần dư lớn nhất của
    bước 2 + T_PWM + 50 µs. Khoảng không lấy từ đoạn LA, nên một chu kỳ bất thường làm tách đoạn LA vẫn vào u_duty.
    Sai lệch theo trung bình khoảng chỉ ghi làm chỉ báo (`dev_mean_max`, `u_duty_mean`).
  * **t_s [S6G-9; v2]:** `--sample-rate-hz` (tốc độ thực ghi cùng lượt) được kiểm trên **mọi** mốc thời gian: tồn tại
    pha chung φ sao cho mọi mốc cách lưới φ + k·t_s không quá 0,6 ns (lượng tử in 9 chữ số + sai số số học); φ là
    pha cực tiểu hóa phần dư lớn nhất (giữa cung trống lớn nhất của các phần dư theo modulo t_s) [v2]. Tốc độ khai
    báo phải hữu hạn và > 0, không thì mã 2 (gõ nhầm) [v3, S6G-9]. Không
    có tốc độ khai báo thì vẫn suy từ dữ liệu để báo, nhưng **không cấp u_duty cho lượt chính**: mã tối đa 3.
  * Đủ mức Z11: mỗi bánh phải có các mức 0; ±0,03; ±0,5; ±0,97; ±1 trong phần đã ghép; thiếu → mã 3.
  * Dòng cuối `#ket_qua` theo `s06_stream.report_result` (CB2) [S6G-13]; lỗi đầu vào (mã 2) không in dòng đó (CB1)
    [v2, S6G-13].

Giới hạn: đầu dò ở phía ESP32 chỉ kiểm nhãn đầu dò và mức ra của ESP32, không kiểm dây tới đúng chân H7 (phần
đó T6 kiểm qua MISO và W15). Cả CSV và các mảng tích phân nằm trong RAM (36 MB CSV thử: khoảng 2 s).

Usage:
  python tools/s06_la_duty.py la_T6.csv --esp32-events esp32_events.txt --out cham/Z11 --probe-at h7
         --sample-rate-hz 24e6 [--run N] [--map "Channel 0=3,…"] [--pwm-hz 20000]
Mã thoát: 0 ánh xạ đúng, đủ mức, có u_duty; 1 lệch ánh xạ; 3 thiếu mức, không phủ cả lượt, thiếu W15, thiếu tốc
độ lấy mẫu khai báo, đầu dò phía ESP32, chu kỳ không thống nhất, lượt không chọn được hay thiếu mốc lượt, X trong
khoảng giữ mức; 2 lỗi đầu vào (không in `#ket_qua`).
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
BETA_PPM_MAX = 1000.0         # [ĐỀ XUẤT CODE] Logic 2 clock vs ESP32 clock [v2, S6G-11]
APPLY_S = 50e-6               # a compare write reaches the pin within one PWM period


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
    """Largest distance of the time stamps from the best common grid phi + k*ts, over every row [S6G-9]. [v2] phi
    minimises the largest distance: the residues t mod ts on the circle of length ts leave a largest empty arc g; the
    shortest arc holding them all is ts - g, and its middle is at most (ts - g) / 2 from every residue."""
    r = np.sort(np.mod(np.asarray(t, dtype=float), ts))
    if len(r) == 0:
        return 0.0
    g = max(float(np.max(np.diff(r))) if len(r) > 1 else 0.0, float(r[0] + ts - r[-1]))
    return max((ts - g) / 2.0, 0.0)


def sample_period(t, rate_hz=None):
    """(t_s, source). Given: checked on every row; else the coarsest common rate on whose grid every row sits."""
    if rate_hz is not None:
        if not (np.isfinite(rate_hz) and rate_hz > 0):          # [v3, S6G-9] a mistyped rate (e.g. negative)
            raise ValueError(f'--sample-rate-hz {rate_hz!r}: phải là số hữu hạn > 0')
        ts = 1.0 / rate_hz
        r = grid_residual(t, ts)
        if r > GRID_TOL_S:
            raise ValueError(f'mốc thời gian không nằm trên lưới {rate_hz:g} S/s (lệch {r * 1e9:.2f} ns): kiểm '
                             '--sample-rate-hz')
        # S6K-16 (Liam 02/12 ở CODE "Duyệt, sửa"): every stamp of a 12 MS/s capture also sits on the 24 MS/s grid,
        # so a rate typed too high would halve the 2*t_s/T term. S6K5-06 (Sol vòng 5, v3.7 K10): a real 24 MS/s
        # capture of a 20 kHz PWM (1 200 samples a period) can have every edge on an even sample, i.e. also on the
        # 12 MS/s grid, so refusing would drop a good capture. The rate written down at capture time (Logic 2,
        # meta.yaml) is used; a lower standard rate that fits too is only reported (summary t_s_grid_ambiguous)
        amb = [rr for rr in sorted(RATES_HZ) if rr < rate_hz and grid_residual(t, 1.0 / rr) <= GRID_TOL_S]
        return ts, 'sample_rate_hz', amb
    for rr in sorted(RATES_HZ):
        if grid_residual(t, 1.0 / rr) <= GRID_TOL_S:
            return 1.0 / rr, 'suy_tu_du_lieu', []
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
    runs >= min_len windows, drop `trim` windows each end; merge neighbours whose means differ < jump when the
    windows between them are at most 3 without X, or hold X (NaN) and no window of another level (marked
    `x_bridged`) [S6G-12, v2]."""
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
            xs = np.isnan(between)
            same = not np.any(np.abs(between[~xs] - seg['mean']) > jump)
            # [v2, S6G-12] the same level on both sides of an X hole is one hold (marked), as is a short glitch
            if (xs.any() and same) or (len(between) <= 3 and not xs.any()):
                a0, b0 = prev['core'][0], seg['core'][1]
                prev.update(i1=seg['i1'], t1=seg['t1'], core=(a0, b0), mean=float(np.nanmean(x[a0:b0])),
                            x_bridged=bool(prev.get('x_bridged') or xs.any()))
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


def la_time(fit, t_esp_us):
    return fit['alpha_s'] + fit['beta'] * np.asarray(t_esp_us, dtype=float) * 1e-6


def refine_change(x, t0, T, t_guess, d_old, d_new, half):
    """[v2, S6G-10] (start of the first window, scanning from t_guess - half, whose value is nearer the new level
    than the old one, 'ok'); (None, 'x') when an X comes first; (None, 'none') when no such window until
    t_guess + half (the change is not where the common axis puts it)."""
    k0 = max(int(np.floor((t_guess - half - t0) / T)), 0)
    k1 = min(int(np.ceil((t_guess + half - t0) / T)) + 1, len(x))
    for k in range(k0, k1):
        v = x[k]
        if np.isnan(v):
            return None, 'x'
        if abs(v - d_new) < abs(v - d_old):
            return t0 + k * T, 'ok'
    return None, 'none'


def check_axis(fit, res_ms, tpairs, time_tol_ms, step, reasons):
    if fit['resid_max_ms'] > time_tol_ms:
        bad_w = sorted({tpairs[i][2] for i in np.flatnonzero(res_ms > time_tol_ms)})
        reasons.append(f"trục thời gian chung ({step}): phần dư {fit['resid_max_ms']:.2f} ms > {time_tol_ms} ms (bánh "
                       f"{', '.join(bad_w)}): đoạn của bánh đó không cùng lúc với dòng P của nó")
    if abs(fit['ppm']) > BETA_PPM_MAX:
        reasons.append(f"trục thời gian chung ({step}): hệ số đồng hồ Logic 2 / ESP32 lệch {fit['ppm']:.0f} ppm > "
                       f"{BETA_PPM_MAX:g} ppm: dòng P không phải của lần chụp này (S6G-11)")


def analyse(t, ch, P, *, rate_hz=None, pwm_hz=20000.0, min_plateau_s=0.1, trim_ms=1.0, match_tol=0.01,
            time_tol_ms=TIME_TOL_MS, probe_at='h7', wiring=t6.WIRING, run_marks=None):
    """run_marks: {'run_start': µs, 'run_end': µs} (ESP32 clock) of the selected run; missing -> mã 3, no u_duty."""
    t_s, ts_src, ts_amb = sample_period(t, rate_hz)
    T, n_iv, g_T, per = pwm_period(t, ch, pwm_hz)
    need = sorted({g for w in wiring for g, _ in wiring[w]})
    absent = [g for g in need if g not in ch]
    if absent:
        raise ValueError(f'CSV thiếu kênh GPIO {absent} (cần đủ 8 đường của bảng nối dây)')
    reasons, missing, cond = [], [], []
    rm = run_marks or {}
    if 'run_start' not in rm or 'run_end' not in rm:
        cond.append('thiếu #run_start hoặc #run_end của lượt: không cấp u_duty (S6G-13)')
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
    rows, wheels, matched = [], {}, {}
    tpairs, segs_esp, xs = [], {}, {}
    for w in sorted(wiring):
        (gr, _), (gl, _) = wiring[w]
        x = hf[gl] - hf[gr]
        xs[w] = x
        segs = plateaus(x, t[0], T, min_len, trim, jump)
        seq = p_sequence(P.get(w, []), w)
        segs_esp[w] = [(tb, d) for tb, d, _ in seq]
        name = t6.WHEELS[w]
        info = dict(n_plateau_la=len(segs), n_level_p=len(seq), x_bridged=sum(1 for s in segs if s.get('x_bridged')))
        wheels[name] = info
        if not seq:
            missing.append(f'{name}: không có dòng P')
            info['align'] = 'khong_co_P'
            continue
        means, duties = [s['mean'] for s in segs], [d for _, d, _ in seq]
        ks = align(means, duties, match_tol)
        if len(ks) == 1:
            info['align'] = 'ok'
            pairs = [(ks[0] + i, i) for i in range(len(seq))]                  # (LA segment, P level)
        else:
            js = align_cut(means, duties, match_tol) if not ks else []
            if len(js) == 1:
                info['align'] = 'cat_ngan'
                missing.append(f'{name}: Logic 2 không phủ cả lượt (khớp mức {js[0]}…{js[0] + len(segs) - 1} '
                               f'trong {len(seq)} mức của dòng P)')
                pairs = [(i, js[0] + i) for i in range(len(segs))]
            elif not ks and not js and len(segs) < 3:
                info['align'] = 'qua_ngan'
                missing.append(f'{name}: Logic 2 chỉ có {len(segs)} đoạn giữ mức, không đủ để ghép')
                continue
            else:
                info['align'] = 'nhieu_cach' if (ks or js) else 'khong_ghep'
                ok = np.flatnonzero(~np.isnan(x))
                if len(ok) and np.isnan(x[ok[0]:ok[-1] + 1]).any():   # [v3, S6G-12] X inside: not proven wrong
                    missing.append(f'{name}: dãy mức không ghép được và có X trong lần chụp: chưa đủ quan sát')
                else:
                    reasons.append(f'{name}: dãy mức Logic 2 không chứa đúng một lần dãy duty của dòng P '
                                   f'({info["align"]})')
                continue
        matched[w] = (segs, seq, pairs)
        # [v2, S6G-11] only certain changes: P level >= 1 (differs from the level before) and not the first LA segment
        for si, pi_ in pairs:
            if pi_ >= 1 and si >= 1:
                tpairs.append((seq[pi_][0], segs[si]['t0'], name, w, pi_))
    # [S6G-11] one time axis for all wheels; [v2] step 2 on the changes as the Logic 2 saw them
    fit1, res1 = time_axis([(a, b) for a, b, *_ in tpairs])
    fit = None
    if fit1 is None:
        missing.append('dưới 3 lần đổi mức ghép được: không dựng được trục thời gian chung Logic 2 ↔ ESP32')
    else:
        half = time_tol_ms * 1e-3 + T          # [v3, S6G-11] step 1 only places the search; step 2 decides
        rp, lost = [], set()
        for tb, _, name, w, pi_ in tpairs:
            seq = matched[w][1]
            tr, why = refine_change(xs[w], t[0], T, float(la_time(fit1, tb)), seq[pi_ - 1][1], seq[pi_][1], half)
            if tr is not None:
                rp.append((tb, tr, name, w, pi_))
            elif why == 'none':
                lost.add(name)
        if lost:                                 # [v3, S6G-11] a change not seen near the common axis (not an X)
            reasons.append(f"trục thời gian chung (bước 2): bánh {', '.join(sorted(lost))} có lần đổi mức không thấy "
                           f"trong ±{time_tol_ms} ms + T của trục chung: đoạn của bánh đó không cùng lúc với dòng P")
        fit, res2 = time_axis([(a, b) for a, b, *_ in rp])
        if fit is None:
            missing.append('dưới 3 sườn đổi mức tìm được trên Logic 2 (bước 2)')
        else:
            check_axis(fit, res2, rp, time_tol_ms, 'bước 2', reasons)
            fit['step1'] = fit1
    w15_missing = t6.w15_rows_present(segs_esp)
    if w15_missing:
        missing.append(f'dòng P thiếu mức W15 {w15_missing}: không phân biệt được bánh')
    # [v2, S6G-10] holds from the synced P lines; every whole period inside goes into the deviation
    dev_mean = dev_win = dev_pin = 0.0
    n_hold_windows = x_windows = 0
    if fit is not None and 'run_end' in rm:
        g = fit['resid_max_ms'] * 1e-3 + T + APPLY_S
        t_end_la = float(la_time(fit, rm['run_end']))
        rise = {gp: t[1:][(ch[gp][:-1] == 0) & (ch[gp][1:] == 1)] for gp in need}
        for w, (segs, seq, pairs) in matched.items():
            (gr, _), (gl, _) = wiring[w]
            name = t6.WHEELS[w]
            x = xs[w]
            got, xw = set(), 0
            for si, pi_ in pairs:
                tb, d, cmp = seq[pi_]
                h0 = float(la_time(fit, tb)) + max(trim_ms * 1e-3, g)
                h1 = (float(la_time(fit, seq[pi_ + 1][0])) if pi_ + 1 < len(seq) else t_end_la) - g
                ka = max(int(np.ceil((h0 - t[0]) / T - 1e-9)), 0)
                kb = min(int(np.floor((h1 - t[0]) / T + 1e-9)), len(x))
                if kb <= ka:
                    continue
                hp0, hp1 = t[0] + ka * T, t[0] + kb * T
                rs = {gp: rise[gp][(rise[gp] >= hp0) & (rise[gp] <= hp1)] for gp in (gr, gl)}
                gc = max((gr, gl), key=lambda gp: len(rs[gp]))
                if len(rs[gc]) >= 2:               # [v3, S6G-10] one value per PWM period of the chopping pin
                    pv = {gp: high_fraction(t, ch[gp], rs[gc]) for gp in (gr, gl)}
                else:                               # not chopping (0, ±1): windows of one period
                    pv = {gp: hf[gp][ka:kb] for gp in (gr, gl)}
                v = pv[gl] - pv[gr]
                nan = np.isnan(v)
                nx = int(np.isnan(x[ka:kb]).sum())     # X counted on the window grid (the periods may skip it)
                xw += nx
                if nan.all():
                    continue
                n_hold_windows += int((~nan).sum())
                dw = float(np.max(np.abs(v[~nan] - d)))
                dm = abs(float(np.mean(v[~nan])) - d)
                pins = {}
                for gp in (gr, gl):
                    hm = float(np.nanmean(pv[gp]))
                    pins[gp] = hm
                    dev_pin = max(dev_pin, abs(hm - cmp[gp] / 1000.0))
                    if abs(hm - cmp[gp] / 1000.0) > match_tol:
                        reasons.append(f'{name} GPIO{gp}: mức cao {hm:.4f}, compare {cmp[gp]}/1000 (lệch đường)')
                        wheels[name]['align'] = 'lech_duong'
                dev_mean, dev_win = max(dev_mean, dm), max(dev_win, dw)
                for lv in Z11_LEVELS:
                    if abs(d - lv) < 1e-9:
                        got.add(lv)
                rows.append(dict(wheel=name, idx=pi_, t_esp_before_us=tb, duty_ref=round(d, 6),
                                 t_hold_start_s=round(t[0] + ka * T, 9), t_hold_end_s=round(t[0] + kb * T, 9),
                                 n_windows=int((~nan).sum()), x_windows=nx,
                                 duty_la=round(float(np.mean(v[~nan])), 6), dev_mean=round(dm, 6),
                                 dev_window_max=round(dw, 6),
                                 **{f'hf_gpio{gr}': round(pins[gr], 6), f'hf_gpio{gl}': round(pins[gl], 6)}))
            x_windows += xw
            miss = [lv for lv in Z11_LEVELS if lv not in got]
            wheels[name].update(z11_levels_missing=miss, x_windows_in_holds=xw)
            if miss:
                missing.append(f'{name}: thiếu mức Z11 {miss}')
            if xw:
                missing.append(f'{name}: {xw} chu kỳ X (không có dữ liệu) trong khoảng giữ mức: chưa quan sát đủ (S6G-12)')
        if n_hold_windows == 0:
            missing.append('không có chu kỳ nào trong các khoảng giữ mức')
    elif fit is not None:
        missing.append('không có #run_end: không dựng được khoảng giữ mức cuối')
    code = 1 if reasons else (3 if (cond or missing) else 0)
    quant = 2.0 * t_s / T
    summ = dict(t_s=t_s, t_s_source=ts_src, t_s_grid_ambiguous=ts_amb, sample_rate_hz=1.0 / t_s, pwm_period_s=T, pwm_period_intervals=n_iv,
                pwm_period_gpio=g_T, pwm_period_by_gpio={int(g): p for g, (p, n) in per.items()},
                quant_term=quant, dev_window_max=dev_win, dev_mean_max=dev_mean, dev_pin_max=dev_pin,
                u_duty=quant + dev_win if code == 0 else None, u_duty_mean=quant + dev_mean,
                u_rule='u_duty = 2·t_s/T_PWM + max trên mọi chu kỳ trọn của các khoảng giữ mức từ dòng P đã đồng bộ '
                       '|duty_LA − duty_ref| (Z11, S6G-10)',
                hold_windows=n_hold_windows, x_windows_in_holds=x_windows, time_axis=fit, probe_at=probe_at,
                wheels=wheels, cond=cond, reasons=reasons, missing=missing, exit_code=code,
                why='khong_du_dieu_kien' if cond else 'thieu_bang_chung')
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
        marks = {}
        P, _, _ = t6.read_events(a.esp32_events, marks=marks, run=a.run)     # S6G-13: always pick the run
        summ, rows = analyse(t, ch, P, rate_hz=a.sample_rate_hz, pwm_hz=a.pwm_hz, min_plateau_s=a.min_plateau_s,
                             trim_ms=a.trim_ms, match_tol=a.match_tol, time_tol_ms=a.time_tol_ms,
                             probe_at=a.probe_at, run_marks=marks)
    except stm.RunProblem as ex:
        return stm.report_run_problem(ex)
    except (ValueError, OSError, KeyError) as ex:
        print(f'LỖI: {ex}', file=sys.stderr)
        return 2                                         # [v2, S6G-13] CB1: no #ket_qua line
    summ.update(csv=os.path.abspath(a.csv), esp32_events=os.path.abspath(a.esp32_events), run=a.run)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'la_duty.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1)
    with open(os.path.join(a.out, 'la_levels.csv'), 'w', newline='', encoding='utf-8') as f:
        if rows:
            wr = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            wr.writeheader()
            wr.writerows(rows)
    for r in summ['cond'] + summ['reasons'] + summ['missing']:
        print('  ' + r)
    print(f't_s = {summ["t_s"] * 1e9:.3f} ns ({summ["t_s_source"]}), T_PWM = {summ["pwm_period_s"] * 1e6:.4f} µs')
    if summ['t_s_grid_ambiguous']:
        print(f'! mọi mốc cũng nằm trên lưới {", ".join(f"{r:g}" for r in summ["t_s_grid_ambiguous"])} S/s: dùng '
              f'--sample-rate-hz đã ghi lúc thu; đối chiếu với tốc độ Logic 2 trong meta.yaml (S6K5-06)')
    if summ['u_duty'] is not None:
        print(f'u_duty = {summ["u_duty"]:.6f}  (s06_t6_check.py --u-duty {summ["u_duty"]:.6f})')
    return stm.report_result(summ['exit_code'], [summ['why']])


if __name__ == '__main__':
    raise SystemExit(main())
