#!/usr/bin/env python3
"""
s06_z15_exti4.py — S06 v3.6 Z15 (1), "Trễ vào ISR EXTI4" (spec dòng 131): từ CSV Logic 2 có cạnh CS của SPI4 (NSS,
PE4, chân host ESP32 kéo) và chân debug PG12 của H7 (đảo mức một lần ở mỗi cạnh lên CS bình thường, ngay sau lúc lấy
CYCCNT, hil `feat/s06-z15-exti4`), ghép mỗi cạnh lên CS với cạnh PG12 đầu tiên sau nó trong 1 ms, báo phân bố trễ
và **cận thực nghiệm** = trễ lớn nhất quan sát + 2·t_s.

Written by Claude (CODE_S06, 29/11/2026).

Đầu vào: CSV "Export Raw Data" kênh số của Logic 2 (`Time [s],<tên kênh>,…`, một dòng mỗi lần đổi mức, 0/1/X;
cùng định dạng `tools/s06_la_duty.py` đọc). Tên kênh của CS và PG12: `--cs`, `--pin` (mặc định `CS`, `PG12`).
Chụp dưới khối tải nặng (spec), N ≥ 10 000 cặp.

Spec: cạnh không ghép được hoặc xung thừa thì đếm, báo, so với `_n_missed_edge`; còn chênh thì lặp lại sau khi tìm
nguyên nhân. H7 không đảo PG12 ở các nhánh lỡ cạnh, nên số cạnh lên CS không ghép được phải bằng số lỡ cạnh của H7
trong lúc chụp (`--missed-edge-delta`, hiệu `missed=` của dòng thống kê BNO H7 đầu và cuối lần chụp, `main.c` 383).

  * t_s: `--sample-rate-hz` (kiểm mọi mốc nằm trên lưới), không có thì suy từ dữ liệu như s06_la_duty.py (lưới
    thô nhất trong các tốc độ thường dùng: suy sai chỉ ra t_s lớn hơn thật, cận rộng hơn).
  * Cạnh lên CS trong 1 ms cuối lần chụp: không chấm (`cut_end`).
  * Mỗi cạnh PG12 dùng cho một cạnh CS; cạnh PG12 không gắn với cạnh CS nào là xung thừa.

Mã thoát: 0 N ≥ `--min-n`, không xung thừa, số không ghép được = `--missed-edge-delta`; 1 có xung thừa hoặc chênh
số lỡ cạnh; 3 N nhỏ hơn `--min-n` hoặc thiếu `--missed-edge-delta`; 2 lỗi đầu vào.

Usage:
  python tools/s06_z15_exti4.py la_z15.csv --out cham/Z15 --missed-edge-delta 0 [--cs CS --pin PG12]
         [--sample-rate-hz 24e6] [--t-from S --t-to S]
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

import numpy as np
import pandas as pd

MATCH_S = 1e-3                  # spec: xung debug đầu tiên sau cạnh lên CS trong 1 ms
MIN_N = 10_000                  # spec: N ≥ 10 000
RATES_HZ = (500e6, 250e6, 125e6, 100e6, 50e6, 25e6, 24e6, 20e6, 16e6, 12.5e6, 12e6, 10e6, 8e6, 6.25e6,
            6e6, 5e6, 4e6, 3.125e6, 2e6, 1.5625e6, 1e6, 500e3, 250e3)
GRID_TOL_S = 0.6e-9             # Logic 2 in thời gian 9 chữ số thập phân


def read_channels(path, names):
    df = pd.read_csv(path, na_values=['X', 'x'], keep_default_na=False, skipinitialspace=True)
    cols = [str(c).strip() for c in df.columns]
    df.columns = cols
    if not cols or not cols[0].startswith('Time'):
        raise ValueError(f'{path}: cột đầu phải là "Time [s]" (Logic 2 digital export)')
    t = pd.to_numeric(df[cols[0]], errors='raise').to_numpy(dtype=float)
    if len(t) < 2 or np.any(np.diff(t) < 0):
        raise ValueError(f'{path}: thời gian phải tăng dần, ít nhất hai dòng')
    out = {}
    for n in names:
        if n not in df.columns:
            raise ValueError(f'{path}: không có kênh "{n}" (có {cols[1:]})')
        v = pd.to_numeric(df[n], errors='coerce').to_numpy(dtype=float)
        bad = ~(np.isnan(v) | (v == 0) | (v == 1)) | (np.isnan(v) & df[n].notna().to_numpy())
        if bad.any():
            raise ValueError(f'{path}: kênh "{n}" có giá trị khác 0/1/X')
        out[n] = v
    return t, out


def sample_period(t, rate_hz=None):
    d = t - t[0]
    if len(d) > 200_000:
        d = d[np.linspace(0, len(d) - 1, 200_000).astype(int)]

    def on_grid(ts):
        return float(np.max(np.abs(d - np.round(d / ts) * ts))) <= GRID_TOL_S

    if rate_hz:
        if not on_grid(1.0 / rate_hz):
            raise ValueError(f'mốc thời gian không nằm trên lưới {rate_hz:g} S/s: kiểm --sample-rate-hz')
        return 1.0 / rate_hz, 'sample_rate_hz'
    for r in sorted(RATES_HZ):
        if on_grid(1.0 / r):
            return 1.0 / r, 'suy_tu_du_lieu'
    raise ValueError('không suy được tốc độ lấy mẫu từ dữ liệu: cho --sample-rate-hz')


def edges(t, v, rising_only):
    """Times where the level changes between two known samples (X on either side: not an edge)."""
    a, b = v[:-1], v[1:]
    ok = ~np.isnan(a) & ~np.isnan(b) & (a != b)
    if rising_only:
        ok &= (b == 1)
    return t[1:][ok]


def match(cs_up, pin, t_end, window=MATCH_S):
    """Greedy in time order: each CS rise takes the first unused PG12 edge in [t_cs, t_cs + window]."""
    lat, unmatched, cut = [], [], 0
    cut_from = t_end
    j = 0
    used = np.zeros(len(pin), dtype=bool)
    for tc in cs_up:
        if tc + window > t_end:
            cut += 1
            cut_from = min(cut_from, tc)
            continue
        while j < len(pin) and (pin[j] < tc or used[j]):
            j += 1
        if j < len(pin) and pin[j] - tc <= window:
            used[j] = True
            lat.append(pin[j] - tc)
            j += 1
        else:
            unmatched.append(tc)
    # PG12 edges at or after the first CS rise not scored (last 1 ms) may belong to it: not counted as extra
    extra = [float(x) for x, u in zip(pin, used) if not u and x < cut_from]
    return np.array(lat), unmatched, extra, cut


def analyse(t, ch, cs, pin, rate_hz=None, t_from=None, t_to=None, missed_delta=None, min_n=MIN_N):
    t_s, src = sample_period(t, rate_hz)
    lo = t[0] if t_from is None else max(t[0], t_from)
    hi = t[-1] if t_to is None else min(t[-1], t_to)
    cs_up = edges(t, ch[cs], True)
    pe = edges(t, ch[pin], False)
    cs_up = cs_up[(cs_up >= lo) & (cs_up <= hi)]
    pe_in = pe[(pe >= lo) & (pe <= hi)]
    lat, unmatched, extra, cut = match(cs_up, pe_in, hi)
    # a PG12 edge before the first scored CS rise belongs to a rise before the window: not an extra pulse
    if len(cs_up):
        extra = [x for x in extra if x >= cs_up[0]]
    n = len(lat)
    reasons, missing = [], []
    if extra:
        reasons.append(f'{len(extra)} cạnh PG12 thừa (không sau cạnh lên CS nào trong 1 ms)')
    if missed_delta is None:
        missing.append('thiếu --missed-edge-delta (số lỡ cạnh H7 trong lúc chụp): không so được')
    elif len(unmatched) != missed_delta:
        reasons.append(f'{len(unmatched)} cạnh lên CS không ghép được, H7 đếm {missed_delta} lỡ cạnh')
    if n < min_n:
        missing.append(f'N = {n} cặp < {min_n}')
    code = 1 if reasons else (3 if missing else 0)
    summ = dict(t_s=t_s, t_s_source=src, sample_rate_hz=1.0 / t_s, window_s=[float(lo), float(hi)],
                cs_rises=int(len(cs_up)), pin_edges=int(len(pe_in)), n_pairs=n, unmatched=len(unmatched),
                cut_end=cut, extra=len(extra), missed_edge_delta=missed_delta,
                latency_us=dict(min=float(lat.min() * 1e6), median=float(np.median(lat) * 1e6),
                                p99=float(np.percentile(lat, 99) * 1e6), max=float(lat.max() * 1e6)) if n else None,
                bound_us=float(lat.max() * 1e6 + 2e6 * t_s) if n else None,
                bound_rule='cận thực nghiệm = trễ lớn nhất quan sát + 2·t_s (spec Z15 (1))',
                unmatched_t_s=[float(x) for x in unmatched[:50]], extra_t_s=extra[:50],
                reasons=reasons, missing=missing, exit_code=code)
    return summ, lat


def main(argv=None):
    ap = argparse.ArgumentParser(description='S06 Z15 (1): EXTI4 latency from a Logic 2 CSV (CS of SPI4, PG12)')
    ap.add_argument('csv')
    ap.add_argument('--out', required=True)
    ap.add_argument('--cs', default='CS')
    ap.add_argument('--pin', default='PG12')
    ap.add_argument('--sample-rate-hz', type=float, default=None)
    ap.add_argument('--t-from', type=float, default=None, help='đầu khoảng chấm, giây trên đồng hồ Logic 2')
    ap.add_argument('--t-to', type=float, default=None)
    ap.add_argument('--missed-edge-delta', type=int, default=None)
    ap.add_argument('--min-n', type=int, default=MIN_N)
    a = ap.parse_args(argv)
    try:
        t, ch = read_channels(a.csv, [a.cs, a.pin])
        summ, lat = analyse(t, ch, a.cs, a.pin, a.sample_rate_hz, a.t_from, a.t_to, a.missed_edge_delta, a.min_n)
    except (ValueError, OSError, KeyError) as ex:
        print(f'LỖI: {ex}', file=sys.stderr)
        return 2
    summ['csv'] = os.path.abspath(a.csv)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'z15_exti4.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1)
    with open(os.path.join(a.out, 'z15_latency.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['idx', 'latency_us'])
        for i, x in enumerate(lat):
            w.writerow([i, f'{x * 1e6:.4f}'])
    for r in summ['reasons'] + summ['missing']:
        print('  ' + r)
    if summ['latency_us']:
        L = summ['latency_us']
        print(f"N = {summ['n_pairs']}, trễ µs min {L['min']:.3f} trung vị {L['median']:.3f} p99 {L['p99']:.3f} "
              f"max {L['max']:.3f}; cận = {summ['bound_us']:.3f} µs (t_s {summ['t_s'] * 1e9:.2f} ns)")
    print(f"mã {summ['exit_code']}")
    return summ['exit_code']


if __name__ == '__main__':
    raise SystemExit(main())
