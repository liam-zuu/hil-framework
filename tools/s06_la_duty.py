#!/usr/bin/env python3
"""
s06_la_duty.py — Z11 của spec S06 v3.6 (T6): đọc CSV xuất từ Saleae Logic 2 trên 8 đường PWM ESP32 → H7,
kiểm ánh xạ điện từng đường và tính bất định phía chuẩn `u_duty` cho `s06_t6_check.py --u-duty`.

Written by Claude (CODE_S06, 29/11/2026; phiên CODE `local_54b58787` giao, C7 của hướng dẫn buổi bàn S06 nền).

Đầu vào:
  * CSV "Export Raw Data" kênh số của Logic 2: dòng đầu `Time [s],<tên kênh 1>,<tên kênh 2>,…`; mỗi dòng là
    một thời điểm có ít nhất một kênh đổi mức (không phải mọi mẫu); giá trị 0, 1, hoặc X (không có dữ liệu);
    hai dòng cuối có thể không đổi mức (Logic 2 luôn ghi một dòng ở mẫu cuối). Nguồn định dạng: trang Saleae
    "Binary and CSV Export Formats (2025 Update)" và "Exporting Data" (đọc 29/11/2026). Chưa có file xuất
    thật trong `05_DATA`: test dùng mẫu dựng theo tài liệu (`tools/tests/data/logic2_digital_mau_dung.csv`).
  * `esp32_events.txt` của chính lượt T6 (s06_logger.py, env `s06_load` hồ sơ `t6`): dòng P mỗi lần ghi
    compare, theo tên GPIO (đọc bằng `s06_t6_check.read_events`).
  * Tên kênh → GPIO: tự nhận `GPIO<n>`, `<n>` hoặc tên chân của AGV motor.h (`FL_LPWM` …); tên khác
    (vd `Channel 0`) thì phải có `--map "Channel 0=3,Channel 1=8,…"`.

Cách tính:
  * Tỉ lệ mức cao mỗi chân trên các cửa sổ dài đúng một chu kỳ PWM (chu kỳ đo từ dữ liệu: trung bình khoảng
    cách hai sườn lên liên tiếp quanh 1/`--pwm-hz`); cửa sổ chạm X bị loại. duty của bánh = mức cao ở GPIO nối
    vào LPWM của H7 − mức cao ở GPIO nối vào RPWM của H7 (`s06_t6_check.WIRING`, spec Z11), cùng công thức
    với `duty_ref`.
  * Mỗi bánh chia thành các đoạn giữ mức (đoạn ≥ `--min-plateau-s`, bỏ `--trim-ms` hai đầu). Dãy mức của
    Logic 2 phải chứa trọn dãy duty_ref của dòng P (bỏ lặp liền nhau) như một dãy con liên tiếp, từng cặp lệch
    ≤ `--match-tol`; không có, hoặc có nhiều cách ghép → lỗi ánh xạ (mã 1). Mỗi chân cũng so với compare/1000
    của chính GPIO đó (kiểm từng đường; GPIO46 có dòng ra riêng, motor.c 88–90).
  * u_duty = 2·t_s/T_PWM + sai lệch lớn nhất quan sát được (spec Z11). t_s: `--sample-rate-hz` nếu có (kiểm
    mọi mốc thời gian nằm trên lưới t_s), không có thì suy từ dữ liệu: lưới thô nhất trong các tốc độ thường
    dùng mà mọi mốc nằm trên (suy sai chỉ có thể ra t_s lớn hơn thật, tức u lớn hơn: phía chặt).
    **Diễn giải của CODE [ĐỀ XUẤT, THESIS xác nhận khi khóa]:** "sai lệch quan sát được" lấy theo trung bình
    từng đoạn giữ mức (|duty_LA − duty_ref| lớn nhất trên mọi bánh, mọi mức); lượng tử từng chu kỳ đã nằm
    trong số hạng 2·t_s/T_PWM. Số theo cửa sổ một chu kỳ (`dev_window_max`) cũng ghi, để chọn lại nếu cần.
  * Đủ mức Z11: mỗi bánh phải có các mức 0; ±0,03; ±0,5; ±0,97; ±1 trong phần đã ghép; thiếu → mã 3.

Giới hạn: Logic 2 nghe ở phía ESP32 thì chỉ kiểm nhãn đầu dò và mức ra của ESP32, không kiểm dây tới đúng chân
H7 (phần đó T6 kiểm qua MISO và W15).

Usage:
  python tools/s06_la_duty.py la_T6.csv --esp32-events esp32_events.txt --out cham/Z11 [--run N]
         [--map "Channel 0=3,…"] [--sample-rate-hz 24e6] [--pwm-hz 20000]
Mã thoát: 0 ánh xạ đúng, đủ mức, có u_duty; 1 lệch ánh xạ; 3 thiếu mức hay Logic 2 không phủ cả lượt;
2 lỗi đầu vào.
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
import s06_t6_check as t6  # noqa: E402

# AGV motor.h names -> GPIO (s06_t6_check test MOTOR_CFG: FL {FL_LPWM 3, FL_RPWM 8}, …; spec: GPIO46 = RL_RPWM)
PIN_NAMES = {'FL_LPWM': 3, 'FL_RPWM': 8, 'FR_LPWM': 41, 'FR_RPWM': 40,
             'RL_LPWM': 9, 'RL_RPWM': 46, 'RR_LPWM': 21, 'RR_RPWM': 47}
Z11_LEVELS = (0.0, 0.03, -0.03, 0.5, -0.5, 0.97, -0.97, 1.0, -1.0)   # spec Z11, each direction
# Logic 2 sample rates in common use (Logic 8 / Pro 8 / Pro 16 and older units; the spec example is 24 MS/s)
RATES_HZ = (500e6, 250e6, 125e6, 100e6, 50e6, 25e6, 24e6, 20e6, 16e6, 12.5e6, 12e6, 10e6, 8e6, 6.25e6,
            6e6, 5e6, 4e6, 3.125e6, 2e6, 1.5625e6, 1e6, 500e3, 250e3)
PRINT_RES_S = 1e-9            # Logic 2 prints time with 9 decimals
GRID_TOL_S = 0.6e-9           # half the print step + float slack


def gpio_of(name, mapping):
    if name in mapping:
        return mapping[name]
    s = name.strip()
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
    if not cols or not str(cols[0]).strip().startswith('Time'):
        raise ValueError(f'{path}: cột đầu phải là "Time [s]" (Logic 2 digital export), có {cols[:1]}')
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


def sample_period(t, rate_hz=None):
    """(t_s, source). Every time stamp minus the first must sit on the t_s grid (print step 1 ns)."""
    d = t - t[0]
    if len(d) > 200_000:
        d = d[np.linspace(0, len(d) - 1, 200_000).astype(int)]

    def on_grid(ts):
        return float(np.max(np.abs(d - np.round(d / ts) * ts))) <= GRID_TOL_S

    if rate_hz:
        ts = 1.0 / rate_hz
        if not on_grid(ts):
            raise ValueError(f'mốc thời gian không nằm trên lưới {rate_hz:g} S/s: kiểm --sample-rate-hz')
        return ts, 'sample_rate_hz'
    for r in sorted(RATES_HZ):
        if on_grid(1.0 / r):
            return 1.0 / r, 'suy_tu_du_lieu'
    raise ValueError('không suy được tốc độ lấy mẫu từ dữ liệu: cho --sample-rate-hz')


def pwm_period(t, ch, pwm_hz):
    """Mean rising-edge interval of the channel with the most edges, using intervals within 10 % of
    1/pwm_hz (a level hold without edges or an X gap is skipped)."""
    nominal, best = 1.0 / pwm_hz, None
    for g, s in ch.items():
        up = t[1:][(s[:-1] == 0) & (s[1:] == 1)]
        iv = np.diff(up)
        iv = iv[np.abs(iv - nominal) <= 0.1 * nominal]
        if len(iv) and (best is None or len(iv) > best[1]):
            best = (float(np.mean(iv)), len(iv), g)
    if best is None:
        return nominal, 0, None
    return best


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


def plateaus(x, t0, w, min_len, trim, jump):
    """Runs of windows that hold one level: split where the window value jumps by > jump or is NaN; keep
    runs >= min_len windows, drop `trim` windows each end; merge neighbours whose means differ < jump."""
    n = len(x)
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
        seg = dict(i0=int(a), i1=int(b), t0=t0 + a * w, t1=t0 + b * w, mean=float(np.mean(core)), core=(a + trim, b - trim))
        if out and abs(out[-1]['mean'] - seg['mean']) < jump:
            prev = out[-1]
            a0, b0 = prev['core'][0], seg['core'][1]
            prev.update(i1=seg['i1'], t1=seg['t1'], core=(a0, b0), mean=float(np.nanmean(x[a0:b0])))
        else:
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


def analyse(t, ch, P, *, rate_hz=None, pwm_hz=20000.0, min_plateau_s=0.1, trim_ms=1.0, match_tol=0.01,
            wiring=t6.WIRING):
    t_s, ts_src = sample_period(t, rate_hz)
    T, n_iv, g_T = pwm_period(t, ch, pwm_hz)
    need = sorted({g for w in wiring for g, _ in wiring[w]})
    missing = [g for g in need if g not in ch]
    if missing:
        raise ValueError(f'CSV thiếu kênh GPIO {missing} (cần đủ 8 đường của bảng nối dây)')
    edges = np.arange(t[0], t[-1], T)
    hf = {g: high_fraction(t, ch[g], edges) for g in need}
    min_len, trim = int(round(min_plateau_s / T)), int(round(trim_ms * 1e-3 / T))
    jump = max(match_tol, 6.0 * t_s / T)
    rows, wheels, reasons = [], {}, []
    dev_mean = dev_win = dev_pin = 0.0
    for w in sorted(wiring):
        (gr, _), (gl, _) = wiring[w]
        x = hf[gl] - hf[gr]
        segs = plateaus(x, t[0], T, min_len, trim, jump)
        seq = p_sequence(P.get(w, []), w)
        name = t6.WHEELS[w]
        info = dict(n_plateau_la=len(segs), n_level_p=len(seq))
        wheels[name] = info
        if not seq:
            reasons.append(f'{name}: không có dòng P')
            info['align'] = 'khong_co_P'
            continue
        means, duties = [s['mean'] for s in segs], [d for _, d, _ in seq]
        ks = align(means, duties, match_tol)
        if len(ks) == 1:
            info['align'] = 'ok'
            pairs = [(segs[ks[0] + i], seq[i]) for i in range(len(seq))]
        else:
            js = align_cut(means, duties, match_tol) if not ks else []
            if len(js) == 1:
                info['align'] = 'cat_ngan'
                reasons.append(f'{name}: Logic 2 không phủ cả lượt (khớp mức {js[0]}…{js[0] + len(segs) - 1} '
                               f'trong {len(seq)} mức của dòng P)')
                pairs = [(segs[i], seq[js[0] + i]) for i in range(len(segs))]
            else:
                info['align'] = 'nhieu_cach' if (ks or js) else 'khong_ghep'
                reasons.append(f'{name}: dãy mức Logic 2 không chứa đúng một lần dãy duty của dòng P ({info["align"]})')
                continue
        got = set()
        for i, (s, (tb, d, cmp)) in enumerate(pairs):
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
            reasons.append(f'{name}: thiếu mức Z11 {miss}')
    mapping_bad = any(v.get('align') in ('khong_ghep', 'nhieu_cach', 'lech_duong') for v in wheels.values())
    levels_missing = any(v.get('z11_levels_missing') for v in wheels.values()) or \
        any(v.get('align') in ('khong_co_P', 'cat_ngan') for v in wheels.values())
    code = 1 if mapping_bad else (3 if levels_missing else 0)
    quant = 2.0 * t_s / T
    summ = dict(t_s=t_s, t_s_source=ts_src, sample_rate_hz=1.0 / t_s, pwm_period_s=T, pwm_period_intervals=n_iv,
                pwm_period_gpio=g_T, quant_term=quant, dev_mean_max=dev_mean, dev_window_max=dev_win,
                dev_pin_max=dev_pin, u_duty=quant + dev_mean if code != 1 else None,
                u_duty_window=quant + dev_win if code != 1 else None,
                u_rule='u_duty = 2·t_s/T_PWM + max|duty_LA(trung bình đoạn) − duty_ref| [ĐỀ XUẤT CODE, Z11]',
                wheels=wheels, reasons=reasons, exit_code=code)
    return summ, rows


def main(argv=None):
    ap = argparse.ArgumentParser(description='S06 Z11: Logic 2 CSV -> mapping check and u_duty for T6')
    ap.add_argument('csv')
    ap.add_argument('--esp32-events', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--run', type=int, default=None)
    ap.add_argument('--map', default='')
    ap.add_argument('--sample-rate-hz', type=float, default=None)
    ap.add_argument('--pwm-hz', type=float, default=1e6 / t6.PWM_PERIOD_US)
    ap.add_argument('--min-plateau-s', type=float, default=0.1)
    ap.add_argument('--trim-ms', type=float, default=1.0)
    ap.add_argument('--match-tol', type=float, default=0.01)
    a = ap.parse_args(argv)
    try:
        t, ch = read_logic2(a.csv, parse_map(a.map))
        P, _, _ = t6.read_events(a.esp32_events, marks={} if a.run is not None else None, run=a.run)
        summ, rows = analyse(t, ch, P, rate_hz=a.sample_rate_hz, pwm_hz=a.pwm_hz, min_plateau_s=a.min_plateau_s,
                             trim_ms=a.trim_ms, match_tol=a.match_tol)
    except (ValueError, OSError, KeyError) as ex:
        print(f'LỖI: {ex}', file=sys.stderr)
        return 2
    summ.update(csv=os.path.abspath(a.csv), esp32_events=os.path.abspath(a.esp32_events), run=a.run)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'la_duty.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1)
    with open(os.path.join(a.out, 'la_levels.csv'), 'w', newline='', encoding='utf-8') as f:
        if rows:
            wr = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            wr.writeheader()
            wr.writerows(rows)
    for r in summ['reasons']:
        print('  ' + r)
    print(f't_s = {summ["t_s"] * 1e9:.3f} ns ({summ["t_s_source"]}), T_PWM = {summ["pwm_period_s"] * 1e6:.4f} µs')
    if summ['u_duty'] is not None:
        print(f'u_duty = {summ["u_duty"]:.6f}  (s06_t6_check.py --u-duty {summ["u_duty"]:.6f})')
    print(f'mã {summ["exit_code"]}')
    return summ['exit_code']


if __name__ == '__main__':
    raise SystemExit(main())
