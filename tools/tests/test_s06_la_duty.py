"""tools/s06_la_duty.py (S06 Z11: Logic 2 CSV of the 8 PWM lines ESP32 -> H7, u_duty for T6).

Written by Claude (CODE_S06, 29/11/2026). There is no real Logic 2 export in 05_DATA yet, so every input here
is BUILT: `data/logic2_digital_mau_dung.csv` is a hand-made sample in the documented Logic 2 digital format
(Time [s] header, one row per change, X = no data, last row repeated), and the T6 run is synthesised: the
s06_load T6 level list (shorter holds), compares by GPIO as AGV motor.c writes them, 20 kHz PWM on an ESP32
clock 20 ppm fast, edges sampled on a 24 MS/s grid and printed with 9 decimals.
Run: python -m pytest tools/tests/test_s06_la_duty.py"""
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5'), os.path.dirname(__file__)]
import s06_la_duty as la  # noqa: E402
import s06_t6_check as t6  # noqa: E402
from test_s06_t6_check import STEPS, motor_set_info  # noqa: E402

DATA = os.path.join(os.path.dirname(__file__), 'data', 'logic2_digital_mau_dung.csv')
HOLD_S = 0.03                      # per level (s06_load holds 1 s; shorter here to keep the CSV small)
RATE = 24e6
GPIOS = sorted({g for w in t6.WIRING for g, _ in t6.WIRING[w]})
ARGS = ['--min-plateau-s', '0.01', '--trim-ms', '1']


def test_sample_csv_format():
    t, ch = la.read_logic2(DATA, la.parse_map(','.join(f'Channel {i}={g}' for i, g in enumerate(GPIOS))))
    assert len(t) == 8 and t[1] == pytest.approx(12.5e-6)
    assert set(ch) == set(GPIOS)
    assert np.isnan(ch[GPIOS[6]][4]) and ch[GPIOS[1]][1] == 0 and ch[GPIOS[0]][0] == 1
    with pytest.raises(ValueError, match='--map'):
        la.read_logic2(DATA)                                   # "Channel 0" is not a GPIO name
    edges = np.arange(0.0, 150e-6, 50e-6)
    hf = la.high_fraction(t, ch[GPIOS[1]], edges)
    assert hf == pytest.approx([0.25, 0.25])                   # 12.5 µs high in each 50 µs
    hx = la.high_fraction(t, ch[GPIOS[6]], np.array([50e-6, 100e-6, 150e-6]))
    assert hx[0] == 1.0 and np.isnan(hx[1])                    # the X window is dropped


def test_names():
    assert la.gpio_of('GPIO46', {}) == 46 and la.gpio_of('46', {}) == 46 and la.gpio_of('rl_rpwm', {}) == 46
    assert la.gpio_of('Channel 3', {}) is None and la.gpio_of('Channel 3', {'Channel 3': 21}) == 21


def build(tmp_path, steps=STEPS, swap=None, start_s=0.0, stop_s=None, header=None, ppm=20e-6, bias=None):
    """Logic 2 CSV and esp32_events.txt of one T6 run. swap = (gpio_a, gpio_b): probe labels exchanged;
    start_s/stop_s cut the capture; bias = (gpio, frac): that pin high `frac` longer each period."""
    T = 50e-6 * (1 - ppm)                                      # ESP32 PWM period seen on the LA clock
    pre, post = 0.05, 0.05
    t_cmd = [pre + i * HOLD_S for i in range(len(steps))]
    t_end = pre + len(steps) * HOLD_S + post
    ev = []
    q = 0
    cmp_t = {g: [(0.0, 1000)] for g in GPIOS}                  # idle: both pins compare 1000 (duty 0)
    for i, st in enumerate(steps):
        for w in range(4):
            if i > 0 and steps[i - 1][w] == st[w]:
                continue
            (g0, c0), (g1, c1) = motor_set_info(w, st[w])
            q += 1
            tb = int(3e6 + t_cmd[i] * 1e6 * (1 + ppm)) + 20 * w
            ev.append(f'{int(t_cmd[i] * 1e6) + 3000}\tP,{q},{tb},{tb + 15},{w},{st[w]},{g0},{c0},{g1},{c1}')
            cmp_t[g0].append((t_cmd[i], c0))
            cmp_t[g1].append((t_cmd[i], c1))
    k = np.arange(int(t_end / T))
    p0 = k * T                                                 # period starts (compare updates on the zero)
    trans_t, trans_g, trans_v = [], [], []
    for g in GPIOS:
        times = np.array([c[0] for c in cmp_t[g]])
        vals = np.array([c[1] for c in cmp_t[g]])
        c = vals[np.searchsorted(times, p0, side='right') - 1] / 1000.0
        if bias and bias[0] == g:
            c = np.where((c > 0) & (c < 1), np.minimum(c + bias[1], 1.0), c)
        hi_end = p0 + c * T
        for tt, vv, keep in ((p0, 1, c > 0), (hi_end, 0, c < 1)):
            trans_t.append(tt[keep])
            trans_g.append(np.full(keep.sum(), g))
            trans_v.append(np.full(keep.sum(), vv))
    tt = np.concatenate(trans_t)
    gg = np.concatenate(trans_g)
    vv = np.concatenate(trans_v)
    tt = np.ceil(tt * RATE - 1e-6) / RATE                      # the LA sees an edge at the next sample
    o = np.lexsort((vv, tt))
    tt, gg, vv = tt[o], gg[o], vv[o]
    lo, hi_t = start_s, (stop_s if stop_s is not None else t_end)
    times = np.unique(np.concatenate([[lo], tt[(tt > lo) & (tt < hi_t)], [hi_t]]))
    cols = {}
    for g in GPIOS:
        m = gg == g
        tg, vg = tt[m], vv[m]
        idx = np.searchsorted(tg, times, side='right') - 1
        st = np.where(idx >= 0, vg[np.maximum(idx, 0)], 0)
        cols[g] = st
    names = dict(zip(GPIOS, GPIOS))
    if swap:
        names[swap[0]], names[swap[1]] = swap[1], swap[0]
    hdr = header or (lambda g: f'GPIO{names[g]}')
    csv_path = os.path.join(tmp_path, 'la.csv')
    with open(csv_path, 'w', newline='') as f:
        f.write('Time [s],' + ','.join(hdr(g) for g in GPIOS) + '\n')
        block = np.column_stack([times] + [cols[g] for g in GPIOS])
        for r in block:
            f.write(f'{r[0]:.9f},' + ','.join(str(int(x)) for x in r[1:]) + '\n')
        f.write(f'{times[-1]:.9f},' + ','.join(str(int(cols[g][-1])) for g in GPIOS) + '\n')
    ev_path = os.path.join(tmp_path, 'esp32_events.txt')
    with open(ev_path, 'w') as f:
        f.write('\n'.join(ev) + '\n')
    return csv_path, ev_path


def run(tmp_path, *extra, **kw):
    csv_path, ev_path = build(tmp_path, **kw)
    out = os.path.join(tmp_path, 'out')
    code = la.main([csv_path, '--esp32-events', ev_path, '--out', out, *ARGS, *extra])
    import json
    with open(os.path.join(out, 'la_duty.json'), encoding='utf-8') as f:
        return code, json.load(f)


@pytest.fixture(scope='module')
def clean(tmp_path_factory):
    tmp = tmp_path_factory.mktemp('clean')
    return run(tmp)


def test_clean_run(clean):
    code, s = clean
    assert code == 0, s['reasons']
    assert s['t_s_source'] == 'suy_tu_du_lieu' and s['sample_rate_hz'] == pytest.approx(RATE)
    assert s['pwm_period_s'] == pytest.approx(50e-6 * (1 - 20e-6), rel=1e-6)
    quant = 2 / RATE / 50e-6
    assert s['quant_term'] == pytest.approx(quant, rel=1e-4)
    # edges land on the next LA sample: the high time of a chopping pin is off by < 1 sample per period
    assert 0 < s['dev_mean_max'] < 1 / RATE / 50e-6
    assert s['u_duty'] == pytest.approx(s['quant_term'] + s['dev_mean_max'])
    assert all(v['align'] == 'ok' and not v['z11_levels_missing'] for v in s['wheels'].values())


def test_given_rate_checked(tmp_path):
    code, s = run(tmp_path, '--sample-rate-hz', '24e6')
    assert code == 0 and s['t_s_source'] == 'sample_rate_hz'
    csv_path, ev_path = os.path.join(tmp_path, 'la.csv'), os.path.join(tmp_path, 'esp32_events.txt')
    assert la.main([csv_path, '--esp32-events', ev_path, '--out', str(tmp_path / 'o2'), *ARGS,
                    '--sample-rate-hz', '25e6']) == 2       # times are not on a 40 ns grid


def test_probe_swap_inside_wheel(tmp_path):
    code, s = run(tmp_path, swap=(3, 8))                     # FL's two lines labelled the other way round
    assert code == 1 and s['wheels']['FL']['align'] != 'ok' and s['u_duty'] is None


def test_probe_swap_across_wheels(tmp_path):
    code, s = run(tmp_path, swap=(46, 47))                   # RL_RPWM (GPIO46) and RR's GPIO47 exchanged
    assert code == 1
    assert s['wheels']['RL']['align'] != 'ok' and s['wheels']['RR']['align'] != 'ok'
    assert s['wheels']['FL']['align'] == 'ok'


def test_one_line_drives_high_longer(tmp_path):
    # GPIO46 high 2 % longer each period: RL's levels no longer match its P lines -> mapping fault, mã 1
    code, s = run(tmp_path, bias=(46, 0.02))
    assert code == 1 and s['wheels']['RL']['align'] == 'khong_ghep'
    assert all(s['wheels'][w]['align'] == 'ok' for w in ('FL', 'FR', 'RR'))


def test_small_bias_goes_into_u(tmp_path, clean):
    code, s = run(tmp_path, bias=(46, 0.002))
    assert code == 0
    assert s['dev_mean_max'] == pytest.approx(0.002, abs=1e-4)
    assert s['u_duty'] > clean[1]['u_duty'] + 0.0018


def test_capture_cut(tmp_path):
    code, s = run(tmp_path, start_s=0.05 + 5.5 * HOLD_S)     # Liam started Logic 2 late
    assert code == 3
    assert all(v['align'] == 'cat_ngan' for v in s['wheels'].values())


def test_level_missing(tmp_path):
    steps = [st for st in STEPS if 970 not in st and -970 not in st]
    code, s = run(tmp_path, steps=steps)
    assert code == 3 and s['wheels']['FL']['z11_levels_missing'] == [0.97, -0.97]


def test_channel_map(tmp_path):
    names = {g: f'Channel {i}' for i, g in enumerate(GPIOS)}
    csv_path, ev_path = build(tmp_path, header=lambda g: names[g])
    out = str(tmp_path / 'o')
    assert la.main([csv_path, '--esp32-events', ev_path, '--out', out, *ARGS]) == 2
    mp = ','.join(f'{names[g]}={g}' for g in GPIOS)
    assert la.main([csv_path, '--esp32-events', ev_path, '--out', out, *ARGS, '--map', mp]) == 0
