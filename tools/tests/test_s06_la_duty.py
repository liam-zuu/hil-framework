"""tools/s06_la_duty.py (S06 Z11: Logic 2 CSV of the 8 PWM lines ESP32 -> H7, u_duty for T6).

Written by Claude (CODE_S06, 29/11/2026). There is no real Logic 2 export in 05_DATA yet, so every input here
is BUILT: `data/logic2_digital_mau_dung.csv` is a hand-made sample in the documented Logic 2 digital format
(Time [s] header, one row per change, X = no data, last row repeated), and the T6 run is synthesised: the
s06_load T6 level list (shorter holds), compares by GPIO as AGV motor.c writes them, 20 kHz PWM on an ESP32
clock 20 ppm fast, edges sampled on a 24 MS/s grid and printed with 9 decimals.
After Codex Sol round 1/2 (S6G-9..S6G-14): phase of the time grid, per-cycle deviation, one time axis, W15, X gaps,
short captures, run choice. After round 2/2 (S6G-9..S6G-14): min-max grid phase (Sol's counterexample), glitch right
after the trim, P lines of another timing (beta 2), a level before the run, X inside a hold (mã 3), run marks
required, mã 2 without #ket_qua; every run has #run_start / #run_end by default. Round 3 (sửa hẹp, Liam 29/11):
one wide period seen from four capture phases, a negative sample rate, a glitch that delays the LA segment beyond the
2 ms step-1 tolerance, X over the start of a level and over a whole W15 level.
Run: python -m pytest tools/tests/test_s06_la_duty.py"""
import json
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
ARGS = ['--min-plateau-s', '0.01', '--trim-ms', '1', '--probe-at', 'h7', '--sample-rate-hz', '24e6']
ARGS_NO_RATE = ARGS[:-2]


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
    assert la.gpio_of('Channel 3', {}) is None and la.gpio_of(' Channel 3', {'Channel 3': 21}) == 21


def build(tmp_path, steps=STEPS, swap=None, start_s=0.0, stop_s=None, header=None, ppm=20e-6, bias=None,
          shift=None, phase=0.0, glitch=None, x_gap=None, runs=(1,), p_time_scale=1.0, pre_level=None):
    """Logic 2 CSV and esp32_events.txt of one T6 run. swap = (gpio_a, gpio_b): probe labels exchanged;
    start_s/stop_s cut the capture; bias = (gpio, frac): that pin high `frac` longer each period; shift = (wheel, s):
    that wheel's waveform late on the LA only; phase: added to every LA time (grid not at 0); glitch = (gpio, t, frac):
    one period near t high `frac` longer; x_gap = (gpio, t0, t1): no data; runs: run ids with #run_start / #run_end
    lines (empty: no marks); p_time_scale: P times scaled (P lines of another timing); pre_level: speed of every wheel
    from the capture start until 30 ms before the first P line (a level left from before the run)."""
    T = 50e-6 * (1 - ppm)                                      # ESP32 PWM period seen on the LA clock
    pre, post = 0.05, 0.05
    t_cmd = [pre + i * HOLD_S for i in range(len(steps))]
    t_end = pre + len(steps) * HOLD_S + post
    ev = [f'1000\t#run_start,run={r},first_data_seq=1,timestamp_us=3000000,qseq=0' for r in (runs or [])]
    q = 0
    cmp_t = {g: [(0.0, 1000)] for g in GPIOS}                  # idle: both pins compare 1000 (duty 0)
    if pre_level is not None:
        for w in range(4):
            for g, c in motor_set_info(w, pre_level):
                cmp_t[g] = [(0.0, c), (pre - 0.03, 1000)]
    for i, st in enumerate(steps):
        for w in range(4):
            if i > 0 and steps[i - 1][w] == st[w]:
                continue
            (g0, c0), (g1, c1) = motor_set_info(w, st[w])
            q += 1
            tb = int(3e6 + t_cmd[i] * p_time_scale * 1e6 * (1 + ppm)) + 20 * w
            run_f = f',{runs[0]}' if runs else ''
            ev.append(f'{int(t_cmd[i] * 1e6) + 3000}\tP,{q},{tb},{tb + 15},{w},{st[w]},{g0},{c0},{g1},{c1}{run_f}')
            dt = shift[1] if shift and shift[0] == w else 0.0
            cmp_t[g0].append((t_cmd[i] + dt, c0))
            cmp_t[g1].append((t_cmd[i] + dt, c1))
    k = np.arange(int(t_end / T))
    p0 = k * T                                                 # period starts (compare updates on the zero)
    trans_t, trans_g, trans_v = [], [], []
    for g in GPIOS:
        times = np.array([c[0] for c in cmp_t[g]])
        vals = np.array([c[1] for c in cmp_t[g]])
        c = vals[np.searchsorted(times, p0, side='right') - 1] / 1000.0
        if bias and bias[0] == g:
            c = np.where((c > 0) & (c < 1), np.minimum(c + bias[1], 1.0), c)
        if glitch and glitch[0] == g:
            j = int(np.searchsorted(p0, glitch[1]))
            c = c.copy()
            c[j] = min(c[j] + glitch[2], 1.0)
        hi_end = p0 + c * T
        for tt, vv, keep in ((p0, 1, c > 0), (hi_end, 0, c < 1)):
            trans_t.append(tt[keep])
            trans_g.append(np.full(keep.sum(), g))
            trans_v.append(np.full(keep.sum(), vv))
    tt = np.concatenate(trans_t)
    gg = np.concatenate(trans_g)
    vv = np.concatenate(trans_v)
    tt = np.ceil((tt + phase) * RATE - 1e-6) / RATE            # the LA sees an edge at the next sample
    o = np.lexsort((vv, tt))
    tt, gg, vv = tt[o], gg[o], vv[o]
    lo = np.ceil((start_s + phase) * RATE - 1e-6) / RATE
    hi_t = np.ceil(((stop_s if stop_s is not None else t_end) + phase) * RATE - 1e-6) / RATE
    times = np.unique(np.concatenate([[lo], tt[(tt > lo) & (tt < hi_t)], [hi_t]]))
    cols = {}
    for g in GPIOS:
        m = gg == g
        tg, vg = tt[m], vv[m]
        idx = np.searchsorted(tg, times, side='right') - 1
        st = np.where(idx >= 0, vg[np.maximum(idx, 0)], 0).astype(int).astype(str).astype(object)
        if x_gap and x_gap[0] == g:
            st[(times >= x_gap[1]) & (times < x_gap[2])] = 'X'
        cols[g] = st
    names = dict(zip(GPIOS, GPIOS))
    if swap:
        names[swap[0]], names[swap[1]] = swap[1], swap[0]
    hdr = header or (lambda g: f'GPIO{names[g]}')
    csv_path = os.path.join(tmp_path, 'la.csv')
    with open(csv_path, 'w', newline='') as f:
        f.write('Time [s],' + ','.join(hdr(g) for g in GPIOS) + '\n')
        for i in range(len(times)):
            f.write(f'{times[i]:.9f},' + ','.join(cols[g][i] for g in GPIOS) + '\n')
        f.write(f'{times[-1]:.9f},' + ','.join(cols[g][-1] for g in GPIOS) + '\n')
    for r in (runs or []):
        ev.append(f'{int(t_end * 1e6) + 3000}\t#run_end,run={r},timestamp_us={int(3e6 + t_end * 1e6 * (1 + ppm))},'
                  f'qseq={q + 1}')
    ev_path = os.path.join(tmp_path, 'esp32_events.txt')
    with open(ev_path, 'w') as f:
        f.write('\n'.join(ev) + '\n')
    return csv_path, ev_path


def run(tmp_path, *extra, args=None, **kw):
    csv_path, ev_path = build(tmp_path, **kw)
    out = os.path.join(tmp_path, 'out')
    code = la.main([csv_path, '--esp32-events', ev_path, '--out', out, *(ARGS if args is None else args), *extra])
    p = os.path.join(out, 'la_duty.json')
    if not os.path.exists(p):
        return code, None
    with open(p, encoding='utf-8') as f:
        return code, json.load(f)


@pytest.fixture(scope='module')
def clean(tmp_path_factory):
    tmp = tmp_path_factory.mktemp('clean')
    return run(tmp)


def test_clean_run(clean):
    code, s = clean
    assert code == 0, s['reasons'] + s['missing']
    assert s['t_s_source'] == 'sample_rate_hz' and s['sample_rate_hz'] == pytest.approx(RATE)
    assert s['pwm_period_s'] == pytest.approx(50e-6 * (1 - 20e-6), rel=1e-6)
    quant = 2 / RATE / 50e-6
    assert s['quant_term'] == pytest.approx(quant, rel=1e-4)
    # S6G-10: u_duty = quantisation term + the largest per-period deviation (edges land on the next sample)
    assert 0 < s['dev_window_max'] <= 2 / RATE / 50e-6 + 1e-9
    assert s['u_duty'] == pytest.approx(s['quant_term'] + s['dev_window_max'])
    assert s['dev_mean_max'] <= s['dev_window_max']
    assert all(v['align'] == 'ok' and not v['z11_levels_missing'] for v in s['wheels'].values())
    assert s['time_axis']['resid_max_ms'] < 0.2 and s['time_axis']['n'] >= 4 * 20


def test_rate_inferred_is_not_enough(tmp_path):
    # S6G-9: without the rate recorded with the run, t_s is only inferred and no u_duty is given
    code, s = run(tmp_path, args=ARGS_NO_RATE)
    assert code == 3 and s['t_s_source'] == 'suy_tu_du_lieu' and s['u_duty'] is None
    csv_path, ev_path = os.path.join(tmp_path, 'la.csv'), os.path.join(tmp_path, 'esp32_events.txt')
    assert la.main([csv_path, '--esp32-events', ev_path, '--out', str(tmp_path / 'o2'), *ARGS_NO_RATE,
                    '--sample-rate-hz', '25e6']) == 2       # times are not on a 40 ns grid


def test_s6k16_rate_typed_too_high_is_reported(tmp_path, capsys):
    # S6K-16: a 24 MS/s capture also sits on the 48 MS/s grid. S6K5-06 (Sol round 5): a real 24 MS/s capture can
    # have every edge on the 12 MS/s grid too, so the lower grid is reported, never refused (the rate written at
    # capture time is the one used)
    code, s = run(tmp_path, args=ARGS_NO_RATE + ['--sample-rate-hz', '48e6'])
    assert code != 2 and s['t_s_source'] == 'sample_rate_hz' and 24e6 in s['t_s_grid_ambiguous']
    assert 'đối chiếu với tốc độ Logic 2' in capsys.readouterr().out
    rng = np.random.default_rng(1)
    t = (np.sort(rng.choice(10**6, 2000, replace=False)) * 2 + 7) / 24e6   # every stamp also on the 12 MS/s grid
    ts, src, amb = la.sample_period(t, 24e6)
    assert ts == pytest.approx(1 / 24e6) and src == 'sample_rate_hz' and amb == [12e6]
    assert la.sample_period(t, 12e6)[2] == []


def test_grid_phase_and_rounding():
    # S6G-9 (Codex): samples 1, 5, 30 at 24 MS/s printed with 9 decimals are 42, 208, 1250 ns
    t = np.array([42e-9, 208e-9, 1250e-9])
    assert la.sample_period(t, 24e6)[0] == pytest.approx(1 / 24e6)
    assert la.grid_residual(t, 1 / 24e6) <= la.GRID_TOL_S


def test_grid_phase_min_max():
    # S6G-9 (round 2, Codex): samples 1, 4, ..., 298, 302 at 24 MS/s printed with 9 decimals: every stamp is within
    # 0.5 ns of the grid, but a circular mean is pulled towards the crowd (0.66 ns) and refused the right rate
    idx = np.array([1] + list(range(4, 299, 3)) + [302])
    t = np.round(idx / 24e6, 9)
    assert la.grid_residual(t, 1 / 24e6) <= 0.5e-9 + 1e-12
    assert la.sample_period(t, 24e6)[0] == pytest.approx(1 / 24e6)


def test_grid_phase_on_run(tmp_path):
    code, s = run(tmp_path, phase=17.3e-9)                    # Logic 2 time origin not on the sample grid
    assert code == 0, s['reasons'] + s['missing']


def test_probe_swap_inside_wheel(tmp_path):
    code, s = run(tmp_path, swap=(3, 8))                     # FL's two lines labelled the other way round
    assert code == 1 and s['wheels']['FL']['align'] != 'ok' and s['u_duty'] is None


def test_probe_swap_across_wheels(tmp_path):
    code, s = run(tmp_path, swap=(46, 47))                   # RL_RPWM (GPIO46) and RR's GPIO47 exchanged
    assert code == 1
    assert s['wheels']['RL']['align'] != 'ok' and s['wheels']['RR']['align'] != 'ok'
    assert s['wheels']['FL']['align'] == 'ok'


def test_one_wheel_late_on_the_la(tmp_path):
    # S6G-11: FL's waveform 10 ms late (its level order still matches its own P lines): the common time axis fails
    code, s = run(tmp_path, shift=(0, 0.010))
    assert code == 1 and any('trục thời gian chung' in r for r in s['reasons']), s['reasons']


def test_w15_required(tmp_path):
    # S6G-11: without the W15 level a swap of two wheels' lines cannot show; not enough evidence
    steps = [st for st in STEPS if len(set(st)) == 1]
    code, s = run(tmp_path, steps=steps)
    assert code == 3 and any('W15' in m for m in s['missing'])
    (tmp_path / 'b').mkdir()
    code, s = run(tmp_path / 'b', steps=steps, swap=(46, 47))
    assert code == 3 and s['u_duty'] is None


def test_one_line_drives_high_longer(tmp_path):
    # GPIO46 high 2 % longer each period: RL's levels no longer match its P lines -> mapping fault, mã 1
    code, s = run(tmp_path, bias=(46, 0.02))
    assert code == 1 and s['wheels']['RL']['align'] == 'khong_ghep'
    assert all(s['wheels'][w]['align'] == 'ok' for w in ('FL', 'FR', 'RR'))


def test_small_bias_goes_into_u(tmp_path, clean):
    code, s = run(tmp_path, bias=(46, 0.002))
    assert code == 0
    assert s['dev_mean_max'] == pytest.approx(0.002, abs=1e-4)
    assert s['u_duty'] > clean[1]['u_duty'] + 0.0015


def test_one_cycle_error_reaches_u(tmp_path):
    # S6G-10 (Codex): one period 0.10 off inside a hold must not vanish in a mean
    t_hold = 0.05 + 7 * HOLD_S + HOLD_S / 2                 # in the hold of STEPS[7] (FL +550 -> GPIO8 chopping)
    code, s = run(tmp_path, glitch=(8, t_hold, 0.10))
    assert code == 0, s['reasons'] + s['missing']
    assert s['dev_window_max'] == pytest.approx(0.10, abs=0.005) and s['u_duty'] > 0.1
    assert s['dev_mean_max'] < 0.01


def test_x_gap_inside_a_hold(tmp_path):
    # S6G-12 (round 2): no data on one line inside a hold: the two parts are one level for the matching (marked), the
    # X periods are not observed -> mã 3 (not a wiring fault, mã 1), no u_duty
    x = la.plateaus(np.array([0.5] * 30 + [np.nan] * 2 + [0.5] * 30), 0.0, 1.0, 10, 1, 0.01)
    assert len(x) == 1 and x[0]['x_bridged']
    assert len(la.plateaus(np.array([0.5] * 30 + [np.nan, 0.2, np.nan] + [0.5] * 30), 0.0, 1.0, 10, 1, 0.01)) == 2
    t_hold = 0.05 + 7 * HOLD_S + HOLD_S / 2
    code, s = run(tmp_path, x_gap=(8, t_hold, t_hold + 0.00025))
    assert code == 3 and s['u_duty'] is None, s['reasons']
    assert s['wheels']['FL']['align'] == 'ok' and s['wheels']['FL']['x_windows_in_holds'] > 0


def test_glitch_right_after_the_trim(tmp_path):
    # S6G-10, S6G-14 (round 2, Codex): one period 0.10 off 1.2 ms after the command splits the LA segment; the hold
    # comes from the synced P line, so that period still reaches u_duty
    code, s = run(tmp_path, glitch=(8, 0.05 + 7 * HOLD_S + 1.2e-3, 0.10))
    assert code == 0, s['reasons'] + s['missing']
    assert s['dev_window_max'] == pytest.approx(0.10, abs=0.005) and s['u_duty'] > 0.1


@pytest.mark.parametrize('start', [0.0, 12.5e-6, 25e-6, 37.5e-6])
def test_one_period_seen_from_any_capture_phase(tmp_path, start):
    # S6G-10 (round 3, Codex): the same waveform captured from another phase: the 0.10 wider pulse of one PWM period
    # must not be split across two windows (0.05)
    code, s = run(tmp_path, glitch=(8, 0.05 + 7 * HOLD_S + HOLD_S / 2, 0.10), start_s=start)
    assert code == 0, s['reasons'] + s['missing']
    assert s['dev_window_max'] == pytest.approx(0.10, abs=0.005)


def test_negative_sample_rate_refused(tmp_path, capsys):
    # S6G-9 (round 3, Codex): a mistyped negative rate made 2 t_s / T negative and u_duty smaller
    code, s = run(tmp_path, args=ARGS_NO_RATE + ['--sample-rate-hz=-24e6'])
    assert code == 2 and s is None and '#ket_qua' not in capsys.readouterr().out


def test_late_segment_is_decided_on_step_2(tmp_path):
    # S6G-11 (round 3, Codex): a 0.10 glitch 3 ms after a command delays where the LA segment starts beyond 2 ms
    # (step 1); the change itself is found at step 2, so no mapping fault, and the glitch reaches u_duty
    code, s = run(tmp_path, glitch=(8, 0.05 + 7 * HOLD_S + 3e-3, 0.10))
    assert code == 0, s['reasons'] + s['missing']
    assert s['dev_window_max'] == pytest.approx(0.10, abs=0.005)


def test_x_over_a_change_or_a_level(tmp_path):
    # S6G-12 (round 3, Codex): X over the start of a level, or over the whole W15 level of FL: not enough data
    # (mã 3), not a wiring fault (mã 1)
    t7 = 0.05 + 7 * HOLD_S
    code, s = run(tmp_path, x_gap=(8, t7 - 0.5e-3, t7 + 3e-3))
    assert code == 3 and not s['reasons'], s['reasons']
    t14 = 0.05 + 14 * HOLD_S
    (tmp_path / 'b').mkdir()
    code, s = run(tmp_path / 'b', x_gap=(8, t14 - 1e-3, t14 + HOLD_S + 1e-3))
    assert code == 3 and not s['reasons'], s['reasons']


def test_p_lines_of_another_timing(tmp_path):
    # S6G-11 (round 2, Codex): the same capture with P holds half as long fits a line with beta ~ 2: refused (mã 1)
    code, s = run(tmp_path, p_time_scale=0.5)
    assert code == 1 and any('ppm' in r for r in s['reasons']), s['reasons']


def test_level_before_the_run(tmp_path):
    # S6G-11 (round 2, Codex): the capture starts on a level left from before the run, back to 0 30 ms before the
    # first P line (which writes 0 again): that first P line is not an electrical change and is not in the fit
    code, s = run(tmp_path, pre_level=500)
    assert code == 0, s['reasons'] + s['missing']
    assert s['time_axis']['resid_max_ms'] < 0.2


def test_no_run_marks_no_u(tmp_path):
    # S6G-13 (round 2): a file with only P lines (no #run_start / #run_end) gives no u_duty
    code, s = run(tmp_path, runs=())
    assert code == 3 and s['u_duty'] is None and s['why'] == 'khong_du_dieu_kien'


def test_last_whole_period_kept():
    # S6G-12: a capture of exactly one period gives one window
    assert len(la.window_edges(0.0, 50e-6, 50e-6)) == 2
    assert len(la.window_edges(1.0, 1.0 + 3 * 50e-6, 50e-6)) == 4


def test_capture_cut(tmp_path):
    code, s = run(tmp_path, start_s=0.05 + 5.5 * HOLD_S)     # Liam started Logic 2 late
    assert code == 3
    assert all(v['align'] == 'cat_ngan' for v in s['wheels'].values())


def test_capture_too_short(tmp_path):
    # S6G-12: only one or two holds on the LA: not enough evidence (mã 3), not a mapping fault
    code, s = run(tmp_path, start_s=0.05 + 10.2 * HOLD_S, stop_s=0.05 + 11.8 * HOLD_S)
    assert code == 3 and all(v['align'] == 'qua_ngan' for v in s['wheels'].values()), s['wheels']


def test_level_missing(tmp_path):
    steps = [st for st in STEPS if 970 not in st and -970 not in st]
    code, s = run(tmp_path, steps=steps)
    assert code == 3 and s['wheels']['FL']['z11_levels_missing'] == [0.97, -0.97]


def test_probe_at_esp32_is_not_enough(tmp_path):
    code, s = run(tmp_path, args=[x if x != 'h7' else 'esp32' for x in ARGS])
    assert code == 3 and s['u_duty'] is None


def test_run_choice(tmp_path, capsys):
    # S6G-13: two #run_start without --run -> no run chosen (X18, mã 3), and the #ket_qua line is printed
    code, s = run(tmp_path, runs=[1, 2])
    assert code == 3 and s is None
    assert '#ket_qua,ma=3' in capsys.readouterr().out
    (tmp_path / 'b').mkdir()
    code, s = run(tmp_path / 'b', '--run', '1', runs=[1])
    assert code == 0, s['reasons'] + s['missing']


def test_channel_map(tmp_path, capsys):
    names = {g: f'Channel {i}' for i, g in enumerate(GPIOS)}
    csv_path, ev_path = build(tmp_path, header=lambda g: names[g])
    out = str(tmp_path / 'o')
    assert la.main([csv_path, '--esp32-events', ev_path, '--out', out, *ARGS]) == 2
    assert '#ket_qua' not in capsys.readouterr().out             # S6G-13 (round 2): CB1
    mp = ','.join(f'{names[g]}={g}' for g in GPIOS)
    assert la.main([csv_path, '--esp32-events', ev_path, '--out', out, *ARGS, '--map', mp]) == 0
