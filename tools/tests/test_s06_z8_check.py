"""tools/s06_z8_check.py (S06 Z8, đủ tải theo cửa sổ) on a synthetic s06_load run built here.

Written by Claude (CODE_S06, 29/11/2026); rebuilt after Codex Sol round 1/2 (S6G-1..S6G-8, S6G-14). 80 s of 1 kHz
frames (MOSI seq = step, manifest), heavy block 10..70 s with the Z8 omega table (30 / 39.2 rad/s, swap every 50 ms,
phases 0/13/25/38 ms) and 20 rad/s outside; the ESP32 clock 2 s off and 20 ppm fast; encoder counts integrated
independently of the tool (exact integral of |omega_eff| on the ESP32 clock, H7 0.6 ms late, floor), one E line per
1 ms with the producer counts in #run_stats / #run_end; duty 0.5 / 0.03 swapping every 15 s (P lines as AGV motor.c
writes them) and the PWMdma rate on the H7 channel of the chopping pin (s06_t6_check.WIRING, as on the bench, not on a
fixed half); PWMdma lines 2.0-2.5 s apart, Relay: every 0.5 s, SPI link up 20 ms after the first frame on the Pi
clock; S lines every 1 s; J lines of the three IMU reports at 100 Hz; every non-E line carries one qseq. Faults are
put in on purpose and must be caught. Run: python -m pytest tools/tests/test_s06_z8_check.py"""
import json
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5'), os.path.dirname(__file__)]
import s06_load_activity as act  # noqa: E402
import s06_t6_check as t6  # noqa: E402
import s06_z8_check as z8  # noqa: E402
from protocol import FRAME_SIZE  # noqa: E402
from test_s06_t6_check import motor_set_info  # noqa: E402

N = 80_000
HEAVY = (10_000, 70_000)
OFF, RATE = -2e6, 1 + 20e-6                     # t_pi = OFF + RATE * t_esp
K = 1320.0 / (2 * np.pi)
T0_PI = 5e6                                     # µs, first frame (Pi monotonic)
OK_ARGS = ('--accept-relay-coarse', '--imu-hz', '100')


def esp(t_pi):
    return (np.asarray(t_pi, dtype=float) - OFF) / RATE


def pi(t_esp):
    return OFF + RATE * np.asarray(t_esp, dtype=float)


def omegas(heavy=True):
    w = np.full((N, 4), 20.0)
    if heavy:
        a, b = HEAVY
        w[a:b] = act.heavy_omega_table(b - a)
    return w


def chop_channel(wheel, speed):
    """H7 PWMdma channel index of the pin that chops for this speed (RPWM w or LPWM 4 + w)."""
    (g0, c0), (g1, c1) = motor_set_info(wheel, speed)
    g = g0 if c0 != 1000 else g1
    return wheel if g == t6.WIRING[wheel][0][0] else 4 + wheel


def build(tmp_path, freeze=None, pwm_low=None, no_new=None, drop_e=(), heavy=True, relay_flat=False,
          run_end=True, drop_q=(), qdrop=0, drop_row=None, no_p_wheel=None, sparse_e=None, drop_pwm_line=None,
          link_late=False, j_rate=100, logger_first=False, flip_omega_wheel=None):
    t_pi = T0_PI + np.arange(N) * 1000.0
    w = omegas(heavy)
    if flip_omega_wheel is not None:              # that wheel changes omega every frame of the heavy block
        a, b = HEAVY
        w[a:b, flip_omega_wheel] = np.where(np.arange(b - a) % 2, 30.0, 39.2)
    raw = np.round(w * 32767 / 40.0).astype(np.int64)
    mosi = np.zeros((N, FRAME_SIZE), dtype=np.uint8)
    for j in range(4):
        mosi[:, 2 * j:2 * j + 2] = np.frombuffer(raw[:, j].astype('>i2').tobytes(), dtype=np.uint8).reshape(N, 2)
    mosi[:, 21] = np.arange(N) % 256
    new = (np.arange(N) % 100) == 37
    if no_new:
        new[no_new[0]:no_new[1]] = False
    mosi[:, 30] = np.where(new, 3, 1)
    man = dict(step_first=0, step_last=N - 1, steps=N, period_us=1000)
    if heavy:
        man['heavy_block'] = list(HEAVY)
    t_send = t_pi
    if drop_row is not None:                      # a frame row lost from the log (S6G-2)
        keep = np.ones(N, dtype=bool)
        keep[drop_row] = False
        t_send, mosi = t_pi[keep], mosi[keep]
    npz = os.path.join(tmp_path, 'frames.npz')
    np.savez(npz, t_send_ns=(t_send * 1000).astype(np.int64), mosi=mosi, miso=np.zeros_like(mosi),
             manifest=json.dumps(man))
    # encoder on the ESP32 clock: frame k drives the H7 from esp(t_pi[k] + 0.6 ms)
    eff = np.where(np.abs(raw) * 40.0 / 32767 > 0.3, np.abs(raw) * 40.0 / 32767, 0.0)
    te = esp(np.append(t_pi, t_pi[-1] + 1000.0) + 600.0)
    cum = np.vstack([np.zeros(4), np.cumsum(eff * np.diff(te)[:, None], axis=0)])
    t_run0 = float(esp(t_pi[0])) + (-3e6 if logger_first else 5000.0)
    t_run1 = float(esp(t_pi[-1])) - 5000.0
    tb = np.arange(t_run0 + 100.0, t_run1, 1000.0)
    if sparse_e:                                  # E lines only every sparse_e ms in the heavy block (S6G-4)
        hb0, hb1 = float(esp(t_pi[HEAVY[0]])), float(esp(t_pi[HEAVY[1]]))
        keep = ~((tb > hb0) & (tb < hb1)) | (np.round((tb - tb[0]) / 1000.0) % sparse_e == 0)
        tb = tb[keep]
    phi = np.column_stack([np.interp(tb, te, cum[:, j]) for j in range(4)]) * 1e-6
    cnt = np.floor(K * phi).astype(np.int64)
    if freeze:                                    # (wheel, esp time from run start, duration µs): counts stall
        j, s, d = freeze
        m = (tb >= t_run0 + s) & (tb < t_run0 + s + d)
        lost = cnt[m, j][-1] - cnt[m, j][0]
        cnt[m, j] = cnt[np.flatnonzero(m)[0], j]
        cnt[~m & (tb >= t_run0 + s + d), j] -= lost
    ev = []                                       # (t_esp, text without qseq or with {q}), E lines apart
    e_lines = []
    for i, t in enumerate(tb):
        if i in drop_e:
            continue
        e_lines.append((t, f'E,{i + 1},{int(t)},{int(t) + 30},' + ','.join(str(int(x)) for x in cnt[i]) + ',1'))
    ev.append((t_run0, '#run_start,run=1,first_data_seq=1,timestamp_us={t0},qseq={q}'))
    sw0 = float(esp(t_pi[0] + HEAVY[0] * 1000.0)) - 10e6
    for r in range(6):
        t_sw = sw0 + r * 15e6
        for wh in range(4):
            if wh == no_p_wheel:
                continue
            sp = (500 if wh < 2 else 30) if r % 2 == 0 else (30 if wh < 2 else 500)
            (g0, c0), (g1, c1) = motor_set_info(wh, sp)
            ev.append((t_sw + 20 * wh, f'P,{{q}},{int(t_sw) + 20 * wh},{int(t_sw) + 20 * wh + 15},{wh},{sp},'
                                       f'{g0},{c0},{g1},{c1},1'))
    ok = 0
    # S and J lines run all the time, also before #run_start and after #run_end (s06_load.c: no run field)
    for i, t in enumerate(np.arange(t_run0 - 2e6, t_run1 + 2e6, 1e6)):
        ok += 0 if relay_flat and 32 <= i <= 34 else 10
        ev.append((t + 1, f'S,{{q}},{int(t)},1,0,0,0,0,0,0,{ok},0,0,0,0,30.0'))
    for kind, ph in ((1, 0.0), (2, 3000.0), (8, 6000.0)):
        for t in np.arange(t_run0 - 2e6 + ph + 500.0, t_run1 + 2e6, 1e6 / j_rate):
            ev.append((t, f'J,{{q}},{int(t)},{kind},1,0,0'))
    if run_end:
        ev.append((t_run1, f'#run_end,run=1,last_data_seq=9,timestamp_us={int(t_run1)},ev_qdrop_run={qdrop},'
                           'enc_ovf_run=0,qseq={q}'))
        ev.append((t_run1 + 1, f'#run_stats,run=1,log_send_err_run=0,enc_reads_run={len(tb)},qseq={{q}}'))
    ev.sort(key=lambda x: x[0])
    lines = []
    q = 0
    for t, text in ev:
        txt = text.replace('{t0}', str(int(t_run0))).replace('{q}', str(q)) if text.startswith('#run_start') \
            else text.replace('{q}', str(q))
        if q not in drop_q:
            lines.append((t, txt))
        q += 1
    lines += e_lines
    lines.sort(key=lambda x: x[0])
    path = os.path.join(tmp_path, 'esp32_events.txt')
    with open(path, 'w') as f:
        f.write('\n'.join(f'{int(pi(t)) + 2000}\t{x}' for t, x in lines) + '\n')
    # H7: PWMdma every 2.0-2.5 s (printed 30 ms after the snapshot), Relay every 0.5 s, SPI link up near frame 0
    rng = np.random.default_rng(5)
    h7 = [(int(T0_PI + (3e6 if link_late else 20e3)), 'SPI link up at t=1234 ms')]
    t = T0_PI + 0.2e6
    j = 0
    while t < t_pi[-1]:
        es = [0] * 8
        t_e = float(esp(t))
        r = int((t_e - sw0) // 15e6)
        for wh in range(4):
            sp = (500 if wh < 2 else 30) if r % 2 == 0 else (30 if wh < 2 else 500)
            es[chop_channel(wh, sp)] = 40000
        if pwm_low and j in pwm_low[0]:
            es[chop_channel(pwm_low[1], (500 if pwm_low[1] < 2 else 30) if r % 2 == 0 else
                            (30 if pwm_low[1] < 2 else 500))] = 30000
        if j != drop_pwm_line:
            h7.append((int(t + 30e3), 'PWMdma: e/s=' + ','.join(map(str, es)) + ' lost=0,0,0,0,0,0,0,0 lap=0'))
        t += rng.uniform(2.0e6, 2.5e6)
        j += 1
    for i, t in enumerate(np.arange(T0_PI - 2e6, t_pi[-1] + 2e6, 0.5e6)):
        h7.append((int(t), f'Relay: sent={5 * i} dropped=0  traj vx=0.00 vy=0.00 wz=0.00'))
    h7.sort()
    log = os.path.join(tmp_path, 'h7_serial.log')
    with open(log, 'w') as f:
        f.write('\n'.join(f'{a}\t{b}' for a, b in h7) + '\n')
    return npz, path, log


def run(tmp_path, *extra, affine=True, test='heavy', **kw):
    npz, ev, log = build(tmp_path, **kw)
    out = os.path.join(tmp_path, 'out')
    args = [npz, '--esp32-events', ev, '--h7-serial', log, '--out', out, '--test', test, *extra]
    if affine:
        args += ['--clock-affine', str(OFF), repr(RATE)]
    code = z8.main(args)
    p = os.path.join(out, 'z8_summary.json')
    return code, (json.load(open(p, encoding='utf-8')) if os.path.exists(p) else None)


@pytest.fixture(scope='module')
def clean(tmp_path_factory):
    return run(tmp_path_factory.mktemp('c'), *OK_ARGS)


def test_clean_heavy_passes(clean):
    code, s = clean
    assert code == 0, s['cond'] + s['fails'] + s['missing']
    enc = s['encoder']
    assert enc.get('fail', 0) == 0 and enc.get('missing', 0) == 0
    # omega swaps every 50 ms and a change counts for 1 ms more (apply): about 1 window in 4 is left out
    assert 0.1 < enc['excluded_change'] / (enc['pass'] + enc['excluded_change']) < 0.4
    assert enc['pass'] + enc['excluded_change'] >= 4 * 5990
    assert all(v > 0 for v in s['scored_per_wheel']['pwm'].values())
    assert s['pwm'].get('fail', 0) == 0 and s['pwm']['excluded_change'] > 0
    assert s['relay']['windows_no_new'] == 0 and s['relay']['windows_100ms'] >= 599
    assert s['imu']['windows_bad'] == 0 and s['imu']['gap_ok'] and s['imu']['windows'] >= 59
    assert s['qseq_stream']['ok'] and s['enc_stream']['ok'] and s['enc_stream']['known']


def test_relay_100ms_not_provable_without_flag(tmp_path):
    code, s = run(tmp_path, '--imu-hz', '100')
    assert code == 3 and s['relay']['relay_100ms'] == 'khong_du_du_lieu'


def test_missing_run_end_heavy(tmp_path):
    # S6G-1: the heavy scope also needs both marks; missing = khong_du_dieu_kien (mã 3)
    code, s = run(tmp_path, *OK_ARGS, run_end=False)
    assert code == 3 and s['why'] == 'khong_du_dieu_kien'


def test_stream_losses(tmp_path):
    # S6G-2: first E line lost, one S line lost (qseq hole), ev_qdrop_run = 1, one MOSI row lost
    for i, kw in enumerate((dict(drop_e=(0,)), dict(drop_q=(5000,)), dict(qdrop=1), dict(drop_row=30_000))):
        d = tmp_path / f'c{i}'
        d.mkdir()
        code, s = run(d, *OK_ARGS, **kw)
        assert code == 1, (kw, s['fails'])


def test_wheel_without_p_lines(tmp_path):
    # S6G-3: FR has no P line: its PWM duty is unknown -> not enough evidence, not 'no chop'
    code, s = run(tmp_path, *OK_ARGS, no_p_wheel=1)
    assert code == 3 and s['scored_per_wheel']['pwm']['FR'] == 0


def test_wheel_never_scored_encoder(tmp_path):
    # S6G-3: FR changes omega every frame of the block: no encoder window of FR is scored -> mã 3
    code, s = run(tmp_path, *OK_ARGS, flip_omega_wheel=1)
    assert code == 3 and s['scored_per_wheel']['encoder']['FR'] == 0


def test_sparse_reads_not_scored(tmp_path):
    # S6G-4: E lines every 60 ms in the block: edges reads are too far from the window edges -> missing, not 0 >= 0
    code, s = run(tmp_path, *OK_ARGS, sparse_e=60)
    assert code in (1, 3) and s['encoder'].get('missing', 0) > 0
    assert s['encoder'].get('pass', 0) < 4 * 500


def test_encoder_stall_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, freeze=(1, 30e6 + 3e3, 25e3))   # FR stalls 25 ms
    assert code == 1 and s['encoder']['fail'] >= 1


def test_encoder_stall_outside_heavy_not_scored(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, freeze=(1, 2e6, 25e3))          # before the heavy block
    assert code == 0, s['fails'] + s['missing']


def test_pwm_low_rate_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, pwm_low=(range(12, 20), 2))   # RL at 30 000 edges/s in 8 lines
    assert code == 1 and s['pwm']['fail'] >= 1


def test_pwm_line_lost_cuts_the_chain(tmp_path, clean):
    # S6G-6: one PWMdma line missing: the next line's counts span two snapshots, so no envelope across the hole
    code, s = run(tmp_path, *OK_ARGS, drop_pwm_line=15)
    assert code == 0
    assert s['pwm']['pass'] < clean[1]['pwm']['pass']


def test_h7_clock_not_proven(tmp_path):
    # S6G-5: SPI link up 3 s after the first frame: the receiver clock cannot be shown to be the Pi clock
    code, s = run(tmp_path, *OK_ARGS, link_late=True)
    assert code == 3 and any('giờ của log H7' in m for m in s['missing'])


def test_relay_gap_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, no_new=(40_000, 40_300))
    assert code == 1 and s['relay']['windows_no_new'] >= 2


def test_relay_counter_flat_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, relay_flat=True)
    assert code == 1 and s['relay']['esp32']['flat'] >= 1


def test_imu_rate_low_fails(tmp_path):
    # S6G-8: 95 reports/s at 100 Hz is outside [f - 1; f + 1] (T4 (2)), even if a ±5 % rule would pass it
    code, s = run(tmp_path, *OK_ARGS, j_rate=95)
    assert code == 1 and s['imu']['windows_bad'] > 0


def test_imu_needs_rate(tmp_path):
    code, _ = run(tmp_path, '--accept-relay-coarse')
    assert code == 2


def test_no_affine_is_not_a_pass(tmp_path):
    assert run(tmp_path, *OK_ARGS, affine=False)[0] == 3


def test_t6_background_tasks(tmp_path):
    # S6G-7: T6 scores encoder, relay, IMU as background; PWM is the measured quantity, not scored here
    code, s = run(tmp_path, *OK_ARGS, test='T6', heavy=False)
    assert code == 0, s['fails'] + s['missing']
    assert 'pwm' not in s['tasks'] and s['encoder']['pass'] > 0


def test_logger_first_run(tmp_path):
    # S6G-7: the ESP32 run opened 3 s before the Pi frames: the scope starts at the first frame, relay not failed
    code, s = run(tmp_path, *OK_ARGS, test='T5', heavy=False, logger_first=True)
    assert code == 0, s['fails'] + s['missing']
    assert s['relay']['windows_no_new'] == 0


def test_heavy_needs_heavy_block(tmp_path):
    code, _ = run(tmp_path, *OK_ARGS, heavy=False)
    assert code == 2                                                   # --test heavy needs heavy_block
