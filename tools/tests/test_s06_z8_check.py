"""tools/s06_z8_check.py (S06 Z8, đủ tải theo cửa sổ) on a synthetic s06_load run built here.

Written by Claude (CODE_S06, 29/11/2026). 80 s of 1 kHz frames, heavy block 10..70 s with the Z8 omega table
(30 / 39.2 rad/s, swap every 50 ms, phases 0/13/25/38 ms) and 20 rad/s outside; the ESP32 clock 2 s off and 20 ppm
fast; encoder counts integrated independently of the tool (exact integral of |omega_eff| on the ESP32 clock, H7
1 ms late, floor); duty 0.5 / 0.03 swapping every 15 s (P lines as AGV motor.c writes them); PWMdma lines every
2-2.5 s with 40 000 edges/s on the chopping channel; Relay: lines every 0.5 s; S lines every 1 s; NEW flag every
100 frames. Faults are put in on purpose and must be caught.
Run: python -m pytest tools/tests/test_s06_z8_check.py"""
import json
import os
import struct
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5'), os.path.dirname(__file__)]
import s06_load_activity as act  # noqa: E402
import s06_z8_check as z8  # noqa: E402
from protocol import FRAME_SIZE  # noqa: E402
from test_s06_t6_check import motor_set_info  # noqa: E402

N = 80_000
HEAVY = (10_000, 70_000)
OFF, RATE = -2e6, 1 + 20e-6                     # t_pi = OFF + RATE * t_esp
K = 1320.0 / (2 * np.pi)
T0_PI = 5e6                                     # µs, first frame (Pi monotonic)


def esp(t_pi):
    return (np.asarray(t_pi, dtype=float) - OFF) / RATE


def omegas():
    w = np.full((N, 4), 20.0)
    a, b = HEAVY
    w[a:b] = act.heavy_omega_table(b - a)
    return w


def build(tmp_path, freeze=None, pwm_low=None, no_new=None, drop_e=None, heavy=True, relay_flat=False):
    t_pi = T0_PI + np.arange(N) * 1000.0
    w = omegas()
    raw = np.round(w * 32767 / 40.0).astype(np.int64)
    mosi = np.zeros((N, FRAME_SIZE), dtype=np.uint8)
    for j in range(4):
        b = raw[:, j].astype('>i2').tobytes()
        mosi[:, 2 * j:2 * j + 2] = np.frombuffer(b, dtype=np.uint8).reshape(N, 2)
    mosi[:, 21] = np.arange(N) % 256
    new = (np.arange(N) % 100) == 37
    if no_new:
        new[no_new[0]:no_new[1]] = False
    mosi[:, 30] = np.where(new, 3, 1)
    man = dict(step_first=0, step_last=N - 1, steps=N, period_us=1000)
    if heavy:
        man['heavy_block'] = list(HEAVY)
    npz = os.path.join(tmp_path, 'frames.npz')
    np.savez(npz, t_send_ns=(t_pi * 1000).astype(np.int64), mosi=mosi, miso=np.zeros_like(mosi),
             manifest=json.dumps(man))
    # encoder on the ESP32 clock: frame k drives the H7 from esp(t_pi[k] + 1 ms)
    eff = np.where(np.abs(raw) * 40.0 / 32767 > 0.3, np.abs(raw) * 40.0 / 32767, 0.0)
    te = esp(np.append(t_pi, t_pi[-1] + 1000.0) + 1000.0)
    cum = np.vstack([np.zeros(4), np.cumsum(eff * np.diff(te)[:, None], axis=0)])
    t_run0 = float(esp(t_pi[0])) + 5000.0
    t_run1 = float(esp(t_pi[-1])) - 5000.0
    tb = np.arange(t_run0 + 100.0, t_run1, 1000.0)
    phi = np.column_stack([np.interp(tb, te, cum[:, j]) for j in range(4)]) * 1e-6
    cnt = np.floor(K * phi).astype(np.int64)
    if freeze:                                  # (wheel, esp time from run start, duration µs): counts stall
        j, s, d = freeze
        m = (tb >= t_run0 + s) & (tb < t_run0 + s + d)
        lost = cnt[m, j][-1] - cnt[m, j][0] if m.any() else 0
        i0 = np.flatnonzero(m)[0]
        cnt[m, j] = cnt[i0, j]
        cnt[~m & (tb >= t_run0 + s + d), j] -= lost
    lines = [f'{int(T0_PI)}\t#run_start,run=1,first_data_seq=1,timestamp_us={int(t_run0)},qseq=0']
    q = 0
    for i, t in enumerate(tb):
        if drop_e and drop_e[0] <= i < drop_e[1]:
            continue
        lines.append(f'{int(OFF + RATE * t) + 2000}\tE,{i + 1},{int(t)},{int(t) + 30},' +
                     ','.join(str(int(x)) for x in cnt[i]) + ',1')
    # duty: FL, FR 0.5 and RL, RR 0.03, roles swap every 15 s from the heavy block start
    for r in range(6):
        t_sw = float(esp(t_pi[0] + HEAVY[0] * 1000.0)) - 10e6 + r * 15e6
        for wh in range(4):
            sp = (500 if wh < 2 else 30) if r % 2 == 0 else (30 if wh < 2 else 500)
            (g0, c0), (g1, c1) = motor_set_info(wh, sp)
            q += 1
            lines.append(f'{int(OFF + RATE * t_sw) + 3000}\tP,{q},{int(t_sw) + 20 * wh},{int(t_sw) + 20 * wh + 15},'
                         f'{wh},{sp},{g0},{c0},{g1},{c1},1')
    ok = 0
    for i, t in enumerate(np.arange(t_run0, t_run1, 1e6)):
        ok += 0 if relay_flat and 30 <= i <= 32 else 10
        q += 1
        lines.append(f'{int(OFF + RATE * t) + 2000}\tS,{q},{int(t)},1,0,0,0,0,0,0,{ok},0,0,0,0,30.0')
    q += 1
    lines.append(f'{int(OFF + RATE * t_run1) + 2000}\t#run_end,run=1,last_data_seq=9,timestamp_us={int(t_run1)},'
                 f'ev_qdrop_run=0,enc_ovf_run=0,qseq={q}')
    ev = os.path.join(tmp_path, 'esp32_events.txt')
    with open(ev, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    # H7: PWMdma every 2.0-2.5 s (printed 30 ms after the snapshot), Relay every 0.5 s
    rng = np.random.default_rng(5)
    h7 = []
    t = T0_PI + 0.2e6
    j = 0
    while t < t_pi[-1]:
        es = [0] * 8
        for wh in range(4):
            es[wh] = 40000                      # rpwm slot chops for positive speed (motor_set_info)
        if pwm_low and j == pwm_low[0]:
            es[pwm_low[1]] = 30000
        h7.append((int(t + 30e3), 'PWMdma: e/s=' + ','.join(map(str, es)) + ' lost=0,0,0,0,0,0,0,0 lap=0'))
        t += rng.uniform(2.0e6, 2.5e6)
        j += 1
    for i, t in enumerate(np.arange(T0_PI, t_pi[-1], 0.5e6)):
        h7.append((int(t), f'Relay: sent={5 * i} dropped=0  traj vx=0.00 vy=0.00 wz=0.00'))
    h7.sort()
    log = os.path.join(tmp_path, 'h7_serial.log')
    with open(log, 'w') as f:
        f.write('\n'.join(f'{a}\t{b}' for a, b in h7) + '\n')
    return npz, ev, log


def run(tmp_path, *extra, affine=True, **kw):
    npz, ev, log = build(tmp_path, **kw)
    out = os.path.join(tmp_path, 'out')
    args = [npz, '--esp32-events', ev, '--h7-serial', log, '--out', out, *extra]
    if affine:
        args += ['--clock-affine', str(OFF), repr(RATE)]
    code = z8.main(args)
    p = os.path.join(out, 'z8_summary.json')
    return code, (json.load(open(p, encoding='utf-8')) if os.path.exists(p) else None)


@pytest.fixture(scope='module')
def clean(tmp_path_factory):
    return run(tmp_path_factory.mktemp('c'), '--accept-relay-coarse')


def test_clean_heavy_passes(clean):
    code, s = clean
    assert code == 0, s['reasons'] + s['missing']
    enc = s['encoder']
    assert enc.get('fail', 0) == 0 and enc.get('missing', 0) == 0
    # 60 s of 10 ms windows x 4 wheels; omega swaps every 50 ms, so about 1 window in 5 crosses a change
    assert 0.1 < enc['excluded_change'] / (enc['pass'] + enc['excluded_change']) < 0.35
    assert enc['pass'] + enc['excluded_change'] >= 4 * 5990
    assert s['pwm']['pass'] >= 4 * 15 and s['pwm'].get('fail', 0) == 0 and s['pwm']['excluded_change'] > 0
    assert s['relay']['windows_no_new'] == 0 and s['relay']['windows_100ms'] >= 599


def test_relay_100ms_not_provable_without_flag(tmp_path):
    code, s = run(tmp_path)
    assert code == 3 and s['relay']['relay_100ms'] == 'khong_du_du_lieu'


def test_encoder_stall_fails(tmp_path):
    code, s = run(tmp_path, '--accept-relay-coarse', freeze=(1, 30e6 + 3e3, 25e3))  # FR stalls 25 ms
    assert code == 1 and s['encoder']['fail'] >= 1


def test_encoder_stall_outside_heavy_not_scored(tmp_path):
    code, s = run(tmp_path, '--accept-relay-coarse', freeze=(1, 2e6, 25e3))         # before the heavy block
    assert code == 0


def test_pwm_low_rate_fails(tmp_path):
    code, s = run(tmp_path, '--accept-relay-coarse', pwm_low=(15, 2))
    assert code == 1 and s['pwm']['fail'] == 1


def test_relay_gap_fails(tmp_path):
    code, s = run(tmp_path, '--accept-relay-coarse', no_new=(40_000, 40_300))
    assert code == 1 and s['relay']['windows_no_new'] >= 2


def test_relay_counter_flat_fails(tmp_path):
    code, s = run(tmp_path, '--accept-relay-coarse', relay_flat=True)
    assert code == 1 and s['relay']['esp32_flat'] >= 1


def test_lost_e_lines_fail(tmp_path):
    code, s = run(tmp_path, '--accept-relay-coarse', drop_e=(30_000, 30_003))
    assert code == 1 and s['eseq_gaps'] == 3


def test_no_affine_is_not_a_pass(tmp_path):
    assert run(tmp_path, '--accept-relay-coarse', affine=False)[0] == 3


def test_scope_run_without_heavy(tmp_path):
    code, s = run(tmp_path, '--accept-relay-coarse', '--scope', 'run', heavy=False)
    assert code == 0 and s['scope'] == 'run'
    (tmp_path / 'h').mkdir()
    code, _ = run(tmp_path / 'h', '--accept-relay-coarse', heavy=False)
    assert code == 2                                                   # --scope heavy needs heavy_block
