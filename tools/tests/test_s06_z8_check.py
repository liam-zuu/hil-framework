"""tools/s06_z8_check.py (S06 Z8, đủ tải theo cửa sổ) on a synthetic s06_load run built here.

Written by Claude (CODE_S06, 29/11/2026); rebuilt after Codex Sol round 1/2 (S6G-1..S6G-8, S6G-14) and round 2/2
(S6G-1, 2, 4..8, 13, 14). 80 s of 1 kHz frames (MOSI seq = step, manifest), heavy block 10..70 s with the Z8 omega
table (30 / 39.2 rad/s, swap every 50 ms, phases 0/13/25/38 ms) and 20 rad/s outside; the ESP32 clock 2 s off and
20 ppm fast; encoder counts integrated independently of the tool (exact integral of |omega_eff| on the ESP32 clock,
H7 0.6 ms late, floor), one E line per 1 ms with the producer counts in #run_stats / #run_end; a #cfg line after
#run_start (imu_period_us); duty 0.5 / 0.03 swapping every 15 s (P lines as AGV motor.c writes them).
H7 log as the firmware prints it (main.c f5b67e4): one block every 500-510 ms on the H7 tick (PWM:, PWMdma when
>= 2 s since the last PWM snapshot with the time-weighted edge rate of the chopping pin of s06_t6_check.WIRING,
Relay: with the NEW frames relayed so far, S06log:, ---), each block delivered 5-300 ms late (ring + USB), SPI link
up after the first frame, SPI link lost + Link period 51 ms after the last; written by default as hil_bench_session
writes h7_COM3.txt: laptop wall clock (30 ppm off, ms, the run crosses midnight) with session.json.
S lines every 1 s (relay_ok grows only while frames flow), J lines of the three IMU reports at 100 Hz; every non-E
line carries one qseq. Faults are put in on purpose and must be caught. Files named as hil_bench_session names
them (R1_frames.npz, R1_esp/esp32_events.txt); round 3 (sửa hẹp, Liam 29/11): no E line, last window at #run_end,
PWMdma 5 blocks apart on a clean H7, plant-first run starting late, mistyped --session-run.
Run: python -m pytest tools/tests/test_s06_z8_check.py"""
import datetime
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
EPOCH0 = datetime.datetime(2026, 12, 5, 23, 59, 20).timestamp()    # laptop time of the first frame
LAPTOP_PPM = 30e-6
UP_MS = 4321


def esp(t_pi):
    return (np.asarray(t_pi, dtype=float) - OFF) / RATE


def pi(t_esp):
    return OFF + RATE * np.asarray(t_esp, dtype=float)


def laptop(t_pi):
    return EPOCH0 + (t_pi - T0_PI) / 1e6 * (1 + LAPTOP_PPM)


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


def speed_at(wheel, t_esp, sw0):
    r = int((t_esp - sw0) // 15e6)
    return (500 if wheel < 2 else 30) if r % 2 == 0 else (30 if wheel < 2 else 500)


def build(tmp_path, freeze=None, pwm_low=None, no_new=None, drop_e=(), heavy=True, relay_flat=False,
          run_end=True, drop_q=(), qdrop=0, drop_row=None, no_p_wheel=None, sparse_e=None, drop_pwm_line=None,
          j_rate=100, logger_first=False, flip_omega_wheel=None, fmt='wall', log_qdrop=0, send_err=0,
          stats_no_end=False, heavy_block=None, long_read=None, cfg=True, imu_period_us=10000, drop_relay_block=None,
          print_drop_at=None, reboot_mid=False, bad_period_n=False, pi_cut_s=0.0, first_frame_late_s=None,
          h7_shift_us=0.0, no_e=False, end_on_grid=False, pwm_tick_late=False, first_read_us=100.0,
          j_after_first_frame_us=None):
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
    n_keep = N - int(pi_cut_s * 1000)             # Pi stops early: fewer frames, manifest says so (S6G-7)
    man = dict(step_first=0, step_last=n_keep - 1, steps=n_keep, period_us=1000)
    if heavy:
        man['heavy_block'] = list(heavy_block or HEAVY)
    t_send, mosi_l = t_pi[:n_keep], mosi[:n_keep]
    if drop_row is not None:                      # a frame row lost from the log (S6G-2)
        keep = np.ones(n_keep, dtype=bool)
        keep[drop_row] = False
        t_send, mosi_l = t_send[keep], mosi_l[keep]
    npz = os.path.join(tmp_path, 'R1_frames.npz')
    np.savez(npz, t_send_ns=(t_send * 1000).astype(np.int64), mosi=mosi_l, miso=np.zeros_like(mosi_l),
             manifest=json.dumps(man))
    t_pi_last = t_pi[n_keep - 1]
    # encoder on the ESP32 clock: frame k drives the H7 from esp(t_pi[k] + 0.6 ms)
    eff = np.where(np.abs(raw) * 40.0 / 32767 > 0.3, np.abs(raw) * 40.0 / 32767, 0.0)
    eff[n_keep:] = 0.0
    te = esp(np.append(t_pi, t_pi[-1] + 1000.0) + 600.0)
    cum = np.vstack([np.zeros(4), np.cumsum(eff * np.diff(te)[:, None], axis=0)])
    lead = first_frame_late_s * 1e6 if first_frame_late_s is not None else (3e6 if logger_first else -5000.0)
    t_run0 = float(esp(t_pi[0])) - lead
    t_run1 = float(esp(t_pi[-1])) - 5000.0
    if end_on_grid:                               # #run_end 50 µs after a window edge: no read after that edge
        t_run1 = t_run0 + np.floor((t_run1 - t_run0) / 1e4) * 1e4 + 50.0
    tb = np.arange(t_run0 + first_read_us, t_run1, 1000.0)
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
    ta = tb + 30.0
    if long_read is not None:                     # one read that lasts 22 ms (S6G-4)
        i = int(np.searchsorted(tb, float(esp(t_pi[0])) + long_read))
        ta[i] = tb[i] + 22000.0
    ev = []                                       # (t_esp, text without qseq or with {q}), E lines apart
    e_lines = []
    for i, t in enumerate(tb):
        if i in drop_e or no_e:
            continue
        e_lines.append((t, f'E,{i + 1},{int(t)},{int(ta[i])},' + ','.join(str(int(x)) for x in cnt[i]) + ',1'))
    ev.append((t_run0, '#run_start,run=1,first_data_seq=1,timestamp_us={t0},qseq={q}'))
    if cfg:
        ev.append((t_run0 + 0.5, f'#cfg,profile=heavy;duration_us=70000000;auto_end=1;imu_period_us={imu_period_us};'
                                 'enc_period_us=1000;heavy_swap_us=50000;t6_hold_us=1000000,qseq={q}'))
    sw0 = float(esp(t_pi[0] + HEAVY[0] * 1000.0)) - 10e6
    for r in range(6):
        t_sw = sw0 + r * 15e6
        for wh in range(4):
            if wh == no_p_wheel:
                continue
            sp = speed_at(wh, t_sw + 1, sw0)
            (g0, c0), (g1, c1) = motor_set_info(wh, sp)
            ev.append((t_sw + 20 * wh, f'P,{{q}},{int(t_sw) + 20 * wh},{int(t_sw) + 20 * wh + 15},{wh},{sp},'
                                       f'{g0},{c0},{g1},{c1},1'))
    ok = 0
    e_first, e_last = float(esp(t_pi[0])), float(esp(t_pi_last))
    # S and J lines run all the time, also before #run_start and after #run_end (s06_load.c: no run field);
    # relay_ok grows only while the Pi sends frames (iBUS from the H7)
    for i, t in enumerate(np.arange(t_run0 - 2e6, t_run1 + 2e6, 1e6)):
        if e_first < t <= e_last + 1e6:
            ok += 0 if relay_flat and 32 <= i <= 34 else 10
        ev.append((t + 1, f'S,{{q}},{int(t)},1,0,0,0,0,0,0,{ok},0,0,0,0,30.0'))
    for kind, ph in ((1, 0.0), (2, 3000.0), (8, 6000.0)):
        for t in np.arange(t_run0 - 2e6 + ph + 500.0, t_run1 + 2e6, 1e6 / j_rate):
            if j_after_first_frame_us is not None and t < float(esp(t_pi[0])) + j_after_first_frame_us:
                continue                          # the H7 sends no report before Pi frames come (logger-first)
            ev.append((t, f'J,{{q}},{int(t)},{kind},1,0,0'))
    if run_end and not stats_no_end:
        ev.append((t_run1, f'#run_end,run=1,last_data_seq=9,timestamp_us={int(t_run1)},log_qdrop_run={log_qdrop},'
                           f'ev_qdrop_run={qdrop},enc_ovf_run=0,qseq={{q}}'))
    if run_end or stats_no_end:
        ev.append((t_run1 + 1, f'#run_stats,run=1,log_send_err_run={send_err},enc_reads_run={len(tb)},qseq={{q}}'))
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
    os.makedirs(os.path.join(tmp_path, 'R1_esp'), exist_ok=True)
    path = os.path.join(tmp_path, 'R1_esp', 'esp32_events.txt')
    with open(path, 'w') as f:
        f.write('\n'.join(f'{int(pi(t)) + 2000}\t{x}' for t, x in lines) + '\n')
    # H7 log, Pi clock first (delivery = enqueue + 5..300 ms)
    rng = np.random.default_rng(5)
    t_new = t_send[(mosi_l[:, 30] & 2) != 0]
    h7 = [(T0_PI - 3.5e6, '--- H753 HIL boot ---'),
          (T0_PI + rng.uniform(5e3, 300e3), f'SPI link up at t={UP_MS} ms')]
    t_lost = t_pi_last + 51e3 + rng.uniform(5e3, 300e3)
    n_h7 = len(t_send) + (7 if bad_period_n else 0)
    h7 += [(t_lost, 'SPI link lost (no frame for 50 ms): encoders stopped, iBUS stopped, SPI1 restart'),
           (t_lost + 1, f'Link period: {n_h7} frames, H7 {int(t_pi_last - T0_PI) // 1000} ms from first to last '
                        f'frame (Pi: {n_h7 - 1} ms at 1 kHz) up_ms={UP_MS}')]
    if reboot_mid:
        h7 += [(T0_PI + 40e6, '--- H753 HIL boot ---'), (T0_PI + 41e6, 'SPI link up at t=900 ms')]
    s, last_pwm, j, k = T0_PI - 2e6, T0_PI - 2e6, 0, 0
    while s < t_pi[-1] + 2e6:
        d = s + rng.uniform(5e3, 300e3)
        blk = [f'PWM: 0.50 0.50 0.03 0.03']
        if s - last_pwm >= 2e6:
            ts = np.arange(last_pwm, s, 1000.0)
            es = [0.0] * 8
            for wh in range(4):
                for t in ts:
                    es[chop_channel(wh, speed_at(wh, float(esp(t)), sw0))] += 40000.0 / len(ts)
            if pwm_low and j in pwm_low[0]:
                es[chop_channel(pwm_low[1], speed_at(pwm_low[1], float(esp(s)), sw0))] = 30000.0
            if j != drop_pwm_line:
                blk.append('PWMdma: e/s=' + ','.join(str(int(round(x))) for x in es) + ' lost=0,0,0,0,0,0,0,0 lap=0')
            last_pwm, j = s + (1e3 if pwm_tick_late else 0.0), j + 1     # tick read twice (main.c 701, 705)
        if k != drop_relay_block:
            sent = int(np.searchsorted(t_new, s))
            blk.append(f'Relay: sent={sent} dropped=0  traj vx=0.00 vy=0.00 wz=0.00')
        pd = 1 if print_drop_at is not None and k >= print_drop_at else 0
        blk += [f'S06log: pushed=0 dropped=0  print_drop={pd}', '---']
        h7 += [(d + i, x) for i, x in enumerate(blk)]
        s += 500e3 + (0.0 if pwm_tick_late else rng.uniform(0, 10e3))
        k += 1
    h7.sort(key=lambda x: x[0])
    log = os.path.join(tmp_path, 'h7_serial.log')
    sess = None
    with open(log, 'w', encoding='utf-8') as f:
        if fmt == 'wall':
            for t, x in h7:
                ts = datetime.datetime.fromtimestamp(laptop(t + h7_shift_us)).strftime('%H:%M:%S.%f')[:-3]
                f.write(f'{ts} > {x}\n')
            sess = os.path.join(tmp_path, 'session.json')
            with open(sess, 'w', encoding='utf-8') as g:
                json.dump(dict(started=datetime.datetime.fromtimestamp(EPOCH0 - 20).isoformat(timespec='seconds'),
                               runs=[dict(name=nm, t0=laptop(T0_PI - 1e6), t1=laptop(t_pi[-1] + 3e6),
                                          s06=dict(logger_first=logger_first)) for nm in ('R1', 'R2')]), g)
        else:
            f.write('\n'.join(f'{int(t + h7_shift_us)}\t{x}' for t, x in h7) + '\n')
    return npz, path, log, sess


def run(tmp_path, *extra, affine=True, test='heavy', session=True, session_run='R1', **kw):
    npz, ev, log, sess = build(tmp_path, **kw)
    out = os.path.join(tmp_path, 'out')
    args = [npz, '--esp32-events', ev, '--h7-serial', log, '--out', out, '--test', test, *extra]
    if sess and session:
        args += ['--session', sess, '--session-run', session_run]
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
    # S6G-5: the laptop clock (30 ppm, across midnight) is calibrated on the two H7 anchors
    hc = s['h7_clock']
    assert hc['format'] == 'wall' and hc['n_frames_h7'] == N
    assert abs(hc['rate_ppm'] + 30) < 0.3e6 / 80 and abs(hc['rate_ppm']) < hc['rate_ppm_limit']


def test_deliver_default_is_ring_bound():
    # S6G-5: 4096 B x 10 bit / 115200 baud = 355.6 ms + 100 ms read timeout + VCP: 500 ms, not 100 ms
    assert z8.DELIVER_US == 500_000.0 and z8.DELIVER_US >= 4096 * 10 / 115200 * 1e6 + 100e3


def test_us_format_log_shift_absorbed(tmp_path):
    # S6G-5: a µs-format log (h7_serial_capture) on a clock 500 ms off the Pi: the anchors absorb the offset
    for i, sh in enumerate((0.0, 500e3, -500e3)):
        d = tmp_path / f's{i}'
        d.mkdir()
        code, s = run(d, *OK_ARGS, fmt='us', h7_shift_us=sh)
        assert code == 0, (sh, s['fails'] + s['missing'])
        assert abs(s['h7_clock']['rate_ppm']) < s['h7_clock']['rate_ppm_limit']


def test_h7_period_not_matched(tmp_path):
    # S6G-5: the link period of the log does not hold the frames of this run: not enough evidence (mã 3)
    code, s = run(tmp_path, *OK_ARGS, bad_period_n=True, fmt='us')
    assert code == 3 and any('đoạn link' in m for m in s['missing'])


def test_relay_100ms_not_provable_without_flag(tmp_path):
    code, s = run(tmp_path, '--imu-hz', '100')
    assert code == 3 and s['relay']['relay_100ms'] == 'khong_du_du_lieu'


def test_missing_run_end_heavy(tmp_path):
    # S6G-1: the heavy scope also needs both marks; missing = khong_du_dieu_kien (mã 3)
    code, s = run(tmp_path, *OK_ARGS, run_end=False)
    assert code == 3 and s['why'] == 'khong_du_dieu_kien'


def test_loss_wins_over_run_condition(tmp_path):
    # S6G-1 (round 2): a loss counter already read is mã 1 even when #run_end is missing or the block leaves the run
    for i, kw in enumerate((dict(stats_no_end=True, send_err=7), dict(heavy_block=(10_000, 80_000), qdrop=1))):
        d = tmp_path / f'c{i}'
        d.mkdir()
        code, s = run(d, *OK_ARGS, **kw)
        assert code == 1, (kw, s['cond'], s['fails'])


def test_run_loss_counters(tmp_path):
    # S6G-2 (round 2): log_qdrop_run / log_send_err_run of the run are lost data, also when encoder is not scored
    for i, (test, kw) in enumerate((('heavy', dict(log_qdrop=5)), ('heavy', dict(send_err=7)),
                                    ('T5', dict(log_qdrop=5, heavy=False)))):
        d = tmp_path / f'c{i}'
        d.mkdir()
        code, s = run(d, *OK_ARGS, test=test, **kw)
        assert code == 1, (kw, s['fails'])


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


def test_long_read_not_scored(tmp_path):
    # S6G-4 (round 2): a read lasting 22 ms makes its midpoint pass the next read: those windows are not scored
    code, s = run(tmp_path, *OK_ARGS, long_read=30.005e6)          # the edge read of window 3000
    assert code == 3 and s['encoder'].get('missing', 0) > 0, s['fails'] + s['missing']
    assert s['encoder'].get('fail', 0) == 0


def test_encoder_stall_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, freeze=(1, 30e6 + 3e3, 25e3))   # FR stalls 25 ms
    assert code == 1 and s['encoder']['fail'] >= 1


def test_encoder_stall_outside_heavy_not_scored(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, freeze=(1, 2e6, 25e3))          # before the heavy block
    assert code == 0, s['fails'] + s['missing']


def test_pwm_low_rate_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, pwm_low=(range(12, 20), 2))   # RL at 30 000 edges/s in 8 lines
    assert code == 1 and s['pwm']['fail'] >= 1


def test_h7_log_holes_fail(tmp_path):
    # S6G-6, S6G-14 (round 2): a lost PWMdma line, a lost Relay: line, print_drop up, an H7 boot + link up in the
    # run are lost data observed (mã 1), not fewer intervals
    for i, kw in enumerate((dict(drop_pwm_line=15), dict(drop_relay_block=80), dict(print_drop_at=90),
                            dict(reboot_mid=True))):
        d = tmp_path / f'c{i}'
        d.mkdir()
        code, s = run(d, *OK_ARGS, **kw)
        assert code == 1 and any('log H7' in f for f in s['fails']), (kw, s['fails'], s['missing'])


def test_relay_gap_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, no_new=(40_000, 40_300))
    assert code == 1 and s['relay']['windows_no_new'] >= 2


def test_relay_counter_flat_fails(tmp_path):
    code, s = run(tmp_path, *OK_ARGS, relay_flat=True)
    assert code == 1 and s['relay']['esp32']['flat'] >= 1


def test_relay_flat_only_outside_passes(tmp_path):
    # S6G-6, S6G-14 (round 2): relay counters are flat before the first frame (no link, no iBUS); T5 scope starts at
    # the first frame: the pairs crossing the scope edge only prove coverage, they are not scored
    code, s = run(tmp_path, *OK_ARGS, test='T5', heavy=False, logger_first=True)
    assert code == 0, s['fails'] + s['missing']
    assert s['relay']['esp32']['flat'] == 0 and s['relay']['h7']['flat'] == 0


def test_imu_rate_low_fails(tmp_path):
    # S6G-8: 95 reports/s at 100 Hz is outside [f - 1; f + 1] (T4 (2)), even if a ±5 % rule would pass it
    code, s = run(tmp_path, *OK_ARGS, j_rate=95)
    assert code == 1 and s['imu']['windows_bad'] > 0


def test_imu_rate_from_run_config(tmp_path, capsys):
    # S6G-8 (round 2): f comes from #cfg imu_period_us; --imu-hz only cross-checks it
    code, s = run(tmp_path, '--accept-relay-coarse')
    assert code == 0 and s['imu_hz_cfg'] == 100.0
    capsys.readouterr()
    (tmp_path / 'b').mkdir()
    code, _ = run(tmp_path / 'b', '--accept-relay-coarse', '--imu-hz', '95', j_rate=95)
    assert code == 2 and '#ket_qua' not in capsys.readouterr().out          # S6G-13: CB1
    (tmp_path / 'c').mkdir()
    code, s = run(tmp_path / 'c', '--accept-relay-coarse', cfg=False)
    assert code == 3 and any('#cfg' in m for m in s['missing'])


def test_no_affine_is_not_a_pass(tmp_path):
    assert run(tmp_path, *OK_ARGS, affine=False)[0] == 3


def test_t6_background_tasks(tmp_path):
    # S6G-7: T6 scores encoder, relay, IMU as background; PWM is the measured quantity, not scored here
    code, s = run(tmp_path, *OK_ARGS, test='T6', heavy=False)
    assert code == 0, s['fails'] + s['missing']
    assert 'pwm' not in s['tasks'] and s['encoder']['pass'] > 0


def test_logger_first_start_bound(tmp_path):
    # S6G-7 (round 2): first frame 3 s after #run_start is scored from the first frame; 12 s > --start-max-s 10
    code, s = run(tmp_path, *OK_ARGS, test='T5', heavy=False, logger_first=True)
    assert code == 0, s['fails'] + s['missing']
    (tmp_path / 'b').mkdir()
    code, s = run(tmp_path / 'b', *OK_ARGS, test='T5', heavy=False, logger_first=True, first_frame_late_s=12)
    assert code == 3 and s['why'] == 'khong_du_dieu_kien'


def test_logger_first_imu_starts_after_first_frame(tmp_path):
    # S06 03/12 run07b (T3b, logger-first): no IMU report before the Pi frames come; the first report 5 ms after the
    # first frame. That gap is scored (≤ T_age), not 'IMU: ... không phủ hai đầu' missing evidence (mã 3)
    code, s = run(tmp_path, *OK_ARGS, test='T5', heavy=False, logger_first=True, j_after_first_frame_us=5000.0)
    assert code == 0, s['fails'] + s['missing']
    # a first report later than T_age after the first frame is a gap failure, not a pass
    (tmp_path / 'b').mkdir()
    code, s = run(tmp_path / 'b', *OK_ARGS, test='T5', heavy=False, logger_first=True, j_after_first_frame_us=60000.0)
    assert code == 1 and any('hở gyro' in f for f in s['fails']), s['fails'] + s['missing']


def test_plant_first_run_may_not_start_late(tmp_path):
    # S6G-7 (round 3, Codex): T6 runs the plant first; its first frame 8 s after #run_start is not excused
    code, s = run(tmp_path, *OK_ARGS, test='T6', heavy=False, first_frame_late_s=8)
    assert code == 3 and s['why'] == 'khong_du_dieu_kien', s['cond']


def test_session_run_name_must_match(tmp_path, capsys):
    # S6G-5 (round 3, Codex): --session-run of another run of the session (same frame count) is a typed mistake
    code, _ = run(tmp_path, *OK_ARGS, session_run='R2')
    assert code == 2 and '#ket_qua' not in capsys.readouterr().out


def test_no_e_line_is_loss(tmp_path):
    # S6G-2 (round 3, Codex): every E line lost while the producer counted its reads -> lost data, mã 1 (not 2)
    code, s = run(tmp_path, *OK_ARGS, no_e=True)
    assert code == 1, s and s['fails']


def test_first_window_starts_at_first_read(tmp_path):
    # S06 03/12 run05, run05b (T6): the first E read of the run came 2243 µs (2146 µs) after #run_start, past
    # READ_TOL_US = 2 ms from window 0's edge, so window 0 was 'missing' on all 4 wheels (z8 mã 3) although the E
    # stream was complete. Before the first read the firmware has not read the encoder: no window to score there
    # (as the last-window rule, S6G-4). READ_TOL_US itself stays 2 ms (C1-13).
    code, s = run(tmp_path, *OK_ARGS, test='T6', heavy=False, first_read_us=2243.0)
    assert code == 0, s['cond'] + s['fails'] + s['missing']


def test_last_window_ends_at_run_end(tmp_path):
    # S6G-4 (round 3, Codex): #run_end 50 µs after a window edge, so no read after that edge: a clean run is not
    # missing evidence
    code, s = run(tmp_path, *OK_ARGS, test='T6', heavy=False, end_on_grid=True)
    assert code == 0, s['cond'] + s['fails'] + s['missing']


def test_pwm_five_blocks_apart_clean(tmp_path):
    # S6G-6 (round 3, Codex): blocks every 500 ms and the PWM snapshot one tick after the block tick: the PWM line
    # comes every 5 blocks on a clean H7, not a lost line
    code, s = run(tmp_path, *OK_ARGS, pwm_tick_late=True)
    assert code == 0, s['fails'] + s['missing']


def test_pi_stops_early_fails(tmp_path):
    # S6G-7 (round 2): the Pi log ends 25 s before #run_end (manifest says so): the end of the run had no load
    code, s = run(tmp_path, *OK_ARGS, test='T5', heavy=False, pi_cut_s=25)
    assert code == 1 and any('trước #run_end' in f for f in s['fails']), s['fails']


def test_heavy_needs_heavy_block(tmp_path, capsys):
    code, _ = run(tmp_path, *OK_ARGS, heavy=False)
    assert code == 2                                                   # --test heavy needs heavy_block
    assert '#ket_qua' not in capsys.readouterr().out                   # S6G-13: CB1


def test_s6k02_t3_has_no_pwm_task():
    # S6K-02 (K22, Liam 02/12 at THESIS: "Sửa bảng về PWM 0 (Recommended)"): the s06_load profile t3 does not chop PWM
    # (AGV b172222 src/s06/s06_load.c 735-746), so T3 has no PWM interval to score (it was a sure code 3)
    assert z8.TASKS['T3'] == ('relay', 'imu')


def test_s6k5_10_pwm_time_scored_is_reported():
    # S6K5-10 (Sol round 5, indicator only): the part of the heavy span with a scored PWM print interval
    rows = [dict(wheel=z8.WHEELS[0], t_env_start_us=0, t_env_end_us=600, verdict='pass'),
            dict(wheel=z8.WHEELS[0], t_env_start_us=500, t_env_end_us=800, verdict='fail'),
            dict(wheel=z8.WHEELS[0], t_env_start_us=800, t_env_end_us=1000, verdict='excluded_change'),
            dict(wheel=z8.WHEELS[1], t_env_start_us=-100, t_env_end_us=300, verdict='pass')]
    f = z8.pwm_time_scored(rows, 0.0, 1000.0)
    assert f[z8.WHEELS[0]] == 0.8 and f[z8.WHEELS[1]] == 0.3 and f[z8.WHEELS[2]] == 0.0


def test_s6k5_10_clean_run_reports_the_fraction(clean):
    code, s = clean
    assert code == 0 and set(s['pwm_time_scored_frac']) == set(z8.WHEELS)
    assert all(0.5 < v <= 1.0 for v in s['pwm_time_scored_frac'].values()), s['pwm_time_scored_frac']
