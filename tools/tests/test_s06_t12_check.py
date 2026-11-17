"""tools/s06_t12_check.py (S06 T12, iBUS of the H7) on synthetic Logic 2 raw CSV files and synthetic
hil_bench_session folders: good captures pass, and each fault the spec row names (bad frame, P over 8 ms,
iBUS restarted inside the run, motor off-on inside a long run, motor off early, EN not falling or too late,
iBUS not stopping) is found; missing evidence gives code 3."""
import csv
import datetime
import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [HERE, os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
import s06_t12_check as t12  # noqa: E402

BIT = 1.0 / 115200


def frame(swa=2000, swc=1000, mid=1500, bad_sum=False):
    ch = [mid] * 14
    ch[4], ch[6] = swc, swa
    b = [0x20, 0x40]
    for c in ch:
        b += [c & 0xFF, c >> 8]
    s = (0xFFFF - sum(b)) & 0xFFFF
    if bad_sum:
        s ^= 1
    return b + [s & 0xFF, s >> 8]


def uart_edges(t0, data, bad_stop_at=None):
    """(time, level) changes of 8N1 bytes sent back to back from t0."""
    ev = []
    t = t0
    for k, byte in enumerate(data):
        bits = [0] + [(byte >> i) & 1 for i in range(8)] + [0 if k == bad_stop_at else 1]
        for i, lv in enumerate(bits):
            ev.append((t + i * BIT, lv))
        if k == bad_stop_at:                 # back to idle for one bit, so the next start bit has an edge
            ev.append((t + 10 * BIT, 1))
            t += BIT
        t += 10 * BIT
    return ev


def write_la(path, channels, t_end):
    """channels: {name: [(t, level)]}; every channel starts at 1 (an event at t = -1e-6 sets another start)."""
    names = list(channels)
    events = sorted({round(t, 9) for evs in channels.values() for t, _ in evs} | {-1e-6, round(t_end, 9)})
    state = {n: 1 for n in names}
    idx = {n: 0 for n in names}
    ev = {n: sorted(channels[n]) for n in names}
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Time [s]'] + names)
        for t in events:
            for n in names:
                while idx[n] < len(ev[n]) and round(ev[n][idx[n]][0], 9) <= t:
                    state[n] = ev[n][idx[n]][1]
                    idx[n] += 1
            w.writerow([f'{t:.9f}'] + [state[n] for n in names])


def ibus_stream(t0, t1, period=0.007, frames=None, gap_at=None):
    ev, t, k = [], t0, 0
    while t < t1:
        if gap_at is not None and abs(t - gap_at) < period / 2:
            t += 0.012                       # one long gap: P = 12 ms
        fr = frames(k) if frames else frame()
        ev += uart_edges(t, fr)
        t += period
        k += 1
    return ev


@pytest.fixture(autouse=True)
def short_limits(monkeypatch):
    """Smaller sizes so the synthetic captures stay small: 100 frames for (a), 5 s of wire for (b)."""
    monkeypatch.setattr(t12, 'MIN_FRAMES_A', 100)
    monkeypatch.setattr(t12, 'MIN_WIRE_S', 5.0)


def test_spec_numbers():
    import importlib
    m = importlib.reload(t12)
    assert (m.P_MAX_LIMIT_MS, m.T_STOP_LIMIT_MS, m.MIN_FRAMES_A, m.MIN_WIRE_S, m.MIN_LONG_S, m.REPS_D) == \
        (8.0, 100.0, 1000, 60.0, 1800.0, 5)


# ── a ──
def run_part(tmp_path, argv):
    out = tmp_path / 'out'
    code = t12.main(argv + ['--out', str(out)])
    return code, (json.load(open(out / f'T12_{argv[0]}_summary.json', encoding='utf-8')) if code != 2 else None)


def test_a_good_frames_pass(tmp_path, capsys):
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.9)}, 1.0)
    code, s = run_part(tmp_path, ['a', '--la', str(p), '--ch-ibus', 'Channel 0', '--swa-expect', '2000'])
    assert code == 0, s
    assert s['frames'] >= 100 and s['bad_frames'] == 0
    assert 6.9 < s['p_max_ms'] < 7.1
    assert capsys.readouterr().out.strip().endswith('#ket_qua,ma=0')


@pytest.mark.parametrize('kind', ['sum', 'swc', 'swa', 'mid', 'stop', 'short'])
def test_a_bad_frame_found(tmp_path, kind):
    def fr(k):
        if k != 60:
            return frame()
        if kind == 'sum':
            return frame(bad_sum=True)
        if kind == 'swc':
            return frame(swc=1500)
        if kind == 'swa':
            return frame(swa=1000)
        if kind == 'mid':
            return frame(mid=1499)
        return frame()[:31] if kind == 'short' else frame()
    ev = ibus_stream(0.001, 0.9, frames=fr)
    if kind == 'stop':                     # stop bit of one byte of frame 60 at 0
        t_fr = 0.001 + 60 * 0.007
        ev = [e for e in ev if not (t_fr <= e[0] < t_fr + 32 * 10 * BIT)] + uart_edges(t_fr, frame(), bad_stop_at=5)
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ev}, 1.0)
    code, s = run_part(tmp_path, ['a', '--la', str(p), '--ch-ibus', 'Channel 0', '--swa-expect', '2000'])
    assert code == 1, s
    assert s['bad_frames'] >= 1


def test_a_short_glitch_is_not_a_byte(tmp_path):
    """A 1 µs low spike in the gap between two frames (shorter than half a bit) is not a start bit."""
    ev = ibus_stream(0.001, 0.9)
    t_g = 0.001 + 30 * 0.007 + 0.005
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ev + [(t_g, 0), (t_g + 1e-6, 1)]}, 1.0)
    code, s = run_part(tmp_path, ['a', '--la', str(p), '--ch-ibus', 'Channel 0', '--swa-expect', '2000'])
    assert code == 0 and s['bad_frames'] == 0, s


def test_a_few_frames_or_no_swa_is_code3(tmp_path):
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.3)}, 0.4)
    code, _ = run_part(tmp_path, ['a', '--la', str(p), '--ch-ibus', 'Channel 0', '--swa-expect', '2000'])
    assert code == 3
    p2 = tmp_path / 'a2.csv'
    write_la(p2, {'Channel 0': ibus_stream(0.001, 0.9)}, 1.0)
    code, _ = run_part(tmp_path, ['a', '--la', str(p2), '--ch-ibus', 'Channel 0'])
    assert code == 3


def test_a_wrong_channel_is_input_error(tmp_path):
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.5)}, 0.6)
    assert t12.main(['a', '--la', str(p), '--ch-ibus', 'Channel 3', '--out', str(tmp_path / 'o')]) == 2
    bad = tmp_path / 'bad.csv'
    bad.write_text('Time,Channel 0\n0,1\n1,1\n')
    assert t12.main(['a', '--la', str(bad), '--ch-ibus', 'Channel 0', '--out', str(tmp_path / 'o')]) == 2


# ── session folder for b, c ──
T0 = datetime.datetime(2026, 11, 20, 23, 50, 0).timestamp()      # crosses midnight in the long run


def hhmmss(t):
    return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]


def make_session(tmp_path, name, dur_s, h7_windows=None, esp_lines=(), motor=None, run_ends=1, env='ladrc',
                 swa_segments=None):
    sd = tmp_path / 'sess'
    (sd / 'frames').mkdir(parents=True)
    (sd / 'pi').mkdir()
    t1 = T0 + dur_s + 2
    json.dump(dict(runs=[dict(name=name, t0=T0, t1=t1, esp32_fw=[dict(sha='5bde4c5', dirty=0, env=env)])]),
              open(sd / 'session.json', 'w'))
    with open(sd / 'h7_COM3.txt', 'w') as f:
        for t, s in (h7_windows or []):
            f.write(f'{hhmmss(t)} > {s}\n')
    with open(sd / 'esp32_COM5.txt', 'w') as f:
        for t, s in esp_lines:
            f.write(f'{hhmmss(t)} > {s}\n')
    # frame log: 10 Hz is enough for the SWA segments (tool reads only t_send_ns, mosi byte 20)
    n = int((dur_s + 2) * 10)
    t_ns = (np.arange(n) * 0.1 * 1e9).astype(np.int64)
    mosi = np.zeros((n, 48), dtype=np.uint8)
    for a, b in (swa_segments or [(1.0, 1.0 + dur_s)]):
        mosi[(t_ns >= a * 1e9) & (t_ns <= b * 1e9), 20] |= 1 << 3
    np.savez(sd / 'frames' / f'{name}_frames.npz', t_send_ns=t_ns, mosi=mosi, miso=np.zeros((n, 48), np.uint8))
    with open(sd / 'pi' / f'{name}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['log_seq', 'timestamp_us', 'motor_on'])
        for k, (ts, m) in enumerate(motor or []):
            w.writerow([k, ts, m])
    with open(sd / 'pi' / f'{name}.csv.events.txt', 'w') as f:
        for j in range(run_ends):
            for c in range(3):
                f.write(f'#run_end,seq={1000 * j + c + 1},last_data_seq={1000 * j},log_qdrop=0,log_send_err=0\n')
    return sd


def ibus_line(win, frames, pmax, en, total, n=None):
    return (f'IBUS: win={win} on=1 frames={frames} P=7.01..{pmax:.2f} ms n={n if n is not None else frames} '
            f'late=0 tgap=150 us en={en} total={total} swa={frames}/{frames} chg=0 now=1')


def h7_lines(n_win, pmax=7.09, en_at=(1,), skip=None, start_win=10):
    out, total = [], 5000
    out.append((T0 - 3, ibus_line(start_win, 0, 0, 0, total, n=0).replace('P=7.01..0.00', 'P=0.00..0.00')))
    for k in range(1, n_win + 1):
        fr = 1418
        total += fr
        if skip == k:
            continue
        out.append((T0 + 10 * k - 3, ibus_line(start_win + k, fr, pmax if k == 3 else 7.09, int(k in en_at), total)))
    return out


def test_b_pass_and_faults(tmp_path):
    dur = 60
    la = tmp_path / 'w.csv'
    write_la(la, {'Channel 0': ibus_stream(0.001, 6.0)}, 6.1)
    nw = 7
    base = ['b', '--run', 'T12B', '--la', str(la), '--ch-ibus', 'Channel 0']
    for case, kw, want in [('ok', {}, 0), ('pmax', dict(pmax=8.2), 1), ('restart', dict(en_at=(1, 4)), 1),
                           ('gap', dict(skip=4), 3)]:
        d = tmp_path / case
        d.mkdir()
        sd = make_session(d, 'T12B', dur, h7_windows=h7_lines(nw, **kw))
        code, s = run_part(d, base + ['--session', str(sd)])
        assert code == want, (case, s)
    d = tmp_path / 'nola'
    d.mkdir()
    sd = make_session(d, 'T12B', dur, h7_windows=h7_lines(nw))
    code, _ = run_part(d, ['b', '--run', 'T12B', '--session', str(sd)])
    assert code == 3


def test_b_wire_gap_fails(tmp_path):
    la = tmp_path / 'w.csv'
    write_la(la, {'Channel 0': ibus_stream(0.001, 6.0, gap_at=3.0)}, 6.1)
    sd = make_session(tmp_path, 'T12B', 60, h7_windows=h7_lines(7))
    code, s = run_part(tmp_path, ['b', '--run', 'T12B', '--la', str(la), '--ch-ibus', 'Channel 0',
                                  '--session', str(sd)])
    assert code == 1 and s['wire']['p_max_ms'] > 8, s


def long_motor(dur_s, off_at=None, end_early=0.0):
    rows, t = [], 0
    for k in range(int((dur_s + 2) * 10)):
        ts = int(k * 100_000)
        on = 1.0 <= k / 10 <= 1.0 + dur_s - end_early
        if off_at is not None and abs(k / 10 - off_at) < 0.05:
            on = False
        rows.append((ts, int(on)))
    return rows


@pytest.mark.parametrize('case,want', [('ok', 0), ('udp_pair', 1), ('serial_pair', 1), ('run_end', 1),
                                       ('early', 1), ('short', 3), ('s06_load', 3), ('two_segments', 3)])
def test_c(tmp_path, case, want):
    dur = 1800 + 5 if case != 'short' else 600
    esp = [(T0 + 1, 'I (1) MOTOR: Motor enabled'), (T0 + dur + 1.5, 'I (2) MOTOR: Motor disabled')]
    if case == 'serial_pair':
        esp[1:1] = [(T0 + 900, 'I (3) MOTOR: Motor disabled'), (T0 + 900.01, 'I (4) MOTOR: Motor enabled')]
    kw = dict(esp_lines=esp, motor=long_motor(dur, off_at=900 if case == 'udp_pair' else None,
                                              end_early=5.0 if case == 'early' else 0.0),
              run_ends=2 if case == 'run_end' else 1, env='s06_load' if case == 's06_load' else 'ladrc')
    if case == 'two_segments':
        kw['swa_segments'] = [(1.0, 900.0), (901.0, 1.0 + dur)]
    sd = make_session(tmp_path, 'T12C', dur, **kw)
    code, s = run_part(tmp_path, ['c', '--session', str(sd), '--run', 'T12C'])
    assert code == want, (case, s)


# ── d ──
def stop_capture(path, n_stops=1, t_stop=0.06, en_fall=True, ibus_keeps=False, en_low_before=False):
    """CS active 2 s (1 kHz pulses), then quiet 3 s; EN falls t_stop after the last CS edge; iBUS stops
    50 ms after it (or keeps going)."""
    cs, en, ib, t = [], [(-1e-6, 0 if en_low_before else 1)], [], 0.0
    for s in range(n_stops):
        for k in range(1200):
            tk = t + k * 1e-3
            cs += [(tk, 0), (tk + 40e-6, 1)]
        last = t + 1199e-3 + 40e-6
        ib += ibus_stream(t + 0.0005, last + (2.0 if ibus_keeps else 0.045))
        if en_fall:
            en.append((last + t_stop, 0))
        t = last + 3.0
        if s + 1 < n_stops:
            en.append((t - 0.5, 1))
    write_la(path, {'CS': cs, 'EN': en, 'IBUS': ib}, t + 0.1)


D_ARGS = ['--ch-ibus', 'IBUS', '--ch-en', 'EN', '--ch-cs', 'CS']


def test_d_five_stops_pass(tmp_path):
    p = tmp_path / 'd.csv'
    stop_capture(p, n_stops=5)
    code, s = run_part(tmp_path, ['d', '--la', str(p)] + D_ARGS)
    assert code == 0, s
    assert s['valid'] == 5 and all(40 < x['t_stop_ms'] < 80 for x in s['stops'])
    assert all(x['ibus_stopped'] for x in s['stops'])


def test_d_files_add_up(tmp_path):
    ps = []
    for k in range(5):
        p = tmp_path / f'd{k}.csv'
        stop_capture(p)
        ps += ['--la', str(p)]
    code, s = run_part(tmp_path, ['d'] + ps + D_ARGS)
    assert code == 0 and s['valid'] == 5


@pytest.mark.parametrize('kw,want', [(dict(t_stop=0.15), 1), (dict(en_fall=False), 1), (dict(ibus_keeps=True), 1),
                                     (dict(n_stops=4), 3), (dict(en_low_before=True), 3)])
def test_d_faults(tmp_path, kw, want):
    p = tmp_path / 'd.csv'
    n = kw.pop('n_stops', 5)
    stop_capture(p, n_stops=n, **kw)
    code, s = run_part(tmp_path, ['d', '--la', str(p)] + D_ARGS)
    assert code == want, s
