"""tools/s06_t12_check.py (S06 T12, iBUS of the H7) on synthetic Logic 2 raw CSV files and synthetic
hil_bench_session folders: good captures pass, and each fault the spec row names (bad frame, P over 8 ms,
iBUS restarted inside the run, motor off-on inside a long run, motor off early, EN not falling, too late or
coming back, iBUS not stopping) is found; missing evidence gives code 3. Tests named t12c<n> are the counter-
examples of Codex Sol round 1 (03_CODE/docs/review/2026-11-17_Tham_dinh_S06_T12_vong1.md)."""
import base64
import csv
import datetime
import json
import os
import shutil
import sys

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [HERE, os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
import s06_t12_check as t12  # noqa: E402
import agv_logger as logger  # noqa: E402

BIT = 1.0 / 115200
FW = dict(sha='f8bd538abcde', dirty=0, env='ladrc')
EXPECT = ['--expect-esp32', 'f8bd538']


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


def uart_edges(t0, data, bad_stop_at=None, pause_after=None, pause=0.0):
    """(time, level) changes of 8N1 bytes sent back to back from t0; optional idle pause after byte index."""
    ev, t = [], t0
    for k, byte in enumerate(data):
        bits = [0] + [(byte >> i) & 1 for i in range(8)] + [0 if k == bad_stop_at else 1]
        for i, lv in enumerate(bits):
            ev.append((t + i * BIT, lv))
        if k == bad_stop_at:                 # back to idle for one bit, so the next start bit has an edge
            ev.append((t + 10 * BIT, 1))
            t += BIT
        t += 10 * BIT
        if k == pause_after:
            t += pause
    return ev


def write_la(path, channels, t_end, t_start=-1e-6):
    """channels: {name: [(t, level)]}; every channel starts at 1 (an event at t_start sets another start)."""
    names = list(channels)
    events = sorted({round(t, 9) for evs in channels.values() for t, _ in evs if t >= t_start}
                    | {round(t_start, 9), round(t_end, 9)})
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


def ibus_stream(t0, t1, period=0.007, frames=None, gap_at=None, edges=None):
    ev, t, k = [], t0, 0
    while t < t1:
        if gap_at is not None and abs(t - gap_at) < period / 2:
            t += 0.012                       # one long gap: P = 12 ms
        fr = frames(k) if frames else frame()
        ev += (edges(k, t, fr) if edges else uart_edges(t, fr))
        t += period
        k += 1
    return ev


@pytest.fixture(autouse=True)
def short_limits(monkeypatch):
    """Smaller sizes so the synthetic captures stay small: 100 frames for (a), 5 s of wire for (b)."""
    monkeypatch.setattr(t12, 'MIN_FRAMES_A', 100)
    monkeypatch.setattr(t12, 'MIN_WIRE_S', 5.0)


def test_spec_numbers():
    src = open(os.path.join(ROOT, 'tools', 's06_t12_check.py'), encoding='utf-8').read()
    for line in ('P_MAX_LIMIT_MS = 8.0', 'T_STOP_LIMIT_MS = 80.0', 'MIN_FRAMES_A = 1000', 'MIN_WIRE_S = 60.0',
                 'MIN_LONG_S = 30 * 60.0', 'REPS_D = 5'):
        assert line in src


def run_part(tmp_path, argv, out='out'):
    if '--la' in argv and '--la-ppm' not in argv:
        argv = argv + ['--la-ppm', '0']  # exact synthetic clock
    if argv[0] in ('c', 'd') and '--expect-esp32' not in argv:
        argv = argv + EXPECT
    if argv[0] == 'd' and '--session' not in argv:
        argv = argv + ['--session', str(kill_session(tmp_path))]
    if argv[0] == 'b' and '--la' in argv and '--la-sample-hz' not in argv:
        argv = argv + LA_RATE
    o = tmp_path / out
    code = t12.main(argv + ['--out', str(o)])
    return code, (json.load(open(o / f'T12_{argv[0]}_summary.json', encoding='utf-8')) if code != 2 else None)


A = ['--ch-ibus', 'Channel 0', '--swa-expect', '2000']


# ── a ──
def test_a_good_frames_pass(tmp_path, capsys):
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.9)}, 1.0)
    code, s = run_part(tmp_path, ['a', '--la', str(p)] + A)
    assert code == 0, s
    assert s['frames'] >= 100 and s['bad_frames'] == 0 and s['edge_frames_dropped'] == 0
    assert 6.9 < s['p_max_ms'] < 7.1
    assert capsys.readouterr().out.strip().endswith('#ket_qua,ma=0')


@pytest.mark.parametrize('kind', ['sum', 'swc', 'swa', 'mid', 'stop', 'short'])
def test_a_bad_frame_found(tmp_path, kind):
    def fr(k):
        if k != 60:
            return frame()
        return dict(sum=frame(bad_sum=True), swc=frame(swc=1500), swa=frame(swa=1000), mid=frame(mid=1499),
                    short=frame()[:31], stop=frame())[kind]
    ev = ibus_stream(0.001, 0.9, frames=fr)
    if kind == 'stop':                       # stop bit of byte 5 of frame 60 at 0
        t_fr = 0.001 + 60 * 0.007
        ev = [e for e in ev if not (t_fr <= e[0] < t_fr + 32 * 10 * BIT)] + uart_edges(t_fr, frame(), bad_stop_at=5)
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ev}, 1.0)
    code, s = run_part(tmp_path, ['a', '--la', str(p)] + A)
    assert code == 1, s
    assert s['bad_frames'] >= 1


def test_a_short_glitch_is_not_a_byte(tmp_path):
    """A 1 µs low spike in the gap between two frames (shorter than half a bit) is not a start bit."""
    t_g = 0.001 + 30 * 0.007 + 0.005
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.9) + [(t_g, 0), (t_g + 1e-6, 1)]}, 1.0)
    code, s = run_part(tmp_path, ['a', '--la', str(p)] + A)
    assert code == 0 and s['bad_frames'] == 0, s


def test_t12c1_bad_whole_edge_frames_are_scored(tmp_path):
    """First and last frames are whole (well inside the file) but wrong: they count (old code dropped them)."""
    def fr(k):
        return frame(bad_sum=True) if k in (0, 127) else frame()
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.010, 0.9, frames=fr)}, 0.95)
    code, s = run_part(tmp_path, ['a', '--la', str(p)] + A)
    assert code == 1 and s['bad_frames'] == 2 and s['edge_frames_dropped'] == 0, s


def test_t12c1_cut_edge_frames_dropped(tmp_path):
    """A capture that starts inside a frame and ends inside one: the two cut frames are not counted as bad."""
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.9)}, 0.001 + 127 * 0.007 + 0.0015, t_start=0.0025)
    code, s = run_part(tmp_path, ['a', '--la', str(p)] + A)
    assert code == 0 and s['edge_frames_dropped'] == 2, s


def test_t12c2_byte_pause_inside_frame(tmp_path):
    """16 bytes, a 3 ms pause (late tick), then the other 16: one good frame, not two bad halves."""
    def e(k, t, fr):
        return uart_edges(t, fr, pause_after=15 if k == 40 else None, pause=0.003)
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.9, period=0.0075, edges=e)}, 1.0)
    code, s = run_part(tmp_path, ['a', '--la', str(p)] + A)
    assert code == 0 and s['bad_frames'] == 0 and s['byte_gap_max_ms'] > 2.9, s


def test_a_few_frames_or_no_swa_is_code3(tmp_path):
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.3)}, 0.4)
    assert run_part(tmp_path, ['a', '--la', str(p)] + A)[0] == 3
    p2 = tmp_path / 'a2.csv'
    write_la(p2, {'Channel 0': ibus_stream(0.001, 0.9)}, 1.0)
    assert run_part(tmp_path, ['a', '--la', str(p2), '--ch-ibus', 'Channel 0'], out='o2')[0] == 3


def test_a_input_errors(tmp_path):
    p = tmp_path / 'a.csv'
    write_la(p, {'Channel 0': ibus_stream(0.001, 0.5)}, 0.6)
    assert run_part(tmp_path, ['a', '--la', str(p), '--ch-ibus', 'Channel 3'])[0] == 2
    bad = tmp_path / 'bad.csv'
    bad.write_text('Time,Channel 0\n0,1\n1,1\n')
    assert run_part(tmp_path, ['a', '--la', str(bad), '--ch-ibus', 'Channel 0'])[0] == 2
    nan = tmp_path / 'nan.csv'                                  # T12C-18
    nan.write_text('Time [s],Channel 0\n0,1\n0.5,1\nnan,1\n')
    assert run_part(tmp_path, ['a', '--la', str(nan), '--ch-ibus', 'Channel 0'])[0] == 2


def test_t12c16_rounding():
    assert t12.p_stats([0.1, 0.108])[1] == 8.0                 # 8.000000000002672 before rounding
    assert t12.ns_round((34.89136 - 34.79136) * 1e3) == 100.0


# ── session folder for b, c ──
T0 = datetime.datetime(2026, 11, 20, 23, 50, 0).timestamp()      # the long run crosses midnight
BASE_NS = 5_000_000_000_000                                      # Pi monotonic clock of the frame log


def hhmmss(t):
    return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]


def data_line(seq, ts_us, motor):
    fields = ['0'] * len(logger.COLUMNS)
    for key, value in (('timestamp_us', ts_us), ('log_seq', seq), ('motor_on', motor)):
        fields[logger.COL[key]] = str(value)
    return ','.join(fields)


def raw_packet(line, ns):
    return dict(ip='192.168.1.181', t_mono_ns=ns, b64=base64.b64encode(line.encode()).decode())


def make_session(d, name, dur_s, h7_windows=(), esp_lines=(), motor=((0, 0), (1, 1), (2, 1), (3, 0)),
                 run_ends=None, env='ladrc', swa_segments=None, profile=None, holes=0, t0=T0, extra_files=True):
    """run_ends: [(last_data_seq, seconds after the frame log start the Pi got it)]; default one, 30 ms after the
    last SWA-on frame."""
    sd = d / 'sess'
    (sd / 'frames').mkdir(parents=True)
    (sd / 'pi').mkdir()
    t1 = t0 + dur_s + 2
    rec = dict(name=name, t0=t0, t1=t1, esp32_fw=[dict(FW, env=env)])
    if profile:
        rec['s06'] = dict(profile=profile, duration=dur_s)
    json.dump(dict(runs=[rec]), open(sd / 'session.json', 'w'))
    with open(sd / 'h7_COM3.txt', 'w') as f:
        for t, s in h7_windows:
            f.write(f'{hhmmss(t)} > {s}\n')
    with open(sd / 'esp32_COM5.txt', 'w') as f:
        for t, s in esp_lines:
            f.write(f'{hhmmss(t)} > {s}\n')
    n = int((dur_s + 2) * 10)                 # 10 Hz is enough: the tool reads the SWA bit and the frame times
    t_ns = BASE_NS + (np.arange(n) * 100_000_000).astype(np.int64)
    mosi = np.zeros((n, 48), dtype=np.uint8)
    segs = swa_segments or [(1.0, 1.0 + dur_s)]
    for a, b in segs:
        mosi[(t_ns >= BASE_NS + a * 1e9) & (t_ns <= BASE_NS + b * 1e9), 20] |= 1 << 3
    np.savez(sd / 'frames' / f'{name}_frames.npz', t_send_ns=t_ns, mosi=mosi, miso=np.zeros((n, 48), np.uint8))
    if not extra_files:
        return sd
    with open(sd / 'pi' / f'{name}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['log_seq', 'timestamp_us', 'motor_on'])
        for seq, m in motor:
            w.writerow([seq, seq * 10_000, m])
    ends = run_ends if run_ends is not None else [(500, segs[-1][1] + 0.03)]
    with open(sd / 'pi' / f'{name}.csv.raw.jsonl', 'w') as f:
        f.write(json.dumps(raw_packet(data_line(0, 0, motor[0][1]), BASE_NS)) + '\n')
        for L, ts in ends:
            rx = int(BASE_NS + ts * 1e9)
            f.write(json.dumps(raw_packet(data_line(L, int(ts * 1e6), 1), rx)) + '\n')
            for c in range(3):
                line = f'#run_end,seq={L + c + 1},last_data_seq={L},log_qdrop=0,log_send_err=0\n'
                f.write(json.dumps(raw_packet(line, rx + c * 1000)) + '\n')
    json.dump(dict(status='closed', mode='strict', src_ip='192.168.1.181', segments=[dict(segment=0, seq_holes=holes, consistent=True,
                                                   run_end_groups=[dict(last_data_seq=L) for L, _ in ends])]),
              open(sd / 'pi' / f'{name}.csv.summary.json', 'w'))
    return sd


def ibus_line(win, frames, pmax, en, total, on=1):
    p = f'7.01..{pmax:.2f}' if frames else '0.00..0.00'
    return (f'IBUS: win={win} on={on if frames else 0} frames={frames} P={p} ms n={frames} '
            f'late=0 tgap=150 us en={en} total={total} swa={frames}/{frames} chg=0 now=1')


def h7_lines(n_win, pmax=7.09, en_at=(1,), skip=None, pre_frames=0, post_empty=True, t0=T0):
    """Window lines: one before t0 (empty unless pre_frames), n_win busy windows, then an empty one after t1."""
    out, total, w = [], 5000, 10
    total += pre_frames
    out.append((t0 - 3, ibus_line(w, pre_frames, 7.09, 0, total)))
    for k in range(1, n_win + 1):
        total += 1418
        if skip != k:
            out.append((t0 + 10 * k - 3, ibus_line(w + k, 1418, pmax if k == 3 else 7.09, int(k in en_at), total)))
    if post_empty:
        out.append((t0 + 10 * (n_win + 1) - 3, ibus_line(w + n_win + 1, 0, 0, 0, total)))
    return out


B_DUR = 60


@pytest.fixture
def wire(tmp_path):
    la = tmp_path / 'w.csv'
    write_la(la, {'Channel 0': ibus_stream(0.001, 6.0)}, 6.0)
    return la


@pytest.mark.parametrize('case,kw,want', [
    ('ok', {}, 0), ('pmax', dict(pmax=8.2), 1), ('restart', dict(en_at=(1, 4)), 1), ('gap', dict(skip=4), 3),
    ('t12c4_pre_busy', dict(pre_frames=200), 3), ('t12c4_no_post', dict(post_empty=False), 3)])
def test_b_h7(tmp_path, wire, case, kw, want):
    sd = make_session(tmp_path, 'T2H', B_DUR, h7_windows=h7_lines(6, **kw), profile='heavy')
    code, s = run_part(tmp_path, ['b', '--run', 'T2H', '--la', str(wire), '--ch-ibus', 'Channel 0',
                                  '--session', str(sd)])
    assert code == want, (case, s)


def test_b_no_la_or_not_heavy_is_code3(tmp_path, wire):
    sd = make_session(tmp_path, 'T2H', B_DUR, h7_windows=h7_lines(6), profile='heavy')
    assert run_part(tmp_path, ['b', '--run', 'T2H', '--session', str(sd)])[0] == 3
    d2 = tmp_path / 'light'
    d2.mkdir()
    sd2 = make_session(d2, 'T2H', B_DUR, h7_windows=h7_lines(6), profile='t3')     # T12C-21
    assert run_part(d2, ['b', '--run', 'T2H', '--la', str(wire), '--ch-ibus', 'Channel 0', '--session', str(sd2)])[0] == 3


def test_b_wire_gap_fails(tmp_path):
    la = tmp_path / 'w.csv'
    write_la(la, {'Channel 0': ibus_stream(0.001, 6.0, gap_at=3.0)}, 6.0)
    sd = make_session(tmp_path, 'T2H', B_DUR, h7_windows=h7_lines(6), profile='heavy')
    code, s = run_part(tmp_path, ['b', '--run', 'T2H', '--la', str(la), '--ch-ibus', 'Channel 0', '--session', str(sd)])
    assert code == 1 and s['wire']['p_max_ms'] > 8, s


def test_t12c4_post_window_busy_is_code3(tmp_path, wire):
    """The window printed after t1 still has frames (no empty window after the run): code 3, even though the
    windows are continuous and every P is in range."""
    lines = h7_lines(6)
    t_post, _ = lines[-1]
    lines[-1] = (t_post, ibus_line(17, 1418, 7.09, 0, 5000 + 7 * 1418))
    sd = make_session(tmp_path, 'T2H', B_DUR, h7_windows=lines, profile='heavy')
    code, s = run_part(tmp_path, ['b', '--run', 'T2H', '--la', str(wire), '--ch-ibus', 'Channel 0',
                                  '--session', str(sd)])
    assert code == 3 and s['h7']['post_empty'] is False, s


def test_t12c15_wire_capture_length_at_the_limit(tmp_path):
    """The capture is exactly 5 s (limit patched to 5 s): passes; 4.9 s: code 3."""
    sd = make_session(tmp_path, 'T2H', B_DUR, h7_windows=h7_lines(6), profile='heavy')
    for end, want in ((5.0, 0), (4.9, 3)):
        la = tmp_path / f'w{end}.csv'
        # Last packet ends exactly at 5 s (or 4.9 s) after the first start.
        count = round(end / 0.007)
        period = (end - t12.FRAME_S) / count
        write_la(la, {'Channel 0': ibus_stream(0.001, 0.001 + end - 0.001, period=period)}, end + 0.002)
        code, s = run_part(tmp_path, ['b', '--run', 'T2H', '--la', str(la), '--ch-ibus', 'Channel 0',
                                      '--session', str(sd)], out=f'o{end}')
        assert code == want, (end, s)


def test_t12c6_session_before_midnight_run_after(tmp_path, wire):
    """The log starts on day D at 23:50, the run starts on D+1 at 00:10."""
    t0 = datetime.datetime(2026, 11, 21, 0, 10, 0).timestamp()
    early = [(T0, 'boot line')]
    sd = make_session(tmp_path, 'T2H', B_DUR, h7_windows=early + h7_lines(6, t0=t0), profile='heavy', t0=t0)
    code, s = run_part(tmp_path, ['b', '--run', 'T2H', '--la', str(wire), '--ch-ibus', 'Channel 0', '--session', str(sd)])
    assert code == 0 and s['h7']['windows'] == 7, s


# ── c ──
C_DUR = 1800 + 5
ESP_OK = [(T0 - 1, 'heartbeat'), (T0 + 1, 'I (1) MOTOR: Motor enabled'), (T0 + C_DUR + 1.5, 'I (2) MOTOR: Motor disabled')]


@pytest.mark.parametrize('case,want', [
    ('ok', 0), ('udp_pair', 1), ('serial_pair', 1), ('t12c7_early_half_second', 1), ('t12c7_run_end_mid', 1),
    ('short', 3), ('s06_load', 3), ('t12c9_two_segments', 3), ('t12c8_holes', 3), ('t12c8_no_run_end', 3),
    ('t12c8_serial_cut', 3), ('t12c17_no_raw', 3)])
def test_c(tmp_path, case, want):
    dur = C_DUR if case != 'short' else 600
    esp = list(ESP_OK) if case != 'short' else [*ESP_OK[:2], (T0 + 601.5, 'I (2) MOTOR: Motor disabled')]
    kw = dict(esp_lines=esp)
    last_on = 1.0 + dur
    if case == 'udp_pair':
        kw['motor'] = ((0, 0), (1, 1), (2, 0), (3, 1), (4, 0))
    if case == 'serial_pair':
        esp[2:2] = [(T0 + 900, 'I (3) MOTOR: Motor disabled'), (T0 + 900.01, 'I (4) MOTOR: Motor enabled')]
    if case == 't12c7_early_half_second':          # motor off 0.5 s before the Pi stops SWA, not back on
        kw['run_ends'] = [(500, last_on - 0.5)]
    if case == 't12c7_run_end_mid':                 # a 10 ms off-on pair seen only as a #run_end group
        kw['run_ends'] = [(300, 900.0), (500, last_on + 0.03)]
    if case == 's06_load':
        kw['env'] = 's06_load'
    if case == 't12c9_two_segments':                # two commanded on periods: not one long run (code 3 first)
        kw['swa_segments'] = [(1.0, 900.0), (901.0, 1.0 + dur)]
        kw['run_ends'] = [(300, 900.03), (500, last_on + 0.03)]
        esp[2:2] = [(T0 + 900, 'I (3) MOTOR: Motor disabled'), (T0 + 901.02, 'I (4) MOTOR: Motor enabled')]
    if case == 't12c8_holes':
        kw['holes'] = 3
    if case == 't12c8_no_run_end':
        kw['run_ends'] = []
    if case == 't12c8_serial_cut':
        kw['esp_lines'] = esp[:2]
    sd = make_session(tmp_path, 'T12C', dur, **kw)
    if case == 't12c17_no_raw':
        os.remove(sd / 'pi' / 'T12C.csv.raw.jsonl')
    code, s = run_part(tmp_path, ['c', '--session', str(sd), '--run', 'T12C'])
    assert code == want, (case, s)


def test_c_no_main_envs_option(tmp_path):                  # T12C-20: the env list is not an option
    with pytest.raises(SystemExit):
        t12.main(['c', '--session', str(tmp_path), '--run', 'X', '--main-envs', 's06_load', '--out', str(tmp_path)])


def test_t12c7_run_end_half_second_early_with_full_motor_log(tmp_path):
    """The UDP motor log covers the whole run at 100 Hz (motor on for all but about 0.5 s of the SWA-on time), and
    the Pi got the only #run_end group 0.5 s before the last SWA-on frame: motor off outside the command, code 1.
    No end tolerance (T12C-7)."""
    last_on = 1.0 + C_DUR
    n_on = int(round((C_DUR - 0.5) * 100))
    motor = [(0, 0)] + [(k, 1) for k in range(1, n_on + 1)] + [(n_on + 1, 0)]
    sd = make_session(tmp_path, 'T12C', C_DUR, esp_lines=list(ESP_OK), motor=motor,
                      run_ends=[(n_on, last_on - 0.5)])
    with open(sd / 'pi' / 'T12C.csv.events.txt', 'w') as f:      # what the earlier tool read
        f.write(f'#run_end,seq={n_on + 1},last_data_seq={n_on},log_qdrop=0,log_send_err=0\n')
    code, s = run_part(tmp_path, ['c', '--session', str(sd), '--run', 'T12C'])
    assert code == 1 and s['run_end']['before_last_on'] == [n_on], s


def test_t12c18_bad_frame_log_shape_is_input_error(tmp_path):
    sd = make_session(tmp_path, 'T12C', C_DUR, esp_lines=ESP_OK)
    np.savez(sd / 'frames' / 'T12C_frames.npz', t_send_ns=np.arange(5), mosi=np.zeros((5, 20), np.uint8))
    assert run_part(tmp_path, ['c', '--session', str(sd), '--run', 'T12C'])[0] == 2


def test_t12c15_swa_duration_to_first_off_frame():
    """1 kHz: SWA on from frame 1000 to 1800999 (last on), first off frame 1801000: 1800.000 s, not 1799.999."""
    t = np.array([0, 1_000_000_000, 1_800_999_000_000, 1_801_000_000_000], dtype=np.int64)
    mosi = np.zeros((4, 48), np.uint8)
    mosi[1:3, 20] = 1 << 3
    (a, last, off), = t12.swa_on_segments(t, mosi)
    assert (off - a) / 1e9 == 1800.0


# ── d ──
def stop_capture(path, n_stops=1, t_stop=0.06, en_fall=True, ibus_keeps=False, en_low_before=False,
                 en_up_after=None, no_ibus=False, quiet=3.0, cs_stuck_low_at=None, active_pulses=1200, byte_offsets=()):
    """CS active 1.2 s (1 kHz pulses), then quiet; EN falls t_stop after the last CS rising edge; iBUS stops 45 ms
    after it (or keeps going); EN back to 1 after CS starts again."""
    cs, en, ib, t = [], [(-1e-6, 0 if en_low_before else 1)], [], 0.0
    for s in range(n_stops):
        for k in range(active_pulses):
            tk = t + k * 1e-3
            cs += [(tk, 0), (tk + 40e-6, 1)]
        last = t + (active_pulses - 1) * 1e-3 + 40e-6
        if cs_stuck_low_at is not None:
            cs.append((last + cs_stuck_low_at, 0))
        if not no_ibus:
            ib += ibus_stream(t + 0.0005, last + (quiet - 0.5 if ibus_keeps else 0.045))
        for offset in byte_offsets:
            ib += uart_edges(last + offset, [0xff])
        if en_fall:
            en.append((last + t_stop, 0))
        if en_up_after is not None:
            en.append((last + t_stop + en_up_after, 1))
        t = last + quiet
        if s + 1 < n_stops:
            en.append((t + 0.1, 1))
    write_la(path, {'CS': cs, 'EN': en, 'IBUS': ib}, t + (0.3 if cs_stuck_low_at is None else 0))


LA_RATE = ['--la-sample-hz', '10000000']
D_ARGS = LA_RATE + ['--ch-ibus', 'IBUS', '--ch-en', 'EN', '--ch-cs', 'CS', '--baud-ppm', '0']


def kill_session(path):
    runs = [dict(name=f'D{i}', esp32_fw=[FW], pi_stop=dict(kind='kill', ssh_exit=0)) for i in range(t12.REPS_D)]
    (path / 'session.json').write_text(json.dumps(dict(runs=runs)), encoding='utf-8')
    return path


def test_d_five_stops_pass(tmp_path):
    p = tmp_path / 'd.csv'
    stop_capture(p, n_stops=5)
    code, s = run_part(tmp_path, ['d', '--la', str(p)] + D_ARGS)
    assert code == 0, s
    assert s['valid'] == 5 and all(59 < x['t_stop_ms'] < 61 for x in s['stops'])
    assert all(x['ibus_after_deadline'] == 0 for x in s['stops'])


def test_d_files_add_up(tmp_path):
    ps = []
    for k in range(5):
        p = tmp_path / f'd{k}.csv'
        stop_capture(p, t_stop=0.06 + k * 0.001)
        ps += ['--la', str(p)]
    code, s = run_part(tmp_path, ['d'] + ps + D_ARGS)
    assert code == 0 and s['valid'] == 5


def test_t12c14_same_file_twice_is_input_error(tmp_path):
    p = tmp_path / 'd.csv'
    stop_capture(p)
    assert run_part(tmp_path, ['d'] + ['--la', str(p)] * 5 + D_ARGS)[0] == 2


@pytest.mark.parametrize('kw,want', [
    (dict(t_stop=0.15), 1), (dict(en_fall=False), 1), (dict(ibus_keeps=True), 1), (dict(n_stops=4), 3),
    (dict(en_low_before=True), 3),
    (dict(no_ibus=True), 3),                         # T12C-10: iBUS never ran
    (dict(en_up_after=0.01), 1),                     # T12C-12: EN back to 1 while the link is still lost
    (dict(t_stop=0.15, quiet=0.5), 1),               # T12C-13: a 0.5 s quiet is a link loss
    (dict(cs_stuck_low_at=0.05, t_stop=0.14), 3),    # T12C-11: CS stayed low
])
def test_d_faults(tmp_path, kw, want):
    p = tmp_path / 'd.csv'
    n = kw.pop('n_stops', 5)
    stop_capture(p, n_stops=n, **kw)
    code, s = run_part(tmp_path, ['d', '--la', str(p)] + D_ARGS)
    assert code == want, s


def update_json(path, change):
    data = json.loads(path.read_text(encoding='utf-8'))
    change(data)
    path.write_text(json.dumps(data), encoding='utf-8')


def test_t12c1_full_bad_checksums_at_both_margins(tmp_path):
    path = tmp_path / 'edges.csv'
    stream = ibus_stream(0.001, 0.891, frames=lambda i: frame(bad_sum=i in (0, 127)))
    write_la(path, {'IBUS': stream}, 0.001 + 127 * 0.007 + t12.FRAME_S + 0.0001)
    code, s = run_part(tmp_path, ['a', '--la', str(path), '--ch-ibus', 'IBUS', '--swa-expect', '2000'])
    assert code == 1 and s['bad_kinds'] == {'tong_kiem': 2} and s['edge_frames_dropped'] == 0


@pytest.mark.parametrize('missing', ['udp_prefix', 'serial_prefix'])
def test_t12c8_missing_start_is_insufficient(tmp_path, capsys, missing):
    motor = [(0, 1 if missing == 'udp_prefix' else 0), (1, 1), (2, 0)]
    serial = ESP_OK[1:] if missing == 'serial_prefix' else ESP_OK
    sd = make_session(tmp_path, 'C', C_DUR, motor=motor, esp_lines=serial)
    assert run_part(tmp_path, ['c', '--session', str(sd), '--run', 'C'])[0] == 3
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


@pytest.mark.parametrize('motor,want', [([0, 1, 0], 0), ([0, 1, 0, 1, 0], 1),
                                        ([1, 0], 3), ([0, 1], 3)])
def test_c_wifi_without_laptop_serial(tmp_path, motor, want):
    sd = make_session(tmp_path, 'C', C_DUR, motor=list(enumerate(motor)))
    (sd / 'esp32_COM5.txt').unlink()
    update_json(sd / 'session.json', lambda s: s.update(esp_port=None))
    code, s = run_part(tmp_path, ['c', '--session', str(sd), '--run', 'C'])
    assert code == want and s['esp_source'] == 'wifi'
    assert s['serial'] is None and not s['missing']


def test_r2_1_only_accepted_footer_groups(tmp_path):
    sd = make_session(tmp_path, 'C', C_DUR, esp_lines=ESP_OK, run_ends=[(501, 900), (900, C_DUR + 1.03)])
    summary = sd / 'pi/C.csv.summary.json'
    update_json(summary, lambda s: s['segments'][0]['run_end_groups'].pop(0))
    update_json(summary, lambda s: s.update(src_ip='192.168.1.181'))
    raw = sd / 'pi/C.csv.raw.jsonl'
    packets = [dict(json.loads(line), ip='192.168.1.181') for line in raw.read_text().splitlines()]
    packets.append(dict(packets[-1], ip='192.168.1.9', t_mono_ns=BASE_NS))
    packets.append(dict(packets[-2], b64=base64.b64encode(b'#run_end,last_data_seq=900').decode(),
                        t_mono_ns=BASE_NS))
    raw.write_text(''.join(json.dumps(d) + '\n' for d in packets))
    code, s = run_part(tmp_path, ['c', '--session', str(sd), '--run', 'C'])
    assert code == 0 and s['run_end'] == dict(groups=1, before_last_on=[], after_last_on=1)


def test_r2_2_restart_after_t1_is_ambiguous(tmp_path, wire, capsys):
    lines = h7_lines(8, en_at=(1, 8))
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=lines, profile='heavy')
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H', '--la', str(wire), '--ch-ibus', 'Channel 0'])
    assert code == 3 and s['h7']['post_restart'] and not s['h7']['covered']
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


def test_r2_3_idle_padding_does_not_count(tmp_path):
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=h7_lines(6), profile='heavy')
    la = tmp_path / 'padded.csv'
    write_la(la, {'IBUS': ibus_stream(1, 2)}, 60)
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H', '--la', str(la), '--ch-ibus', 'IBUS'])
    assert code == 3 and 0.99 < s['wire']['capture_s'] < 1.01


def test_b_h7_current_bench_without_la(tmp_path, capsys):
    active = ('IBUS: win=97 on=1 frames=1258 P=7.00..7.09 ms n=1257 late=0 tgap=134 us en=1 total=96240 '
              'swa=1257/1258 chg=1 now=1 off=0 offon=0 offcyc=259..38307')
    lines = [(T0 - 0.2, ibus_line(96, 197, 7.09, 0, 94982, on=0)), (T0 + 10, active),
             (T0 + 20, ibus_line(98, 0, 0, 0, 96240))]
    sd = make_session(tmp_path, 'T2d', 12, h7_windows=lines, profile='heavy')
    update_json(sd / 'session.json', lambda s: s.update(esp_port=None))
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'T2d'])
    assert code == 3 and s['wire'] is None and not s['h7']['pre_empty']
    assert (s['h7']['frames'], s['h7']['p_max_ms'], s['h7']['u_ms']) == (1258, 7.09, 0.1)
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


def test_r2_4_ambiguous_origin_is_input_error(tmp_path, capsys):
    lines = [(T0, 'day 1'), (T0 + 3600, 'after midnight'), (T0 + 86400, 'day 2')]
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=lines, profile='heavy')
    assert run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H'])[0] == 2
    captured = capsys.readouterr()
    assert 'hai ngày gốc' in captured.err and '#ket_qua' not in captured.out


def test_r2_5_non_main_env_without_frames(tmp_path, capsys):
    serial = [*ESP_OK[:2], (T0 + 50, 'Motor enabled'), ESP_OK[-1]]
    sd = make_session(tmp_path, 'C', C_DUR, env='s06_load', esp_lines=serial)
    (sd / 'frames/C_frames.npz').unlink()
    code, s = run_part(tmp_path, ['c', '--session', str(sd), '--run', 'C'])
    assert code == 3 and s['motor_off_count'] == 1
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=khong_du_dieu_kien')


@pytest.mark.parametrize('s06', ['heavy', None, []])
def test_r2_7_s06_type_is_input_error(tmp_path, capsys, s06):
    sd = make_session(tmp_path, 'H', B_DUR)
    update_json(sd / 'session.json', lambda s: s['runs'][0].update(s06=s06))
    assert run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H'])[0] == 2
    assert '#ket_qua' not in capsys.readouterr().out


@pytest.mark.parametrize('p_h7,p_wire,want', [(7.89, 7.9998, 0), (7.90, 7, 3), (8.1, 7, 3),
                                             (8.11, 7, 1), (7.09, 7.9999, 3), (7.09, 8.0001, 3),
                                             (7.09, 8.0004, 1), (8.00, 8.0004, 1)])
def test_r2_6_period_uncertainty(tmp_path, monkeypatch, capsys, p_h7, p_wire, want):
    monkeypatch.setattr(t12, 'MIN_WIRE_S', 0.02)
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=h7_lines(6, pmax=p_h7), profile='heavy')
    la = tmp_path / 'wire.csv'
    write_la(la, {'IBUS': ibus_stream(0.001, 0.08, period=p_wire / 1e3)}, 0.09)
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H', '--la', str(la), '--ch-ibus', 'IBUS'])
    assert code == want and s['wire']['p_max_ms'] == p_wire
    assert s['wire']['u_ms'] == 0.0001 and s['h7']['u_ms'] == 0.1
    if want == 3:
        assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=chua_ket_luan')


def test_r2_8_part_c_duration_and_serial_after_t1(tmp_path):
    # 10 Hz: exactly 1800 s to the first off frame, 1799.9 s to the last on frame.
    serial = [ESP_OK[0], ESP_OK[1], (T0 + 1801, 'Motor disabled'), (T0 + 1804, 'Motor enabled')]
    sd = make_session(tmp_path, 'C', 1800, esp_lines=serial, swa_segments=[(1, 1800.9)])
    code, s = run_part(tmp_path, ['c', '--session', str(sd), '--run', 'C'])
    assert code == 0 and s['swa_on_s'] == 1800 and s['serial']['enabled'] == 1


@pytest.mark.parametrize('delay,want', [(0.0799998, 0), (0.0799999, 3), (0.08, 3), (0.0800001, 3), (0.0800004, 1)])
def test_r2_6_r2_8_stop_uncertainty_and_short_activity(tmp_path, monkeypatch, capsys, delay, want):
    monkeypatch.setattr(t12, 'REPS_D', 1)
    path = tmp_path / 'stop.csv'
    stop_capture(path, active_pulses=201, t_stop=delay)
    code, s = run_part(tmp_path, ['d', '--la', str(path)] + D_ARGS)
    assert code == want and s['valid'] == 1
    assert s['stops'][0]['t_stop_ms'] == round(delay * 1000, 6) and s['stops'][0]['u_ms'] == 0.0001
    if want == 3:
        assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=chua_ket_luan')


@pytest.mark.parametrize('offset,want', [(0.061, 0), (0.08 - 10 * BIT, 3), (0.07995, 1), (0.08, 1), (0.22, 1)])
def test_t12c19_byte_until_end_of_quiet(tmp_path, monkeypatch, offset, want):
    monkeypatch.setattr(t12, 'REPS_D', 1)
    path = tmp_path / 'stop.csv'
    stop_capture(path, t_stop=0.06, byte_offsets=[offset], active_pulses=250)
    code, s = run_part(tmp_path, ['d', '--la', str(path)] + D_ARGS)
    assert code == want and s['stops'][0]['ibus_after_deadline'] == int(want == 1)


def test_t12c11_stuck_low_invalid_with_fast_en(tmp_path):
    path = tmp_path / 'stop.csv'
    stop_capture(path, n_stops=5, cs_stuck_low_at=0.05)
    code, s = run_part(tmp_path, ['d', '--la', str(path)] + D_ARGS)
    assert code == 3 and s['valid'] == 0 and all('cs_khong_nghi_cao' in r['why'] for r in s['stops'])


@pytest.mark.parametrize('rate', [[], ['--la-sample-hz', '0'], ['--la-sample-hz', 'nan']])
def test_timing_requires_positive_sample_rate(tmp_path, rate, capsys):
    args = ['d', '--la', 'unused.csv', '--ch-ibus', 'IBUS', '--ch-en', 'EN', '--ch-cs', 'CS']
    assert run_part(tmp_path, args + rate)[0] == 2
    assert '--la-sample-hz' in capsys.readouterr().err


def wifi_run(tmp_path, first_off_ns, discarded_seq=None):
    motor = [(898, 0), (899, 1), (900, 0)]
    sd = make_session(tmp_path, 'C', C_DUR, motor=motor)
    update_json(sd / 'session.json', lambda s: s.update(esp_port=None))
    end_ns = BASE_NS + (C_DUR + 2) * 10**9
    rows = []
    for (seq, on), rx in zip(motor, (first_off_ns, first_off_ns + 10**7, end_ns)):
        rows.append(raw_packet(data_line(seq, (rx - BASE_NS) // 1000, on), rx))
    footer = '#run_end,seq={},last_data_seq=900,log_qdrop=0,log_send_err=0'
    if discarded_seq:
        rows.insert(2, raw_packet(footer.format(discarded_seq), first_off_ns + 2 * 10**7))
    rows.append(raw_packet(footer.format(901), end_ns + 100))
    core = logger.LoggerCore(strict=True, src_ip=rows[0]['ip'])
    for row in rows:
        core.feed_datagram(base64.b64decode(row['b64']), row['ip'], row['t_mono_ns'] // 1000)
    summary = dict(core.summary(), status='closed')
    (sd / 'pi/C.csv.raw.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    (sd / 'pi/C.csv.summary.json').write_text(json.dumps(summary))
    return sd, summary


@pytest.mark.parametrize('offset_ns,want', [(10**9, 0), (10**9 + 1, 3), (900 * 10**9, 3)])
def test_t12v3_1_wifi_zero_arrival_vs_first_swa(tmp_path, capsys, offset_ns, want):
    sd, _ = wifi_run(tmp_path, BASE_NS + offset_ns)
    code, s = run_part(tmp_path, ['c', '--run', 'C', '--session', str(sd)])
    assert code == want and s['udp']['off_before_on']
    if want == 3:
        assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


@pytest.mark.parametrize('discarded_seq', [902, 901])
def test_t12v3_8_footer_assigned_by_receive_clock(tmp_path, discarded_seq):
    sd, summary = wifi_run(tmp_path, BASE_NS, discarded_seq)
    assert summary['run_end_unassigned'] == [dict(seq=discarded_seq, last_data_seq=900, candidates=[])]
    assert summary['segments'][0]['run_end_groups'][0]['footer_seqs'] == [901]
    code, s = run_part(tmp_path, ['c', '--run', 'C', '--session', str(sd)])
    assert code == 0 and s['run_end'] == dict(groups=1, before_last_on=[], after_last_on=1)


@pytest.mark.parametrize('inside,bad_tail,want', [(8.50, False, 1), (7.09, True, 3)])
def test_t12v3_3_restart_only_observed_windows(tmp_path, capsys, inside, bad_tail, want):
    lines = h7_lines(8, pmax=inside, en_at=(1, 8))
    if bad_tail:
        t, line = lines[-2]
        lines[-2] = (t, line.replace('..7.09', '..8.50'))
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=lines, profile='heavy')
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H'])
    assert code == want and s['h7']['post_restart']
    if want == 3:
        assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


@pytest.mark.parametrize('part', ['c', 'd'])
@pytest.mark.parametrize('fw,reason', [
    ([dict(FW, sha='badc0ffee123')], 'khong_du_dieu_kien'), ([dict(FW, dirty=1)], 'khong_du_dieu_kien'),
    ([dict(FW, sha='f8bd538')], 'khong_du_dieu_kien'), ([dict(FW, env='s06_load')], 'khong_du_dieu_kien'),
    ([], 'thieu_bang_chung'),
])
def test_t12v3_4_check_per_run_fw(tmp_path, monkeypatch, capsys, part, fw, reason):
    if part == 'c':
        sd = make_session(tmp_path, 'C', C_DUR, esp_lines=ESP_OK)
        args = ['--run', 'C']
    else:
        monkeypatch.setattr(t12, 'REPS_D', 2)
        sd = kill_session(tmp_path)
        p = tmp_path / 'stops.csv'
        stop_capture(p, n_stops=2, active_pulses=202)
        args = ['--la', str(p)] + D_ARGS
    update_json(sd / 'session.json', lambda s: s['runs'][-1].update(esp32_fw=fw))
    code, _ = run_part(tmp_path, [part, '--session', str(sd)] + args)
    assert code == 3 and capsys.readouterr().out.strip().endswith('ly_do=' + reason)


@pytest.mark.parametrize('stop,want', [(dict(kind='kill', ssh_exit=0), 0), (dict(kind='stop', ssh_exit=0), 3),
                                       (dict(kind='kill', ssh_exit=1), 3), ({}, 3)])
def test_t12v3_4_kill_without_npz(tmp_path, monkeypatch, stop, want):
    monkeypatch.setattr(t12, 'REPS_D', 2)
    sd = kill_session(tmp_path)
    update_json(sd / 'session.json', lambda s: s['runs'][-1].update(pi_stop=stop))
    p = tmp_path / 'stops.csv'
    stop_capture(p, n_stops=2, active_pulses=202)
    assert run_part(tmp_path, ['d', '--session', str(sd), '--la', str(p)] + D_ARGS)[0] == want


def test_t12v3_4_missing_child_with_complete_capture(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(t12, 'REPS_D', 2)
    sd = kill_session(tmp_path)
    update_json(sd / 'session.json', lambda s: s['runs'].pop())
    p = tmp_path / 'stops.csv'
    stop_capture(p, n_stops=2, active_pulses=202)
    assert run_part(tmp_path, ['d', '--session', str(sd), '--la', str(p)] + D_ARGS)[0] == 3
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


def test_t12v3_5_wire_timebase(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(t12, 'MIN_WIRE_S', 0.02)
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=h7_lines(6), profile='heavy')
    p = tmp_path / 'wire.csv'
    write_la(p, {'IBUS': ibus_stream(0.001, 0.08, period=0.0079996)}, 0.09)
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H', '--la', str(p), '--ch-ibus', 'IBUS',
                                  '--la-ppm', '50'])
    assert code == 3 and s['wire']['u_ms'] == pytest.approx(0.0001 + 7.9996 * 50e-6)
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=chua_ket_luan')


@pytest.mark.parametrize('delay,offset,ppm,baud_ppm', [
    (0.079998, 0.06, 50, 0), (0.060, 0.079999 - 10 * BIT, 0, 20000)])
def test_t12v3_5_stop_timebase_and_uart(tmp_path, monkeypatch, capsys, delay, offset, ppm, baud_ppm):
    monkeypatch.setattr(t12, 'REPS_D', 1)
    p = tmp_path / 'd.csv'
    stop_capture(p, active_pulses=202, t_stop=delay, byte_offsets=[offset])
    code, s = run_part(tmp_path, ['d', '--la', str(p)] + D_ARGS[:-1] + [str(baud_ppm), '--la-ppm', str(ppm)])
    assert code == 3 and capsys.readouterr().out.strip().endswith('ma=3,ly_do=chua_ket_luan')
    stop = s['stops'][0]
    assert stop['u_ms'] == pytest.approx(0.0001 + 1000 * delay * ppm * 1e-6)
    assert stop['last_byte_u_ms'] == pytest.approx(0.0001 + stop['last_byte_end_ms'] * ppm * 1e-6
                                                   + 10_000 / 115200 * baud_ppm / (1e6 - baud_ppm))


@pytest.mark.parametrize('part', ['a', 'b', 'd'])
def test_t12v3_5_la_requires_ppm(tmp_path, capsys, part):
    args = [part, '--la', 'unused.csv', '--session', str(tmp_path), '--run', 'H'] + D_ARGS + EXPECT
    assert t12.main(args + ['--out', str(tmp_path)]) == 2
    assert '--la-ppm' in capsys.readouterr().err


@pytest.mark.parametrize('delay,want', [(0.06, 3), (0.09, 1)])
def test_t12v3_6_cut_start_after_deadline(tmp_path, capsys, delay, want):
    p = tmp_path / 'd.csv'
    stop_capture(p, n_stops=5, active_pulses=202, t_stop=delay)
    lines = p.read_text().splitlines()
    t_end = float(lines[-1].split(',')[0])
    lines[-1:] = [f'{t_end - 20e-6:.9f},1,0,0', f'{t_end:.9f},1,0,0']
    p.write_text('\n'.join(lines) + '\n')
    code, s = run_part(tmp_path, ['d', '--la', str(p)] + D_ARGS)
    assert code == want and s['stops'][-1]['code'] == want
    if want == 3:
        assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


def test_t12v3_7_h7_at_limit_without_la(tmp_path, capsys):
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=h7_lines(6, pmax=8), profile='heavy')
    assert run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H'])[0] == 3
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


@pytest.mark.parametrize('count,delay,want', [(1, 0.08, 3), (1, 0.09, 1), (6, 0.06, 0)])
def test_t12v3_7_fixed_stop_count(tmp_path, capsys, count, delay, want):
    p = tmp_path / 'd.csv'
    stop_capture(p, n_stops=count, active_pulses=202, t_stop=delay)
    assert run_part(tmp_path, ['d', '--la', str(p)] + D_ARGS)[0] == want
    if want == 3:
        assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=khong_du_dieu_kien')


# ── T12V4 (Sol vòng 4; Liam 09/12 "Sửa hẹp, dừng rà": Claude sửa, không Sol vòng 5) ──

def test_t12v4_2_lost_restart_line_not_attributed(tmp_path, capsys):
    """Lượt kết thúc ở t1; dòng báo lần bật của lượt kế bị mất; cửa sổ in sau t1 + 10 s + trễ in có 8,50 ms
    (thuộc lượt kế) không được quy cho lượt: thiếu mép sau → mã 3, không phải 1."""
    lines = h7_lines(6, post_empty=False)
    t_last = lines[-1][0]
    lines.append((t_last + 20, ibus_line(17, 1418, 8.50, 0, 5000 + 7 * 1418)))   # in lúc t1 + 15 s
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=lines, profile='heavy')
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H'])
    assert code == 3 and s['h7']['observed_p_max_ms'] == pytest.approx(7.09)
    assert capsys.readouterr().out.strip().endswith('ma=3,ly_do=thieu_bang_chung')


def test_t12v4_2_fault_inside_run_kept_without_edges(tmp_path):
    """Mất mép trước (không có dòng trước t0, mất cửa sổ 1, 2) và không có mép sau: cửa sổ đầu còn đọc được
    (cửa sổ 3) nằm chắc trong lượt có 8,50 ms vẫn ra mã 1 (bản 1784fe3 bỏ cửa sổ đầu, ra mã 3)."""
    lines = h7_lines(6, pmax=8.50, post_empty=False)[3:]
    sd = make_session(tmp_path, 'H', B_DUR, h7_windows=lines, profile='heavy')
    code, s = run_part(tmp_path, ['b', '--session', str(sd), '--run', 'H'])
    assert code == 1 and s['h7']['observed_p_max_ms'] == pytest.approx(8.50)


def test_t12v4_4_wrong_config_overrides_late_en(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(t12, 'REPS_D', 2)
    sd = kill_session(tmp_path)
    update_json(sd / 'session.json', lambda s: [r.update(esp32_fw=[dict(FW, sha='badc0ffee123')]) for r in s['runs']])
    p = tmp_path / 'stops.csv'
    stop_capture(p, n_stops=2, active_pulses=202, t_stop=0.09)
    code, s = run_part(tmp_path, ['d', '--session', str(sd), '--la', str(p)] + D_ARGS)
    assert code == 3 and capsys.readouterr().out.strip().endswith('ma=3,ly_do=khong_du_dieu_kien')
    assert all(st['code'] == 1 for st in s['stops'] if st.get('valid'))   # số đo vẫn giữ


def test_t12v4_5_extra_stop_keeps_planned_fault(tmp_path):
    late, ok = tmp_path / 'late.csv', tmp_path / 'ok.csv'
    stop_capture(late, n_stops=1, active_pulses=202, t_stop=0.09)
    stop_capture(ok, n_stops=5, active_pulses=202, t_stop=0.06)
    code, s = run_part(tmp_path, ['d', '--la', str(late), '--la', str(ok)] + D_ARGS)
    assert code == 1 and s['valid'] == 5 and s['extra_valid'] == 1


def test_t12v4_6_session_not_object(tmp_path):
    (tmp_path / 'session.json').write_text('[]', encoding='utf-8')
    p = tmp_path / 'd.csv'
    stop_capture(p, n_stops=1, active_pulses=202)
    assert t12.main(['d', '--session', str(tmp_path), '--la', str(p)] + D_ARGS + EXPECT
                    + ['--la-ppm', '0', '--out', str(tmp_path / 'o')]) == 2
