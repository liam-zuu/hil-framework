"""tools/s06_t1_check.py (S06 T1) on synthetic frames built here from the MISO v4 layout (H7 feat/s06-h7:
answer at N+2, CRC-16/CCITT-FALSE, little-endian, one log record per frame). A clean run passes; each
fault put in on purpose must make T1 fail with the matching count. Not checked against frames of the
real H7. Run: python -m pytest tools/tests"""
import binascii
import json
import os
import struct
import subprocess
import sys
import tempfile

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
from protocol import FRAME_SIZE as FRAME_LEN  # noqa: E402  RS-4 P1: 48-byte frames
import s06_t1_check as t1  # noqa: E402
from protocol import encode_state  # noqa: E402

N = 20_000
F_H7 = 480.0007e6                  # K12: H7 rate measured 02/12 (CLOSED_LOOP 2026-12-02_run08, +1.5 ppm)
FAST = dict(skip_s=1.0, window_s=5.0, min_s=10.0)


def crc(b):
    return binascii.crc_hqx(bytes(b), 0xFFFF)


def build(n=N, faults=None, period_us=1000.0):
    f = faults or {}
    rng = np.random.default_rng(5)
    t_send_ns = (np.arange(n) * period_us * 1e3 + rng.uniform(-12e3, 12e3, n)).astype(np.int64)
    mosi = np.zeros((n, FRAME_LEN), dtype=np.uint8)
    for k in range(n):
        w = 10 * np.sin(k / 300.0)
        st = [w, -w, w, -w, 0.001 * k % 5, 0.0, 0.0, 0.1, 0.0, 0.2]
        imu = (0.1 * np.sin(k / 50), 0.0, 0.0, 9.81, 0.0)
        mosi[k] = np.frombuffer(encode_state(st, seq=k, imu=imu, imu_seq=k // 10), dtype=np.uint8)
    miso = np.zeros((n, FRAME_LEN), dtype=np.uint8)
    idx, seqs, rx_shift = 0, [0, 0, 0], 0
    reps = []                                             # (kind 0..2, seq, Pi send time of the frame, µs)
    for j in range(2, n):
        i = j - 2
        if j in f.get('stale', ()):                       # main loop missed frame i: answer i-1 again
            i = j - 3
        if j >= f.get('h7_lost_from', n):                 # H7 never counted one frame
            rx_shift = 1
        cyc_full = int((t_send_ns[i] / 1e3 + 45.0) * 1e-6 * F_H7)
        cyc = cyc_full & 0xFFFFFFFF
        if j in f.get('empty', ()):                       # S1: the H7 did not answer this frame
            continue
        b = bytearray(FRAME_LEN)
        mc = crc(mosi[i]) ^ (1 if j in f.get('mixed', ()) else 0)
        b[10:12] = struct.pack('<H', mc)
        b[12:16] = struct.pack('<I', cyc)
        b[17] = mosi[i][21] ^ (0x80 if j in f.get('bad_seq', ()) else 0)    # 'bad_seq': matches no recent frame
        b[18:20] = struct.pack('<H', (i + 1 - rx_shift) & 0xFFFF)
        b[20:22] = struct.pack('<H', f.get('age', {}).get(j, 300))
        if f.get('v5'):                                   # MISO v5: bit 7 mark, window pre_us | dur4 << 11
            b[16] = t1.dec.STATUS_V5
            if j in f.get('sat', ()):
                b[20:22] = struct.pack('<H', 2047 | (5 << 11))
            elif j in f.get('sat_dur', ()):
                b[20:22] = struct.pack('<H', 100 | (31 << 11))
        rec = None
        if i > 20 and i % 10 == 0 and i not in f.get('no_log', ()):
            s = (i // 10) % 3
            src = i - (f.get('imu_age', {}).get(i, 1))
            raw = bytes(mosi[src][k] for k in t1.dec.MOSI_IMU_BYTES)
            flags = 1 | (2 if i in f.get('qfull', ()) else 0)
            rec = (0x10 + s, bytes([seqs[s] & 0xFF, flags, 1, mosi[src][39]]) + struct.pack(
                '<HHHI', (src + 1) & 0xFFFF, (i + 1) & 0xFFFF, crc(raw), cyc))
            reps.append((s, seqs[s], t_send_ns[i] / 1e3))
            seqs[s] += 0 if i in f.get('seq_dup', ()) else 1
        elif i % 500 == 499 and not f.get('no_tick'):      # TICK: CYCCNT, _cyc_total (64 bit), dropped
            rec = (0x40, struct.pack('<IIIH', cyc, cyc_full & 0xFFFFFFFF, cyc_full >> 32, 0))
        if rec is not None:
            b[22] = rec[0]
            b[23:25] = struct.pack('<H', idx & 0xFFFF)
            b[25:25 + len(rec[1])] = rec[1]
            idx += 1 + (1 if i in f.get('log_gap', ()) else 0)
        b[8:10] = struct.pack('<H', crc(b[:8] + b[10:]))
        if j in f.get('miso_bit', ()):
            b[30] ^= 0x10
        miso[j] = np.frombuffer(bytes(b), dtype=np.uint8)
    return t_send_ns, mosi, miso, reps


def esp32_events(data, path=None, drop=()):
    """esp32_events.txt for build(): each H7 report reaches the ESP32 SPI port 300 µs after its frame (J),
    callback 50 µs later (I); ESP32 epoch = H7 epoch + 1; ESP32 clock = Pi clock; #run_start/#run_end
    inside the frames."""
    t = data[0]
    path = path or os.path.join(tempfile.mkdtemp(), 'esp32_events.txt')
    t0 = int(t[0] / 1e3) + 1_200_000                       # ≥ PAD_US inside the frames (S38)
    lines = [f'{t0}\t#run_start,first_data_seq=1,timestamp_us={t0},qseq=0']
    q = 0
    for s, seq, tp in sorted(data[3], key=lambda x: x[2]):
        q += 1
        if (s, seq) in drop:
            continue
        tj = int(tp) + 300
        lines.append(f'{tj}\tJ,{q},{tj},{(1, 2, 8)[s]},1,{seq % 256},2')
        lines.append(f'{tj + 50}\tI,{q},{tj + 50},{(1, 2, 8)[s]},1,{seq % 256},2,{seq},{seq},0,0,0')
    t1 = int(t[-1] / 1e3) - 1_200_000
    lines.append(f'{t1}\t#run_end,last_data_seq=1,timestamp_us={t1},qseq={q + 1}')
    with open(path, 'w') as fh:
        fh.write('\n'.join(lines) + '\n')
    return path


SERIAL = """--- H753 HIL boot ---
Init done, entering main loop
Link: down lost=0  SPI frames=0/s err={e0} rearm=0 last_err=0x0
Frame: unread=0  new seen=0 taken=0 repl=0 drop=0  applied=0 skipped={s0} age_max=0us
SPI link up at t=1200 ms
Link: up lost=0  SPI frames=1000/s err={e0} rearm=0 last_err=0x0
Frame: unread=0  new seen=10 taken=10 repl=0 drop=0  applied=500 skipped={s0} age_max=310us
S06log: pushed=10 dropped=0  print_drop=0
Link: up lost=0  SPI frames=1000/s err={e1} rearm=0 last_err=0x0
Frame: unread=0  new seen=20 taken=20 repl=0 drop=0  applied=20500 skipped={s1} age_max=320us
S06log: pushed=30 dropped=0  print_drop=0
SPI link lost (no frame for 50 ms): encoders stopped, SPI1 restart
Link period: 20001 frames, H7 20128 ms from first to last frame (Pi: 20000 ms at 1 kHz)
Link: down lost=1  SPI frames=0/s err={e1} rearm=1 last_err=0x0
Frame: unread=0  new seen=20 taken=20 repl=0 drop=0  applied=20501 skipped={s1} age_max=320us
"""


def serial(e0=0, e1=0, s0=0, s1=0, text=SERIAL):
    return t1.ser.parse_lines(text.format(e0=e0, e1=e1, s0=s0, s1=s1).splitlines())


@pytest.fixture(scope='module')
def clean():
    return build()


def run(data, full=True, **kw):
    """Score with the serial log and esp32_events of the run (full=True), as a real T1 run has them."""
    t, mosi, miso = data[:3]
    extra = dict(serial_events=serial(), esp32_events=esp32_events(data), manifest=whole(t)) if full else {}
    return t1.check(t, mosi, miso, **{**FAST, **extra, **kw})


def whole(t):
    return dict(step_first=0, step_last=len(t) - 1, steps=len(t), period_us=1000)


def test_s81_frame_log_checked(clean):
    t, mosi, miso = clean[:3]
    # the manifest says one step more than the file holds
    out = run(clean, manifest=dict(whole(t), step_last=len(t), steps=len(t) + 1))
    assert out['verdict'] == 'fail' and any('mất frame' in x for x in out['fails'])
    # a row lost, its neighbour repeated: the row count still matches
    m, mi = mosi.copy(), miso.copy()
    m[9000], mi[9000] = m[9001], mi[9001]
    assert any('seq MOSI' in x for x in t1.check(t, m, mi, **{**FAST, 'manifest': whole(t)})['fails'])
    # no manifest: evidence missing, not a pass
    out = run(clean, manifest=None)
    assert out['verdict'] == 'incomplete' and any('manifest' in x for x in out['incomplete'])


def test_clean_run_passes(clean):
    out = run(clean)
    assert out['verdict'] == 'pass', out['fails']
    h1 = out['h1']
    assert abs(h1['mean_period_us'] - 1000.0) < 1e-3 and h1['ok'] and h1['gaps_over_1p5ms'] == 0
    fr = out['frames']
    assert fr['frames_rx'] == fr['pi_answered'] > 0 and fr['seq_gaps'] == fr['miso_seq_bad'] == fr['mixed'] == 0
    assert out['imu']['n'] > 0 and out['imu']['age_over_1'] == 0
    cov = out['coverage_pct']
    assert cov['seq'] == pytest.approx(100.0) and cov['w1'] > 50 and cov['y'] == 0.0
    w = out['_windows']
    assert len(w) == 4 and all(x['seq_gaps'] == 0 and x['frames_rx'] == x['pi_frames'] for x in w)
    st = out['_steps']
    assert st[0]['crc_h7'] == st[0]['crc_sent'] and st[0]['miso_crc_ok']


def test_period_drift_fails():
    out = run(build(n=12_000, period_us=1000.01))
    assert out['verdict'] == 'fail' and not out['h1']['ok']


@pytest.mark.parametrize('faults, key, n', [
    ({'mixed': {5000}}, ('frames', 'mixed'), 1),
    ({'miso_bit': {6000}}, ('frames', 'miso_crc_bad'), 1),
    ({'age': {7000: 1500}}, ('frames', 'age_max_us'), 1500),
    ({'imu_age': {8000: 2}}, ('imu', 'age_over_1'), 1),
    ({'qfull': {9000}}, ('imu', 'queue_full'), 1),
    ({'log_gap': {10000}}, ('stream', 'log_gaps'), 1),
])
def test_single_fault_fails(faults, key, n):
    out = run(build(faults=faults))
    assert out['verdict'] == 'fail'
    assert out[key[0]][key[1]] == n


def test_stale_answer_is_seq_bad_and_gap():
    out = run(build(faults={'stale': {5000}}))
    fr = out['frames']
    # frame 5000 answers 4997 (lag 3, repeat of the previous answer) and 5001 answers 4999: frame 4998 skipped
    assert out['verdict'] == 'fail' and fr['miso_seq_bad'] == 2 and fr['seq_gaps'] == 1


def test_h7_missing_frame_count():
    out = run(build(faults={'h7_lost_from': 12_000}))
    assert out['verdict'] == 'fail' and out['frames']['pi_answered'] - out['frames']['frames_rx'] == 1
    assert any(m.startswith('H7 nhận') for m in out['fails'])       # the count itself, not a side effect


def test_constant_other_lag_points_at_h7_build(clean):
    out = run(clean, answer_lag=1)                           # as if the old H7 (answer at N+1) were expected
    assert out['verdict'] == 'fail' and out['answer_lag_hist'] == {2: N - 2}
    assert any('kiểm bản H7' in m for m in out['fails'])
    assert not any('kiểm bản H7' in m for m in run(build(faults={'stale': {5000}}))['fails'])


def test_short_run_is_short(clean):
    assert run(clean, min_s=60.0)['verdict'] == 'short'


@pytest.mark.parametrize('e1, s1, ok', [(0, 0, True), (2, 0, False), (0, 3, False)])
def test_serial_link_counters(clean, e1, s1, ok):
    out = run(clean, serial_events=serial(e1=e1, s1=s1))
    assert (out['verdict'] == 'pass') == ok
    sr = out['serial']
    assert sr['applied'] == 20501 and sr['link_periods'] == [dict(frames=20001, h7_ms=20128, pi_ms=20000)]


def test_s1_no_answer_is_not_a_pass():
    # MISO all zero (MISO line held low, H7 never built an answer): no evidence, fails
    t, mosi, miso, reps = build(n=12_000)
    out = run((t, mosi, np.zeros_like(miso), []), full=False)
    assert out['verdict'] == 'fail'
    assert any('toàn 0' in m for m in out['fails']) and any('REPORT' in m for m in out['fails'])
    # one empty answer in the middle of the run
    out = run(build(faults={'empty': {9000}}))
    assert out['verdict'] == 'fail' and out['frames']['miso_empty'] == 1
    # no TICK: the H7 log stream is not shown to run
    assert any('TICK' in m for m in run(build(n=12_000, faults={'no_tick': True}))['fails'])


def test_s6_whole_run_scored_and_length(clean):
    # a fault at second 5 is scored (T1 does not drop the first 10 s), and N frames = N ms
    out = run(build(faults={'mixed': {5000}}), skip_s=0.0)
    assert out['verdict'] == 'fail' and out['frames']['mixed'] == 1
    out = run(clean, full=False, skip_s=0.0, min_s=N / 1000.0 - 0.01)       # send jitter ±12 µs at both ends
    assert out['scored_s'] == pytest.approx(N / 1000.0, abs=0.001) and out['verdict'] != 'short'


def test_c1_9_scored_span_is_the_run(clean):
    # #run_start..#run_end of the events, not the frames logged around them: esp32_events() puts both marks
    # 1.2 s inside the log, and the H7 window opens 100 ms early
    out = run(clean, skip_s=0.0)
    assert out['scored_s'] == pytest.approx(N / 1000.0 - 2.4 + 0.1, abs=0.01)
    t = clean[0]
    t_mid_lo, t_mid_hi = t[3000] / 1e3, t[17000] / 1e3
    assert t[0] / 1e3 + 1.1e6 == pytest.approx(out['_windows'][0]['t_start_us'], abs=2000) and t_mid_lo < t_mid_hi
    # a fault after #run_end is not this run's; one inside it is
    data = build(faults={'mixed': {19_500}})
    assert run(data, skip_s=0.0)['frames']['mixed'] == 0
    assert run(build(faults={'mixed': {10_000}}), skip_s=0.0)['frames']['mixed'] == 1


def _last_scored(data):
    return int(np.flatnonzero(data[0] / 1e3 <= int(data[0][-1] / 1e3) - 1_200_000)[-1])


def _first_scored(data):
    return int(np.flatnonzero(data[0] / 1e3 >= run(data, skip_s=0.0)['_windows'][0]['t_start_us'])[0])


def test_c3_5_scored_set_is_by_source_frame(clean):
    # frame F of the run is answered in F + 2: the two MISO before that answer frames before the run
    first = _first_scored(clean)
    for j, ours in ((first, False), (first + 1, False), (first + 2, True)):
        out = run(build(faults={'age': {j: 5000}}), skip_s=0.0)
        assert out['frames']['age_max_us'] == (5000 if ours else 300), j
    assert run(build(faults={'empty': {first + 1}}), skip_s=0.0)['frames']['miso_empty'] == 0
    assert run(build(faults={'empty': {first + 2}}), skip_s=0.0)['frames']['miso_empty'] == 1


def test_c3_6_log_stream_of_the_run(clean):
    # X16: a hole in the log during the padding before #run_start is not this run's; one inside it is
    out = run(build(faults={'log_gap': {100}}), skip_s=0.0)
    assert out['stream']['log_gaps'] == 0 and out['verdict'] != 'fail', out['fails']
    out = run(build(faults={'log_gap': {10_000}}), skip_s=0.0)
    assert out['stream']['log_gaps'] == 1 and out['verdict'] == 'fail'
    # no run marks: the whole log, as before
    assert run(build(faults={'log_gap': {100}}), full=False, skip_s=0.0)['stream']['log_gaps'] == 1


def _rec(idx, j, dropped=None):
    return dict(idx=idx, carrier_j=j, type=t1.dec.REC_TICK if dropped is not None else 0x10, cyc_full=1,
                f=dict(dropped=dropped))


def test_c3_6_run_stream_edges_and_ticks():
    # j 100..200 is the run. Drops before it are not this run's
    recs = [_rec(1, 10, 0), _rec(2, 20, 5), _rec(3, 100, 5), _rec(4, 150), _rec(5, 200, 5), _rec(6, 210, 9)]
    assert t1.dec.run_stream(recs, 100, 200) == dict(gaps=0, ticks=2, h7_dropped=0)
    # a hole far before the run is not counted; a hole right at either edge cannot be put outside the run
    assert t1.dec.run_stream([_rec(1, 10), _rec(5, 20), _rec(6, 100), _rec(7, 150)], 100, 200)['gaps'] == 0
    assert t1.dec.run_stream([_rec(1, 90), _rec(4, 100), _rec(5, 150)], 100, 200)['gaps'] == 2
    assert t1.dec.run_stream([_rec(1, 100), _rec(2, 150), _rec(6, 210)], 100, 200)['gaps'] == 3
    # 16-bit counter of the H7, fewer than two TICK, no record in the run
    assert t1.dec.run_stream([_rec(1, 100, 65535), _rec(2, 150, 2)], 100, 200)['h7_dropped'] == 3
    assert t1.dec.run_stream([_rec(1, 100, 4)], 100, 200) == dict(gaps=0, ticks=1, h7_dropped=None)
    assert t1.dec.run_stream([_rec(1, 10, 4)], 100, 200) == dict(gaps=0, ticks=0, h7_dropped=None)


def test_c3_2_decoder_counts_empty_miso_of_the_run(clean):
    # CB5 has no T1: the decoder itself must not pass a frame the H7 did not answer
    t, mosi, miso = clean[:3]
    assert t1.dec.problems(t1.dec.decode(t, mosi, miso)) == []
    m = miso.copy()
    m[5003] = 0                                                    # a frame with no log record on it
    res = t1.dec.decode(t, mosi, m)
    assert res['frames']['empty_in_run'] == 1 and any('toàn 0' in x for x in t1.dec.problems(res))
    # inside the run marks only; the first frames of a log have nothing to answer
    ev = esp32_events(clean)
    m = miso.copy()
    m[300] = 0
    assert t1.dec.decode(t, mosi, m, ev)['frames']['empty_in_run'] == 0
    assert t1.dec.decode(t, mosi, m)['frames']['empty_in_run'] == 1
    m = miso.copy()
    m[10_003] = 0
    assert t1.dec.decode(t, mosi, m, ev)['frames']['empty_in_run'] == 1


def test_c2_3_answers_to_the_last_frames_are_scored(clean):
    # frame N is answered in frame N + 2: the state age of the last two frames of the run lies after #run_end
    last = _last_scored(clean)
    for j, lost in ((last + 1, True), (last + 2, True), (last + 3, False)):
        data = build(faults={'age': {j: 5000}})
        out = run(data, skip_s=0.0)
        assert out['frames']['age_max_us'] == (5000 if lost else 300), j
        assert (out['verdict'] == 'fail') == lost, out['fails']
    # no answer to the last frame is an empty MISO of the run; the answers fall in the last window
    assert run(build(faults={'empty': {last + 2}}), skip_s=0.0)['frames']['miso_empty'] == 1
    assert run(build(faults={'empty': {last + 3}}), skip_s=0.0)['frames']['miso_empty'] == 0
    assert run(clean, skip_s=0.0)['_steps'][-1]['miso_crc_ok']
    # a window edge just before frame last + 1: the answers stay in the last window of the run
    t0 = run(clean, skip_s=0.0)['_windows'][0]['t_start_us']
    win = (clean[0][last + 1] / 1e3 - t0) / 3 / 1e6 - 1e-7
    assert [w['window'] for w in run(clean, skip_s=0.0, window_s=win)['_windows']] == [0, 1, 2]


def test_c2_6_reports_of_the_run_only(clean):
    # a REPORT fault before #run_start, while the run itself is clean, is not this run's; one inside it is
    out = run(build(faults={'imu_age': {100: 3}}), skip_s=0.0)
    assert out['imu']['age_over_1'] == 0 and out['verdict'] != 'fail', out['fails']
    out = run(build(faults={'imu_age': {10_000: 3}}), skip_s=0.0)
    assert out['imu']['age_over_1'] == 1 and out['verdict'] == 'fail'
    assert run(clean, skip_s=0.0)['imu']['n'] < run(clean, full=False, skip_s=0.0)['imu']['n']
    # a report is of the run by its source frame, even when the log record travels after #run_end
    last = _last_scored(clean)
    i = (last // 10 + 2) * 10
    assert run(build(faults={'imu_age': {i: i - last}}), skip_s=0.0)['imu']['age_over_1'] == 1
    assert run(build(faults={'imu_age': {i: i - last - 1}}), skip_s=0.0)['imu']['age_over_1'] == 0
    # a report with no source frame counts by the frame that carried it
    assert run(build(faults={'imu_age': {100: 15_000}}), skip_s=0.0)['imu']['no_source_frame'] == 0
    assert run(build(faults={'imu_age': {10_000: 15_000}}), skip_s=0.0)['imu']['no_source_frame'] == 1
    # the sequence flags too
    assert not any('report H7 bất thường' in x for x in run(build(faults={'seq_dup': {100}}), skip_s=0.0)['fails'])
    assert any('report H7 bất thường' in x for x in run(build(faults={'seq_dup': {10_000}}), skip_s=0.0)['fails'])


def test_reasons_of_code_3(clean, tmp_path):
    assert run(clean, full=False)['reasons'] == ['thieu_bang_chung']
    assert run(clean, min_s=1e6)['reasons'] == ['khong_du_dieu_kien']
    assert run(clean)['reasons'] == []
    ev = esp32_events(clean, str(tmp_path / 'ev.txt'))
    with open(ev, 'a') as fh:
        fh.write(f'{10 ** 12}\t#run_start,run=2,timestamp_us={10 ** 12},qseq=9\n')
    with pytest.raises(t1.dec.stm.RunProblem):
        t1.check(*clean[:3], esp32_events=ev)


def test_s12_age_in_true_microseconds():
    # 1004 nominal µs at 480 MHz is 997.6 µs at 483.1 MHz: passes; 1010 nominal fails
    v = t1.age_verdict(1004, 483.1)
    assert v['verdict'] == 'pass' and v['age_true_hi_us'] < 1000
    assert t1.age_verdict(1010, 483.1)['verdict'] == 'fail'
    # K12 (S6K-11): without a fit the band is 480 MHz ± 100 ppm: 1000 nominal brackets 1000, 1004 is over it
    assert t1.age_verdict(1000, None)['verdict'] == 'inconclusive'
    assert t1.age_verdict(1004, None)['verdict'] == 'fail'
    out = run(build(faults={'age': {7000: 998}}))                       # 998 + 1 nominal µs at 480.0007 MHz < 1000
    assert out['verdict'] == 'pass' and out['state_age']['verdict'] == 'pass', out['fails']


def test_s25_serial_log_required_and_bounded(clean):
    out = run(clean, serial_events=None)
    assert out['verdict'] == 'incomplete' and t1.exit_code(out) == 3
    cut = '\n'.join(SERIAL.splitlines()[:-2])                 # no line after the final loss
    out = run(clean, serial_events=serial(text=cut))
    assert out['verdict'] == 'incomplete' and any('bao hai đầu' in m for m in out['incomplete'])
    reconnect = SERIAL.replace('S06log: pushed=30', 'SPI link lost (no frame for 50 ms): x\n'
                                                    'SPI link up at t=9000 ms\nS06log: pushed=30')
    out = run(clean, serial_events=serial(text=reconnect))
    assert out['verdict'] == 'fail' and any('lên lại' in m for m in out['fails'])


def test_report_missing_at_esp32_fails(clean):
    out = run(clean, esp32_events=esp32_events(clean, drop={(1, 100)}))
    assert out['verdict'] == 'fail' and out['imu']['not_at_esp32_spi'] == 1


def test_report_missing_just_after_run_start_fails(clean):
    # S38: the first report after #run_start (inside the 0,5 s the old window left out) never reached
    # the ESP32 SPI port
    t0 = clean[0][0] / 1e3 + 1_200_000
    s, seq, _ = min((r for r in clean[3] if r[2] > t0 + 1_000), key=lambda r: r[2])
    out = run(clean, esp32_events=esp32_events(clean, drop={(s, seq)}))
    assert out['verdict'] == 'fail' and out['imu']['not_at_esp32_spi'] == 1


def test_cli(clean, tmp_path):
    t, mosi, miso = clean[:3]
    npz = tmp_path / 'frames.npz'
    np.savez(npz, t_send_ns=t, mosi=mosi, miso=miso, manifest=np.array(json.dumps(whole(t))))
    out = tmp_path / 'out'
    script = os.path.join(ROOT, 'tools', 's06_t1_check.py')
    log = tmp_path / 'h7.log'
    log.write_text(SERIAL.format(e0=0, e1=0, s0=0, s1=0), encoding='utf-8')
    ev = esp32_events(clean, str(tmp_path / 'esp32_events.txt'))
    p = subprocess.run([sys.executable, script, str(npz), '--out', str(out), '--skip-s', '1', '--window-s', '5',
                        '--min-s', '10', '--h7-serial', str(log), '--esp32-events', ev], capture_output=True,
                       text=True)
    assert p.returncode == 0, p.stdout[-2000:]
    summ = json.load(open(out / 'T1_summary.json', encoding='utf-8'))
    assert summ['verdict'] == 'pass'
    for name, first in (('T1.csv', 'idx'), ('T1_steps.csv', 'idx'), ('T1_imu_builds.csv', 'idx')):   # S31
        assert open(out / name).readline().split(',')[0].strip() == first
    assert subprocess.run([sys.executable, script, str(npz), '--out', str(out)], capture_output=True,
                          text=True).returncode == 3           # 19 s scored < 600 s


def test_saturated_apply_window_counted_apart_and_fails():
    """S06 T1 [H7 v6] (Liam 14/11, phiên THESIS local_2bb6f593, "Đếm riêng, đòi bằng 0"): MISO v5 frames with a
    saturated apply window (pre_us 2047 or dur4 31: age 0xFFFF in s06_frames_decode) do not enter the age
    maximum; they are counted in n_age_unknown (per window and total) and T1 fails unless it is 0."""
    ok = run(build(faults={'v5': True}))
    assert ok['verdict'] == 'pass' and ok['frames']['n_age_unknown'] == 0 and ok['frames']['age_max_us'] == 300
    assert ok['state_age']['n_age_unknown'] == 0
    # Codex T1A-R1-2: per window, the expected count (the window of the source frame j - 2, by its send time) and a
    # max that a saturated frame (0xFFFF) never reaches; frames 7000, 7001 and 12000 lie in two different windows
    for key in ('sat', 'sat_dur'):
        data = build(faults={'v5': True, key: {7000, 7001, 12000}})
        out = run(data)
        assert out['verdict'] == 'fail' and out['frames']['n_age_unknown'] == 3, key
        assert out['frames']['age_max_us'] == 300 and any('n_age_unknown' in f for f in out['fails']), key
        want = _per_window(out, data[0], {7000, 7001, 12000})
        assert sorted(want.values()) == [0] * (len(want) - 2) + [1, 2], want
        assert {w['window']: w['n_age_unknown'] for w in out['_windows']} == want, key
        assert all(w['max_state_age_us'] == 300 for w in out['_windows']), key
        assert out['state_age']['n_age_unknown'] == 3 and 'known ages only' in out['state_age']['scope']


def _per_window(out, t_send_ns, js, lag=2):
    """Expected n_age_unknown per window: MISO frame j answers source frame j - lag, whose send time sets the window."""
    want = {w['window']: 0 for w in out['_windows']}
    for j in js:
        t = t_send_ns[j - lag] / 1e3
        w = next(w['window'] for w in out['_windows'] if w['t_start_us'] <= t < w['t_start_us'] + 5e6)
        want[w] += 1
    return want


def test_saturated_frame_with_unmatched_seq_still_counted():
    """Codex T1A-R1-1: a saturated MISO v5 frame with a good CRC whose seq matches no recent MOSI frame
    (answered None) is counted in n_age_unknown (window and total), besides being unanswered."""
    data = build(faults={'v5': True, 'sat': {7000}, 'bad_seq': {7000}})
    out = run(data)
    assert out['verdict'] == 'fail' and out['frames']['unanswered'] == 1
    assert out['frames']['n_age_unknown'] == 1
    assert {w['window']: w['n_age_unknown'] for w in out['_windows']} == _per_window(out, data[0], {7000})
    assert out['frames']['age_max_us'] == 300


def test_s6k22_age_lower_bound_uses_window_start():
    """S6K-22 (Sol vòng 4 S06): in MISO v5 the speed took effect inside [pre_us, pre_us + 4 dur4]; the upper end is
    the bound for 'pass', the LOWER end (pre_us) the bound for 'fail'. pre 990 + 4*8 = 1022: not a sure failure."""
    out = run(build(faults={'v5': True, 'age': {7000: 990 | (8 << 11)}}))
    assert out['frames']['age_max_us'] == 1022
    assert out['state_age']['verdict'] == 'inconclusive' and out['state_age']['age_true_lo_us'] < 1000
    assert not any('tuổi trạng thái lớn nhất' in f for f in out['fails'])
    sure = run(build(faults={'v5': True, 'age': {7000: 1010 | (2 << 11)}}))  # window starts after 1 000 µs
    assert sure['state_age']['verdict'] == 'fail'


def test_s6k21_run_window_through_the_marker_clock():
    """S6K-21 (X17 [C2-1]): with --clock-affine the run window is #run_start..#run_end (ESP32 timestamp_us) mapped
    onto the Pi clock by the marker affine, not the UDP receive time widened by UDP_MAX_US; without it T1 says that
    its code 0 is an indicator only."""
    data = build()
    ev = esp32_events(data)
    marks = [int(x.split('timestamp_us=')[1].split(',')[0]) for x in open(ev).read().splitlines() if '#run_' in x]
    t, mosi, miso = data[:3]
    kw = dict(FAST, serial_events=serial(), esp32_events=ev, manifest=whole(t))
    udp = t1.check(t, mosi, miso, **kw)
    assert udp['window_source'] == 'udp' and 'X17' in udp['x17_note']
    for off in (0.0, 2000.0):
        mk = t1.check(t, mosi, miso, clock_affine=(off, 1.0), **kw)
        assert mk['window_source'] == 'marker' and mk['x17_note'] == ''
        assert mk['verdict'] == udp['verdict']
    res = t1.dec.decode(t, mosi, miso, ev, clock_affine=(2000.0, 1.0))
    assert res['esp32_match']['window_pi_us'] == (marks[0] + 2000.0, marks[1] + 2000.0)
    assert res['esp32_match']['udp_note'] == ''


def test_s6k11_k12_band_and_longest_segment():
    """S6K-11 / K12 (Liam 02/12 at THESIS: 480 MHz ± 100 ppm on the Pi clock, longest matched segment, the trial part
    fails outside the band): the rate is the longest segment's, not the median of the segments."""
    segs = [dict(n=4, f_h7_mhz=459.366), dict(n=9000, f_h7_mhz=480.0007), dict(n=3, f_h7_mhz=459.4)]
    assert t1.dec.h7_rate_mhz(segs) == 480.0007                      # the median of the three would be 459.4
    assert t1.dec.in_k12(480.0007) and not t1.dec.in_k12(483.1) and not t1.dec.in_k12(None)
    ok = run(build())
    assert ok['verdict'] == 'pass' and ok['clock']['k12_ok'] is True
    t, mosi, miso = build(period_us=1000.0)[:3]
    fast = t1.check((t.astype(np.float64) * (480.0007 / 483.1)).astype(np.int64), mosi, miso,
                    **{**FAST, 'serial_events': serial(), 'manifest': whole(t)})
    assert fast['clock']['k12_ok'] is False and any('K12' in f for f in fast['fails'])
