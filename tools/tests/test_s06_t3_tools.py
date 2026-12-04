"""S06 T3 tools (design 2026-11-15_Thiet_ke_S06_T3_danh_dau_v1 section 4; line format T3,qseq,t_us,src,gpio,lvl,
gseq,run agreed with CODE 17/11): the T3 line in s06_esp32_check.parse_events and s06_stream (qseq whole,
bad = 0), s06_clock_sync, s06_t3_score on a whole simulated run (Pi frames from the real schedule playback and
marker rule, ESP32 events from a model of the H7 and the ESP32 ISR)."""
import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
RPI5 = os.path.join(os.path.dirname(TOOLS), 'rpi5')
for p in (TOOLS, RPI5):
    if p not in sys.path:
        sys.path.insert(0, p)

import s06_esp32_check as chk          # noqa: E402
import s06_stream as stm               # noqa: E402
import s06_clock_sync as cs            # noqa: E402
import s06_t3_score as t3s             # noqa: E402
import t3_schedule as ts               # noqa: E402
from t3b_schedule import ScheduleOmegaPlant, write_csv   # noqa: E402
from hil_node import marker_due        # noqa: E402
from protocol import encode_state, FRAME_SIZE   # noqa: E402

OFF_US, RATE = 7_000_000.0, 1.0 + 30e-6        # t_pi = OFF + RATE * t_esp
T0_PI_NS = 1_000_000_000_000


# ── T3 line in the shared readers (CODE condition 17/11) ──────────────────────

def test_parse_events_t3_qseq_whole_bad_zero():
    raw = [(10, '#run_start,run=1,timestamp_us=5,profile=t3,qseq=1'),
           (11, 'T3,2,100,M,38,1,1,1'), (12, 'J,3,105,2,1,7,0'), (13, 'T3,4,400,D,36,0,2,1'),
           (14, 'T3,5,900,N,4,1,3,1'), (15, 'T3,6,1000,O,39,1,4,1'), (16, 'T3,7,1006,L,37,1,5,1')]
    ev = chk.parse_events(raw)
    assert ev['bad'] == 0
    assert ev['qseq'] == [1, 2, 3, 4, 5, 6, 7]
    assert [r['src'] for r in ev['T3']] == ['M', 'D', 'N', 'O', 'L']
    assert ev['T3'][1] == dict(qseq=4, t_us=400, src='D', gpio=36, lvl=0, gseq=2, run=1, t_rx=13)


@pytest.mark.parametrize('line', ['T3,2,100,X,38,1,1,1', 'T3,2,100,M,38,1,1', 'T3,2,1x0,M,38,1,1,1',
                                  'T3,2,100,MM,38,1,1,1'])
def test_parse_events_t3_malformed_is_bad(line):
    ev = chk.parse_events([(1, line)])
    assert ev['bad'] == 1 and ev['T3'] == [] and ev['qseq'] == []


def test_qseq_stream_counts_t3_lines(tmp_path):
    f = tmp_path / 'esp32_events.txt'
    f.write_text('\n'.join([
        '10\t#run_start,run=1,timestamp_us=5,profile=t3,qseq=1',
        '11\tT3,2,100,M,38,1,1,1',
        '12\tT3,3,400,D,36,0,2,1',
        '13\t#run_end,run=1,ev_qdrop_run=0,enc_ovf_run=0,log_qdrop_run=0,qseq=4',
    ]) + '\n', encoding='utf-8')
    q = stm.qseq_stream(str(f))
    assert q['ok'] and q['missing'] == 0 and q['malformed'] == 0


def test_qseq_stream_bad_t3_is_missing(tmp_path):
    f = tmp_path / 'esp32_events.txt'
    f.write_text('\n'.join([
        '10\t#run_start,run=1,timestamp_us=5,profile=t3,qseq=1',
        '11\tT3,2,100,Q,38,1,1,1',
        '13\t#run_end,run=1,ev_qdrop_run=0,enc_ovf_run=0,log_qdrop_run=0,qseq=3',
    ]) + '\n', encoding='utf-8')
    q = stm.qseq_stream(str(f))
    assert not q['ok'] and q['malformed'] == 1


# ── clock sync ────────────────────────────────────────────────────────────────

def _periodic(n=600, start=50, stop=550, drift=40e-6, lose=(), lat_rx=(1500, 30000)):
    """Pi 10 Hz marks p, ESP32 M times e of marks start..stop-1 (offset OFF_TRUE, drift), and an anchor dict of a
    START ack 0.5 s before the first ESP32 mark (send 3 ms before the ack, ack received 8 ms after)."""
    rng = np.random.default_rng(1)
    p = np.arange(n) * 100_000.0 + 5e6 + rng.normal(0, 3, n)
    idx = np.arange(start, stop)
    off = -123_456.0
    e = (p[idx] - off) / (1 + drift) + rng.normal(0, 5, len(idx))
    keep = np.ones(len(e), bool)
    keep[list(lose)] = False
    e = e[keep]
    t_ack = float(e[0] - 500_000.0)
    t_ack_pi = off + (1 + drift) * t_ack
    anc = dict(t_ack_esp=t_ack, t_rx=t_ack_pi + 8000.0, t_sent=t_ack_pi - 3000.0)
    anc.update(lo=anc['t_sent'] - t_ack, hi=anc['t_rx'] - t_ack)
    anc['width'] = anc['hi'] - anc['lo']
    return p, e, anc


def test_clock_sync_periodic_10hz_with_drift():
    """10 Hz marks are periodic: the START anchor finds the right pairs; 40 ppm drift over 50 s is followed."""
    p, e, anc = _periodic()
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert s['n_pairs'] == len(e) and s['esp_unmatched'] == 0 and s['pi_unmatched_in_span'] == 0
    assert s['anchor_ok'] and not s['problem']
    assert abs(s['rate'] - (1 + 40e-6)) < 2e-6 and s['res_max_us'] < 40
    assert cs.verdict(s) == (0, '')
    assert all(i == j + 50 for i, j in s['_pairs'])


def test_clock_sync_late_receive_is_refused_not_shifted():
    """T3C-8: every line received 101.5 ms late. Round 1 anchored on t_rx and paired one period off with code 0;
    now the START bracket [send - slack; receive] is > 40 ms wide, so no pairing (code 3), never a shifted one."""
    p, e, anc = _periodic()
    anc = dict(anc, t_rx=anc['t_rx'] + 101_500.0, hi=anc['hi'] + 101_500.0, width=anc['width'] + 101_500.0)
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert 'khoảng kẹp' in s['problem'] and cs.verdict(s) == (3, 'thieu_bang_chung')


def test_clock_sync_fit_outside_bracket_detected():
    """Guard: if the pairing lands one period off the bracket (here the pairing start is moved by 100 ms while
    the send and receive times stay true), the fit puts the #ack outside [send; receive] → code 3."""
    p, e, anc = _periodic()
    anc = dict(anc, lo=anc['lo'] + 100_000.0, hi=anc['hi'] + 100_000.0)
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert not s['anchor_ok'] and cs.verdict(s)[0] == 3


def test_clock_sync_long_run_drift_t3c15():
    """T3C-15: 610 s at 10 Hz, rate 0.99996: the anchor sits at START, the refit follows the drift."""
    p, e, anc = _periodic(n=6200, start=50, stop=6150, drift=-40e-6)
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert s['n_pairs'] == len(e) and cs.verdict(s)[0] == 0


def test_clock_sync_lost_marks_are_data_loss():
    p, e, anc = _periodic(lose=(10, 300))
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert s['pi_unmatched_in_span'] == 2 and cs.verdict(s)[0] == 1


def test_clock_sync_no_anchor_or_no_loop_is_missing_evidence():
    p, e, anc = _periodic()
    assert cs.verdict(cs.sync(p, np.full(len(p), 1.0), e, None, 12.0)) == (3, 'thieu_bang_chung')
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, None)                       # T3C-9: no ISR latency bound
    assert s['delta_sync_us'] is None and s['delta_sync_isr_us'] is not None
    assert cs.verdict(s) == (3, 'thieu_bang_chung')


def test_clock_sync_delta_sync_adds_isr_latency():
    """T3C-9: delta_sync_us (task-time events) = delta_sync_isr_us + the largest O→L latency."""
    p, e, anc = _periodic()
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=200.0)
    assert abs(s['delta_sync_us'] - (s['delta_sync_isr_us'] + 200.0)) < 1e-9


def test_read_commands_and_anchor(tmp_path):
    cap = tmp_path / 'capture.yaml'
    cap.write_text('profile: t3\ncommands:\n  - {t_us: 1000000, cmd: "START t3 20 1 n=0a1b2c3d.1"}\n'
                   '  - {t_us: 1500000, cmd: "START t3 20 1 n=0a1b2c3d.2"}\nacks:\n  - {t_rx_us: 1, line: "x"}\n',
                   encoding='utf-8')
    cmds = cs.read_commands(str(cap))
    assert cmds == [(1000000, 'START t3 20 1 n=0a1b2c3d.1'), (1500000, 'START t3 20 1 n=0a1b2c3d.2')]
    ev = chk.parse_events([(1_520_000, '#ack,t_us=7000,ok=1,why=ok,cmd=START t3 20 1 n=0a1b2c3d.2,qseq=5')])
    anc = cs.anchor(ev, cmds)
    assert anc['t_sent'] == 1_500_000 and anc['lo'] == 1_500_000 - 7000
    assert anc['hi'] == 1_520_000 - 7000
    ev = chk.parse_events([(1_520_000, '#ack,t_us=7000,ok=0,why=busy,cmd=START t3 20 1 n=0a1b2c3d.2,qseq=5')])
    assert cs.anchor(ev, cmds) is None


def test_anchor_ack_paired_by_command_text_t3c8():
    """T3C-8 (Codex round 2): two START tries, the #ack of the first (n=1) arrives after the second was sent. The
    #ack is paired with the send of the same text, never with the last START before it; the same text sent twice
    (an old log without n=<k>) cannot be paired surely → no anchor."""
    cmds = [(9_499_500, 'START t3 20 1 n=0a1b2c3d.1'), (10_499_500, 'START t3 20 1 n=0a1b2c3d.2')]
    ev = chk.parse_events([(10_501_500, '#ack,t_us=9376544,ok=1,why=ok,cmd=START t3 20 1 n=0a1b2c3d.1,qseq=5'),
                           (10_501_600, '#ack,t_us=10376544,ok=0,why=busy,cmd=START t3 20 1 n=0a1b2c3d.2,qseq=6')])
    anc = cs.anchor(ev, cmds)
    assert anc['t_sent'] == 9_499_500 and anc['cmd'] == 'START t3 20 1 n=0a1b2c3d.1'
    assert anc['width'] == 10_501_500 - 9_499_500                       # 1 s wide: refused by sync, below
    same = [(9_499_500, 'START t3 20 1 n=0a1b2c3d.1'), (10_499_500, 'START t3 20 1 n=0a1b2c3d.1')]
    ev = chk.parse_events([(10_501_500, '#ack,t_us=9376544,ok=1,why=ok,cmd=START t3 20 1 n=0a1b2c3d.1,qseq=5')])
    assert cs.anchor(ev, same) is None
    assert cs.anchor(ev, [(10_600_000, 'START t3 20 1 n=0a1b2c3d.1')]) is None   # sent after the #ack was received
    ev = chk.parse_events([(10_501_500, '#ack,t_us=9376544,ok=1,why=ok,cmd=START t3 20 1,qseq=5')])
    assert cs.anchor(ev, [(9_499_500, 'START t3 20 1')]) is None        # old logger: no capture code


def test_clock_sync_late_ack_of_first_start_not_shifted_t3c8():
    """T3C-8, Codex round 2 counterexample: Pi marks 5 s + 100 ms·i, ESP32 has marks 50..549 (offset 123 456,
    rate 1); the #ack of the first START (sent 9 499 500) arrives at 10 501 500, after the second START (10 499 500).
    Round 2 paired the #ack with the second send and returned offset 1 123 456 with code 0; now never code 0."""
    p = 5_000_000.0 + 100_000.0 * np.arange(600)
    e = p[50:550] - 123_456.0
    cmds = [(9_499_500, 'START t3 20 1 n=0a1b2c3d.1'), (10_499_500, 'START t3 20 1 n=0a1b2c3d.2')]
    ev = chk.parse_events([(10_501_500, '#ack,t_us=9376544,ok=1,why=ok,cmd=START t3 20 1 n=0a1b2c3d.1,qseq=5')])
    s = cs.sync(p, np.full(len(p), 1.0), e, cs.anchor(ev, cmds), loop_max_us=12.0)
    assert cs.verdict(s)[0] != 0
    assert s['offset_us'] is None or abs(s['offset_us'] - 123_456.0) < 100


def test_anchor_ignores_late_ack_of_another_capture_t3c8_round3():
    """T3C-8, Codex round 3 counterexample: two logger runs both sent `n=1`; the #ack of the previous capture
    (t_ack_esp 9 376 544, true Pi time 9 500 000) arrives late at 28 511 500, after this capture's own #ack
    (28 501 000). Round 3 took the latest #ack and paired 19 s off with code 0. Now the capture code differs, the
    stale #ack is ignored, this capture's #ack anchors right; without it, no anchor (code 3), never a shifted fit."""
    p = 5_000_000.0 + 100_000.0 * np.arange(800)
    e = p[236:425] - 123_456.0
    cmds = [(28_499_500, 'START heavy 19 1 n=c0ffee02.1')]
    own = (28_501_000, '#ack,t_us=28376544,ok=1,why=ok,cmd=START heavy 19 1 n=c0ffee02.1,qseq=7')
    stale = (28_511_500, '#ack,t_us=9376544,ok=1,why=ok,cmd=START heavy 19 1 n=c0ffee01.1,qseq=3')
    anc = cs.anchor(chk.parse_events([own, stale]), cmds, t_rx_ref=28_502_000)
    assert anc['t_ack_esp'] == 28_376_544 and anc['cmd'].endswith('c0ffee02.1')
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert cs.verdict(s) == (0, '') and abs(s['offset_us'] - 123_456.0) < 1
    anc = cs.anchor(chk.parse_events([stale]), cmds, t_rx_ref=28_502_000)
    assert anc is None
    assert cs.verdict(cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0))[0] == 3


def test_logger_send_time_taken_before_sendto_t3c8(monkeypatch):
    """T3C-8: the command time in capture.yaml is a lower bound of the ESP32 receive time: taken before sendto
    (and before print), not after."""
    import s06_logger as lg
    clock = [1_000_000]
    monkeypatch.setattr(lg, 'now_us', lambda: clock[0])

    class Sock:
        def sendto(self, data, addr):
            clock[0] += 100_000                                       # the process is held 100 ms in sendto

    assert lg.send_cmd(Sock(), ('127.0.0.1', 1), 'START t3 20 1 n=0a1b2c3d.1') == 1_000_000


def test_logger_start_tries_carry_try_number_t3c8(tmp_path):
    """T3C-8: each START try ends with n=<k>; a fake s06_load that drops the first try answers the second with
    #ack echoing the text (cmd=), and the anchor pairs it with the second send."""
    import socket
    import threading
    import s06_logger as lg

    def port():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(('127.0.0.1', 0))
        n = s.getsockname()[1]
        s.close()
        return n

    cmd_p, data_p, evt_p = port(), port(), port()
    stop = threading.Event()
    got = []

    def esp():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(('127.0.0.1', cmd_p))
        s.settimeout(0.1)
        o = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        q = 0
        while not stop.is_set():
            try:
                msg = s.recv(200).decode()
            except socket.timeout:
                continue
            got.append(msg)
            if msg.startswith('START') and len(got) == 1:
                continue                                              # first try lost
            for line in (f'#ack,t_us=5000,ok=1,why=ok,cmd={msg},qseq={q + 1}',
                         f'#run_start,timestamp_us=6000,profile=zero,duration_s=1,auto_end=1,qseq={q + 2}',
                         f'#run_end,timestamp_us=7000,reason=duration,qseq={q + 3}'):
                o.sendto((line + '\n').encode(), ('127.0.0.1', evt_p))
            q += 3
        s.close()
        o.close()

    th = threading.Thread(target=esp, daemon=True)
    th.start()
    out = tmp_path / 'cap'
    (tmp_path / 'temp').write_text('45000\n')
    try:
        rc = lg.main(['--esp32', '127.0.0.1', '--profile', 'zero', '--duration', '1', '--out', str(out),
                      '--listen-before', '0.1', '--linger', '0.2', '--bind', '127.0.0.1', '--cmd-port', str(cmd_p),
                      '--data-port', str(data_p), '--evt-port', str(evt_p), '--temp-path', str(tmp_path / 'temp')])
    finally:
        stop.set()
        th.join(1)
    assert rc == 0
    import re
    y = (out / 'capture.yaml').read_text(encoding='utf-8')
    code = re.search(r'^start_nonce: "([0-9a-f]{8})"$', y, re.M).group(1)
    assert got[:2] == [f'START zero 1 1 n={code}.1', f'START zero 1 1 n={code}.2']
    cmds = cs.read_commands(str(out / 'capture.yaml'))
    assert [c for _, c in cmds] == got[:2]
    ev = chk.parse_events(chk.read_raw(str(out / 'esp32_events.txt')))
    anc = cs.anchor(ev, cmds)
    assert anc['cmd'] == got[1] and anc['t_sent'] == cmds[1][0]


def test_clock_sync_bracket_off_centre_still_pairs_r2_1():
    """T3C-R2-1 (Codex round 2): send 2 ms before the #ack, receive 20 ms after: the bracket is 22 ms wide and its
    centre is 9 ms off the true offset, outside the ±3 ms pairing window. Round 2 found 0 pairs (code 3) on a whole
    10 Hz run; the coarse offset now comes from the Pi edges inside the bracket."""
    p, e, anc = _periodic()
    t_ack_pi = anc['t_sent'] + 3000.0
    anc = dict(anc, t_sent=t_ack_pi - 2000.0, t_rx=t_ack_pi + 20_000.0)
    anc.update(lo=anc['t_sent'] - anc['t_ack_esp'], hi=anc['t_rx'] - anc['t_ack_esp'])
    anc['width'] = anc['hi'] - anc['lo']
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert s['n_pairs'] == len(e) and s['anchor_ok'] and cs.verdict(s) == (0, '')
    assert all(i == j + 50 for i, j in s['_pairs'])


def test_clock_sync_bracket_wide_at_limit_pairs_r2_1():
    """T3C-R2-1: a 40 ms bracket (the limit) with the true offset at its low edge still pairs right, never one
    period off."""
    p, e, anc = _periodic()
    t_ack_pi = anc['t_sent'] + 3000.0
    anc = dict(anc, t_sent=t_ack_pi - 100.0, t_rx=t_ack_pi + 39_900.0)
    anc.update(lo=anc['t_sent'] - anc['t_ack_esp'], hi=anc['t_rx'] - anc['t_ack_esp'])
    anc['width'] = anc['hi'] - anc['lo']
    s = cs.sync(p, np.full(len(p), 1.0), e, anc, loop_max_us=12.0)
    assert cs.verdict(s) == (0, '') and all(i == j + 50 for i, j in s['_pairs'])


@pytest.mark.parametrize('rows,ok,counts', [
    ([('O', 1), ('L', 1), ('O', 0), ('L', 0)], True, (0, 0, 0)),
    ([('O', 1), ('L', 1), ('O', 0)], True, (0, 0, 0)),                      # last O may lack its L
    ([('O', 1), ('O', 0), ('L', 0)], False, (1, 0, 0)),                     # O without L
    ([('O', 1), ('L', 1), ('L', 1)], False, (0, 1, 0)),                     # L without O
    ([('O', 1), ('L', 0)], False, (0, 0, 1)),                               # L of the wrong level
])
def test_loop_latency_unmatched_t3c7(rows, ok, counts):
    t3 = [dict(src=s, lvl=l, gseq=i + 1, t_us=1000 * i + (6 if s == 'L' else 0)) for i, (s, l) in enumerate(rows)]
    r = cs.loop_latency(t3)
    assert r['ok'] is ok and (r['o_without_l'], r['l_without_o'], r['l_wrong_level']) == counts


# ── a whole simulated T3 run ──────────────────────────────────────────────────

def _events_file(path, lines, cmds=()):
    with open(path, 'w', encoding='utf-8') as f:
        for t, l in sorted(lines):
            f.write(f'{t}\t{l}\n')
    with open(os.path.join(os.path.dirname(str(path)), 'capture.yaml'), 'w', encoding='utf-8') as f:
        f.write('profile: x\ncommands:\n')
        for t, c in cmds:
            f.write(f'  - {{t_us: {t}, cmd: "{c}"}}\n')
        f.write('acks:\n')


def _make_cal(tmp_path, n_pairs=1100, profile='heavy', o_without_l=0, lat=(5.0, 9.0)):
    """esp32_events.txt of a heavy run with the O→L loop (Liam 17/11 'Bật cả trong heavy')."""
    d = tmp_path / 'cal'
    d.mkdir(exist_ok=True)
    lines, q, g = [], 1, 0
    t0 = 1_000_000
    lines.append((t0, f'#run_start,run=4,timestamp_us={t0},profile={profile},qseq={q}'))
    g0 = g
    for i in range(n_pairs):
        t = t0 + 50_000 + i * 100_000
        lv = (i + 1) & 1
        g += 1; q += 1
        lines.append((t + 3000, f'T3,{q},{t},O,39,{lv},{g},4'))
        if i < o_without_l:
            continue
        g += 1; q += 1
        tl = t + int(lat[0] + (lat[1] - lat[0]) * ((i * 7919) % 101) / 100)
        lines.append((tl + 3000, f'T3,{q},{tl},L,37,{lv},{g},4'))
    t_end = t0 + 50_000 + n_pairs * 100_000
    q += 1
    lines.append((t_end + 2000, f'#run_end,run=4,timestamp_us={t_end},ev_qdrop_run=0,enc_ovf_run=0,log_qdrop_run=0,'
                                f'qseq={q}'))
    q += 1
    lines.append((t_end + 2001, f'#run_stats,run=4,log_send_err_run=0,enc_reads_run=0,t3_ovf_run=0,t3_g0={g0},'
                                f't3_g1={g},qseq={q}'))
    _events_file(d / 'esp32_events.txt', lines)
    return d / 'esp32_events.txt'


def _make_run(tmp_path, delay=lambda j: 300.0 + 7 * (j % 5), quant_frac=0.5, drop_dbg=(), extra_dbg=(),
              stray_dbg=0, loop=True, gseq_hole=None, profile='t3', pf3_before=1, t3_ovf=0, delay_override=None,
              drop_n=(), same_level_d=None, drop_tail=0, frame_us=1000, drop_marker_frame=None, drop_m=(),
              blind_n=(), blind_dn=15.0, blind_next_off=0.0):
    sched = ts.make_schedule(1)
    write_csv(str(tmp_path / 'T3_schedule.csv'), sched)
    plant = ScheduleOmegaPlant(sched)
    n = plant.total_steps + 20
    mosi = np.zeros((n, FRAME_SIZE), np.uint8)
    marker = np.zeros(n, np.uint8)
    prev = None
    for k in range(n):
        m = encode_state(plant.get_state(), seq=k)
        marker[k] = marker_due('t3', k, prev, m)
        mosi[k] = np.frombuffer(bytes(m), np.uint8)
        prev = m
        plant.step([0] * 4)
    t_send = T0_PI_NS + np.arange(n, dtype=np.int64) * frame_us * 1000 + 30_000
    p0, p1 = t_send - 25_000, t_send - 23_000
    man = dict(step_first=0, step_last=n - 1, steps=n, period_us=1000, marker_mode='t3',
               marker_frames=int(marker.sum()))
    arrs = dict(t_send_ns=t_send, t_recv_ns=t_send + 400_000, t_pulse0_ns=p0, t_pulse1_ns=p1, mosi=mosi,
                miso=np.zeros((n, FRAME_SIZE), np.uint8), marker=marker)
    if drop_marker_frame is not None:                  # T3C-10: a marked frame lost from the log, manifest intact
        k = int(np.nonzero(marker)[0][drop_marker_frame])
        arrs = {key: np.delete(v, k, axis=0) for key, v in arrs.items()}
    np.savez(tmp_path / 'frames.npz', manifest=np.array(json.dumps(man)), **arrs)
    # ESP32 side
    to_esp = lambda t_pi_us: (t_pi_us - OFF_US) / RATE
    ev = []                                            # (t_esp, kind, pin, lvl)
    rows = sorted(sched, key=lambda r: r.t0_ms)
    mk = np.nonzero(marker)[0]
    lvl = 0
    for j, k in enumerate(mk):
        t_m = to_esp((p0[k] + p1[k]) / 2000.0) + 4.0
        if j not in drop_m:                            # T3C-R3-1: an M edge never recorded (qseq, gseq whole)
            ev.append((t_m, 'M', 38, 1))
        if j in drop_dbg:
            continue
        d = delay(j) if delay_override is None else delay_override.get(j, delay(j))
        t_d = t_m + d
        lvl = lvl if j == same_level_d else lvl ^ 1
        ev.append((t_d, 'D', 36, lvl))
        if j in extra_dbg:
            lvl ^= 1
            ev.append((t_d + 200.0, 'D', 36, lvl))
        r = rows[j]
        # encoder_gen.c _retime: the next edge keeps its old time or moves to now + hp_new, whichever is sooner
        hp = min(ts.hp_ticks(r.w_from), ts.hp_ticks(r.w_to))
        hp_new = ts.hp_ticks(r.w_to)
        a, b = t3s.WHEEL_PINS[r.wheel]
        if j in blind_n:                               # vùng mù: N (chân a) ở t_D + blind_dn không ghi; F = N + hp/2
            t_n = t_d + blind_dn
            ev.append((t_n + hp_new / 2, 'N', b, 0))
            ev.append((t_n + hp_new + blind_next_off, 'N', a, 0))
        elif j not in drop_n:
            ev.append((t_d + quant_frac * hp, 'N', a, 1))
            ev.append((t_d + quant_frac * hp + hp_new / 2, 'N', b, 0))
        for other in range(4):                         # other wheels' pins opened by D too
            if other != r.wheel:
                ev.append((t_d + 50.0 + other, 'N', t3s.WHEEL_PINS[other][0], 1))
    t_first = to_esp((p0[mk[0]] + p1[mk[0]]) / 2000.0)
    t_last = to_esp((p0[mk[-1]] + p1[mk[-1]]) / 2000.0)
    for i in range(stray_dbg):
        lvl ^= 1
        ev.append((t_first + 30_000.0 + i * 100_000.0, 'D', 36, lvl))
    if loop:
        t = t_first - 500_000.0
        lv = 0
        while t < t_last + 200_000.0:
            lv ^= 1
            ev.append((t, 'O', 39, lv))
            ev.append((t + 6.0 + (int(t) % 3), 'L', 37, lv))
            t += 100_000.0
    t_start = t_first - 900_000.0
    for i in range(pf3_before):
        ev.append((t_start - 1000.0 - i, 'D', 36, 1))
    ev.sort(key=lambda x: x[0])
    lines, q, g = [], 1, 0
    t_rx = lambda te: int(OFF_US + RATE * te + 2500)
    t_ack = t_start - 300.0
    lines.append((t_rx(t_ack) + 4000, f'#ack,t_us={int(t_ack)},ok=1,why=ok,cmd=START {profile} 20 1 n=5e6f7a8b.1,'
                                            f'qseq={q}'))
    cmds = [(int(OFF_US + RATE * t_ack) - 2000, f'START {profile} 20 1 n=5e6f7a8b.1')]
    q += 1
    lines.append((t_rx(t_start), f'#run_start,run=1,timestamp_us={int(t_start)},profile={profile},duration_s=20,'
                                 f'auto_end=1,qseq={q}'))
    g0 = None
    t3_lines = []
    for (te, src, pin, lv) in ev:
        g += 1
        if gseq_hole is not None and g == gseq_hole:
            g += 1
        q += 1
        # PF3-4 case: a D edge carrying the run id but stamped before #run_start (the tool must drop it)
        run = 1 if te >= t_start or src == 'D' else 0
        if run and g0 is None:
            g0 = g - 1
        t3_lines.append((t_rx(te), f'T3,{q},{int(round(te))},{src},{pin},{lv},{g},{run}'))
    g1 = g
    t_end = t_last + 400_000.0
    q += 1
    lines.append((t_rx(t_end), f'#run_end,run=1,timestamp_us={int(t_end)},ev_qdrop_run=0,enc_ovf_run=0,'
                               f'log_qdrop_run=0,qseq={q}'))
    q += 1
    lines.append((t_rx(t_end) + 1, f'#run_stats,run=1,log_send_err_run=0,enc_reads_run=0,t3_ovf_run={t3_ovf},'
                                   f't3_g0={g0},t3_g1={g1},qseq={q}'))
    if drop_tail:                                      # T3C-11: the last T3 lines (drained after #run_end) lost
        t3_lines = t3_lines[:-drop_tail]
    _events_file(tmp_path / 'esp32_events.txt', lines + t3_lines, cmds)
    _make_cal(tmp_path)
    return tmp_path


def _score(d, cal=True):
    args = ['--schedule', str(d / 'T3_schedule.csv'), '--frames', str(d / 'frames.npz'),
            '--esp32-events', str(d / 'esp32_events.txt'), '--out', str(d / 'out')]
    if cal:
        args += ['--loop-cal', str(d / 'cal' / 'esp32_events.txt')]
    return t3s.main(args)


def _summary(d):
    return json.load(open(d / 'out' / 'T3_summary.json', encoding='utf-8'))


def test_t3_pass(tmp_path, capsys):
    d = _make_run(tmp_path)
    assert _score(d) == 0
    s = _summary(d)
    assert s['summary']['measured'] == 100 and s['summary']['stray_dbg'] == 0
    assert s['summary']['dbg_before_run_start'] == 1                 # PF3-4: dropped, counted
    assert abs(s['summary']['delay_max_us'] - (300 + 28)) < 2
    assert s['loop_cal']['n'] == 1100 and s['u_us'] < 10
    assert s['summary']['per_wheel'] == {'0': 25, '1': 25, '2': 25, '3': 25}
    cov = s['summary']['coverage']
    assert sum(b['steps'] for b in cov.values()) == 100 and all(b['measured_i'] == b['steps'] for b in cov.values())
    assert s['gseq']['ok'] and s['clock']['anchor_ok']
    rows = open(d / 'out' / 'T3_result.csv', encoding='utf-8').read().splitlines()
    assert len(rows) == 101
    assert capsys.readouterr().out.strip().splitlines()[-1] == '#ket_qua,ma=0'


def test_t3_quant_is_first_edge_of_the_wheel_after_d(tmp_path):
    d = _make_run(tmp_path, quant_frac=0.4)
    assert _score(d) == 0
    import csv
    rows = list(csv.DictReader(open(d / 'out' / 'T3_result.csv', encoding='utf-8')))
    for r in rows:
        assert abs(float(r['quant_us']) - 0.4 * min(float(r['hp_new_us']), float(r['hp_old_us']))) < 1.5
        assert int(r['pin_n']) == t3s.WHEEL_PINS[int(r['wheel'])][0]


def test_t3_delay_over_limit_fails(tmp_path):
    d = _make_run(tmp_path, delay_override={42: 1200.0})
    assert _score(d) == 1


def test_t3_delay_near_limit_inconclusive(tmp_path):
    d = _make_run(tmp_path, delay_override={42: 998.0})        # 998 + u (≈ 6) > 1000, 998 − u < 1000
    assert _score(d) == 3


def test_t3_missing_dbg_expired_fails(tmp_path):
    d = _make_run(tmp_path, drop_dbg=(17,))
    assert _score(d) == 1
    assert _summary(d)['summary']['expired'] == 1


def test_t3_missing_encoder_edge_expired_fails_t3c5(tmp_path):
    d = _make_run(tmp_path, drop_n=(33,))
    assert _score(d) == 1
    assert _summary(d)['summary']['expired_ii'] == 1


def _slow_steps():
    """Chỉ số bậc có hp_mới/2 vượt cửa sổ (ii) [mốc; mốc + 2·hp_cũ + 1 ms] khi N rơi ngay sau D."""
    rows = sorted(ts.make_schedule(1), key=lambda r: r.t0_ms)
    return [j for j, r in enumerate(rows)
            if 300.0 + 15.0 + ts.hp_ticks(r.w_to) / 2 > 2 * ts.hp_ticks(r.w_from) + 1000.0]


def test_t3_blind_zone_edge_inferred_from_follower(tmp_path):
    j = _slow_steps()[0]
    d = _make_run(tmp_path, blind_n=(j,))
    assert _score(d) == 0
    s = _summary(d)['summary']
    assert s['expired_ii'] == 0 and s['inferred_ii'] == 1
    import csv
    r = list(csv.DictReader(open(d / 'out' / 'T3_result.csv', encoding='utf-8')))[j]
    assert r['verdict_ii'] == 'suy_ra' and abs(float(r['quant_us']) - 15.0) < 1.5


def test_t3_blind_zone_without_matching_next_edge_still_expired(tmp_path):
    j = _slow_steps()[0]
    d = _make_run(tmp_path, blind_n=(j,), blind_next_off=500.0)      # N kế không tới N + hp_mới: không suy
    assert _score(d) == 1
    assert _summary(d)['summary']['expired_ii'] == 1


def test_t3_blind_zone_too_late_still_expired(tmp_path):
    j = _slow_steps()[0]
    d = _make_run(tmp_path, blind_n=(j,), blind_dn=600.0)            # N 600 µs sau D: ngoài vùng mù, không suy
    assert _score(d) == 1


def test_t3_two_dbg_in_window_fails(tmp_path):
    d = _make_run(tmp_path, extra_dbg=(60,))
    assert _score(d) == 1
    assert _summary(d)['summary']['extra_pulse'] == 1


def test_t3_stray_dbg_fails(tmp_path):
    d = _make_run(tmp_path, stray_dbg=1)
    assert _score(d) == 1
    assert _summary(d)['summary']['stray_dbg'] == 1


def _stray(d):
    import csv
    return list(csv.DictReader(open(d / 'out' / 'T3_stray.csv', encoding='utf-8')))


def test_t3_stray_file_lists_each_stray_pulse(tmp_path):
    """Spec S06 §5 (Liam 17/11, THESIS, Q1 'Nhờ CODE_S06 ghi file'): T3_stray.csv lists every D pulse outside all
    windows with its ESP32 time, level and gseq (the raw T3 line can be found again); a second D inside a window
    (extra pulse) and the D before #run_start (PF3-4) are not listed."""
    d = _make_run(tmp_path, stray_dbg=2, extra_dbg=(60,))
    assert _score(d) == 1
    rows = _stray(d)
    assert len(rows) == 2 == _summary(d)['summary']['stray_dbg']
    raw = {}
    for l in (d / 'esp32_events.txt').read_text(encoding='utf-8').splitlines():
        f = l.split('	', 1)[1].split(',')
        if f[0] == 'T3' and f[3] == 'D':
            raw[int(f[6])] = (int(f[2]), int(f[5]))
    for r in rows:
        assert raw[int(r['gseq'])] == (int(r['t_dbg_esp_us']), int(r['lvl']))
    t_first = min(int(r['t_dbg_esp_us']) for r in rows)
    assert int(rows[1]['t_dbg_esp_us']) - t_first == 100_000             # in time order
    assert _summary(d)['summary']['stray_file'] == 'T3_stray.csv'


def test_t3_stray_file_empty_on_pass(tmp_path):
    d = _make_run(tmp_path)
    assert _score(d) == 0
    assert _stray(d) == [] and (d / 'out' / 'T3_stray.csv').read_text(encoding='utf-8').startswith('t_dbg_esp_us,')


def test_t3_stray_file_absent_without_clock_pairing(tmp_path):
    """No windows without the clock pairing: no stray list (and a stale file of an earlier scoring is removed)."""
    d = _make_run(tmp_path)
    assert _score(d) == 0 and (d / 'out' / 'T3_stray.csv').exists()
    os.remove(d / 'capture.yaml')
    assert _score(d) == 3
    assert not (d / 'out' / 'T3_stray.csv').exists()
    s = _summary(d)['summary']
    assert s['stray_dbg'] is None and s['stray_file'] is None


def test_t3_same_level_dbg_is_loss_t3c12(tmp_path):
    d = _make_run(tmp_path, same_level_d=40)
    assert _score(d) == 1


def test_t3_without_loop_cal_missing_evidence_t3c6(tmp_path, capsys):
    d = _make_run(tmp_path)
    assert _score(d, cal=False) == 3
    assert 'ly_do=thieu_bang_chung' in capsys.readouterr().out


@pytest.mark.parametrize('kw', [dict(n_pairs=999), dict(profile='t3'), dict(o_without_l=1)])
def test_t3_bad_loop_cal_missing_evidence_t3c6_t3c7(tmp_path, kw):
    d = _make_run(tmp_path)
    _make_cal(tmp_path, **kw)
    assert _score(d) == 3


def test_t3_unmatched_loop_in_t3_run_t3c7(tmp_path):
    d = _make_run(tmp_path)
    p = d / 'esp32_events.txt'
    lines = p.read_text(encoding='utf-8').splitlines()
    # drop one L of the t3 run (and keep the gseq stream whole by renumbering is not possible: drop → gseq gap too)
    i = next(k for k, l in enumerate(lines) if ',L,37,' in l)
    lines[i] = lines[i].replace(',L,37,', ',O,39,')            # an O followed by an O: O without L
    p.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    assert _score(d) == 3


def test_t3_gseq_hole_is_data_loss(tmp_path):
    d = _make_run(tmp_path, gseq_hole=50)
    assert _score(d) == 1


def test_t3_lost_tail_after_run_end_is_data_loss_t3c11(tmp_path):
    d = _make_run(tmp_path, drop_tail=2)
    assert _score(d) == 1
    assert not _summary(d)['gseq']['ok']


def test_t3_overflow_counter_is_data_loss(tmp_path):
    d = _make_run(tmp_path, t3_ovf=2)
    assert _score(d) == 1


def test_t3_lost_marked_frame_is_data_loss_not_input_error_t3c10(tmp_path):
    d = _make_run(tmp_path, drop_marker_frame=20)
    assert _score(d) == 1


def test_t3_lost_prefix_marker_at_row0_is_data_loss_t3c10(tmp_path):
    """T3C-10 (Codex round 2): the frame log lost its first rows (manifest intact), so the first marked frame is
    row 0 and marked_frames() cannot read ω old. The frame loss is known from manifest_check → code 1, not 2."""
    d = _make_run(tmp_path)
    z = np.load(d / 'frames.npz')
    k0 = int(np.nonzero(z['marker'])[0][0])
    arrs = {k: z[k][k0:] for k in z.files if k != 'manifest'}
    man = z['manifest']
    z.close()
    np.savez(d / 'frames.npz', manifest=man, **arrs)
    assert _score(d) == 1


def test_t3_no_anchor_is_missing_evidence_not_lost_edges_r2_2(tmp_path, capsys):
    """T3C-R2-2 (Codex round 2): a clean run whose capture.yaml is missing cannot be anchored. Round 2 made 100
    no_data steps and code 1 ('100 bậc không có cạnh M'); now code 3 thieu_bang_chung, no step counted no_data."""
    d = _make_run(tmp_path)
    os.remove(d / 'capture.yaml')
    assert _score(d) == 3
    assert 'ly_do=thieu_bang_chung' in capsys.readouterr().out
    s = _summary(d)['summary']
    assert s['no_data'] == 0 and s['unsynced'] == 100


def test_t3_wide_bracket_is_missing_evidence_r2_2(tmp_path):
    """T3C-R2-2: the #ack received 60 ms after the send (bracket > 40 ms) → not anchored → code 3, not 1."""
    d = _make_run(tmp_path)
    p = d / 'esp32_events.txt'
    lines = p.read_text(encoding='utf-8').splitlines()
    i = next(k for k, l in enumerate(lines) if '\t#ack,' in l)
    t, rest = lines[i].split('\t', 1)
    lines[i] = f'{int(t) + 60_000}\t{rest}'
    p.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    assert _score(d) == 3


def test_t3_no_anchor_with_real_loss_is_still_loss_r2_2(tmp_path):
    """T3C-R2-2: a true Z19 loss (gseq hole) is judged before the missing anchor → code 1."""
    d = _make_run(tmp_path, gseq_hole=50)
    os.remove(d / 'capture.yaml')
    assert _score(d) == 1


def test_t3_no_anchor_but_missing_m_edge_is_loss_r3_1(tmp_path):
    """T3C-R3-1 (Codex round 3): 100 marked frames, the ESP32 recorded only 99 M edges (qseq, gseq whole) and
    capture.yaml is missing: 99 edges cannot pair one-to-one with 100 frames whatever the affine → code 1, not 3."""
    d = _make_run(tmp_path, drop_m=(37,))
    os.remove(d / 'capture.yaml')
    assert _score(d) == 1
    assert any('99 cạnh M' in r for r in _summary(d)['reasons'])


def test_t3_missing_m_edge_with_anchor_is_loss(tmp_path):
    """Guard (normal path): the same missing M edge with the anchor present is a loss too (code 1)."""
    d = _make_run(tmp_path, drop_m=(37,))
    assert _score(d) == 1


def test_t3_blind_zone_note_r2_3(tmp_path):
    """T3C-R2-3 (Codex round 2): the (ii) blind zone note names the ISR latency of D plus the lock wait, record and
    pin opening (not measured), with the largest O→L latency of BOTH the heavy run and the t3 run (here the t3
    run's 8 µs is larger than the heavy run's 6 µs), never '≤ loop_cal.max_us' alone."""
    d = _make_run(tmp_path)
    _make_cal(tmp_path, lat=(5.0, 6.0))
    assert _score(d) == 0
    s = _summary(d)
    assert s['loop_cal']['max_us'] == 6 and s['loop_run']['max_us'] == 8
    note = next(n for n in s['notes'] if 'vùng mù' in n)
    assert '8 µs' in note and 'chờ khóa' in note and 'chưa đo' in note and '≤' not in note


def test_t3_steps_closer_than_50ms_not_valid_t3c13(tmp_path, capsys):
    d = _make_run(tmp_path, frame_us=700)                      # gaps 60–120 frames → 42–84 ms
    assert _score(d) == 3
    assert 'ly_do=khong_du_dieu_kien' in capsys.readouterr().out


def test_t3_wrong_profile_is_input_error(tmp_path):
    d = _make_run(tmp_path, profile='heavy')
    assert _score(d) == 2


def test_t3_frames_not_following_schedule_is_input_error(tmp_path):
    d = _make_run(tmp_path)
    write_csv(str(d / 'T3_schedule.csv'), ts.make_schedule(2))
    assert _score(d) == 2


# ── hil_bench_session --s06: marker per profile ──────────────────────────────

def test_bench_s06_marker_added_and_checked():
    import hil_bench_session as hb
    plan = hb.plan_runs(['t2=--load-schedule s.csv --steps 70000', 't3=--omega-schedule T3.csv --steps 30000',
                         'x=--steps 70000 --marker t3', 'y=--steps 30000'])
    got = hb.plan_s06(['t2=heavy,60', 't3=t3,20,logger-first'], plan)
    assert got['t2']['marker'] == '10hz' and got['t2']['add_marker']
    assert got['t3']['marker'] == 't3' and got['t3']['add_marker']
    c = hb.s06_run_cmd('~/r', 't3', '--omega-schedule T3.csv --steps 30000', got['t3'], '10.0.0.2')
    assert 'run_hil.py --omega-schedule T3.csv --steps 30000 --marker t3 --frame-log' in c
    assert '--profile t3' in c
    c = hb.s06_run_cmd('~/r', 't2', '--load-schedule s.csv --steps 70000', got['t2'], '10.0.0.2')
    assert '--marker 10hz --frame-log' in c
    with pytest.raises(ValueError, match='--marker 10hz'):
        hb.plan_s06(['x=heavy,60'], plan)                    # non-t3 profile with --marker t3
    with pytest.raises(ValueError, match='omega-schedule'):
        hb.plan_s06(['y=t3,20,logger-first'], plan)          # t3 without the schedule
    with pytest.raises(ValueError, match='logger-first'):
        hb.plan_s06(['t3=t3,20'], plan)                      # T3C-14: t3 needs the ESP32 run started first
    explicit = hb.plan_s06(['x=heavy,60'], hb.plan_runs(['x=--steps 70000 --marker 10hz']))
    assert not explicit['x']['add_marker']


# ── existing frame-log readers with the marker array (CODE 17/11 condition) ──

def _node_frames(tmp_path, mode, steps=320):
    import multiprocessing as mp
    from hil_node import HILConfig, HILNode
    from plant_interface import MockPlant
    plant = MockPlant()
    plant.reset([2.0, 2.0, 2.0, 2.0] + [0.0] * 6)
    path = tmp_path / f'frames_{mode or "default"}.npz'
    cfg = HILConfig(simulate_hw=True, max_steps=steps, period_us=1_000, marker_mode=mode, frame_log=str(path))
    HILNode(plant, config=cfg, shared_state=mp.Array('d', 10)).run()
    return path


def _strip_marker(src, dst):
    z = np.load(src)
    man = json.loads(str(z['manifest']))
    man.pop('marker_mode', None)
    man.pop('marker_frames', None)
    arrs = {k: z[k] for k in z.files if k not in ('marker', 'manifest')}
    np.savez(dst, manifest=np.array(json.dumps(man)), **arrs)
    return dst


def _outcome(fn):
    try:
        return ('ok', fn())
    except Exception as ex:                                   # noqa: BLE001 (same outcome either way)
        return ('err', type(ex).__name__, str(ex))


def _same(a, b):
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(_same(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    if isinstance(a, np.ndarray):
        return np.array_equal(a, b)
    if isinstance(a, float) and np.isnan(a):
        return isinstance(b, float) and np.isnan(b)
    return a == b


def test_frame_log_readers_unchanged_by_marker_array(tmp_path):
    import types
    import s06_frames_decode as fd
    import hil_edge_map as hem
    import hil_o1_score as hos
    with_m = _node_frames(tmp_path, '10hz')
    z = np.load(with_m)
    assert 'marker' in z.files and int(z['marker'].sum()) == 4            # frames 0, 100, 200, 300
    without = _strip_marker(with_m, tmp_path / 'frames_stripped.npz')
    cal_args = types.SimpleNamespace(d1w_us=None, d1w_span_us=None, delta_h_us=None, ts_us=None)

    def dec(p):
        zz = np.load(p)
        return fd.decode(zz['t_send_ns'], zz['mosi'], zz['miso'], cal=fd.load_cal(zz, cal_args))

    def man_check(p):
        zz = np.load(p)
        return fd.manifest_check(fd.load_manifest(zz), zz['t_send_ns'], zz['mosi'], zz['miso'])

    def o1(p):
        man, mosi, miso = hos.load(p)
        man.pop('marker_mode', None)
        man.pop('marker_frames', None)
        return man, mosi, miso

    for fn in (dec, man_check, hem.load_frames, o1):
        a, b = _outcome(lambda: fn(with_m)), _outcome(lambda: fn(without))
        assert _same(a, b), fn
    # (manifest_check itself may flag t_send here: on Windows time.monotonic_ns is coarse, simulated frames share a
    # time; the point is the same outcome with and without the marker array)


def test_clock_sync_cli_makes_the_out_folder(tmp_path):
    # dry run 02/12 (CODE_S06): `--out <run>/cham/clock.json` before cham/ exists crashed (traceback, code 1)
    d = _make_run(tmp_path)
    out = d / 'cham' / 'sub' / 'clock.json'
    code = cs.main(['--frames', str(d / 'frames.npz'), '--esp32-events', str(d / 'esp32_events.txt'),
                    '--loop-cal', str(d / 'cal' / 'esp32_events.txt'), '--out', str(out)])
    assert code == 0 and json.load(open(out, encoding='utf-8'))['ma'] == 0
    assert json.load(open(out, encoding='utf-8'))['frames_abs'] == os.path.abspath(d / 'frames.npz')
