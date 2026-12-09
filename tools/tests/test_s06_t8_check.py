"""tools/s06_t8_check.py (T8 loại I) trên dữ liệu tổng hợp: frames.npz có manifest faults + mosi_true,
bản ghi HOLD_ON/OFF (0x31/0x32), PKT_READ, REPORT 20 Hz mỗi loại, dòng E 1 ms ngắn như thật
(t_after = t_before + 30 µs), #cfg imu_period_us=50000, clock.json ma=0, esp32_data.txt + steps.csv.
Mỗi test lỗi làm hỏng một luật Z14/Y14/L7-16/L7-17 hay một mã 1/2/3 (brief §11); test mới đặt tên
theo mã phát hiện S6T8-n của phản biện.
Run: python -m pytest tools/tests/test_s06_t8_check.py -q
"""
import binascii
import csv
import json
import math
import os
import re
import shlex
import shutil
import struct
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
from protocol import FRAME_SIZE as FRAME_LEN, OFS_IMU_GZ, encode_state, decode_imu, decode_state  # noqa: E402
import s06_frames_decode as dec  # noqa: E402
import s06_t8_check as t8  # noqa: E402
import t8_schedule as t8s  # noqa: E402
import fault_check as fc  # noqa: E402
import fault_schedule as fsch  # noqa: E402
import t3b_schedule as ts  # noqa: E402
import hil_bench_session as hbs  # noqa: E402
import step_log as sl  # noqa: E402

F_H7 = 483.1e6
D_1W_US = 45.0
N8 = 14_000
T0, STOP = 1000, 13_000
RUN_US = (1_500_000, N8 * 1000 - 1_500_000)        # #run_start/#run_end timestamp_us (giờ ESP32 = Pi)
OMEGAS = (5.0, 10.0, 15.0, 20.0)
KINDS = ((0, 1, 'accel'), (1, 2, 'gyro'), (2, 8, 'game_rv'))
DELTA = 5.0                                       # delta_sync_us của clock.json giả
CHECK_T8 = t8s.check_t8                           # bản gốc (autouse fixture vá module)
LOCKED = getattr(t8, 'locked_problem', None)      # bản gốc (lịch khóa TS-6; e4cf773 chưa có)


def crc(b):
    return binascii.crc_hqx(bytes(b), 0xFFFF)


def imu_of(k):
    """Kích thích dốc đơn điệu t8 (L7-16): gz = r·t (r = WZ_RATE 0,5 rad/s²), yaw quấn qua ±π."""
    t = k / 1000.0
    return (0.5 * t, 0.02 * t, 0.01 * t, 9.81 - 0.001 * t, (0.9 * t) % (2 * math.pi) - math.pi)


def callback_value(kind, imu):
    gz, ax, ay, az, yaw = imu[:5]
    if kind == 'accel':
        return [ax + 1e-3, ay - 1e-3, az + 2e-3]
    if kind == 'gyro':
        return [0.0, 0.0, gz + 1e-3]
    return [0.0, 0.0, math.degrees(yaw + 1e-4)]


def make_rows(kind, windows, params=None):
    fault = {'enc': 'enc_loss', 'imu_loss': 'imu_loss', 'delay': 'imu_delay', 'gyro': 'gyro_scale'}[kind]
    return [fsch.Row(f'{fault[:4].upper()}-{tgt}-{i}', fault, tgt, a, b, params or ())
            for i, (tgt, a, b) in enumerate(windows, 1)]


def build_t8(n, rows, t0=T0, stop=STOP, holds=(), hold_missing=(), hold_late=(), seq_jump=None,
             extra_report_cyc=None, leak_report=(), mosi_mut=None, count_flat=(), count_hold=(),
             count_edit=(), cut_at=None, drop_reports=(), true_omegas=None, reset_at=None):
    """(t_send_ns, mosi, miso, mosi_true, seqs, counts): mosi = expected_sent(rows) trên mosi_true
    (enc zero byte bánh, delay byte IMU của k−d, gyro scale, imu_loss bit lỗi); log H7: RESET_DONE,
    read mỗi 50 frame (3 REPORT + 1 PKT_READ, src = F−3), HOLD tại k_on/k_off (hay frame cắt), TICK,
    ENC_START/STOP.
    holds: cửa sổ (k_on, k_off) giữ report — read có src trong cửa sổ không dựng (mất IMU); read đầu
    sau OFF có src = k_off (đúng spec). leak_report: read cố tình dựng dù src trong cửa sổ.
    drop_reports: tập (kind, src) — report đó không được dựng (không tăng seq, khớp events_t8).
    hold_late: tập (row_id, 'on'|'off') — bản ghi HOLD đó có cyc ≈ cyc[k] + 1030 µs·F_H7, nf16 = k+2
    (S6T8-1: nf của frame k+1). true_omegas: hàm k -> 4 ω_d (mặc định OMEGAS). reset_at: frame k_r —
    từ k_r H7 epoch = 2, seqs về 0, có REC_RESET_DONE (events_t8 cùng reset_at: epoch 3, ns về 0).
    t0 = None: lượt chưa RUN (không bản ghi của ca nào, mosi = true)."""
    rng = np.random.default_rng(7)
    t_send_ns = (np.arange(n) * 1e6 + rng.uniform(-20e3, 20e3, n)).astype(np.int64)
    cyc = [(4_000_000_000 + int((t_send_ns[k] / 1e3 + D_1W_US) * 1e-6 * F_H7)) for k in range(n)]
    true = np.zeros((n, FRAME_LEN), dtype=np.uint8)
    for k in range(n):
        om = list(true_omegas(k)) if true_omegas is not None else list(OMEGAS)
        true[k] = np.frombuffer(encode_state(om + [0.0] * 6, seq=k, imu=imu_of(k),
                                             imu_seq=k // 10), dtype=np.uint8)
    mosi = np.array([np.frombuffer(fc.expected_sent(rows, k, t0, stop, true), dtype=np.uint8)
                     for k in range(n)])
    if mosi_mut:
        mosi_mut(mosi)
    k_of = {r.id: (None if t0 is None else t0 + r.start_ms,
                   None if t0 is None else t0 + r.end_ms) for r in rows}
    hold_win = list(holds)
    drop_set = set(drop_reports)

    def held_src(src):
        return any(a <= src < b for a, b in hold_win)

    produced, idx = [[] for _ in range(n)], 0
    seqs = [0, 0, 0]
    epoch = 1
    jumped = set()
    for k in range(n):
        q = produced[k]
        if k == 5:
            q.append((dec.REC_RESET_DONE, bytes([epoch])
                      + struct.pack('<IH', cyc[k] & 0xFFFFFFFF, (k + 1) & 0xFFFF)))
        if reset_at is not None and k == reset_at:      # S6T8-1b: reset giữa lượt
            epoch = 2
            seqs = [0, 0, 0]
            q.append((dec.REC_RESET_DONE, bytes([epoch])
                      + struct.pack('<IH', cyc[k] & 0xFFFFFFFF, (k + 1) & 0xFFFF)))
        forced = any(a <= k <= b for a, b in leak_report)
        if k >= 30 and (k - 30) % 50 == 0 and k < n - 300 or forced:
            src = k - 3
            if forced or not held_src(src):
                raw = bytes(mosi[src][i] for i in dec.MOSI_IMU_BYTES)
                q.append((dec.REC_PKT_READ, bytes([7, seqs[0] & 0xFF, seqs[1] & 0xFF, seqs[2] & 0xFF,
                                                 epoch]) + struct.pack('<I', cyc[k] & 0xFFFFFFFF)))
                for s, code, kind in KINDS:
                    if (kind, src) in drop_set:
                        continue                    # report không tồn tại: seq không tăng (hai phía)
                    q.append((dec.REC_REPORT + s,
                              bytes([seqs[s] & 0xFF, 1, epoch, mosi[src][39]]) + struct.pack(
                                  '<HHHI', (src + 1) & 0xFFFF, (k + 1) & 0xFFFF, crc(raw),
                                            (cyc[k] + 1000 * s) & 0xFFFFFFFF)))
                    seqs[s] += 1
        for r in rows:
            k_on, k_off = k_of[r.id]
            if k_on is None:
                continue                            # t0 None: lượt chưa RUN (S6T8-13b)
            k_eff = (cut_at or {}).get(r.id, k_off)   # sự kiện 'cut': HOLD_OFF/dừng ở frame cắt
            w = fc.WHEEL_IDX.get(r.target)
            for kk, typ, tag in ((k_on, dec.REC_HOLD_ON, 'on'), (k_eff, dec.REC_HOLD_OFF, 'off')):
                if k == kk and (r.id, tag) not in hold_missing:
                    late = (r.id, tag) in hold_late
                    q.append((typ, bytes([epoch]) + struct.pack(
                        '<IH', (cyc[k] + (int(1030e-6 * F_H7) if late else 100)) & 0xFFFFFFFF,
                               (k + 2 if late else k + 1) & 0xFFFF)))
            for kk, ev in ((k_on, 'P'), (k_eff, 'S')):
                if k == kk and w is not None:
                    q.append((dec.REC_ENC_START if ev == 'S' else dec.REC_ENC_STOP,
                              bytes([w]) + struct.pack('<HIIH', (k * 7) & 0xFFFF, 1,
                                                       cyc[k] & 0xFFFFFFFF, (k + 1) & 0xFFFF)))
            if seq_jump is not None and k == k_on + 2 and r.id not in jumped:
                seqs[seq_jump] += 1
                jumped.add(r.id)
        if extra_report_cyc and k == extra_report_cyc[0]:
            s, src, c_add = extra_report_cyc[1:]
            raw = bytes(mosi[src][i] for i in dec.MOSI_IMU_BYTES)
            q.append((dec.REC_REPORT + s,
                      bytes([seqs[s] & 0xFF, 1, epoch, mosi[src][39]]) + struct.pack(
                          '<HHHI', (src + 1) & 0xFFFF, (k + 1) & 0xFFFF, crc(raw),
                                    (cyc[k] + c_add) & 0xFFFFFFFF)))
            seqs[s] += 1
        if k % 500 == 499:
            q.append((dec.REC_TICK, struct.pack('<IIIH', cyc[k] & 0xFFFFFFFF, cyc[k] & 0xFFFFFFFF,
                                                cyc[k] >> 32, 0)))
    miso = np.zeros((n, FRAME_LEN), dtype=np.uint8)
    pending, qi = [], 0
    for j in range(2, n):
        pending += produced[j - 1]
        i = j - 2
        b = bytearray(FRAME_LEN)
        b[10:12] = struct.pack('<H', crc(mosi[i]))
        b[12:16] = struct.pack('<I', cyc[i] & 0xFFFFFFFF)
        b[17] = mosi[i][21]
        b[18:20] = struct.pack('<H', (i + 1) & 0xFFFF)
        if qi < len(pending):
            typ, pl = pending[qi]
            b[22] = typ
            b[23:25] = struct.pack('<H', idx & 0xFFFF)
            b[25:25 + len(pl)] = pl
            idx += 1
            qi += 1
        b[8:10] = struct.pack('<H', crc(b[:8] + b[10:]))
        miso[j] = np.frombuffer(bytes(b), dtype=np.uint8)
    # count mỗi bánh = K·∫ω_d dt của frame GỬI (mosi đã bơm); count_flat: bánh đứng đoạn [a; b) bất kể ω
    w_d = np.array([decode_state(bytes(m))[:4] for m in mosi])
    theta = np.zeros((n + 1, 4))
    for k in range(n - 1):
        theta[k + 1] = theta[k] + w_d[k] * (t_send_ns[k + 1] - t_send_ns[k]) * 1e-9
    counts = np.round(theta[:n] * ts.K_COUNT).astype(np.int64)
    for w, a, b in count_flat:
        counts[a:b, w] = counts[a - 1, w]
    for w, a, b in count_hold:      # encoder mất thật: đứng [a; b) rồi đếm tiếp từ giá trị gốc
        counts[b:, w] -= counts[b - 1, w] - counts[a - 1, w]
        counts[a:b, w] = counts[a - 1, w]
    for fn in count_edit:           # chỉnh counts tuỳ ý (ví dụ nhích 1 count rồi đứng hẳn, S6T8-2)
        fn(counts)
    return t_send_ns, mosi, miso, true, seqs, counts


def events_t8(tmp_path, t_send_ns, mosi, counts, n=N8, name='esp32_events.txt', holds=(),
              leak_report=(), e_skip=(), cb_shift=None, value_fault=None, stats_kv=None,
              rx_delay=0, drop_reports=(), no_cb=(), no_cb_kinds=(), s_lines=None,
              extra_lines=(), run_id=None, pre_run=False, reset_at=None, e_off=0, e_dur=30,
              s_pre=None, j_queued0=(), last_data_seq=None, no_j_kinds=()):
    """esp32_events.txt của lượt: #run_start + #cfg (20 Hz), J/I của mỗi read F = 30 + 50 m
    (callback sau cổng SPI 50 µs; holds/leak/drop_reports/no_cb như build_t8), dòng E 1 ms ngắn
    (e_off, e_dur µs như log thật), dòng S 1 s khi có s_lines, #run_stats, #run_end.
    cb_shift: dạng cũ (cửa sổ src, dt) hoặc danh sách các bộ (cửa sổ src, dt_us, kinds|None) — dời
    callback. rx_delay: µs cộng vào t_rx của dòng J/I (UDP trễ, S6T8-16). no_cb(_kinds): bỏ dòng I
    (report ở cổng SPI không có callback, S6T8-7). run_id: mốc và dòng E mang run=N; pre_run chèn
    một lượt run=1 chỉ có mốc trước 1,5 s. reset_at: từ read k_r ESP32 epoch 3, ns về 0.
    stats_kv: thay nội dung kv của #run_stats (ví dụ bỏ enc_reads_run -> luồng E known=False).
    S6T8-7/10 (Sol vòng 2): luôn có một dòng S TRƯỚC START (t_rx = giờ ESP32 = RUN_US[0] − 1 s,
    mọi bộ đếm 0, `s_pre` dict ghi đè) và dòng S mỗi 1 s trong lượt (mặc định bộ đếm 0, `s_lines`
    ghi đè như cũ); `j_queued0` = tập (kind, src) ghi cột queued của J = 0 (bằng chứng tầng 1 DUT
    bỏ); `last_data_seq` của #run_end (None -> 9 như cũ). `no_j_kinds`: loại report không tới cổng SPI
    ESP32 (không J, không I, ns giữ) dù H7 vẫn dựng (R4-3 Sol vòng 5)."""
    t_send = np.asarray(t_send_ns, dtype=float) / 1e3
    hold_win = list(holds)
    drop_set = set(drop_reports)
    no_cb_set = set(no_cb)
    no_cb_kind = set(no_cb_kinds)
    j_q0 = set(j_queued0)

    def held_src(src):
        return any(a <= src < b for a, b in hold_win)

    if cb_shift is None:
        shift_rules = []
    elif isinstance(cb_shift, tuple):
        shift_rules = [(cb_shift[0], cb_shift[1], cb_shift[2] if len(cb_shift) > 2 else None)]
    else:
        shift_rules = [(w, d, k) for w, d, k in cb_shift]

    def dt_of(src, kind):
        dt = 0.0
        for wins, d, kinds in shift_rules:
            if (kinds is None or kind in kinds) and any(a <= src < b for a, b in wins):
                dt += d
        return dt

    rid = f'run={run_id},' if run_id is not None else ''
    entries = []                               # (t_rx, text, có_qseq)
    if pre_run:                                # S6T8-18: lượt run=1 chỉ có mốc, trước lượt chấm
        t0m = float(RUN_US[0]) - 1_000_000
        entries += [(t0m, f'#run_start,run=1,first_data_seq=1,timestamp_us={int(t0m)}', True),
                    (t0m + 100, '#cfg,profile=heavy;imu_period_us=50000;enc_period_us=1000', True),
                    (t0m + 800_000, f'#run_stats,run=1,enc_reads_run=0,timestamp_us={int(t0m + 800_000)}',
                     True),
                    (t0m + 900_000,
                     f'#run_end,run=1,last_data_seq=0,timestamp_us={int(t0m + 900_000)},'
                     'enc_ovf_run=0,ev_qdrop_run=0', True)]
    counters = ('imu_rx', 'imu_cbq', 'imu_mutex', 'ev_send_err')
    val = {kk: 0 for kk in counters}                  # dòng S trước START, cùng lần khởi động
    for kk, v in (s_pre or {}).items():
        val[kk] = v
    t_s = int(RUN_US[0]) - 1_000_000
    entries.append((float(t_s),
                    f'S,%Q%,{t_s},1,0,0,{val["imu_rx"]},{val["imu_cbq"]},{val["imu_mutex"]},'
                    f'0,0,0,0,0,{val["ev_send_err"]},nan', True))
    entries.append((float(RUN_US[0]),
                    f'#run_start,{rid}first_data_seq=1,timestamp_us={RUN_US[0]}', True))
    entries.append((float(RUN_US[0]) + 100,
                    '#cfg,profile=heavy;imu_period_us=50000;enc_period_us=1000', True))
    ns = [0, 0, 0]
    for k in range(30, n - 300):
        if reset_at is not None and k == reset_at:
            ns = [0, 0, 0]                       # S6T8-1b: ESP32 khởi động lại, epoch 3, ns về 0
        ep = 3 if reset_at is not None and k >= reset_at else 2
        forced = any(a <= k <= b for a, b in leak_report)
        if not ((k - 30) % 50 == 0 or forced) or (held_src(k - 3) and not forced):
            continue
        src = k - 3
        for s, code, kind in KINDS:
            if (kind, src) in drop_set or kind in no_j_kinds:
                continue                        # report không tồn tại: không J, không I, ns giữ
            t_j = t_send[k] + 300 + 2 * s
            nn = ns[s]
            q0 = 0 if (kind, src) in j_q0 else 1      # S6T8-7: J queued=0 = tầng 1 DUT bỏ
            entries.append((t_j + rx_delay,
                            f'J,%Q%,{int(t_j)},{code},{q0},{nn % 256},{ep}', True))
            if (kind, src) in no_cb_set or kind in no_cb_kind:
                ns[s] += 1
                continue                        # J có, I bỏ: report ở cổng không có callback (S6T8-7)
            v = callback_value(kind, decode_imu(bytes(mosi[src])))
            if value_fault and (kind, nn) == (value_fault[0], value_fault[1]):
                v[value_fault[2]] += value_fault[3]
            t_i = t_j + 50 + dt_of(src, kind)
            entries.append((t_i + rx_delay, f'I,%Q%,{int(t_i)},{code},1,{nn % 256},{ep},{nn},{nn},'
                                 + ','.join(f'{x:.9g}' for x in v), True))
            ns[s] += 1
    m0, m1 = int(RUN_US[0] / 1000), int(RUN_US[1] / 1000)
    n_e = 0
    for m in range(m0, m1):
        if m - m0 not in e_skip:
            c = counts[m]
            t_b = m * 1000 + e_off
            run_f = f',{run_id}' if run_id is not None else ''
            entries.append((float(t_b), f'E,{m - m0},{t_b},{t_b + e_dur},'
                            f'{c[0]},{c[1]},{c[2]},{c[3]}{run_f}', False))
            n_e += 1
    for si, t_s in enumerate(range(int(RUN_US[0]) + 1_000_000, int(RUN_US[1]), 1_000_000)):
        val = {kk: 0 for kk in counters}            # dòng S mỗi 1 s trong lượt (bộ đếm 0 mặc định)
        for kk, v in (s_lines or {}).items():
            val[kk] = v(si) if callable(v) else v
        entries.append((float(t_s),
                        f'S,%Q%,{t_s},1,0,0,{val["imu_rx"]},{val["imu_cbq"]},{val["imu_mutex"]},'
                        f'0,0,0,0,0,{val["ev_send_err"]},nan', True))
    for t_rx, text, has_q in extra_lines:       # chèn dòng thô (ví dụ #uart_fail, S6T8-10)
        entries.append((float(t_rx), text, has_q))
    entries.append((float(RUN_US[1]) - 1000,
                    f'#run_stats,{rid}{stats_kv or f"enc_reads_run={n_e},log_send_err_run=0"},'
                    f'timestamp_us={RUN_US[1] - 1000}', True))
    entries.append((float(RUN_US[1]),
                    f'#run_end,{rid}last_data_seq={last_data_seq or 9},timestamp_us={RUN_US[1]},'
                    'enc_ovf_run=0,ev_qdrop_run=0,imu_drop_run=0/0/0', True))
    entries.sort(key=lambda e: e[0])
    lines, q = [], 0
    for t_rx, text, has_q in entries:
        lines.append(f'{int(t_rx)}\t' + text.replace('%Q%', str(q))
                     + (f',qseq={q}' if text[0] == '#' else ''))
        if has_q:
            q += 1
    p = tmp_path / name
    p.write_text('\n'.join(lines) + '\n')
    return str(p)


def manifest(rows=(), n=N8, t0=T0, stop=STOP, evs=None, not_run=None, transitions=None,
             faults_off=False):
    """Manifest của lượt: lifecycle ARM -> RUN (t0) -> STOPPING/END (stop), events/not_run mặc định
    theo fc.expected_events (on/off/cut theo stop — S6T8-13)."""
    if evs is None or not_run is None:
        exp_ev, exp_nr = fc.expected_events(rows, t0, stop, n)
        evs = list(exp_ev) if evs is None else evs
        not_run = list(exp_nr) if not_run is None else not_run
    if transitions is None:
        transitions = [dict(step=0, phase='ARM')]
        if t0 is not None:
            transitions.append(dict(step=t0, phase='RUN'))
        if stop is not None:
            transitions += [dict(step=stop, phase='STOPPING'), dict(step=stop + 1, phase='END')]
    man = dict(step_first=0, step_last=n - 1, steps=n, period_us=1000, max_steps=n,
               stop_reason='max_steps', imu_source='t8', imu_profile='t8', imu_static=None,
               imu_noise=None, id_confirmed=True,
               lifecycle=dict(transitions=transitions, outcome='max_steps'))
    if not faults_off:
        man['faults'] = dict(sha256='x' * 64, rows=fsch.rows_as_json(rows), events=evs,
                             not_run=list(not_run), cut=[], complete=True, t0_step=t0, stop_step=stop)
    return man


def write_aux(tmp_path, n=N8, t_send_ns=None, data_skip=(), miss_step=None, aux=True, steps=True,
              steps_t_off_us=0, data_t_off_us=0, data_period_us=10_000, steps_argv=None,
              data_extra_lines=()):
    """Bằng chứng phụ của lượt: esp32_data.txt (DATA mỗi data_period_us từ RUN_US[0] + 5 ms tới
    ≤ RUN_US[1] − 5 ms, seq 1..N liên tục — mặc định dày như thật theo S6T8-10 §4.3 điều 3;
    data_skip bỏ seq) và steps.csv (+ .json) đủ cột CSV_HEADER của rpi5/step_log (S6T8-R2-2:
    giờ monotonic t_start ≤ t_send ≤ t_done; miss_step đặt miss=1, S6T8-12e).
    steps_t_off_us/data_t_off_us: cộng vào mọi giờ step log / cả ts và t_rx của DATA (file của
    lượt khác — S6T8-R2-2). steps_argv: ghi argv vào steps.csv.json (meta của run_hil.py — ràng
    danh tính lượt, S6T8-R2-2). data_extra_lines: các (t_rx, text) chèn vào esp32_data.txt theo
    t_rx (dòng chữ như #uart_fail — S6T8-10 (b)); rỗng -> file như cũ. aux=False -> không ghi gì
    (thiếu bằng chứng DATA); steps=False -> chỉ không ghi step log. Trả số seq DATA (N) để
    events_t8 ghi last_data_seq."""
    if not aux:
        return 0
    if steps:
        out = [sl.CSV_HEADER]
        for k in range(n):
            t_s = float(t_send_ns[k]) / 1000.0 + steps_t_off_us
            out.append(f'{k},{t_s - 60:.3f},{t_s - 50:.3f},{t_s + 200:.3f},{t_s + 210:.3f},'
                       f'{1 if k == miss_step else 0}')
        (tmp_path / 'steps.csv').write_text('\n'.join(out) + '\n')
        meta = dict(rows=n, lost_or_torn=0, overflow=0)
        if steps_argv is not None:
            meta['argv'] = steps_argv               # S6T8-R2-2: argv của lượt (run_hil.py:918)
        (tmp_path / 'steps.csv.json').write_text(json.dumps(meta))
    t0_d, t1_d = RUN_US[0] + 5_000, RUN_US[1] - 5_000
    n_rows = int((t1_d - t0_d) // data_period_us) + 1
    rows_d = []
    for i in range(n_rows):
        seq = i + 1
        if seq in data_skip:
            continue
        ts_us = t0_d + i * data_period_us + data_t_off_us
        rows_d.append((ts_us, f'{ts_us}\t{ts_us},{seq},0,0'))
    for t_rx, text in (data_extra_lines or ()):
        rows_d.append((float(t_rx), f'{int(t_rx)}\t{text}'))
    rows_d.sort(key=lambda e: e[0])
    data = ['0\ttimestamp_us,log_seq,log_qdrop,log_send_err'] + [x for _, x in rows_d]
    (tmp_path / 'esp32_data.txt').write_text('\n'.join(data) + '\n')
    return n_rows


BUILD_KW = ('hold_missing', 'hold_late', 'seq_jump', 'extra_report_cyc', 'leak_report', 'mosi_mut',
            'count_flat', 'count_hold', 'count_edit', 'cut_at', 'drop_reports', 'true_omegas',
            'reset_at')
EVENTS_KW = ('leak_report', 'e_skip', 'cb_shift', 'value_fault', 'stats_kv', 'rx_delay',
             'drop_reports', 'no_cb', 'no_cb_kinds', 's_lines', 'extra_lines', 'run_id', 'pre_run',
             'reset_at', 'e_off', 'e_dur', 's_pre', 'j_queued0', 'no_j_kinds')
AUX_KW = ('data_skip', 'miss_step', 'steps', 'steps_t_off_us', 'data_t_off_us', 'data_period_us',
          'steps_argv', 'data_extra_lines')


def save_raw(tmp_path, rows, man, n=N8, t0=T0, stop=STOP, sched_kind=None, holds=(),
             aux=True, npz_extra=None, **kw):
    """Ghi một lượt đã có manifest `man` (manifest() hay dựng tay): frames.npz + esp32_events.txt +
    clock.json + esp32_data.txt + steps.csv (+ lịch khi man có faults). Trả dict đường dẫn."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    t_send_ns, mosi, miso, true, seqs, counts = build_t8(
        n, rows, t0=t0, stop=stop, holds=holds,
        **{k: v for k, v in kw.items() if k in BUILD_KW})
    sched = None
    if 'faults' in man:
        st = t8s.to_csv(rows, sched_kind, 12_000)
        man['faults']['sha256'] = fsch.file_sha256(st.encode())
        (tmp_path / 's.csv').write_text(st)
        sched = str(tmp_path / 's.csv')
    f = tmp_path / 'frames.npz'
    extra = npz_extra(t_send_ns) if callable(npz_extra) else (npz_extra or {})
    np.savez(f, t_send_ns=t_send_ns, mosi=mosi, miso=miso, mosi_true=true,
             manifest=json.dumps(man), **extra)
    n_data = write_aux(tmp_path, n=n, t_send_ns=t_send_ns, aux=aux,
                       **{k: v for k, v in kw.items() if k in AUX_KW})
    ev = events_t8(tmp_path, t_send_ns, mosi, counts, n=n, holds=holds,
                   last_data_seq=n_data or 9,
                   **{k: v for k, v in kw.items() if k in EVENTS_KW})
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=DELTA,
                                 frames=str(f), esp32_events=ev)))
    return dict(rows=rows, frames=str(f), ev=ev, clock=str(c), sched=sched, t_send=t_send_ns)


def save_run(tmp_path, kind, windows, params=None, n=N8, hold=True, holds=None, man_mod=None,
             t0=T0, stop=STOP, **kw):
    """Một lượt T8 đầy đủ từ (kind, windows): lịch, manifest (events/not_run theo expected_events),
    frames, events, clock, aux. Trả dict đường dẫn."""
    rows = make_rows(kind, windows, params) if windows is not None else []
    if holds is not None:
        hold_win = list(holds)
    elif hold and t0 is not None:
        hold_win = [(t0 + r.start_ms, t0 + r.end_ms) for r in rows if r.fault == 'imu_loss']
    else:
        hold_win = []
    man = manifest(rows=rows, n=n, t0=t0, stop=stop)
    if man_mod:
        man_mod(man)
    return save_raw(tmp_path, rows, man, n=n, t0=t0, stop=stop, holds=hold_win,
                    sched_kind={'enc': 'enc', 'imu_loss': 'imu_loss', 'delay': 'imu_delay',
                                'gyro': 'gyro_scale'}[kind], **kw)


_T8_SRC = None


def _t8_supports(flag):
    """Công cụ có nhận cờ `flag` không (bản e4cf773 thiếu cờ mới -> lọc argv để bản cũ chạy được,
    test vẫn hỏng ở luật chấm chứ không hỏng ngay argparse)."""
    global _T8_SRC
    if _T8_SRC is None:
        import inspect
        _T8_SRC = inspect.getsource(t8)
    return f"'{flag}'" in _T8_SRC or f'"{flag}"' in _T8_SRC


_OPT_FLAGS = {'--esp32-data': 1, '--step-log': 1, '--clock-affine': 2, '--delta-sync-us': 1,
              '--run': 1, '--h7-serial': 1, '--l-us': 1}


FIXTURE_CAP = '# test fixture: capture.yaml như tools/s06_logger.py ghi'


def fixture_capture(ev, data):
    """capture.yaml của lần thu giả (S6T8-R6-1: data_identity chỉ nhận DATA cùng thư mục thu gốc với
    file events, có capture.yaml ghi lines.data/lines.events khớp — bộ thu thật luôn ghi, 66/66 lượt
    S06 thật có `lines:`). Chỉ ghi khi file DATA cùng thư mục với file events, và capture.yaml chưa có
    hay do chính hàm này ghi (test tự viết capture.yaml thì giữ nguyên). Ghi lại mỗi lần chạy để số
    dòng theo file hiện tại (test sửa file events/DATA sau save_run)."""
    d = os.path.dirname(os.path.abspath(ev))
    if not (os.path.isfile(data) and os.path.isfile(ev)
            and os.path.dirname(os.path.abspath(data)) == d):
        return
    cap = os.path.join(d, 'capture.yaml')
    if os.path.isfile(cap):
        with open(cap, encoding='utf-8') as fh:
            if fh.readline().rstrip('\n') != FIXTURE_CAP:
                return
    with open(cap, 'w', encoding='utf-8') as fh:
        fh.write(f'{FIXTURE_CAP}\nscript: tools/s06_logger.py\nt0_rx_us: 0\n'
                 f'lines: {{data: {t8._count_lines(data)}, events: {t8._count_lines(ev)}}}\n')


def run_tool(*argv, capture=True):
    """t8.main; tự nối --esp32-data/--step-log khi file có trong thư mục của --frames và cờ chưa cho;
    lọc cờ mà parser không nhận (chạy test trên code cũ). capture=True: ghi capture.yaml giả của lần
    thu (fixture_capture); False: không ghi, xóa capture.yaml giả đã ghi ở lần chạy trước (ca thiếu
    capture.yaml)."""
    argv = list(argv)
    if '--frames' in argv:
        d = os.path.dirname(os.path.abspath(argv[argv.index('--frames') + 1]))
        if argv[0] in ('enc', 'imu_loss', 'delay', 'gyro', 'base') and '--esp32-data' not in argv:
            p = os.path.join(d, 'esp32_data.txt')
            if os.path.isfile(p):
                argv += ['--esp32-data', p]
        if argv[0] in ('enc', 'imu_loss', 'delay', 'gyro') and '--step-log' not in argv:
            p = os.path.join(d, 'steps.csv')
            if os.path.isfile(p):
                argv += ['--step-log', p]
    if capture and '--esp32-events' in argv and '--esp32-data' in argv:
        fixture_capture(argv[argv.index('--esp32-events') + 1], argv[argv.index('--esp32-data') + 1])
    elif not capture and '--esp32-events' in argv:
        cap = os.path.join(os.path.dirname(os.path.abspath(argv[argv.index('--esp32-events') + 1])),
                           'capture.yaml')
        if os.path.isfile(cap):
            with open(cap, encoding='utf-8') as fh:
                mine = fh.readline().rstrip('\n') == FIXTURE_CAP
            if mine:
                os.remove(cap)
    out, skip = [], 0
    for x in argv:
        if skip:
            skip -= 1
            continue
        if x in _OPT_FLAGS and not _t8_supports(x):
            skip = _OPT_FLAGS[x]
            continue
        out.append(x)
    return t8.main(out)


@pytest.fixture(autouse=True)
def no_check_t8(monkeypatch):
    """Lịch test ngắn không qua được t8_schedule.check_t8 (cần đủ 5 ca/loại, cách nhau, vùng tự do)
    và không phải lịch khóa TS-6 (locked_problem): vá ở mọi test trừ các test kiểm chính hai luật đó."""
    monkeypatch.setattr(t8s, 'check_t8', lambda *a, **k: None)
    monkeypatch.setattr(t8, 'locked_problem', lambda *a, **k: None, raising=False)


def base_json(tmp_path, d=3350.0, u=60.0, ma=0):
    p = tmp_path / 'T8_base.json'
    p.write_text(json.dumps(dict(tool='s06_t8_check', lenh='base', ma=ma, ket_qua='dat',
                                 frames_sha256='khac-file', d_nen_us=d, u_nen_us=u, n=100,
                                 delta_sync_us=DELTA)))
    return str(p)


# ───────────────── enc (Z14) ─────────────────

def test_enc_dat(tmp_path):
    r = save_run(tmp_path, 'enc', [('FL', 3000, 5000), ('FR', 6500, 8500)])
    code = run_tool('enc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 0
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert [x['ket_qua'] for x in s['cases']] == ['dat', 'dat']


def _scored(tmp_path, kind, windows, params=None, u=None, extra=(), **kw):
    """save_run + run_tool của lệnh kind (delay/gyro tự thêm --base)."""
    r = save_run(tmp_path, kind, windows, params, **kw)
    argv = [kind, '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json', r['clock']]
    if r['sched']:
        argv += ['--faults', r['sched']]
    if kind in ('delay', 'gyro'):
        argv += ['--base', base_json(tmp_path, u=u or 60.0)]
    argv += list(extra) + ['--out', str(tmp_path / 'o')]
    return run_tool(*argv), r


def _rerun(tmp_path, kind, windows, params=None, code_want=None, lenh=None, extra=(), **kw):
    return _scored(tmp_path, kind, windows, params, extra=extra, **kw)


def test_enc_khong_dat_tick(tmp_path):
    """Bánh bơm vẫn đếm: mosi bơm zero (ω_d = 0) nhưng count tăng -> trong cửa sổ count đổi."""
    def fill(c):
        for m in range(T0 + 3000, T0 + 5000):
            c[m, 0] = c[T0 + 2999, 0] + int(round((m - T0 - 2999) * 5.0 * ts.K_COUNT / 1000))
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], count_edit=[fill])
    assert code == 1


def test_enc_recovery_late(tmp_path):
    """Phục hồi trễ: count còn đứng quá T = hết bơm + 1 ms + hp + p -> khong_dat."""
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)],
                     count_flat=[(0, T0 + 5000, T0 + 5100)])
    assert code == 1


def test_enc_pre_not_turning(tmp_path):
    """Trước bơm bánh không quay (count đứng cả 0,6 s trước): lần đọc ngắn (S6T8-4, W5) cho khoảng
    đứng lớn nhất có thể 0,6 s > 20 ms -> ca khong_dat, mã 1 (trước: lần đọc đặc 1 ms chứng minh
    được đứng toàn đoạn -> khong_du_dieu_kien mã 3)."""
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)],
                     count_flat=[(0, T0 + 2400, T0 + 3000)])
    assert code == 1


def test_s6t8_4b_enc_pre_mosi_slow(tmp_path):
    """S6T8-4 (W5): lệnh ω thật chỉ 1 rad/s ở [k_on − 500; k_on) — bánh quay chậm chứ không đứng:
    đọc 1 ms có thể không kịp đổi 1 count -> ca khong_du_dieu_kien, mã 3."""
    def om(k):
        return [1.0 if T0 + 2500 <= k < T0 + 3000 else 5.0, 10.0, 15.0, 20.0]
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], true_omegas=om)
    assert code == 3
    # e4cf773 cũng cho mã 3 nhưng lý do "bánh không quay đủ" (đếm |Δcount|); bản mới chấm theo lệnh MOSI
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert 'MOSI' in s['cases'][0]['ly_do']


def test_enc_missing_e(tmp_path):
    """Thiếu một dòng E (mất dữ liệu đo, Z19) -> mã 1."""
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], e_skip={4000})
    assert code == 1


def test_enc_wrong_wheel(tmp_path):
    """Bơm nhầm bánh: cửa sổ FL nhưng count của FR đứng trong cửa sổ dù mosi vẫn ra lệnh ω = 10
    (encoder mất thật, đếm lại từ giá trị gốc sau cửa sổ) -> ca khong_dat, lý do T3b của bánh FR."""
    r = save_run(tmp_path, 'enc', [('FL', 3000, 5000)],
                 count_hold=[(1, T0 + 3000, T0 + 5000)])
    code = run_tool('enc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'khong_dat' and 'bánh 1' in s['cases'][0]['ly_do']


def test_e_stream_unknown(tmp_path):
    """#run_stats thiếu enc_reads_run: luồng E không chứng minh được đủ cả lượt -> mã 3
    thieu_bang_chung (điều kiện), không phải mất dữ liệu mã 1."""
    r = save_run(tmp_path, 'enc', [('FL', 3000, 5000)], stats_kv='log_qdrop_run=0')
    code = run_tool('enc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung' and s['streams']['E']['known'] is False


# ───────────────── imu_loss (Y14) ─────────────────

def test_imu_loss_dat(tmp_path):
    code, r = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)])
    assert code == 0, open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8').read()


def test_imu_loss_hold_off_missing(tmp_path):
    """Thiếu bản ghi HOLD_OFF của một cửa sổ -> ca khong_dat -> mã 1."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)])
    r2 = save_run(tmp_path / 'm', 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                  hold_missing={(r['rows'][0].id, 'off')})
    code = run_tool('imu_loss', '--frames', r2['frames'], '--esp32-events', r2['ev'],
                    '--clock-json', r2['clock'], '--faults', r2['sched'],
                    '--out', str(tmp_path / 'm' / 'o'))
    assert code == 1


def test_imu_loss_rpt_seq_jump(tmp_path):
    """rpt_seq nhảy qua HOLD (TS-9) -> ca khong_dat -> mã 1."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                     seq_jump=1)
    assert code == 1


def test_imu_loss_cb_src_in_window(tmp_path):
    """Report dựng trong lúc bơm: callback có src_frame trong cửa sổ -> khong_dat."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                     leak_report=[(T0 + 3500, T0 + 3500)])
    assert code == 1


def test_imu_loss_report_cyc_between(tmp_path):
    """REPORT có CYCCNT giữa HOLD_ON/OFF (TS-7) -> khong_dat."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                     extra_report_cyc=(T0 + 3010, 1, T0 + 2990, 500))
    assert code == 1


def test_imu_loss_esp_src_in_window_late(tmp_path):
    """Callback ESP32 có src ∈ (k_on; k_off) nhưng đến sau hết bơm (report dựng trong lúc bơm phát
    muộn) -> khong_dat, lý do luật ESP32."""
    # leak dựng report H7 tại k = 4500 (src = 4497 ∈ cửa sổ); cb_shift dời I của nó +2 s -> t > t_off
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                 leak_report=[(T0 + 3500, T0 + 3500)],
                 cb_shift=([(T0 + 3490, T0 + 3500)], 2_000_000.0))
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert 'callback ESP32' in s['cases'][0]['ly_do']


def test_imu_loss_recovery_within_delta(tmp_path):
    """Callback phục hồi (src ≥ k_off) đến trong δ sau t_off: bỏ qua luật thời gian -> không
    chua_ket_luan, mã 0 (δ = 500 µs cho lớn hơn jitter t_send ±20 µs)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    c = tmp_path / 'clock.json'                                    # cb phục hồi đầu ~t_off+300 µs
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=500.0,
                                 frames=r['frames'], esp32_events=r['ev'])))
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    str(c), '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 0, open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8').read()


# ───────────────── delay (L7-16) ─────────────────

def test_delay_dat(tmp_path):
    """Lượt delay đúng + base mã 0: mã 0 (yaw quấn qua ±π nhiều lần trong ramp, không lỗi)."""
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000), ('imu', 6500, 8500)],
                 (('d_ms', 10),))
    b = base_json(tmp_path)
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 0, open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8').read()
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert s['f7']['a_min_s'] > s['f7']['bound_s']


def test_delay_frame_mismatch(tmp_path):
    """Frame gửi trong cửa sổ khác expected_sent (byte IMU trễ sai) -> ca khong_dat -> mã 1."""
    def mut(mosi):
        for k in range(T0 + 3500, T0 + 3505):
            mosi[k][OFS_IMU_GZ] = 0x7f
            mosi[k][OFS_IMU_GZ + 1] = 0xff
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),), mosi_mut=mut)
    b = base_json(tmp_path)
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 1


def test_delay_d_outside(tmp_path):
    """d_i của ca vượt [d_nền ± u_căn] (callback trong E_w đến muộn hơn) -> khong_dat -> mã 1."""
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),),
                 cb_shift=([(T0 + 2000, T0 + 6000)], 9000.0))
    b = base_json(tmp_path)
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 1


def test_delay_coverage(tmp_path):
    """Độ phủ V4-3 < 2 s nguồn ngoài E_w -> mã 3 khong_du_dieu_kien. S6T8-8b: u_ngoai_us ghi None
    trong summary khi không tính được (cũ vẫn ghi một số)."""
    # cửa sổ (2000;10400): đoạn mở rộng [k_on−1 s; k_off+1 s] nằm gọn trong vùng callback ghép được
    # ([1,5;12,5] s theo #run_*), nguồn ngoài đoạn chỉ ~0,6 s < 2 s (V4-3)
    r = save_run(tmp_path, 'delay', [('imu', 2000, 10400)], (('d_ms', 10),))
    b = base_json(tmp_path)
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert s['u_ngoai_us'] is None


# ───────────────── gyro (L7-17) ─────────────────

def test_gyro_dat(tmp_path):
    r = save_run(tmp_path, 'gyro', [('imu', 3000, 5000)], (('s', 1.5),))
    b = base_json(tmp_path)
    code = run_tool('gyro', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 0, open(tmp_path / 'o' / 'T8_gyro_summary.json', encoding='utf-8').read()


def test_gyro_gz_off(tmp_path):
    """gz của callback lệch quá dung sai lượng tử trong cửa sổ -> ca khong_dat."""
    # report gyro n = 80 -> src = 30 + 50*80 - 3 = 4027 ∈ cửa sổ [k_on; k_off) = [4000; 6000)
    r = save_run(tmp_path, 'gyro', [('imu', 3000, 5000)], (('s', 1.5),),
                 value_fault=('gyro', 80, 2, 0.5))
    b = base_json(tmp_path)
    code = run_tool('gyro', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 1


def test_yaw_wrap_delay(tmp_path):
    """Callback game_rv có yaw lệch đúng +360° trong cửa sổ delay: quấn góc, vẫn mã 0."""
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),),
                 value_fault=('game_rv', 80, 2, 360.0))    # n=80 -> src 4027 ∈ cửa sổ [4000;6000)
    b = base_json(tmp_path)
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 0, open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8').read()


# ───────────────── mã 2 / mã 3 khung ─────────────────

def test_no_faults_input_error(tmp_path):
    """Lượt không có --faults (manifest faults = null) -> mã 2."""
    r = save_raw(tmp_path, [], manifest(rows=[], faults_off=True))
    assert run_tool('enc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--out', str(tmp_path / 'o')) == 2


def test_bad_schedule_check_t8(tmp_path):
    """Lịch không qua t8_schedule.check_t8 -> mã 3 khong_du_dieu_kien (vá gỡ ở test này)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 6500, 8500)])
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(t8s, 'check_t8', CHECK_T8)            # khôi phục hàm thật
        code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'],
                        '--clock-json', r['clock'], '--faults', r['sched'],
                        '--out', str(tmp_path / 'o'))
    assert code == 3


def test_cut_case_khong_tinh(tmp_path):
    """Cửa sổ có sự kiện 'cut' (lượt dừng sớm giữa cửa sổ, S6T8-13) -> ca khong_tinh, không tính
    kết quả; HOLD_OFF ở frame cắt (stop = T0+9200 -> cửa sổ 2 cắt ở 8200 ms)."""
    rows = make_rows('imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)])
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                     stop=T0 + 9200,
                     holds=[(T0 + 3000, T0 + 5000), (T0 + 8000, T0 + 9200)],
                     cut_at={rows[1].id: T0 + 9200})
    assert code == 0
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'dat' and s['cases'][1]['ket_qua'] == 'khong_tinh'


# ───────────────── base / doc / tong / plan ─────────────────

def test_base(tmp_path):
    r = save_raw(tmp_path, [], manifest(rows=[], faults_off=True))
    code = run_tool('base', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--out', str(tmp_path / 'o'))
    assert code == 0
    b = json.load(open(tmp_path / 'o' / 'T8_base.json', encoding='utf-8'))
    assert b['ma'] == 0 and b['d_nen_us'] is not None and b['u_nen_us'] >= 0


def test_base_on_fault_run(tmp_path):
    """base trên lượt có faults -> mã 2."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    assert run_tool('base', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--out', str(tmp_path / 'o')) == 2


def test_doc(tmp_path):
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    assert run_tool('doc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--out', str(tmp_path / 'o')) == 0
    d = json.load(open(tmp_path / 'o' / 'T8_doc.json', encoding='utf-8'))
    assert d['n_frames'] == N8 and d['n_callbacks'] > 0


def summary_json(cases, lenh='enc', sha='a' * 64, run_fails=0, ma=0, ly_do=''):
    return dict(tool='s06_t8_check', lenh=lenh, frames=dict(path='x', sha256=sha),
                cases=[dict(ket_qua=v, wheel=w) for v, w in cases],
                run_level_fails=['x'] * run_fails, data_loss=[], ma=ma, ly_do=ly_do)


def test_tong_full(tmp_path):
    files = []
    for i, w in enumerate(('FL', 'FR', 'RL', 'RR')):
        p = tmp_path / f's_enc_{w}.json'
        p.write_text(json.dumps(summary_json([('dat', w)] * 5, lenh='enc', sha=w * 16)))
        files.append(str(p))
    for lenh in ('imu_loss', 'delay', 'gyro'):
        p = tmp_path / f's_{lenh}.json'
        p.write_text(json.dumps(summary_json([('dat', '')] * 5, lenh=lenh, sha=lenh * 16)))
        files.append(str(p))
    assert run_tool('tong', *files, '--out', str(tmp_path / 't')) == 0


def test_tong_missing_case(tmp_path):
    """Thiếu ca (< 5 đếm được của một loại/bánh) -> mã 3 khong_du_dieu_kien."""
    p = tmp_path / 's1.json'
    p.write_text(json.dumps(summary_json([('dat', 'FL')] * 4, lenh='enc')))
    assert run_tool('tong', str(p), '--out', str(tmp_path / 't')) == 3


def test_tong_dup_frames(tmp_path):
    """Hai summary cùng frames_sha256 -> mã 2."""
    a, b = tmp_path / 'a.json', tmp_path / 'b.json'
    a.write_text(json.dumps(summary_json([('dat', 'FL')] * 5, lenh='enc')))
    b.write_text(json.dumps(summary_json([('dat', 'FR')] * 5, lenh='enc')))
    assert run_tool('tong', str(a), str(b), '--out', str(tmp_path / 't')) == 2


def test_tong_dup_frames_across_lenh(tmp_path):
    """Cùng frames_sha256 ở summary enc và summary imu_loss -> mã 2 (khác lệnh vẫn là một file)."""
    a, b = tmp_path / 'a.json', tmp_path / 'b.json'
    a.write_text(json.dumps(summary_json([('dat', 'FL')] * 5, lenh='enc', sha='e' * 64)))
    b.write_text(json.dumps(summary_json([('dat', '')] * 5, lenh='imu_loss', sha='e' * 64)))
    assert run_tool('tong', str(a), str(b), '--out', str(tmp_path / 't')) == 2


def test_tong_ma3_chua(tmp_path):
    """Summary mã 3 với ly_do chua_ket_luan (ca đều dat) -> tong mã 3 chua_ket_luan (không phải
    khong_du_dieu_kien)."""
    files = []
    for w in ('FL', 'FR', 'RL', 'RR'):
        p = tmp_path / f's_enc_{w}.json'
        p.write_text(json.dumps(summary_json([('dat', w)] * 5, lenh='enc', sha=w * 16)))
        files.append(str(p))
    p = tmp_path / 's_imu_loss.json'
    p.write_text(json.dumps(summary_json([('dat', '')] * 5, lenh='imu_loss', sha='i' * 16,
                                         ma=3, ly_do='chua_ket_luan')))
    files.append(str(p))
    for lenh in ('delay', 'gyro'):
        p = tmp_path / f's_{lenh}.json'
        p.write_text(json.dumps(summary_json([('dat', '')] * 5, lenh=lenh, sha=lenh * 16)))
        files.append(str(p))
    assert run_tool('tong', *files, '--out', str(tmp_path / 't')) == 3
    out = json.load(open(tmp_path / 't' / 'T8_tong.json', encoding='utf-8'))
    assert out['ly_do'] == 'chua_ket_luan'


def test_plan(tmp_path):
    out = tmp_path / 'plan'
    assert run_tool('plan', '--out', str(out)) == 0
    for k in ('enc', 'imu_loss', 'imu_delay', 'gyro_scale'):
        p = out / f'T8_{k}.csv'
        assert p.exists()
        rows = fsch.parse(p.read_text())
        CHECK_T8(rows, k, t8s.make_rows(k)[1])           # lịch plan in ra phải qua check_t8 thật


def test_plan_stdout(tmp_path, capsys):
    """§5 mỗi lượt một thư mục: đúng 5 lệnh hil_bench_session, mỗi lệnh một --run + một --s06;
    sha256 in ra = file_sha256 của file lịch đã ghi. S6T8-19: 'mkdir -p' trước scp đầu; 5 dòng scp
    step log về <THU_MUC_LUOT_T8_x>/pi/; --s06 của T8_imu_loss có ',imu-loss' (S6T8-15); mỗi lệnh
    in ra phân tích được bằng hil_bench_session.plan_runs + plan_s06."""
    out = tmp_path / 'plan'
    assert run_tool('plan', '--out', str(out)) == 0
    txt = capsys.readouterr().out
    assert txt.index('mkdir -p') < txt.index('scp ')           # thư mục Pi phải có trước scp
    scp_log = [l for l in txt.splitlines() if 'scp' in l and '_steps.csv' in l]
    assert len(scp_log) == 5
    for l in scp_log:
        assert re.search(r'<THU_MUC_LUOT_T8_\w+>/pi/', l)
    cmds = [l for l in txt.splitlines() if 'hil_bench_session.py' in l]
    assert len(cmds) == 5
    for l in cmds:
        assert l.count('--run "T8_') == 1 and l.count(' --s06 ') == 1   # --s06-serial khác --s06
        toks = shlex.split(l)
        run_spec = toks[toks.index('--run') + 1]
        s06_spec = toks[toks.index('--s06') + 1]
        plan = hbs.plan_runs([run_spec])
        s06 = hbs.plan_s06([s06_spec], plan)                 # lệnh in ra phải là argv hợp lệ
        name = run_spec.split('=')[0]
        assert name in s06 and s06[name]['duration'] > 0
        if 'T8_imu_loss' in l:
            assert ',imu-loss' in s06_spec and s06[name]['imu_loss'] is True
        else:
            assert 'imu_loss' not in s06[name]
    for k in ('enc', 'imu_loss', 'imu_delay', 'gyro_scale'):
        p = out / f'T8_{k}.csv'
        assert f'sha256={fsch.file_sha256(open(p, "rb").read())}' in txt


def test_s6t8_19_plan_profile_t3(tmp_path):
    """S6T8-19: --profile t3 không dùng được cho T8 -> argparse SystemExit (mã 2, không in gì)."""
    with pytest.raises(SystemExit):
        run_tool('plan', '--profile', 't3', '--out', str(tmp_path / 'p3'))


# ───────────────── S6T8-1: HOLD nf/epoch ─────────────────

def test_s6t8_1a_hold_nf_next_frame(tmp_path):
    """S6T8-1a: bản ghi HOLD có nf của frame k+1 sau (nhận trễ ~1 frame) vẫn ghép đúng cửa sổ theo
    nf ≥ frame bơm -> mã 0 (cũ: đòi nf = k+1 -> 1)."""
    rows = make_rows('imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)])
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                     hold_late={(rows[0].id, 'on')})
    assert code == 0


def test_s6t8_1b_epoch_after_reset(tmp_path):
    """S6T8-1b: ESP32 + H7 reset giữa lượt (frame T0+6500): epoch REPORT lấy theo HOLD của chính cửa
    sổ -> cửa sổ 2 (epoch mới) vẫn đủ report trước ON/sau OFF -> mã 0 (cũ: 1)."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)],
                     reset_at=T0 + 6500)
    assert code == 0


# ───────────────── S6T8-2/3: enc phục hồi / bánh khác ─────────────────

def test_s6t8_2_enc_recovery_edge_before_B(tmp_path):
    """S6T8-2 (Sol vòng 2): bánh nhích đúng 1 count ngay trước B (hết bơm) rồi đứng hẳn — lần đọc
    ngắn không tách được "đổi trước B" với cạnh hợp lệ ngay sau B (khoảng bất định chứa B) ->
    ca chua_ket_luan -> mã 3 (§4; trước: mã 1 vì lấy lần đọc đầu trọn sau B làm gốc)."""
    def nick(c):
        c[T0 + 5000:, 0] = c[T0 + 4999, 0] + 1          # đứng từ frame k_off, giá trị = trước + 1
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], count_edit=[nick])
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'chua_ket_luan'


def test_s6t8_3a_enc_other_wheel_same_segment(tmp_path):
    """S6T8-3a: bánh khác chấm trên ĐOẠN CỬA SỔ của ca [k_on; k_off] (không phải [k_on−500; k_off+500]):
    FR đứng 16 frame giữa cửa sổ -> khong_dat 'bánh 1' (cũ: 0, đoạn rộng hơn có N_tol lớn hơn)."""
    r = save_run(tmp_path, 'enc', [('FL', 3000, 5000)],
                 count_hold=[(1, T0 + 3800, T0 + 3816)])
    code = run_tool('enc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert 'bánh 1' in s['cases'][0]['ly_do']


def test_s6t8_3b_enc_other_wheel_back_step(tmp_path):
    """S6T8-3b: count bánh khác lùi ở một frame giữa cửa sổ -> bước đếm ngược -> khong_dat 'bánh 1'
    (cũ: 0)."""
    def back(c):
        c[T0 + 4000, 1] -= 300                # ω=10 rad/s ~160 count/ms: cần đủ lớn để bước âm
    r = save_run(tmp_path, 'enc', [('FL', 3000, 5000)], count_edit=[back])
    code = run_tool('enc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert 'bánh 1' in s['cases'][0]['ly_do']


def test_s6t8_3c_imu_loss_u_t_limit(tmp_path):
    """S6T8-3c: u_t của bánh ≤ ¼(N_tol − phần cố định): δ_sync lớn (3500 µs, lần đọc 30 µs) làm
    u_t vượt -> ca khong_du_dieu_kien -> mã 3 (cũ: 0)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=3500.0,
                                 frames=r['frames'], esp32_events=r['ev'])))
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    str(c), '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3


# ───────────────── S6T8-5: gyro ranh biên đóng ─────────────────

def test_s6t8_5_gyro_boundary_closed(tmp_path):
    """S6T8-5: src ngay ranh trên của span [t_send[k_on]−1 ms; t_send[k_off]+1 ms] vẫn thuộc tập
    chấm (biên đóng): callback của nó trễ +9 ms -> khong_dat (cũ: 0, bị đếm vào u_ngoài)."""
    rows0 = make_rows('gyro', [('imu', 3000, 4977)], (('s', 1.5),))
    t_send = np.asarray(build_t8(N8, rows0)[0]) / 1e3
    end_ms = None
    for e in range(4977, 9000, 50):               # k_off = T0 + e ≡ 27 (mod 50) -> src = k_off + 1000
        k_off = T0 + e                            # là một src report
        if k_off + 1000 < N8 - 300 and t_send[k_off + 1000] <= t_send[k_off] + 1e6:
            end_ms = e
            break
    assert end_ms is not None, 'không tìm được k_off để src k_off+1000 nằm trong span'
    src = T0 + end_ms + 1000
    code, _ = _rerun(tmp_path, 'gyro', [('imu', 3000, end_ms)], (('s', 1.5),),
                     cb_shift=[([(src, src + 1)], 9000.0, None)])
    assert code == 1


# ───────────────── S6T8-6/7/8/9: delay ─────────────────

def test_s6t8_6a_delay_gyro_gap_across_slices(tmp_path):
    """S6T8-6a: hở gyro qua ranh giới lát (hai report gyro liền nhau cách 150 ms, qua k_on) ->
    khong_dat (cũ: 0, hở chỉ so trong từng lát)."""
    drop = {('gyro', 3977), ('gyro', 4027)}       # chuỗi gyro: 3927 -> 4077 = 150 ms > T_age
    code, _ = _rerun(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),),
                     drop_reports=drop)
    assert code == 1


def test_s6t8_6b_delay_tput_without_ucan(tmp_path):
    """S6T8-6b: thông lượng mỗi lát vẫn chấm khi u_căn không tính được (base mã 3): lát [4;5) s
    thiếu nửa report accel -> khong_dat -> mã 1 (cũ: 3 vì bỏ hẳn chấm thông lượng)."""
    drop = {('accel', s) for s in range(4027, 4978, 50)}   # 4027..4977: chỉ còn 10/20 trong lát
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),),
                 drop_reports=drop)
    b = base_json(tmp_path, ma=3)                 # u_căn không có: thông lượng vẫn chấm được
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 1


def test_s6t8_7a_delay_report_without_callback(tmp_path):
    """S6T8-7a (Sol vòng 2, C1-5/quyết #17): report ở cổng SPI (J) nhưng không có callback (I)
    trong cửa sổ -> mất sau cổng thuộc DUT, không quy lỗi HIL nhưng thiếu bằng chứng đầu–cuối
    (ii)/(iii) -> ca thieu_bang_chung -> mã 3 (cũ: 1); summary ghi dut_flags khác rỗng."""
    code, _ = _rerun(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),),
                     no_cb={('gyro', 4027)})
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung'
    assert s['cases'][0]['ket_qua'] == 'thieu_bang_chung'
    assert s['dut_flags']


def test_s6t8_7b_delay_no_cb_dut_drop(tmp_path):
    """S6T8-7b: cùng report không callback nhưng bộ đếm DUT (dòng S imu_cbq) tăng dần trong lượt
    -> không tách được callback rớt vì bơm hay vì DUT -> mã 3 thieu_bang_chung."""
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),),
                 no_cb={('gyro', 4027)}, s_lines={'imu_cbq': lambda i: i})
    b = base_json(tmp_path)
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung'


def test_s6t8_7c_base_one_kind(tmp_path):
    """S6T8-7c: lượt base thiếu hẳn callback của accel và game_rv -> mã 3 thieu_bang_chung, summary
    ghi missing_kinds (cũ: 0)."""
    r = save_raw(tmp_path, [], manifest(rows=[], faults_off=True),
                 no_cb_kinds={'accel', 'game_rv'})
    code = run_tool('base', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--out', str(tmp_path / 'o'))
    assert code == 3
    b = json.load(open(tmp_path / 'o' / 'T8_base.json', encoding='utf-8'))
    assert set(b['missing_kinds']) == {'accel', 'game_rv'}


def test_s6t8_8a_delay_coverage_duration(tmp_path):
    """S6T8-8a: độ phủ đo bằng thời gian frame nguồn (không phải số lần đọc × chu kỳ): cửa sổ
    (3530;10490) (vòng 3: chuỗi 1527..3527 bị cắt ở frame đầu đoạn mở rộng 3530 — S6T8-8 Sol vòng
    2 — nên dời đầu cửa sổ để phần trước đoạn đủ 2000 ms) -> coverage đủ FREE_MS -> u_ngoai tính
    được -> mã 0 (cũ: 3)."""
    drop = {(kind, 2527) for _, _, kind in KINDS}
    code, _ = _rerun(tmp_path, 'delay', [('imu', 3530, 10490)], (('d_ms', 10),),
                     drop_reports=drop)
    assert code == 0


def test_s6t8_9_delay_ru_gt_q(tmp_path):
    """S6T8-9 (T8-F7): ru = r·u_căn > q (lượng tử trụ IMU) -> mã 3 khong_du_dieu_kien; f7 ghi
    q = 2^-9 và ru_le_q = False (cũ: 0)."""
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 100),))
    b = base_json(tmp_path, u=5000.0)                      # u_căn ~5 ms -> r·u > q
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert s['f7']['q'] == 2 ** -9 and s['f7']['ru_le_q'] is False


# ───────────────── S6T8-10: mất dữ liệu / bằng chứng phụ ─────────────────

def test_s6t8_10a_data_line_missing(tmp_path):
    """S6T8-10a: esp32_data.txt thiếu một seq DATA trong lượt -> mất dữ liệu -> mã 1."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)], data_skip={5})
    assert code == 1


def test_s6t8_10b_uart_fail_line(tmp_path):
    """S6T8-10b: dòng #uart_fail trong lượt -> lỗi đường truyền -> mã 1."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)],
                     extra_lines=[(8_000_000.0, '#uart_fail,chua bat dau lay mau', True)])
    assert code == 1


def test_s6t8_10c_ev_send_err(tmp_path):
    """S6T8-10c (Sol vòng 2): s_ev_send_err TĂNG trong lượt (mốc dòng S trước START = 0, cuối
    trong lượt = 1) -> mất dữ liệu -> mã 1."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)], s_lines={'ev_send_err': 1})
    assert code == 1


def test_s6t8_10d_no_data_file(tmp_path):
    """S6T8-10d: không có esp32_data.txt -> thiếu bằng chứng luồng DATA -> mã 3 thieu_bang_chung."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    os.remove(tmp_path / 'esp32_data.txt')
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung'


def test_s6t8_10e_h7_miss_l7_21a(tmp_path):
    """S6T8-10e (L7-21a): không callback game_rv nào trước hết bơm cửa sổ 1 -> mốc (3)_game_rv
    không có. Không --h7-serial -> mã 3 (không chứng minh được rớt do bơm); có --h7-serial với
    miss tăng (miss=1 -> 3) -> khong_dat -> mã 1."""
    no_cb = {('game_rv', s) for s in range(27, T0 + 3000 + 1, 50)}   # src ≤ k_on = 4000
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)], no_cb=no_cb)
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3
    h7 = tmp_path / 'h7_COM3.txt'
    h7.write_text('12:00:00.000 > BNO: rpt=1/1/1 | xfer=1 mism=0 miss=1 armf=0\n'
                  '12:00:01.000 > BNO: rpt=1/1/1 | xfer=2 mism=0 miss=3 armf=0\n')
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--h7-serial', str(h7),
                    '--out', str(tmp_path / 'o2'))
    assert code == 1


# ───────────────── S6T8-11: thiếu clock ─────────────────

def test_s6t8_11a_imu_loss_no_clock(tmp_path):
    """S6T8-11a: không --clock-json/--clock-affine -> không có giờ Pi cho callback: các luật thời
    gian không chấm -> mã 3 thieu_bang_chung (cũ: chấm nhầm -> mã 1)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'],
                    '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung'


def test_s6t8_11b_imu_loss_affine_no_delta(tmp_path):
    """S6T8-11b: --clock-affine không có --delta-sync-us -> cũng thiếu bằng chứng thời gian:
    mã 3 thieu_bang_chung."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'],
                    '--clock-affine', '0', '1', '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung'
    # e4cf773 cũng mã 3 nhưng ca vẫn 'dat' chỉ kèm điều kiện; bản mới kết ca thieu_bang_chung (S6T8-11)
    assert s['cases'][0]['ket_qua'] == 'thieu_bang_chung'


# ───────────────── S6T8-12: lịch khóa / bằng chứng phụ ─────────────────

def test_s6t8_12a_locked_schedule_unit():
    """S6T8-12a (đơn vị): lịch khóa TS-6 = lịch make_rows của chính lệnh -> locked_problem None;
    lịch delay d_ms = 50 (vẫn qua check_t8 thật) khác lịch khóa -> locked_problem khác None."""
    rows_locked = t8s.make_rows('imu_delay')[0]
    assert LOCKED(fsch.rows_as_json(rows_locked), 'imu_delay') is None
    rows_d50 = [fsch.Row(r.id, r.fault, r.target, r.start_ms, r.end_ms, (('d_ms', 50),))
                for r in rows_locked]
    CHECK_T8(rows_d50, 'imu_delay', t8s.make_rows('imu_delay')[1])   # lịch d=50 vẫn hợp lệ
    assert LOCKED(fsch.rows_as_json(rows_d50), 'imu_delay') is not None


def test_s6t8_12b_locked_in_run(tmp_path):
    """S6T8-12b: lịch của lượt khác lịch khóa -> điều kiện 'lịch khóa' -> mã 3 (vá gỡ ở test này)."""
    r = save_run(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),))
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(t8, 'locked_problem', LOCKED)
        code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'],
                        '--clock-json', r['clock'], '--faults', r['sched'],
                        '--base', base_json(tmp_path), '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert any('lịch khóa' in c for c in s['conditions'])


def test_s6t8_12c_enc_frame_byte_outside_field(tmp_path):
    """S6T8-12c: byte ngoài trường bơm (byte 8, x) của một frame trong cửa sổ khác expected_sent
    -> ca khong_dat (cũ: 0, chỉ so byte của trường bơm)."""
    def mut(mosi):
        mosi[T0 + 4000][8] ^= 0x01
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], mosi_mut=mut)
    assert code == 1


def test_s6t8_12d_events_mismatch(tmp_path):
    """S6T8-12d: manifest events không khớp expected_events ('on' lệch một bước) -> lỗi cấp lượt
    -> mã 1."""
    def mod(man):
        for e in man['faults']['events']:
            if e[3] == 'on':
                e[0] += 1
                break
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)], man_mod=mod)
    assert code == 1


def test_s6t8_12e_step_log_miss(tmp_path):
    """S6T8-12e: steps.csv có một bước miss (lỡ hạn) -> mã 1; không có steps.csv -> mã 3
    thieu_bang_chung."""
    code, _ = _rerun(tmp_path / 'a', 'imu_loss', [('imu', 3000, 5000)], miss_step=5000)
    assert code == 1
    r = save_run(tmp_path / 'b', 'imu_loss', [('imu', 3000, 5000)])
    os.remove(tmp_path / 'b' / 'steps.csv')
    os.remove(tmp_path / 'b' / 'steps.csv.json')
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'b' / 'o'))
    assert code == 3


# ───────────────── S6T8-13: cắt sau frame cuối / t0 = None / vùng cut ─────────────────

def test_s6t8_13a_cut_after_last_frame(tmp_path):
    """S6T8-13a: sự kiện 'cut' sau frame cuối (lượt hết log giữa cửa sổ 2): không đòi HOLD_OFF cho
    cửa sổ bị cắt ngoài log -> mã 0 (cũ: 1). Lifecycle chỉ ARM + RUN."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000), ('imu', 8000, 13500)],
                     stop=None,
                     holds=[(T0 + 3000, T0 + 5000), (T0 + 8000, T0 + 11500)])
    assert code == 0


def test_s6t8_13b_t0_none(tmp_path):
    """S6T8-13b: lifecycle không có RUN (ARM -> STOPPING -> END): t0 = None -> mọi ca not_run
    (khong_tinh), manifest t0_step/stop_step = None -> mã 3 (cũ: exception so sánh với None)."""
    rows = make_rows('imu_loss', [('imu', 3000, 5000)])
    man = manifest(rows=rows, t0=None, stop=None,
                   transitions=[dict(step=0, phase='ARM'), dict(step=5, phase='STOPPING'),
                                dict(step=6, phase='END')])
    r = save_raw(tmp_path, rows, man, t0=None, stop=None, sched_kind='imu_loss')
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'],
                    '--clock-json', r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3


def test_s6t8_13c_delay_cut_region_in_test_set(tmp_path):
    """S6T8-13c: callback có src trong vùng mở rộng của ca 'cut' vẫn được chấm d_i cấp lượt:
    callback trễ +9 ms ở đó -> lỗi cấp lượt -> mã 1 (cũ: 0, chỉ quét ca đếm được)."""
    code, _ = _rerun(tmp_path, 'delay', [('imu', 3000, 5000), ('imu', 8000, 12000)],
                     (('d_ms', 10),), stop=T0 + 9500,
                     cb_shift=[([(8527, 8528)], 9000.0, None)])
    assert code == 1


# ───────────────── S6T8-14: danh tính nguồn vs giờ ─────────────────

def test_s6t8_14a_imu_loss_recovery_cb_before_B(tmp_path):
    """S6T8-14a: callback của report phục hồi (src = k_off ≡ 27 mod 50) đến TRƯỚC t_off ~50 µs
    (clock lệch 200 µs): theo danh tính src vẫn là dữ liệu sau bơm -> mã 0 (cũ: 1, xếp nhầm nhóm)."""
    end_ms = 4027                                # k_off = T0 + 4027 ≡ 27 (mod 50): src report đầu sau OFF
    src = T0 + end_ms
    # chỉ accel: cb của gyro quy trước B sẽ trước cả J(src k_off) -> hở gyro chuỗi liên tục qua cửa
    # sổ mất IMU (> T_age) thành lỗi riêng, không phải điều test này kiểm
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, end_ms)],
                 cb_shift=[([(src, src + 1)], -3400.0, {'accel'})])
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=200.0,
                                 frames=r['frames'], esp32_events=r['ev'])))
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    str(c), '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 0


def test_s6t8_14b_imu_loss_old_cb_not_recovery(tmp_path):
    """S6T8-14b: callback của report cũ (src ≤ k_on) dời tới t_off+1 ms không được tính là phục
    hồi; callback gyro src ∈ [6000;6300) trễ +260 ms -> phục hồi trễ -> khong_dat -> mã 1
    (cũ: 0, callback cũ đến muộn bị đếm làm phục hồi)."""
    rp = save_run(tmp_path / 'probe', 'imu_loss', [('imu', 3000, 5000)])
    t_send = np.asarray(rp['t_send']) / 1e3
    dt_old = t_send[T0 + 5000] + 1000.0 - (t_send[3980] + 352.0)   # cb gyro src 3977 (read 3980) -> t_off+1 ms
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)],
                     cb_shift=[([(3977, 3978)], dt_old, {'gyro'}),
                               ([(6000, 6300)], 260_000.0, {'gyro'})])
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert 'nguồn ≥ hết bơm' in s['cases'][0]['ly_do']


# ───────────────── S6T8-16: t_rx trễ ─────────────────

def test_s6t8_16_rx_delay(tmp_path):
    """S6T8-16: dòng J/I tới Pi trễ 210 ms ở t_rx (UDP): ghép theo t_pi_map (clock) vẫn đủ ->
    mã 0 (cũ: 1, so t_rx với t_pi trượt quá ngưỡng)."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)], rx_delay=210_000)
    assert code == 0


# ───────────────── S6T8-17: mốc (2) m2/m3_m2 ─────────────────

def test_s6t8_17_m2_interval(tmp_path):
    """S6T8-17: mốc (2) chỉ báo m2/m3_m2 của ca imu_loss. (a) marker[k_on] = 0 -> m2_*/m3_m2 = None
    (cột vẫn có); (b) marker[k_on] = 1 + --l-us -> khoảng không None, lo ≤ hi."""
    def extra_a(t_send_ns):
        marker = np.ones(N8, dtype=np.int64)
        marker[T0 + 3000] = 0
        return dict(t_pulse0_ns=t_send_ns - 5000, marker=marker)

    def extra_b(t_send_ns):
        return dict(t_pulse0_ns=t_send_ns - 5000, marker=np.ones(N8, dtype=np.int64))

    r = save_run(tmp_path / 'a', 'imu_loss', [('imu', 3000, 5000)], npz_extra=extra_a)
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--l-us', '50',
                    '--out', str(tmp_path / 'a' / 'o'))
    assert code == 0
    s = json.load(open(tmp_path / 'a' / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    ca = s['cases'][0]
    assert ca['m2_gyro_lo_us'] is None and ca['m2_gyro_hi_us'] is None
    assert 'm3_m2_gyro_lo_us' in ca
    r = save_run(tmp_path / 'b', 'imu_loss', [('imu', 3000, 5000)], npz_extra=extra_b)
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--l-us', '50',
                    '--out', str(tmp_path / 'b' / 'o'))
    assert code == 0
    s = json.load(open(tmp_path / 'b' / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    ca = s['cases'][0]
    for k in ('m2_gyro_lo_us', 'm2_gyro_hi_us', 'm3_m2_gyro_lo_us', 'm3_m2_gyro_hi_us'):
        assert ca[k] is not None, k
    assert ca['m2_gyro_lo_us'] <= ca['m2_gyro_hi_us']
    assert ca['m3_m2_gyro_lo_us'] <= ca['m3_m2_gyro_hi_us']


# ───────────────── S6T8-18: chọn lượt / mã 2 ─────────────────

def test_s6t8_18a_run_selects(tmp_path):
    """S6T8-18a: file events có lượt run=1 chỉ gồm mốc trước 1,5 s và lượt run=2 cần chấm:
    doc và imu_loss với --run 2 -> mã 0 (cũ: 3, không chọn được lượt)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)], run_id=2, pre_run=True)
    assert run_tool('doc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--run', '2', '--out', str(tmp_path / 'd')) == 0
    assert run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--run', '2',
                    '--out', str(tmp_path / 'i')) == 0


def test_s6t8_18b_ma2_no_ket_qua(tmp_path, capsys):
    """S6T8-18b: lỗi đầu vào (mã 2) KHÔNG in '#ket_qua' (cũ: in, runner đọc nhầm mã của công cụ)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    capsys.readouterr()
    code = run_tool('base', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--out', str(tmp_path / 'o'))
    assert code == 2
    assert '#ket_qua' not in capsys.readouterr().out


# ───────────────── S6T8-20: cột idx / log_h7 ok trống ─────────────────

def test_s6t8_20_csv_idx(tmp_path):
    """S6T8-20: mọi CSV có cột 'idx' đầu tiên đánh 0.. (T8_enc.csv, streams_check.csv, T8_tong.csv);
    dòng log_h7 của streams_check ghi ok trống khi h7_dropped không đọc được."""
    r = save_run(tmp_path, 'enc', [('FL', 3000, 5000)])
    code = run_tool('enc', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 0
    for name in ('T8_enc.csv', 'streams_check.csv'):
        with open(tmp_path / 'o' / name, newline='', encoding='utf-8') as fh:
            rows = list(csv.DictReader(fh))
        assert rows and list(rows[0].keys())[0] == 'idx'
        assert [int(x['idx']) for x in rows] == list(range(len(rows)))
    p = tmp_path / 's_tong.json'
    p.write_text(json.dumps(summary_json([('dat', 'FL')] * 5, lenh='enc')))
    assert run_tool('tong', str(p), '--out', str(tmp_path / 't')) == 3  # thiếu các loại khác
    with open(tmp_path / 't' / 'T8_tong.csv', newline='', encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))
    assert rows and list(rows[0].keys())[0] == 'idx'
    assert [int(x['idx']) for x in rows] == list(range(len(rows)))
    ctx = dict(e_stream=dict(run_reads_expected=1, run_reads_received=1, eseq_gaps=0, eseq_dups=0,
                             enc_ovf_run=0, ok=True),
               q_stream=dict(expected=1, received=1, missing=0, dups=0, ev_qdrop_run=0, malformed=0,
                             ok=True),
               res=dict(log=dict(h7_dropped=None, records=5, gaps=0, repeated_frames=0)),
               data_stream=None, marks={})
    row = [x for x in t8.streams_rows(ctx) if x['stream'] == 'log_h7'][0]
    assert row['ok'] is None


# ───────────────── Sol vòng 2/2 (vòng 3 hẹp): test mới S6T8-n / S6T8-R2-n ─────────────────

def test_s6t8_2r_enc_single_edge_after_B(tmp_path):
    """S6T8-2 (phản ví dụ Sol): một cạnh count duy nhất giữa lần đọc trước B và lần đọc B+100 µs
    (khoảng bất định chứa B), count đứng quá hạn T ~ B+3,9 ms rồi đếm tiếp -> ca chua_ket_luan
    -> mã 3 (6bf979e: 1, đếm nhầm cạnh đó là "đổi sau B")."""
    def nick(c):
        k_on, k_off = T0 + 3000, T0 + 5000
        slope = int(c[k_on - 1, 0]) - int(c[k_on - 2, 0])
        base = int(c[k_off - 1, 0])
        for m in range(k_off, k_off + 10):
            c[m, 0] = base + 1
        for m in range(k_off + 10, len(c)):
            c[m, 0] = base + 1 + (m - k_off - 9) * slope
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], count_edit=[nick], e_off=100)
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'chua_ket_luan'


def test_s6t8_4r_enc_pre_flip_flop(tmp_path):
    """S6T8-4 (phản ví dụ Sol): count FL trước bơm nhấp nhô 0,1,0,1 mỗi lần đọc — mọi cửa sổ
    trượt 20 ms có |Δcount| ròng = 0 -> khong_dat '20 ms' -> mã 1 (6bf979e: 0, chỉ cần có lần
    đổi trong 20 ms là đạt)."""
    def flop(c):
        for m in range(T0 + 3000 - 500, T0 + 3000):
            c[m, 0] = c[T0 + 3000 - 501, 0] + (m % 2)
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], count_edit=[flop])
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert '20 ms' in s['cases'][0]['ly_do']


def test_s6t8_3r_imu_loss_wheel_on_window(tmp_path):
    """S6T8-3 (quyết #3, phản ví dụ Sol): bánh FR trừ dần 20 count trên CHÍNH đoạn bơm
    [k_on; k_off] (1 s) — hụt 20 > N_tol 1 s -> khong_dat 'bánh 1' -> mã 1 (6bf979e: 0, đoạn
    [k_on−1000; k_off+1000] = 3 s có N_tol ~39 > 20)."""
    def fr(c):
        k_on, k_off = T0 + 3000, T0 + 4000
        for m in range(k_on, k_off):
            c[m, 1] = int(c[m, 1]) - round(20.0 * (m - k_on) / (k_off - k_on))
        for m in range(k_off, len(c)):
            c[m, 1] = int(c[m, 1]) - 20
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 4000)], count_edit=[fr])
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert 'bánh 1' in s['cases'][0]['ly_do']


def test_s6t8_7r_no_cb_queued0_before_first_S(tmp_path):
    """S6T8-7 (phản ví dụ Sol): report gyro 4027 tới cổng SPI (J queued=0 — tầng 1 DUT bỏ, trước
    dòng S đầu nên bộ đếm S không thấy) không có callback -> C1-5: thieu_bang_chung -> mã 3, lý
    do chứa 'C1-5' và 'J queued=0' (6bf979e: 1)."""
    code, _ = _rerun(tmp_path, 'delay', [('imu', 3000, 5000)], (('d_ms', 10),),
                     no_cb={('gyro', 4027)}, j_queued0={('gyro', 4027)})
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'thieu_bang_chung'
    assert 'C1-5' in s['cases'][0]['ly_do'] and 'J queued=0' in s['cases'][0]['ly_do']


def test_s6t8_8r_coverage_clip():
    """S6T8-8 (đơn vị, Sol vòng 2): coverage_ms cắt chuỗi ở frame đầu đoạn mở rộng kế (stops) —
    chuỗi 0..1950 (chu kỳ 50) cắt tại 1975 -> 1975; không stops -> 2000 (6bf979e: TypeError)."""
    srcs = list(range(0, 1951, 50))
    assert t8.coverage_ms(srcs, stops=[1975]) == 1975
    assert t8.coverage_ms(srcs) == 2000


def test_s6t8_9r_gyro_ru_gt_q(tmp_path):
    """S6T8-9 (Sol vòng 2): r·u_căn > q cũng là điều kiện của gyro (spec dòng 132), không chỉ
    delay -> mã 3 khong_du_dieu_kien, summary ru.ru_le_q = False (6bf979e: 0)."""
    r = save_run(tmp_path, 'gyro', [('imu', 3000, 5000)], (('s', 1.5),))
    b = base_json(tmp_path, u=5000.0)                     # u_căn ~5 ms -> r·u > q
    code = run_tool('gyro', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_gyro_summary.json', encoding='utf-8'))
    assert s['ru']['ru_le_q'] is False


def test_s6t8_10r_send_err_before_start(tmp_path):
    """S6T8-10 (a) (phản ví dụ Sol): s_ev_send_err = 1 đã có từ TRƯỚC START (dòng S mốc) và giữ
    nguyên trong lượt -> không tăng -> không phải mất dữ liệu -> mã 0 (6bf979e: 1)."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)],
                     s_pre={'ev_send_err': 1}, s_lines={'ev_send_err': 1})
    assert code == 0


def test_s6t8_10r_uart_fail_this_boot(tmp_path):
    """S6T8-10 (b) (phản ví dụ Sol): #uart_fail là dòng lúc KHỞI ĐỘNG của một lần boot (s06_load.c:427)
    — đầu lần khởi động đang đo = dòng raw đầu sau dòng có giờ ESP32 cuối của lần trước (lần cuối giờ
    tụt > 1 s trước #run_start).
    (a) #uart_fail ở t_rx 1,0 s, trong lần khởi động đang đo -> mã 1 (6bf979e: 0, chỉ đếm từ
        #run_start);
    (b) #uart_fail ở 100 ms, TRƯỚC dòng S của lần khởi động cũ (200 ms, ESP32 900 s; lần mới bắt đầu
        ~230 ms) -> thuộc lần cũ -> không tính -> mã 0;
    (c) #uart_fail ở 210 ms, GIỮA dòng S cũ 200 ms và dòng J đầu lần mới ~230 ms -> thuộc lần đang
        đo -> mã 1;
    (d) như (b) nhưng #uart_fail ghi trong esp32_data.txt (mốc khởi động lấy từ events) -> mã 0."""
    code, _ = _rerun(tmp_path / 'a', 'imu_loss', [('imu', 3000, 5000)],
                     extra_lines=[(1_000_000.0, '#uart_fail,chua bat dau lay mau', True)])
    assert code == 1
    code, _ = _rerun(tmp_path / 'b', 'imu_loss', [('imu', 3000, 5000)],
                     extra_lines=[(100_000.0, '#uart_fail,lan khoi dong truoc', True),
                                  (200_000.0,
                                   'S,%Q%,900000000,1,0,0,0,0,0,0,0,0,0,0,0,nan', True)])
    assert code == 0
    code, _ = _rerun(tmp_path / 'c', 'imu_loss', [('imu', 3000, 5000)],
                     extra_lines=[(200_000.0,
                                   'S,%Q%,900000000,1,0,0,0,0,0,0,0,0,0,0,0,nan', True),
                                  (210_000.0, '#uart_fail,lan khoi dong truoc', True)])
    assert code == 1
    code, _ = _rerun(tmp_path / 'd', 'imu_loss', [('imu', 3000, 5000)],
                     extra_lines=[(200_000.0,
                                   'S,%Q%,900000000,1,0,0,0,0,0,0,0,0,0,0,0,nan', True)],
                     data_extra_lines=[(100_000.0, '#uart_fail,lan khoi dong truoc')])
    assert code == 0


def test_s6t8_10r_data_gap(tmp_path):
    """S6T8-10 (c) (§4.3 điều 3, phản ví dụ Sol): DATA có seq liền nhưng cách 1 s -> hở timestamp
    > 20 ms -> lượt không đủ điều kiện đo -> mã 3 khong_du_dieu_kien (6bf979e: 0)."""
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)], data_period_us=1_000_000)
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'khong_du_dieu_kien'


def test_s6t8_11r_delta_null(tmp_path):
    """S6T8-11 (a) (phản ví dụ Sol): clock.json mã 3, có offset/rate nhưng delta_sync_us null
    (delta_sync_isr_us = 100) -> không mã 2; mã 3 thieu_bang_chung (6bf979e: 2)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=3, offset_us=0.0, rate=1.0, delta_sync_us=None,
                                 delta_sync_isr_us=100.0,
                                 frames=r['frames'], esp32_events=r['ev'])))
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    str(c), '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung'


def test_s6t8_11r_no_clock_rx_delay(tmp_path):
    """S6T8-11 (b) (phản ví dụ Sol): lượt hợp lệ nhưng J/I tới Pi trễ 210 ms (rx_delay) và KHÔNG
    --clock-json -> ghép ESP32↔H7 không chứng minh được: thiếu bằng chứng -> mã 3
    thieu_bang_chung (6bf979e: 1, quy lỗi ghép làm mất dữ liệu)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)], rx_delay=210_000)
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'],
                    '--faults', r['sched'], '--out', str(tmp_path / 'o'))
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['ly_do'] == 'thieu_bang_chung'


def test_s6t8_14r_recovery_common_window(tmp_path):
    """S6T8-14 (quyết #5, phản ví dụ Sol): game_rv nối lại muộn (~B+230 ms) kéo cửa sổ 1 s phục
    hồi CHUNG muộn theo; trong cửa sổ chung chỉ còn ~15 accel (accel ngừng ~B+980..B+1230 ms)
    -> khong_dat -> mã 1 (6bf979e: 0, lát riêng của accel từ B+30 ms đủ 20)."""
    drop = {('accel', s) for s in range(7027, 7228, 50)}
    drop |= {('game_rv', s) for s in range(6027, 6178, 50)}
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)], drop_reports=drop)
    assert code == 1


def test_s6t8_17r_m2_res(tmp_path, monkeypatch):
    """S6T8-17 (Sol vòng 2): mốc (2) cộng res_max_us của đoạn khớp f_H7 — res 0 vs 40 phải dời
    khoảng m2 ra 40 µs mỗi phía (6bf979e: hai kết quả bằng nhau)."""
    def extra_b(t_send_ns):
        return dict(t_pulse0_ns=t_send_ns - 5000, marker=np.ones(N8, dtype=np.int64))
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)], npz_extra=extra_b)
    argv = ['imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
            r['clock'], '--faults', r['sched'], '--l-us', '50', '--out', str(tmp_path / 'o')]
    orig = t8.dec.decode
    got = {}
    for res_val in (0.0, 40.0):
        def wrap(*a, **k):
            res = orig(*a, **k)
            for seg in res['clock']['segments']:
                seg['res_max_us'] = res_val
            return res
        monkeypatch.setattr(t8.dec, 'decode', wrap)
        code = run_tool(*argv)
        assert code == 0
        s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
        got[res_val] = s['cases'][0]
    assert got[0.0]['m2_gyro_lo_us'] - got[40.0]['m2_gyro_lo_us'] == pytest.approx(40.0)
    assert got[40.0]['m2_gyro_hi_us'] - got[0.0]['m2_gyro_hi_us'] == pytest.approx(40.0)


def test_s6t8_r2_1_last_slice_right_end():
    """S6T8-R2-1 (đơn vị, Sol vòng 2): lát thông lượng nửa mở — 20 report/loại mỗi lát đầu, 21
    trong [2e6; 3e6) và 1 ở đúng đầu phải 3e6 -> [] (report đầu phải không đếm thêm; 6bf979e:
    AttributeError, hàm chưa tách)."""
    items = []
    for s0 in (0.0, 1e6, 2e6):
        n_rep = 21 if s0 == 2e6 else 20
        for i in range(n_rep):
            items += [(s0 + i * 100.0, kind) for kind in t8.KINDS3]
    items += [(3e6, kind) for kind in t8.KINDS3]
    assert t8.tput_slices(items, 0.0, 3e6) == []


def test_s6t8_r2_2_wrong_step_log_and_data(tmp_path):
    """S6T8-R2-2 (phản ví dụ Sol): --step-log / --esp32-data của lượt khác (giờ dịch 5 s) ->
    mã 2 (6bf979e: 0/1 — nhận nhầm file là đúng)."""
    ra = save_run(tmp_path / 'a', 'imu_loss', [('imu', 3000, 5000)],
                  miss_step=5000, data_skip={5})
    code = run_tool('imu_loss', '--frames', ra['frames'], '--esp32-events', ra['ev'],
                    '--clock-json', ra['clock'], '--faults', ra['sched'],
                    '--out', str(tmp_path / 'a' / 'o'))
    assert code == 1                                    # log của chính nó: mất bằng chứng
    save_run(tmp_path / 'b', 'imu_loss', [('imu', 3000, 5000)],
             steps_t_off_us=5_000_000, data_t_off_us=5_000_000)
    d_b = str(tmp_path / 'b')
    base = ['imu_loss', '--frames', ra['frames'], '--esp32-events', ra['ev'], '--clock-json',
            ra['clock'], '--faults', ra['sched']]
    for i, extra in enumerate((['--step-log', os.path.join(d_b, 'steps.csv')],
                               ['--esp32-data', os.path.join(d_b, 'esp32_data.txt')],
                               ['--step-log', os.path.join(d_b, 'steps.csv'),
                                '--esp32-data', os.path.join(d_b, 'esp32_data.txt')])):
        code = run_tool(*base, *extra, '--out', str(tmp_path / f'o{i}'))
        assert code == 2


def test_s6t8_r2_2b_step_log_argv(tmp_path):
    """S6T8-R2-2 (a) (phản ví dụ Sol): step log cùng giờ monotonic nhưng steps.csv.json mang argv
    của lượt khác — --frame-log khác tên lượt, hay --faults khác lịch manifest faults.file ->
    mã 2 (6bf979e: 0, chỉ kiểm giờ)."""
    man_file = '/home/pi/s06_T8/T8_imu_loss.csv'
    # manifest() không có faults.file: gán đường dẫn lịch trên Pi như FaultSchedule.describe()
    mod = lambda m: m['faults'].__setitem__('file', man_file)          # noqa: E731
    wins = [('imu', 3000, 5000)]
    # (i) argv đúng lượt (--frame-log trùng tên frames.npz, --faults trùng manifest file) -> 0
    r = save_run(tmp_path / 'a', 'imu_loss', wins, man_mod=mod,
                 steps_argv=['run_hil.py', '--faults', man_file,
                             '--frame-log', '/home/pi/s06_T8/frames.npz'])
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'a' / 'o'))
    assert code == 0
    # (ii) argv --frame-log tên lượt khác -> 2
    r = save_run(tmp_path / 'b', 'imu_loss', wins, man_mod=mod,
                 steps_argv=['run_hil.py', '--faults', man_file,
                             '--frame-log', '/home/pi/s06_T8/T8_enc_frames.npz'])
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'b' / 'o'))
    assert code == 2
    # (iii) argv --faults=... khác lịch của manifest -> 2
    r = save_run(tmp_path / 'c', 'imu_loss', wins, man_mod=mod,
                 steps_argv=['run_hil.py', '--faults=/home/pi/s06_T8/T8_enc.csv',
                             '--frame-log', '/home/pi/s06_T8/frames.npz'])
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'c' / 'o'))
    assert code == 2


# ───────────────── Sol vòng 3 (vòng 4 hẹp): test mới S6T8-4, -10, -11, -R3-1 ─────────────────

def _sol_grid(edge_fn, n_ms=600):
    """Lần đọc 1 ms tại x,10 ms (tb, µs float như log quy giờ), ta = tb + 30 µs; count = số cạnh ≤ tb."""
    tb = [(k + 0.10) * 1000.0 for k in range(-50, n_ms)]
    ta = [x + 30.0 for x in tb]
    return tb, ta, np.array([edge_fn(x) for x in tb], dtype=np.int64)


def test_s6t8_4r3_edges_every_19_9ms():
    """S6T8-4 (phản ví dụ Sol vòng 3, đơn vị): cạnh đều mỗi 19,9 ms tại 1,05; 20,95; 40,85 ms… — mọi
    cửa sổ 20 ms có cạnh, nhưng lần đọc 1 ms không chứng minh được (dời cạnh trong khoảng giữa hai lần
    đọc thì có cửa sổ trống) -> chua_ket_luan (2c02658: khong_dat, cặp lần đọc 240,10/259,10 ms cách
    19 ms do làm tròn float). Đối chứng: cạnh mỗi 10 ms -> dat; đứng -> khong_dat; nhấp nhô 0,1,0,1
    (Sol vòng 2) -> khong_dat."""
    lo, hi = 0.0, 500_000.0
    tb, ta, c = _sol_grid(lambda x: sum(1 for n in range(-5, 40) if 1050.0 + 19_900.0 * n <= x))
    for d in (0.0, 5.0, 50.0):
        assert t8.stall_verdict(tb, ta, c, lo, hi, d) == t8.CKL
    tb, ta, c = _sol_grid(lambda x: int((x + 50_000.0) // 10_000.0))
    assert t8.stall_verdict(tb, ta, c, lo, hi, 5.0) == t8.DAT
    tb, ta, c = _sol_grid(lambda x: 7)
    assert t8.stall_verdict(tb, ta, c, lo, hi, 5.0) == t8.KDAT
    tb, ta, c = _sol_grid(lambda x: int(round((x - 100.0) / 1000.0)) % 2)
    assert t8.stall_verdict(tb, ta, c, lo, hi, 5.0) == t8.KDAT


def test_s6t8_10r3_send_err_after_last_S_before_start(tmp_path):
    """S6T8-10 (a) (phản ví dụ Sol vòng 3): lỗi gửi SAU dòng S mốc (−1 s) nhưng TRƯỚC #run_start —
    dòng S trước/sau START là 0/1, lỗ qseq (dòng −0,5 s không tới Pi) nằm trọn trước START, luồng
    trong lượt đủ -> phần tăng thuộc trước START -> mã 0 (2c02658: 1). Đối chứng: tăng 0 -> 1 mà
    không có lỗ qseq trước START -> vẫn quy vào lượt -> mã 1."""
    lost = (float(RUN_US[0]) - 500_000, '#lost_line_marker', True)
    r = save_run(tmp_path / 'a', 'imu_loss', [('imu', 3000, 5000)],
                 s_lines={'ev_send_err': 1}, extra_lines=[lost])
    with open(r['ev'], encoding='utf-8') as fh:
        lines = [x for x in fh if '#lost_line_marker' not in x]
    with open(r['ev'], 'w', encoding='utf-8') as fh:
        fh.writelines(lines)
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--out', str(tmp_path / 'a' / 'o'))
    assert code == 0
    s = json.load(open(tmp_path / 'a' / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['s_ev_send_err']['lo_qseq_truoc_start'] == 1 and s['s_ev_send_err']['tang_trong_luot'] == 0
    code, _ = _rerun(tmp_path / 'b', 'imu_loss', [('imu', 3000, 5000)], s_lines={'ev_send_err': 1})
    assert code == 1


@pytest.mark.parametrize('lenh', ['delay', 'gyro', 'base'])
def test_s6t8_11r3_no_clock_rx_delay_delay_gyro_base(tmp_path, lenh):
    """S6T8-11 (b) (phản ví dụ Sol vòng 3): J/I tới Pi trễ 210 ms — có --clock-json -> mã 0; bỏ clock
    -> ghép report ↔ cổng SPI/callback chưa xác nhận -> thông lượng (delay, gyro) và callback không ghép
    được (base) là thiếu bằng chứng -> mã 3 thieu_bang_chung (2c02658: 1 ở cả ba lệnh)."""
    if lenh == 'base':
        r = save_raw(tmp_path, [], manifest(rows=[], faults_off=True), rx_delay=210_000)
        argv = ['base', '--frames', r['frames'], '--esp32-events', r['ev']]
    else:
        params = (('d_ms', 10),) if lenh == 'delay' else (('s', 1.5),)
        r = save_run(tmp_path, lenh, [('imu', 3000, 5000)], params, rx_delay=210_000)
        argv = [lenh, '--frames', r['frames'], '--esp32-events', r['ev'], '--faults', r['sched'],
                '--base', base_json(tmp_path)]
    assert run_tool(*argv, '--clock-json', r['clock'], '--out', str(tmp_path / 'c')) == 0
    assert run_tool(*argv, '--out', str(tmp_path / 'o')) == 3
    name = 'T8_base.json' if lenh == 'base' else f'T8_{lenh}_summary.json'
    s = json.load(open(tmp_path / 'o' / name, encoding='utf-8'))
    assert (s['ket_qua'] if lenh == 'base' else s['ly_do']) == 'thieu_bang_chung'


def test_s6t8_r3_1_all_data_lost_in_run(tmp_path):
    """S6T8-R3-1 (phản ví dụ Sol vòng 3): đúng file DATA của lượt, còn dòng ngay trước START (seq 0) và
    ngay sau END (seq N + 1), mất cả N = 1100 dòng trong dải seq -> mất dữ liệu đo (Z19) -> mã 1
    (2c02658: 2, coi là nhầm file). Đối chứng: chỉ có dòng seq N + 1 sau END 5 s và KHÔNG có
    capture.yaml của lần thu -> không chứng minh được là file của lượt -> mã 2 (R6-1: chỉ capture.yaml
    cùng thư mục khớp số dòng là bằng chứng; có nó thì vẫn mã 1, CẦN QUYẾT 2)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    p = os.path.join(os.path.dirname(r['frames']), 'esp32_data.txt')
    n_data = int((RUN_US[1] - RUN_US[0] - 10_000) // 10_000) + 1
    assert n_data == 1100
    hdr = '0\ttimestamp_us,log_seq,log_qdrop,log_send_err\n'
    t_a, t_b = RUN_US[0] - 5_000, RUN_US[1] + 5_000
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(hdr + f'{t_a}\t{t_a},0,0,0\n{t_b}\t{t_b},{n_data + 1},0,0\n')
    argv = ['imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json', r['clock'],
            '--faults', r['sched'], '--esp32-data', p]
    assert run_tool(*argv, '--out', str(tmp_path / 'o')) == 1
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['streams']['DATA']['gaps'] == n_data
    t_far = RUN_US[1] + 5_000_000
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(hdr + f'{t_far}\t{t_far},{n_data + 1},0,0\n')
    assert run_tool(*argv, '--out', str(tmp_path / 'o2'), capture=False) == 2
    assert run_tool(*argv, '--out', str(tmp_path / 'o3')) == 1


# ───────────────── Sol vòng 4 (vòng 5 hẹp): test mới S6T8-R4-1, -R4-2, -R4-3, -R3-1b ─────────────────

def test_s6t8_r4_1_reverse_edge_before_segment():
    """S6T8-R4-1 (phản ví dụ Sol vòng 4, đơn vị): cạnh −1 tại −50 µs (TRƯỚC đoạn [0; 500 ms]) triệt
    cạnh +1 tại 5 ms trong cặp bao -> Δ ngoài = 0 mà count đổi ròng trong đoạn -> chua_ket_luan
    (a1fcf03: khong_dat). Đối chứng: bỏ cạnh −1 thì cùng các cạnh sau -> dat."""
    lo, hi = 0.0, 500_000.0

    def c_rev(x):
        return (-1 if x >= -50.0 else 0) + (1 if x >= 5_000.0 else 0) \
            + sum(1 for n in range(60) if 21_000.0 + 10_000.0 * n <= x)

    tb, ta, c = _sol_grid(c_rev)
    for d in (0.0, 5.0):
        assert t8.stall_verdict(tb, ta, c, lo, hi, d) == t8.CKL

    def c_fwd(x):
        return (1 if x >= 5_000.0 else 0) + sum(1 for n in range(60) if 21_000.0 + 10_000.0 * n <= x)

    tb, ta, c = _sol_grid(c_fwd)
    assert t8.stall_verdict(tb, ta, c, lo, hi, 5.0) == t8.DAT


def _cut_line(ev_path, t_rx_lost):
    """Bỏ dòng có t_rx = t_rx_lost khỏi file events (dòng không tới Pi: để lại lỗ qseq)."""
    with open(ev_path, encoding='utf-8') as fh:
        lines = [x for x in fh if not x.startswith(f'{t_rx_lost}\t')]
    with open(ev_path, 'w', encoding='utf-8') as fh:
        fh.writelines(lines)


def _run_imu_loss(r, out, clock=True):
    argv = ['imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--faults', r['sched']]
    if clock:
        argv += ['--clock-json', r['clock']]
    code = run_tool(*argv, '--out', str(out))
    return code, json.load(open(os.path.join(str(out), 'T8_imu_loss_summary.json'), encoding='utf-8'))


def test_s6t8_r4_2_send_err_in_run_qseq_below_start(tmp_path):
    """S6T8-R4-2 (phản ví dụ Sol vòng 4): qseq không theo thứ tự giờ ESP32 quanh START (firmware gán
    qseq lúc dequeue theo thứ tự đẩy FIFO, s06_load.c:193) — dòng S mất có qseq ngay dưới #run_start
    mà giờ ESP32 TRONG lượt (s0 + 200 µs): lỗ KHÔNG được trừ vào s_ev_send_err, lượt không được ra mã
    0 (a1fcf03: trừ -> mã 0). Thiết kế lại biên 07/12: dòng mất không ai thấy; lỗ nằm dưới #run_start,
    không dòng đã nhận nào DƯỚI lỗ mang giờ ≥ s0, dòng liền trên lỗ không tới Pi trước giờ Pi của s0 − δ
    -> thời điểm lần gửi hỏng không tách được trước/sau START -> chua_ket_luan, mã 3 (1bbd7ec: mã 1 nhờ
    luật tiền tố, luật đó sai ở R4-2 vòng 5 và R5-2). (b) thứ tự run04 (dòng 1236–1238): dòng mất,
    #ack (t_us > s0), #run_start — #ack đứng TRÊN lỗ, giờ sự kiện của nó không chặn được lần gửi hỏng
    trước nó -> vẫn không tách được, mã 3. (c) #ack (t_us > s0) đứng DƯỚI lỗ: gói chứa #ack phát trước
    gói hỏng và sau s0 -> lần gửi hỏng trong lượt, chứng minh được -> mã 1."""
    s_lost = f'S,%Q%,{RUN_US[0] + 200},1,0,0,0,0,0,0,0,0,0,0,1,nan'
    ack = f'#ack,t_us={RUN_US[0] + 629},ok=1,why=ok,cmd=START heavy 60 1'
    # (a) dòng S mất ngay trước #run_start (qseq dưới qseq #run_start) nhưng t_esp trong lượt
    t_lost = int(RUN_US[0]) - 1
    r = save_run(tmp_path / 'a', 'imu_loss', [('imu', 3000, 5000)],
                 s_lines={'ev_send_err': 1}, extra_lines=[(float(t_lost), s_lost, True)])
    _cut_line(r['ev'], t_lost)
    code, s = _run_imu_loss(r, tmp_path / 'a' / 'o')
    assert code == 3 and s['ly_do'] == 'chua_ket_luan'
    assert s['s_ev_send_err']['lo_qseq_truoc_start'] == 0
    assert s['s_ev_send_err']['ket_luan'] == 'khong_tach' and s['s_ev_send_err']['lo_qseq_khong_tach'] == 1
    # (b) thứ tự run04: dòng mất, #ack (t_us > s0), #run_start
    t_lost, t_ack = int(RUN_US[0]) - 2, int(RUN_US[0]) - 1
    r = save_run(tmp_path / 'b', 'imu_loss', [('imu', 3000, 5000)], s_lines={'ev_send_err': 1},
                 extra_lines=[(float(t_lost), s_lost, True), (float(t_ack), ack, True)])
    _cut_line(r['ev'], t_lost)
    code, s = _run_imu_loss(r, tmp_path / 'b' / 'o')
    assert code == 3 and s['s_ev_send_err']['ket_luan'] == 'khong_tach'
    # (c) #ack (t_us > s0), dòng mất, #run_start: chứng minh được trong lượt
    t_ack, t_lost = int(RUN_US[0]) - 2, int(RUN_US[0]) - 1
    r = save_run(tmp_path / 'c', 'imu_loss', [('imu', 3000, 5000)], s_lines={'ev_send_err': 1},
                 extra_lines=[(float(t_ack), ack, True), (float(t_lost), s_lost, True)])
    _cut_line(r['ev'], t_lost)
    code, s = _run_imu_loss(r, tmp_path / 'c' / 'o')
    assert code == 1 and s['s_ev_send_err']['ket_luan'] == 'trong_luot'
    assert s['s_ev_send_err']['lo_qseq_sau_start'] == 1


def test_s6t8_r3_1b_capture_meta(tmp_path):
    """Đơn vị capture_meta (thay _capture_span của 1bbd7ec; S6T8-R3-1, R5-3): đọc t0_rx_us và
    lines.data/lines.events của capture.yaml kề file events (s06_logger.py ghi); trường thiếu -> None;
    không có file -> None. Không còn cửa sổ ± --listen-before/--linger quanh mốc."""
    d = tmp_path / 'cap'
    d.mkdir()
    (d / 'esp32_events.txt').write_text('5000000\t#cfg,x=1\n9000000\tJ,1,2,3,4,5,6\n')
    ev = str(d / 'esp32_events.txt')
    assert t8.capture_meta(ev) is None
    (d / 'capture.yaml').write_text('t0_rx_us: 123\n')
    c = t8.capture_meta(ev)
    assert (c['t0_rx_us'], c['lines_data'], c['lines_events']) == (123, None, None)
    (d / 'capture.yaml').write_text('script: tools/s06_logger.py\nt0_rx_us: 529423268\n'
                                    'lines: {data: 6401, events: 100495}\n')
    c = t8.capture_meta(ev)
    assert (c['t0_rx_us'], c['lines_data'], c['lines_events']) == (529423268, 6401, 100495)
    assert t8._count_lines(ev) == 2


def test_s6t8_r3_1b_data_lines_1_2s_outside_run(tmp_path):
    """S6T8-R3-1 (Sol vòng 4): cửa sổ khớp file DATA = dải capture của logger, không phải ±1 s quanh
    mốc — dòng seq 0 nhận 1,2 s TRƯỚC START và seq N + 1 nhận 1,2 s SAU END vẫn chứng minh đúng file
    -> mất cả luồng, mã 1, DATA.gaps = 1100 (a1fcf03: 2). Đối chứng: chỉ dòng N + 1 cách END 5 s,
    không có capture.yaml -> không chứng minh được file, mã 2 (R6-1)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    p = os.path.join(os.path.dirname(r['frames']), 'esp32_data.txt')
    n_data = int((RUN_US[1] - RUN_US[0] - 10_000) // 10_000) + 1
    hdr = '0\ttimestamp_us,log_seq,log_qdrop,log_send_err\n'
    t_a, t_b = RUN_US[0] - 1_200_000, RUN_US[1] + 1_200_000
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(hdr + f'{t_a}\t{t_a},0,0,0\n{t_b}\t{t_b},{n_data + 1},0,0\n')
    argv = ['imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json', r['clock'],
            '--faults', r['sched'], '--esp32-data', p]
    assert run_tool(*argv, '--out', str(tmp_path / 'o')) == 1
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['streams']['DATA']['gaps'] == n_data
    t_far = RUN_US[1] + 5_000_000
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(hdr + f'{t_far}\t{t_far},{n_data + 1},0,0\n')
    assert run_tool(*argv, '--out', str(tmp_path / 'o2'), capture=False) == 2


@pytest.mark.parametrize('lenh', ['delay', 'gyro'])
def test_s6t8_r4_3_no_gyro_at_all_no_clock(tmp_path, lenh):
    """S6T8-R4-3 (Sol vòng 4): thiếu TOÀN BỘ report gyro của lượt (H7 không bản ghi, không dòng J
    trong lượt) — mọi cửa sổ thiếu loại này bất kể quy giờ -> khong_dat -> mã 1 cả khi không có
    đồng hồ (a1fcf03: không clock -> thieu_bang_chung, mã 3)."""
    params = (('d_ms', 10),) if lenh == 'delay' else (('s', 1.5),)
    r = save_run(tmp_path, lenh, [('imu', 3000, 5000)], params,
                 drop_reports={('gyro', s) for s in range(N8)})
    argv = [lenh, '--frames', r['frames'], '--esp32-events', r['ev'], '--faults', r['sched'],
            '--base', base_json(tmp_path)]
    assert run_tool(*argv, '--clock-json', r['clock'], '--out', str(tmp_path / 'c')) == 1
    assert run_tool(*argv, '--out', str(tmp_path / 'o')) == 1


# ───────────────── Thiết kế lại biên lượt (07/12, sau Sol vòng 5): R5-1, R4-2, R5-2, R4-3, R3-1, R5-3 ─────────────────

def test_s6t8_4r1_stall_15_to_36ms():
    """S6T8-4 (phản ví dụ Sol vòng 1, đơn vị): count đứng giữa đoạn từ 15 ms — hai lát [0; 20] và
    [20; 40] đều thấy count đổi, cửa sổ trượt [15,2; 35,2] đứng -> khong_dat. Lần đọc 1 ms (rộng 30 µs)
    chỉ chứng minh được khi có 22 lần đọc liền cùng count (đứng tới 36,5 ms); đứng đúng 15 -> 36 ms cho
    21 lần đọc cùng count cách nhau 20 ms − 30 µs: bất định của lần đọc chứa ngưỡng -> chua_ket_luan."""
    def stall(t_end):
        return lambda x: int((min(x, 15_000.0) + 50_000.0) // 1_000.0) + (
            int((x - t_end) // 1_000.0) + 1 if x >= t_end else 0)
    tb, ta, cnt = _sol_grid(stall(36_500.0))
    assert t8.stall_verdict(tb, ta, cnt, 0.0, 500_000.0, 5.0) == t8.KDAT
    tb, ta, cnt = _sol_grid(stall(36_000.0))
    assert t8.stall_verdict(tb, ta, cnt, 0.0, 500_000.0, 5.0) == t8.CKL


def test_s6t8_r5_1_stall_at_segment_start_unit():
    """S6T8-R5-1 (phản ví dụ Sol vòng 5, đơn vị): count đứng suốt 20,5 ms ĐẦU đoạn [0; 500 ms] (cạnh cuối
    trước đoạn tại −5 ms, cạnh kế tại 20,5 ms rồi mỗi 10 ms). Lần đọc ngay trước đầu đoạn (−0,9 ms) và
    các lần đọc tới 20,1 ms cùng count: cửa sổ [δ; 20 ms + δ] có hai đầu nằm trên đoạn count đứng ->
    khong_dat (1bbd7ec: chua_ket_luan — bỏ cửa sổ vì mẫu bên trái nằm trước đầu đoạn). Đối xứng ở CUỐI
    đoạn (đứng từ 478,9 ms tới sau 500 ms: lần đọc bên phải nằm sau cuối đoạn) -> khong_dat. Đối chứng:
    chỉ đứng 18,5 ms (cạnh tại 0,3 và 18,8 ms: 18 lần đọc liền cùng count, đoạn đứng dài nhất có thể
    19,03 ms < 20 ms) -> mọi cửa sổ 20 ms chắc chắn có cạnh -> dat."""
    lo, hi = 0.0, 500_000.0

    def edges(ts_):
        return lambda x: sum(1 for e in ts_ if e <= x)

    head = [-45_000.0 + 10_000.0 * n for n in range(5)]              # … −15 ms, −5 ms
    tail = [20_500.0 + 10_000.0 * n for n in range(60)]
    tb, ta, c = _sol_grid(edges(head + tail))
    for d in (0.0, 5.0, 50.0):
        assert t8.stall_verdict(tb, ta, c, lo, hi, d) == t8.KDAT
    pre = [-45_000.0 + 10_000.0 * n for n in range(53)]             # … 465 ms, 475 ms
    tb, ta, c = _sol_grid(edges(pre + [478_900.0, 505_000.0, 515_000.0]))
    assert t8.stall_verdict(tb, ta, c, lo, hi, 5.0) == t8.KDAT
    tb, ta, c = _sol_grid(edges(head + [300.0, 18_800.0] + [28_800.0 + 10_000.0 * n for n in range(60)]))
    assert t8.stall_verdict(tb, ta, c, lo, hi, 5.0) == t8.DAT


def test_s6t8_r5_1_enc_stall_at_segment_start(tmp_path):
    """S6T8-R5-1 (phản ví dụ Sol vòng 5, cả lệnh enc): count FL đứng 22 lần đọc đầu của 0,5 s trước bơm
    (từ lần đọc ngay trước đầu đoạn) dù MOSI vẫn lệnh quay -> khong_dat '20 ms', mã 1 (a1fcf03: 1;
    1bbd7ec: 3 chua_ket_luan)."""
    k_on = T0 + 3000
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], count_flat=[(0, k_on - 500, k_on - 478)])
    assert code == 1
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'khong_dat' and '20 ms' in s['cases'][0]['ly_do']
    assert s['cases'][0]['pre_stall'] == 'khong_dat'


def test_s6t8_r4_2r5_lost_I_below_T3_edge(tmp_path):
    """S6T8-10 / R4-2 (phản ví dụ Sol vòng 5): dòng I mất mang giờ ESP32 START + 200 µs; qseq ngay sau
    lỗ là một cạnh T3 mang giờ ISR START − 20 µs (firmware xả hàng đợi sự kiện rồi mới xả bộ đệm cạnh,
    s06_load.c tx_task), kế đó là #run_start. Giờ sự kiện < s0 của dòng đứng TRÊN lỗ không chứng minh
    lần gửi hỏng xảy ra trước START -> không trừ, không tách được -> chua_ket_luan, mã 3 (1bbd7ec: trừ
    lỗ vào phần tăng 0 -> 1, mã 0)."""
    t_lost, t_t3 = int(RUN_US[0]) - 2, int(RUN_US[0]) - 1
    i_lost = f'I,%Q%,{RUN_US[0] + 200},2,1,0,2,0,0,0,0,0.5'
    t3 = f'T3,%Q%,{RUN_US[0] - 20},M,38,1,7,0'
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)], s_lines={'ev_send_err': 1},
                 extra_lines=[(float(t_lost), i_lost, True), (float(t_t3), t3, True)])
    _cut_line(r['ev'], t_lost)
    code, s = _run_imu_loss(r, tmp_path / 'o')
    assert code == 3 and s['ly_do'] == 'chua_ket_luan'
    assert s['s_ev_send_err']['ket_luan'] == 'khong_tach'
    assert s['s_ev_send_err']['lo_qseq_truoc_start'] == 0


def test_s6t8_r5_2_send_err_before_start_cpu_line(tmp_path):
    """S6T8-R5-2 (phản ví dụ Sol vòng 5): lỗi gửi thật sự TRƯỚC START — dòng mất ở START − 6,1 ms, dòng
    ngay sau lỗ là `#cpu` (payload không có giờ ESP32) tới Pi 6 ms TRƯỚC giờ Pi của START (đồng hồ đã
    căn, δ = 5 µs): Pi không thể nhận #cpu trước khi ESP32 phát nó, gói hỏng phát trước gói chứa #cpu
    -> lần gửi hỏng trước START, không tính vào lượt -> mã 0 (a1fcf03: 0; 1bbd7ec: 1 — bỏ qua dòng không
    mang giờ ESP32). Không có đồng hồ thì không quy được t_rx về START: không tách được."""
    t_lost, t_cpu = int(RUN_US[0]) - 6_100, int(RUN_US[0]) - 6_000
    lost = f'S,%Q%,{t_lost},0,0,0,0,0,0,0,0,0,0,0,0,nan'
    cpu = '#cpu,run=0,win_us=1000000,IDLE0=900,IDLE1=800,s06_tx@1=50,sum=1750,nf=0,cut=0'
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)], s_lines={'ev_send_err': 1},
                 extra_lines=[(float(t_lost), lost, True), (float(t_cpu), cpu, True)])
    _cut_line(r['ev'], t_lost)
    code, s = _run_imu_loss(r, tmp_path / 'o')
    assert code == 0
    assert s['s_ev_send_err']['ket_luan'] == 'truoc_start'
    assert s['s_ev_send_err']['lo_qseq_truoc_start'] == 1 and s['s_ev_send_err']['tang_trong_luot'] == 0
    code, s = _run_imu_loss(r, tmp_path / 'o2', clock=False)
    assert code == 3 and s['s_ev_send_err']['ket_luan'] == 'khong_tach'


@pytest.mark.parametrize('lenh', ['delay', 'gyro'])
def test_s6t8_r4_3r5_j_gyro_before_start_same_block(tmp_path, lenh):
    """S6T8-R4-3 (phản ví dụ Sol vòng 5): H7 vẫn dựng gyro, cổng SPI ESP32 không nhận gyro nào trong
    lượt; dòng J gyro duy nhất mang giờ ESP32 START − 300 µs, nằm cùng khối UART với #run_start (cùng
    t_rx). Dòng J thuộc lượt theo giờ ESP32 của chính nó, không theo t_rx -> gyro thiếu toàn bộ trong
    lượt -> khong_dat, mã 1 cả khi không có đồng hồ (1bbd7ec: coi dòng J đó thuộc lượt -> mã 3)."""
    params = (('d_ms', 10),) if lenh == 'delay' else (('s', 1.5),)
    j_pre = (float(RUN_US[0]), f'J,%Q%,{RUN_US[0] - 300},2,1,0,2', True)
    r = save_run(tmp_path, lenh, [('imu', 3000, 5000)], params, no_j_kinds=('gyro',),
                 extra_lines=[j_pre])
    rx = [x.split('\t')[0] for x in open(r['ev'], encoding='utf-8')
          if x.split('\t')[1].startswith(('#run_start', 'J,')) and f',{RUN_US[0] - 300},2,' in x
          or '\t#run_start' in x]
    assert len(rx) == 2 and rx[0] == rx[1]                          # cùng t_rx
    argv = [lenh, '--frames', r['frames'], '--esp32-events', r['ev'], '--faults', r['sched'],
            '--base', base_json(tmp_path)]
    assert run_tool(*argv, '--out', str(tmp_path / 'o')) == 1
    s = json.load(open(tmp_path / 'o' / f'T8_{lenh}_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'khong_dat' and 'R4-3' in s['cases'][0]['ly_do']
    assert run_tool(*argv, '--clock-json', r['clock'], '--out', str(tmp_path / 'c')) == 1


def _only_tail_data(tmp_path, t_data_after_end, t_last_event_after_end):
    """Lượt imu_loss có dòng events cuối ở END + t_last_event và file DATA chỉ còn MỘT dòng (seq N + 1)
    nhận ở END + t_data. Trả (r, đường dẫn DATA, N, argv)."""
    t_ev = RUN_US[1] + t_last_event_after_end
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)],
                 extra_lines=[(float(t_ev), f'S,%Q%,{t_ev},0,0,0,0,0,0,0,0,0,0,0,0,nan', True)])
    assert open(r['ev'], encoding='utf-8').read().splitlines()[-1].startswith(f'{t_ev}\t')
    p = os.path.join(os.path.dirname(r['frames']), 'esp32_data.txt')
    n_data = int((RUN_US[1] - RUN_US[0] - 10_000) // 10_000) + 1
    t_d = RUN_US[1] + t_data_after_end
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write('0\ttimestamp_us,log_seq,log_qdrop,log_send_err\n' + f'{t_d}\t{t_d},{n_data + 1},0,0\n')
    argv = ['imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json', r['clock'],
            '--faults', r['sched'], '--esp32-data', p]
    return r, p, n_data, argv


def test_s6t8_r3_1r5_data_after_last_event_line(tmp_path):
    """S6T8-R3-1 (phản ví dụ Sol vòng 5): --linger mặc định, lần đọc cuối của bộ thu kéo qua END + 2 s —
    file DATA đúng lượt chỉ còn dòng ở END + 2.025 ms, dòng events cuối ở END + 2.019 ms. capture.yaml
    của lần thu (cùng thư mục) ghi lines.data = số dòng file DATA -> đúng file, mất cả 1.100 dòng DATA
    của lượt -> Z19, mã 1 (1bbd7ec: 2, cửa sổ END + 2 s). capture.yaml ghi lines.data khác -> file
    không nguyên vẹn/nhầm -> mã 2. Không có capture.yaml: bộ thu không ghi thời điểm kết thúc thu, dòng
    sau dòng events cuối không tách được là đuôi lần thu này hay lần thu sau -> mã 2 (không suy mất
    DATA từ file chưa chứng minh được là của lượt)."""
    r, p, n_data, argv = _only_tail_data(tmp_path, 2_025_000, 2_019_000)
    d = os.path.dirname(r['ev'])
    n_ev = len(open(r['ev'], encoding='utf-8').read().splitlines())
    cap = os.path.join(d, 'capture.yaml')
    with open(cap, 'w', encoding='utf-8') as fh:
        fh.write(f'script: tools/s06_logger.py\nt0_rx_us: 0\nlines: {{data: 2, events: {n_ev}}}\n')
    assert run_tool(*argv, '--out', str(tmp_path / 'o')) == 1
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['streams']['DATA']['gaps'] == n_data and 'P1' in s['data_identity']['proof']
    with open(cap, 'w', encoding='utf-8') as fh:
        fh.write(f'script: tools/s06_logger.py\nt0_rx_us: 0\nlines: {{data: 1102, events: {n_ev}}}\n')
    assert run_tool(*argv, '--out', str(tmp_path / 'o2')) == 2
    os.remove(cap)
    assert run_tool(*argv, '--out', str(tmp_path / 'o3'), capture=False) == 2


def test_s6t8_r5_3_listen_before_short_wrong_data(tmp_path):
    """S6T8-R5-3 (phản ví dụ Sol vòng 5): bộ thu chạy --listen-before 0,2 (capture.yaml t0_rx_us = START
    − 0,25 s; file events không có dòng nào trước đó). --esp32-data nhầm sang DATA của lượt TRƯỚC (cùng
    lần khởi động ESP32: seq < first_data_seq, dòng cuối nhận 1,2 s trước START) -> không dòng nào nhận
    từ lúc lần thu này bắt đầu -> nhầm file, mã 2 (1bbd7ec: cận dưới bị kéo về START − 2 s -> "mất toàn
    bộ DATA", mã 1). Đối chứng: đúng file DATA của lượt với cùng capture.yaml -> mã 0."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    d = os.path.dirname(r['ev'])
    t0_cap = RUN_US[0] - 250_000
    with open(r['ev'], encoding='utf-8') as fh:
        lines = [x for x in fh if int(x.split('\t')[0]) >= t0_cap]
    with open(r['ev'], 'w', encoding='utf-8') as fh:
        fh.writelines(lines)
    good = os.path.join(d, 'esp32_data.txt')
    with open(os.path.join(d, 'capture.yaml'), 'w', encoding='utf-8') as fh:
        fh.write(f'script: tools/s06_logger.py\nt0_rx_us: {t0_cap}\n'
                 f'lines: {{data: {t8._count_lines(good)}, events: {t8._count_lines(r["ev"])}}}\n')
    argv = ['imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json', r['clock'],
            '--faults', r['sched']]
    prev = tmp_path / 'prev_run'
    prev.mkdir()
    rows = [f'{t}\t{t},{seq},0,0' for seq, t in
            zip(range(-20, 1), range(RUN_US[0] - 1_400_000, RUN_US[0] - 1_199_999, 10_000))]
    (prev / 'esp32_data.txt').write_text('0\ttimestamp_us,log_seq,log_qdrop,log_send_err\n'
                                         + '\n'.join(rows) + '\n')
    assert int(rows[-1].split('\t')[0]) == RUN_US[0] - 1_200_000
    assert run_tool(*argv, '--esp32-data', str(prev / 'esp32_data.txt'),
                    '--out', str(tmp_path / 'o_bad')) == 2
    code = run_tool(*argv, '--esp32-data', good, '--out', str(tmp_path / 'o_ok'))
    assert code == 3                               # đúng file; chỉ thiếu dòng S mốc trước START (đã cắt)
    s = json.load(open(tmp_path / 'o_ok' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['data_loss'] == [] and s['streams']['DATA']['gaps'] == 0
    assert 'P1' in s['data_identity']['proof']        # R6-1: chỉ còn P1
    # Sol vòng 7 (R5-3 sau R6-1): bản sao đúng byte của file DATA đúng, ở thư mục khác -> mã 2 theo thư mục,
    # không phải theo số dòng (file nhầm ở trên đã bị loại vì lệch số dòng)
    other = tmp_path / 'ban_sao'
    other.mkdir()
    shutil.copyfile(good, other / 'esp32_data.txt')
    assert run_tool(*argv, '--esp32-data', str(other / 'esp32_data.txt'),
                    '--out', str(tmp_path / 'o_copy')) == 2


def test_data_identity_missing_file(tmp_path):
    """--esp32-data trỏ tới đường dẫn không có file -> lỗi đầu vào, mã 2 (1bbd7ec: coi là file rỗng ->
    "mất toàn bộ DATA", mã 1)."""
    r = save_run(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    code = run_tool('imu_loss', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--esp32-data', str(tmp_path / 'khong_co.txt'),
                    '--out', str(tmp_path / 'o'))
    assert code == 2


@pytest.mark.parametrize('run_us, where', [((1_500_000, 6_020_000), 'cuối'), ((2_500_000, N8 * 1000 - 1_500_000), 'đầu')])
def test_bien_luot_doan_cham_ngoai_luot(tmp_path, monkeypatch, run_us, where):
    """Bảng ca biên, hàng "cửa sổ chấm × mốc lượt" (§4.3 điều 3): lượt ESP32 kết thúc ở 6,02 s — trước
    callback phục hồi đầu tiên của cửa sổ mất IMU [4; 6] s (đoạn bằng chứng tới 7,25 s) — hay bắt đầu ở
    2,5 s (đoạn bằng chứng từ 2,0 s). Callback/dòng E ngoài lượt không thuộc lượt: thiếu chúng không
    phải lỗi sản phẩm -> ca khong_du_dieu_kien, mã 3 (1bbd7ec: 'cuối' ra khong_dat "phục hồi: không có
    callback", mã 1)."""
    monkeypatch.setattr(sys.modules[__name__], 'RUN_US', run_us)
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    assert code == 3
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'khong_du_dieu_kien' and '§4.3 điều 3' in s['cases'][0]['ly_do']


# ───────────────── Sol vòng 6 (Liam 07/12 "Sửa 3, dừng rà"): S6T8-R6-1, -R6-2, -R6-3 ─────────────────

def test_s6t8_r6_1_clean_data_other_capture_same_times(tmp_path):
    """S6T8-R6-1 (phản ví dụ Sol vòng 6): hai lần thu (hai thư mục) cùng dải seq, giờ ESP32, giờ nhận
    và số dòng; lần thu a thiếu một dòng DATA (mã 1), lần thu b sạch. Trỏ --esp32-data của a sang DATA
    sạch của b -> giờ nhận chồng nhau không còn là bằng chứng (bf4ff87: 0) -> mã 2."""
    # S6T8-R7-2 (Sol vòng 7): a thiếu seq 5 nhưng có một dòng trùng seq 6, nên hai file CÙNG số dòng
    # (không để phép so số dòng che phép thử thư mục)
    ts6 = RUN_US[0] + 5_000 + 5 * 10_000
    ra = save_run(tmp_path / 'a', 'imu_loss', [('imu', 3000, 5000)], data_skip={5},
                  data_extra_lines=[(ts6, f'{ts6},6,0,0')])
    base = ['imu_loss', '--frames', ra['frames'], '--esp32-events', ra['ev'], '--clock-json',
            ra['clock'], '--faults', ra['sched']]
    assert run_tool(*base, '--out', str(tmp_path / 'o_a')) == 1          # file của chính nó
    rb = save_run(tmp_path / 'b', 'imu_loss', [('imu', 3000, 5000)])
    d_b = os.path.dirname(rb['frames'])
    p_a, p_b = os.path.join(os.path.dirname(ra['frames']), 'esp32_data.txt'), os.path.join(d_b, 'esp32_data.txt')
    assert t8._count_lines(p_a) == t8._count_lines(p_b)
    fixture_capture(rb['ev'], p_b)                                       # lần thu b có capture.yaml riêng
    assert run_tool(*base, '--esp32-data', p_b, '--out', str(tmp_path / 'o_ab')) == 2


def test_s6t8_r6_2_end_gate_actual_recovery(tmp_path, monkeypatch):
    """S6T8-R6-2 (phản ví dụ Sol vòng 6): bơm hết ở 6,0 s, callback phục hồi muộn nhất quanh 6,0x s,
    lượt ESP32 kết thúc ở 7,15 s — đủ lát thông lượng 1 s từ mốc phục hồi thật. Cổng END theo mốc thật,
    không theo hạn t_off + 5 chu kỳ + 1 s = 7,25 s (bf4ff87: khong_du_dieu_kien, mã 3) -> mã 0."""
    monkeypatch.setattr(sys.modules[__name__], 'RUN_US', (1_500_000, 7_150_000))
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)])
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert code == 0, s['cases'][0]
    assert s['cases'][0]['ket_qua'] == 'dat'


def test_s6t8_r6_3_end_gate_keeps_observed_h7_fault(tmp_path, monkeypatch):
    """S6T8-R6-3 (phản ví dụ Sol vòng 6), CẦN QUYẾT 4: lượt ESP32 kết thúc ở 6,02 s (đoạn chấm vượt
    lượt) và H7 dựng REPORT có CYCCNT giữa HOLD_ON/OFF — lỗi H7 đã quan sát không bị cổng phủ che
    (bf4ff87: 3) -> khong_dat, mã 1 (Z19); phần chấm còn lại chỉ ghi chẩn đoán. Đối chứng: không có
    REPORT thừa -> vẫn khong_du_dieu_kien, mã 3 (test_bien_luot_doan_cham_ngoai_luot)."""
    monkeypatch.setattr(sys.modules[__name__], 'RUN_US', (1_500_000, 6_020_000))
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)],
                     extra_report_cyc=(T0 + 3010, 1, T0 + 2990, 500))
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    c = s['cases'][0]
    assert code == 1, c
    assert c['ket_qua'] == 'khong_dat' and 'CYCCNT giữa HOLD' in c['ly_do']
    assert 'chan_doan_ngoai_luot' in c
    # S6T8-R6-3 (Sol vòng 7, CẦN QUYẾT 4): kết luận phủ vẫn ở cấp lượt khi ca có lỗi quan sát được
    assert any('§4.3 điều 3' in x for x in s['conditions'])


# ───────────────── Sol vòng 7 (hẹp): S6T8-R6-3 (phần còn), -R7-1 ─────────────────

def test_s6t8_r7_imu_recovery_late_observed_end_7s(tmp_path, monkeypatch):
    """S6T8-R6-3 (phản ví dụ Sol vòng 7): END ở 7,0 s, game_rv không có callback phục hồi tới khoảng
    t_off + 280 ms (> hạn 5 chu kỳ 250 ms; lượt phủ qua hạn đó). Callback trễ có mặt trong lượt là lỗi
    quan sát được -> khong_dat, mã 1 dù đoạn chấm (tới t_off + T5 + 1 s) vượt lượt (5f45f36: 3)."""
    monkeypatch.setattr(sys.modules[__name__], 'RUN_US', (1_500_000, 7_000_000))
    k_off = T0 + 5000
    code, _ = _rerun(tmp_path, 'imu_loss', [('imu', 3000, 5000)],
                     drop_reports={('game_rv', s) for s in range(k_off, k_off + 260)})
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    c = s['cases'][0]
    assert code == 1, c
    assert c['ket_qua'] == 'khong_dat' and 'phục hồi trễ' in c['ly_do']
    assert any('§4.3 điều 3' in x for x in s['conditions'])


def test_s6t8_r7_enc_count_changes_during_injection_end_cut(tmp_path, monkeypatch):
    """S6T8-R6-3 (phản ví dụ Sol vòng 7): lượt ESP32 kết thúc ngay sau frame hết bơm (đoạn phục hồi
    vượt lượt), count bánh bơm đổi trong khoảng bơm (lần đọc có mặt trong lượt) -> lỗi quan sát được,
    khong_dat, mã 1 (5f45f36: 3)."""
    monkeypatch.setattr(sys.modules[__name__], 'RUN_US', (1_500_000, (T0 + 5000) * 1000 + 500))

    def fill(c):
        for m in range(T0 + 3000, T0 + 5000):
            c[m, 0] = c[T0 + 2999, 0] + int(round((m - T0 - 2999) * 5.0 * ts.K_COUNT / 1000))
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)], count_edit=[fill])
    s = json.load(open(tmp_path / 'o' / 'T8_enc_summary.json', encoding='utf-8'))
    c = s['cases'][0]
    assert code == 1, c
    assert c['ket_qua'] == 'khong_dat' and 'đổi trong khoảng bơm' in c['ly_do']


def test_s6t8_r7_1_dut_flags_not_from_case_outside_run(tmp_path, monkeypatch):
    """S6T8-R7-1 (Sol vòng 7): ca delay có đoạn mở rộng [bơm − 1 s; hết bơm + 1 s] = [3; 7] s vượt END
    (6,9 s): report trong đoạn mà callback nằm ngoài lượt không được thành cờ DUT cấp lượt; chỉ ghi chẩn
    đoán của ca; mã 3."""
    monkeypatch.setattr(sys.modules[__name__], 'RUN_US', (1_500_000, 6_900_000))
    code, _ = _rerun(tmp_path, 'delay', [('imu', 3000, 5000)], params=(('d_ms', 10),))
    s = json.load(open(tmp_path / 'o' / 'T8_delay_summary.json', encoding='utf-8'))
    assert code == 3, s['cases'][0]
    assert s['dut_flags'] == []
