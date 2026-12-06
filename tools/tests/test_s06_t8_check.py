"""tools/s06_t8_check.py (T8 loại I) trên dữ liệu tổng hợp: frames.npz có manifest faults + mosi_true,
bản ghi HOLD_ON/OFF (0x31/0x32), PKT_READ, REPORT 20 Hz mỗi loại, dòng E 1 ms, #cfg imu_period_us=50000,
clock.json ma=0. Mỗi test lỗi làm hỏng một luật Z14/Y14/L7-16/L7-17 hay một mã 1/2/3 (brief §11).
Run: python -m pytest tools/tests/test_s06_t8_check.py -q
"""
import binascii
import json
import math
import os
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

F_H7 = 483.1e6
D_1W_US = 45.0
N8 = 14_000
T0, STOP = 1000, 13_000
RUN_US = (1_500_000, N8 * 1000 - 1_500_000)        # #run_start/#run_end timestamp_us (giờ ESP32 = Pi)
OMEGAS = (5.0, 10.0, 15.0, 20.0)
KINDS = ((0, 1, 'accel'), (1, 2, 'gyro'), (2, 8, 'game_rv'))
DELTA = 5.0                                       # delta_sync_us của clock.json giả
CHECK_T8 = t8s.check_t8                           # bản gốc (autouse fixture vá module)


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


def build_t8(n, rows, t0=T0, stop=STOP, holds=(), hold_missing=(), seq_jump=None,
             extra_report_cyc=None, leak_report=(), mosi_mut=None, count_flat=(), count_hold=(),
             cut_at=None):
    """(t_send_ns, mosi, miso, mosi_true, seqs, counts): mosi = expected_sent(rows) trên mosi_true
    (enc zero byte bánh, delay byte IMU của k−d, gyro scale, imu_loss bit lỗi); log H7: RESET_DONE,
    read mỗi 50 frame (3 REPORT + 1 PKT_READ, src = F−3), HOLD tại k_on/k_off, TICK, ENC_START/STOP.
    holds: cửa sổ (k_on, k_off) giữ report — read có src trong cửa sổ không dựng (mất IMU); read đầu
    sau OFF có src = k_off (đúng spec). leak_report: read cố tình dựng dù src trong cửa sổ."""
    rng = np.random.default_rng(7)
    t_send_ns = (np.arange(n) * 1e6 + rng.uniform(-20e3, 20e3, n)).astype(np.int64)
    cyc = [(4_000_000_000 + int((t_send_ns[k] / 1e3 + D_1W_US) * 1e-6 * F_H7)) for k in range(n)]
    true = np.zeros((n, FRAME_LEN), dtype=np.uint8)
    for k in range(n):
        true[k] = np.frombuffer(encode_state(list(OMEGAS) + [0.0] * 6, seq=k, imu=imu_of(k),
                                             imu_seq=k // 10), dtype=np.uint8)
    mosi = np.array([np.frombuffer(fc.expected_sent(rows, k, t0, stop, true), dtype=np.uint8)
                     for k in range(n)])
    if mosi_mut:
        mosi_mut(mosi)
    k_of = {r.id: (t0 + r.start_ms, t0 + r.end_ms) for r in rows}
    hold_win = list(holds)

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
        forced = any(a <= k <= b for a, b in leak_report)
        if k >= 30 and (k - 30) % 50 == 0 and k < n - 300 or forced:
            src = k - 3
            if forced or not held_src(src):
                raw = bytes(mosi[src][i] for i in dec.MOSI_IMU_BYTES)
                q.append((dec.REC_PKT_READ, bytes([7, seqs[0] & 0xFF, seqs[1] & 0xFF, seqs[2] & 0xFF,
                                                 epoch]) + struct.pack('<I', cyc[k] & 0xFFFFFFFF)))
                for s in range(3):
                    q.append((dec.REC_REPORT + s,
                              bytes([seqs[s] & 0xFF, 1, epoch, mosi[src][39]]) + struct.pack(
                                  '<HHHI', (src + 1) & 0xFFFF, (k + 1) & 0xFFFF, crc(raw),
                                            (cyc[k] + 1000 * s) & 0xFFFFFFFF)))
                    seqs[s] += 1
        for r in rows:
            k_on, k_off = k_of[r.id]
            k_eff = (cut_at or {}).get(r.id, k_off)   # sự kiện 'cut': HOLD_OFF/dừng ở frame cắt
            w = fc.WHEEL_IDX.get(r.target)
            for kk, typ, tag in ((k_on, dec.REC_HOLD_ON, 'on'), (k_eff, dec.REC_HOLD_OFF, 'off')):
                if k == kk and (r.id, tag) not in hold_missing:
                    q.append((typ, bytes([epoch]) + struct.pack('<IH', (cyc[k] + 100) & 0xFFFFFFFF,
                                                                    (k + 1) & 0xFFFF)))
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
    return t_send_ns, mosi, miso, true, seqs, counts


def events_t8(tmp_path, t_send_ns, mosi, counts, n=N8, name='esp32_events.txt', holds=(),
              leak_report=(), e_skip=(), cb_shift=None, value_fault=None, stats_kv=None):
    """esp32_events.txt của lượt: #run_start + #cfg (20 Hz), J/I của mỗi read F = 30 + 50 m
    (callback sau cổng SPI 50 µs; holds/leak như build_t8), dòng E 1 ms, #run_stats, #run_end.
    cb_shift = (cửa sổ src, dt_us): dời thời điểm callback của report có src trong cửa sổ.
    stats_kv: thay nội dung kv của #run_stats (ví dụ bỏ enc_reads_run -> luồng E known=False)."""
    t_send = np.asarray(t_send_ns, dtype=float) / 1e3
    hold_win = list(holds)

    def held_src(src):
        return any(a <= src < b for a, b in hold_win)

    entries = []                               # (t_rx, text, có_qseq)
    entries.append((float(RUN_US[0]), f'#run_start,first_data_seq=1,timestamp_us={RUN_US[0]}', True))
    entries.append((float(RUN_US[0]) + 100,
                    '#cfg,profile=heavy;imu_period_us=50000;enc_period_us=1000', True))
    ns = [0, 0, 0]
    for k in range(30, n - 300):
        forced = any(a <= k <= b for a, b in leak_report)
        if not ((k - 30) % 50 == 0 or forced) or (held_src(k - 3) and not forced):
            continue
        src = k - 3
        for s, code, kind in KINDS:
            t_j = t_send[k] + 300 + 2 * s
            nn = ns[s]
            entries.append((t_j, f'J,%Q%,{int(t_j)},{code},1,{nn % 256},2', True))
            v = callback_value(kind, decode_imu(bytes(mosi[src])))
            if value_fault and (kind, nn) == (value_fault[0], value_fault[1]):
                v[value_fault[2]] += value_fault[3]
            t_i = t_j + 50
            if cb_shift and any(a <= src < b for a, b in cb_shift[0]):
                t_i += cb_shift[1]
            entries.append((t_i, f'I,%Q%,{int(t_i)},{code},1,{nn % 256},2,{nn},{nn},'
                                 + ','.join(f'{x:.9g}' for x in v), True))
            ns[s] += 1
    m0, m1 = int(RUN_US[0] / 1000), int(RUN_US[1] / 1000)
    n_e = 0
    for m in range(m0, m1):
        if m - m0 not in e_skip:
            c = counts[m]
            entries.append((float(m * 1000), f'E,{m - m0},{m * 1000},{(m + 1) * 1000},'
                            f'{c[0]},{c[1]},{c[2]},{c[3]}', False))
            n_e += 1
    entries.append((float(RUN_US[1]) - 1000,
                    f'#run_stats,{stats_kv or f"enc_reads_run={n_e}"},'
                    f'timestamp_us={RUN_US[1] - 1000}', True))
    entries.append((float(RUN_US[1]),
                    f'#run_end,last_data_seq=9,timestamp_us={RUN_US[1]},enc_ovf_run=0,ev_qdrop_run=0',
                    True))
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


def manifest(rows=(), n=N8, t0=T0, stop=STOP, evs=None, not_run=(), faults_off=False):
    if evs is None:
        evs = []
        for r in rows:
            evs += [[r.start_ms, r.id, 1, 'on'], [r.end_ms, r.id, 0, 'off']]
        evs.sort(key=lambda e: (e[0], e[3] != 'on', e[1]))
    man = dict(step_first=0, step_last=n - 1, steps=n, period_us=1000, max_steps=n,
               stop_reason='max_steps', imu_source='t8', imu_profile='t8', imu_static=None,
               imu_noise=None, id_confirmed=True,
               lifecycle=dict(transitions=[dict(step=0, phase='ARM'), dict(step=t0, phase='RUN'),
                                           dict(step=stop, phase='STOPPING'),
                                           dict(step=stop + 1, phase='END')],
                              outcome='max_steps'))
    if not faults_off:
        man['faults'] = dict(sha256='x' * 64, rows=fsch.rows_as_json(rows), events=evs,
                             not_run=list(not_run), cut=[], complete=True, t0_step=t0, stop_step=stop)
    return man


def save_run(tmp_path, kind, windows, params=None, n=N8, hold=True, man_mod=None, **kw):
    """Một lượt T8 đầy đủ: frames.npz + esp32_events.txt + clock.json + lịch. Trả dict đường dẫn."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    rows = make_rows(kind, windows, params) if windows is not None else []
    hold_win = [(T0 + r.start_ms, T0 + r.end_ms) for r in rows if r.fault == 'imu_loss'] \
        if hold else []
    t_send_ns, mosi, miso, true, seqs, counts = build_t8(
        n, rows, holds=hold_win, **{k: v for k, v in kw.items()
                                    if k in ('hold_missing', 'seq_jump', 'extra_report_cyc',
                                             'leak_report', 'mosi_mut', 'count_flat', 'count_hold')})
    man = manifest(rows=rows, n=n)
    if man_mod:
        man_mod(man)
    if 'faults' in man:
        st = t8s.to_csv(rows, {'enc': 'enc', 'imu_loss': 'imu_loss', 'delay': 'imu_delay',
                               'gyro': 'gyro_scale'}[kind], 12_000)
        man['faults']['sha256'] = fsch.file_sha256(st.encode())
        sched = tmp_path / f'{kind}.csv'
        sched.write_text(st)
    else:
        sched = None
    f = tmp_path / 'frames.npz'
    np.savez(f, t_send_ns=t_send_ns, mosi=mosi, miso=miso, mosi_true=true, manifest=json.dumps(man))
    ev = events_t8(tmp_path, t_send_ns, mosi, counts, n=n, holds=hold_win,
                   **{k: v for k, v in kw.items()
                      if k in ('leak_report', 'e_skip', 'cb_shift', 'value_fault', 'stats_kv')})
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=DELTA,
                                 frames=str(f), esp32_events=ev)))
    return dict(rows=rows, frames=str(f), ev=ev, clock=str(c), sched=str(sched) if sched else None)


def run_tool(*argv):
    return t8.main(list(argv))


@pytest.fixture(autouse=True)
def no_check_t8(monkeypatch):
    """Lịch test ngắn không qua được t8_schedule.check_t8 (cần đủ 5 ca/loại, cách nhau, vùng tự do):
    vá ở mọi test trừ test_bad_schedule."""
    monkeypatch.setattr(t8s, 'check_t8', lambda *a, **k: None)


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


def _rerun(tmp_path, kind, windows, params=None, code_want=None, lenh=None, extra=(), **kw):
    r = save_run(tmp_path, kind, windows, params, **kw)
    code = run_tool(lenh or kind, '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], *(['--faults', r['sched']] if r['sched'] else []), *extra,
                    '--out', str(tmp_path / 'o'))
    return code, r


def test_enc_khong_dat_tick(tmp_path):
    """Bánh bơm vẫn đếm: mosi bơm zero (ω_d = 0) nhưng count tăng -> trong cửa sổ count đổi."""
    rows = make_rows('enc', [('FL', 3000, 5000)])
    t_send_ns, mosi, miso, true, seqs, counts = build_t8(N8, rows)
    for m in range(T0 + 3000, T0 + 5000):
        counts[m, 0] = counts[T0 + 2999, 0] + int(round((m - T0 - 2999) * 5.0 * ts.K_COUNT / 1000))
    man = manifest(rows=rows)
    st = t8s.to_csv(rows, 'enc', 12_000)
    man['faults']['sha256'] = fsch.file_sha256(st.encode())
    (tmp_path / 's.csv').write_text(st)
    f = tmp_path / 'frames.npz'
    np.savez(f, t_send_ns=t_send_ns, mosi=mosi, miso=miso, mosi_true=true, manifest=json.dumps(man))
    ev = events_t8(tmp_path, t_send_ns, mosi, counts)
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=DELTA,
                                 frames=str(f), esp32_events=ev)))
    code = run_tool('enc', '--frames', str(f), '--esp32-events', ev, '--clock-json', str(c),
                    '--faults', str(tmp_path / 's.csv'), '--out', str(tmp_path / 'o'))
    assert code == 1


def test_enc_recovery_late(tmp_path):
    """Phục hồi trễ: count còn đứng quá T = hết bơm + 1 ms + hp + p -> khong_dat."""
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)],
                     count_flat=[(0, T0 + 5000, T0 + 5100)])
    assert code == 1


def test_enc_pre_not_turning(tmp_path):
    """Trước bơm bánh không quay (count đứng cả 0,5 s trước) -> ca khong_du_dieu_kien -> mã 3."""
    code, _ = _rerun(tmp_path, 'enc', [('FL', 3000, 5000)],
                     count_flat=[(0, T0 + 2400, T0 + 3000)])
    assert code == 3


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
    assert code == 0, open(tmp_path / 'o' / 'T8_imu_loss_summary.json').read()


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
    assert code == 0, open(tmp_path / 'o' / 'T8_delay_summary.json').read()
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
    """Độ phủ V4-3 < 2 s nguồn ngoài E_w -> mã 3 khong_du_dieu_kien."""
    r = save_run(tmp_path, 'delay', [('imu', 1500, 11500)], (('d_ms', 10),))
    b = base_json(tmp_path)
    code = run_tool('delay', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 3


# ───────────────── gyro (L7-17) ─────────────────

def test_gyro_dat(tmp_path):
    r = save_run(tmp_path, 'gyro', [('imu', 3000, 5000)], (('s', 1.5),))
    b = base_json(tmp_path)
    code = run_tool('gyro', '--frames', r['frames'], '--esp32-events', r['ev'], '--clock-json',
                    r['clock'], '--faults', r['sched'], '--base', b, '--out', str(tmp_path / 'o'))
    assert code == 0, open(tmp_path / 'o' / 'T8_gyro_summary.json').read()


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
    """Lượt không có --faults (manifest faults = null, không mosi_true) -> mã 2."""
    t_send_ns, mosi, miso, true, seqs, counts = build_t8(N8, [])
    man = manifest(rows=[], faults_off=True)
    f = tmp_path / 'frames.npz'
    np.savez(f, t_send_ns=t_send_ns, mosi=mosi, miso=miso, manifest=json.dumps(man))
    ev = events_t8(tmp_path, t_send_ns, mosi, counts)
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=DELTA,
                                 frames=str(f), esp32_events=ev)))
    assert run_tool('enc', '--frames', str(f), '--esp32-events', ev, '--clock-json', str(c),
                    '--out', str(tmp_path / 'o')) == 2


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
    """Cửa sổ có sự kiện 'cut' -> ca khong_tinh, không tính vào kết quả."""
    rows = make_rows('imu_loss', [('imu', 3000, 5000), ('imu', 8000, 10000)])
    hold_win = [(T0 + 3000, T0 + 4200), (T0 + 8000, T0 + 10000)]   # cửa sổ 1 bị cut lúc 4200 ms
    t_send_ns, mosi, miso, true, seqs, counts = build_t8(
        N8, rows, holds=hold_win, cut_at={rows[0].id: T0 + 4200})
    evs = [[3000, rows[0].id, 1, 'on'], [4200, rows[0].id, 0, 'cut'],
           [8000, rows[1].id, 1, 'on'], [10000, rows[1].id, 0, 'off']]
    man = manifest(rows=rows, evs=evs)
    st = t8s.to_csv(rows, 'imu_loss', 12_000)
    man['faults']['sha256'] = fsch.file_sha256(st.encode())
    (tmp_path / 's.csv').write_text(st)
    f = tmp_path / 'frames.npz'
    np.savez(f, t_send_ns=t_send_ns, mosi=mosi, miso=miso, mosi_true=true, manifest=json.dumps(man))
    ev = events_t8(tmp_path, t_send_ns, mosi, counts, holds=hold_win)
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=DELTA,
                                 frames=str(f), esp32_events=ev)))
    code = run_tool('imu_loss', '--frames', str(f), '--esp32-events', ev, '--clock-json', str(c),
                    '--faults', str(tmp_path / 's.csv'), '--out', str(tmp_path / 'o'))
    assert code == 0
    s = json.load(open(tmp_path / 'o' / 'T8_imu_loss_summary.json', encoding='utf-8'))
    assert s['cases'][0]['ket_qua'] == 'khong_tinh' and s['cases'][1]['ket_qua'] == 'dat'


# ───────────────── base / doc / tong / plan ─────────────────

def test_base(tmp_path):
    t_send_ns, mosi, miso, true, seqs, counts = build_t8(N8, [])
    man = manifest(rows=[], faults_off=True)
    f = tmp_path / 'frames.npz'
    np.savez(f, t_send_ns=t_send_ns, mosi=mosi, miso=miso, manifest=json.dumps(man))
    ev = events_t8(tmp_path, t_send_ns, mosi, counts)
    c = tmp_path / 'clock.json'
    c.write_text(json.dumps(dict(ma=0, offset_us=0.0, rate=1.0, delta_sync_us=DELTA,
                                 frames=str(f), esp32_events=ev)))
    code = run_tool('base', '--frames', str(f), '--esp32-events', ev, '--clock-json', str(c),
                    '--out', str(tmp_path / 'o'))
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
    sha256 in ra = file_sha256 của file lịch đã ghi."""
    out = tmp_path / 'plan'
    assert run_tool('plan', '--out', str(out)) == 0
    txt = capsys.readouterr().out
    cmds = [l for l in txt.splitlines() if 'hil_bench_session.py' in l]
    assert len(cmds) == 5
    for l in cmds:
        assert l.count('--run "T8_') == 1 and l.count(' --s06 ') == 1   # --s06-serial khác --s06
    for k in ('enc', 'imu_loss', 'imu_delay', 'gyro_scale'):
        p = out / f'T8_{k}.csv'
        assert f'sha256={fsch.file_sha256(open(p, "rb").read())}' in txt
