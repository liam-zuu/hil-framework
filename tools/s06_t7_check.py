#!/usr/bin/env python3
"""
s06_t7_check.py — chấm S06 T7 (IMU giả lập so với BNO085 thật; spec S06 v3.7 dòng 125, TS-6 (a), TS-7, TS-9;
file khóa `06_SPECS/2026-12-04_S06_T7_khac_biet_khai_bao.md`, gọi tắt "khóa").

Đầu vào: thư mục lượt của `bno_trace_capture.py` (AGV, vết v2 của env imu_trace_20 / imu_trace_100: raw.txt,
meta.yaml; phía bàn thêm frames.npz của `run_hil.py --imu-profile t4 --frame-log`), 3 lần mỗi env mỗi phía
(hướng dẫn buổi bàn S06 đầy đủ mục 1): S1, S3, S4, S5 lấy từ lượt env imu_trace_20, S2 từ lượt imu_trace_100
(S3–S5 của lượt 100 Hz không chấm). Mỗi kịch bản S1–S5 chấm từng lượt bàn so với 3 lượt xe:

  F1  (khóa §1, §3) chuỗi gói kênh 0–2 trong mỗi đoạn giữa hai lần reset: thứ tự gói chip không do lệnh gây ra
      (advertisement, reset complete, …) trùng, và tập cặp (lệnh host → loại gói chip trả lời) trùng; gói liền
      nhau cùng loại gộp làm một (D10: bốn phản hồi product ID một gói; gói nối tiếp). Nội dung không so (D1, D8,
      D11). S1/S2: khởi tạo thư viện thành công (rc = 0). S4: sau mỗi reset cả 3 report chạy lại.
  F2  bảng kênh và độ dài 3 report trong advertisement trùng hai phía (D8: phần khác miễn); mọi gói input tách
      đúng theo độ dài đó (không thừa, thiếu byte, không ID lạ).
  F3  raw·2⁻ᵠ (accel Q8, gyro Q9, game RV Q14). Xe: |a|/9,81 và chuẩn quaternion trong [1/√2; √2]. Bàn: ghép
      report với frame nguồn theo khóa (epoch, loại, số thứ tự mở vòng) qua luồng log H7 của frames.npz
      (`s06_frames_decode.decode`), so giá trị và dung sai bằng `s06_t4_values` (expected, errors, TOL); lượt
      phải chạy hồ sơ t4 (manifest), MOSI đúng lịch khóa (`stimulus_check`), S1/S2 phủ mọi mức và đoạn dốc.
  F4  số thứ tự gói theo kênh (byte 3 header), F5 số thứ tự report theo loại (byte 1): sau = (trước + 1) mod 256
      trên cả lượt (vết v2 ghi liên tục qua các kịch bản); qua một reset có trong vết (chân RST hay lệnh reset
      của host) chỉ được về 0 hay đi tiếp, và hành vi của bàn phải bằng hành vi của chip thật ở cùng sự kiện
      (cùng kịch bản, loại reset, thứ tự, kênh/loại report; D7 không miễn).
  F6  mỗi lần đọc có dữ liệu có cạnh INT sau giao dịch trước và trước CS.
  F7  (S5) sau mỗi lần host ghi (lúc chip rảnh, lúc chip có gói chờ) gói kênh 2 đầu tiên của chip là 0xFC của
      đúng cảm biến; gói chờ vẫn giao: F4 liên tục.
  S3  (khóa §3) lệnh đặt chu kỳ → 0xFC → report theo chu kỳ mới (khoảng gần chu kỳ mới hơn chu kỳ cũ), từng loại;
      thời gian lệnh → chu kỳ mới chỉ báo.
  F8  (tiêu chí (b)) bàn S1 (20 Hz), S2 (100 Hz): chu kỳ trung bình 60 s từ report đầu sau khởi tạo, mỗi loại,
      so chu kỳ host đặt, ≤ 0,6 %; bất định = (INT→CS ở hai report đầu mút)/khoảng; chứa ngưỡng → chưa kết luận.
  F9, F10, khoảng lớn nhất giữa hai report gyro so T_age = 2,5 chu kỳ: chỉ báo cạnh nhau.
  Kích thích L7-15 (thiếu → kịch bản không đủ điều kiện đo): S1/S2 có reset khởi tạo, quay vòng 255 → 0 ở kênh
  input và ở mỗi loại report, ít nhất một lượt khởi động nguội (meta cold_boot) mỗi phía; S3 hai lần đổi chu kỳ;
  S4 reset bằng chân RST và bằng lệnh host; S5 đọc trễ, ghi lúc rảnh (không INT nào sau giao dịch cuối) và ghi
  lúc có gói chờ (có INT chưa phục vụ).
  Quy tắc chip thật tự vi phạm (luật F4–F6, thứ tự S3, khởi tạo, chạy lại sau reset) hay ba lượt xe không cùng
  hành vi: kịch bản mã 3 (chuẩn so không dùng được), ghi lý do. [ĐỀ XUẤT CODE, chờ quyết]
  Mất dữ liệu vết (thiếu kịch bản, thiếu TRACE END/DONE, chỉ số bản ghi hở hay trùng, lost/bytes_lost > 0, dòng
  hỏng, gói thiếu byte) ở bất kỳ phía nào: mọi kịch bản của lượt đó mã 1 (spec §4.3 điều 6, Z19).

Usage:
  python tools/s06_t7_check.py --xe <lượt xe> ... --ban <lượt bàn> ... --out <thư mục>
Mã thoát: 0 đạt; 1 không đạt hoặc mất dữ liệu; 3 chưa kết luận / không đủ điều kiện đo / thiếu bằng chứng (dòng
cuối `#ket_qua,ma=3,ly_do=…`); 2 lỗi đầu vào (không in `#ket_qua`, như các công cụ S06: S6G-13).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import statistics
import struct
import sys
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_stream as stm  # noqa: E402

ENVS = {'imu_trace_20': 50000, 'imu_trace_100': 10000}
SCEN_ENV = {'S1': 'imu_trace_20', 'S2': 'imu_trace_100', 'S3': 'imu_trace_20', 'S4': 'imu_trace_20',
            'S5': 'imu_trace_20'}
BOOT_PHASE = {'imu_trace_20': 'S1', 'imu_trace_100': 'S2'}
SCENARIOS = ('S1', 'S2', 'S3', 'S4', 'S5')
N_RUNS = 3                       # spec dòng 125: mỗi kịch bản 3 lần ở mỗi phía
SIDES = ('xe', 'ban')
BOARD = {'xe': 'car', 'ban': 'hil'}

T_INT, T_RD, T_WR, T_RST, T_TMO, T_MARK = 1, 2, 3, 4, 5, 6
TYPE_NAME = {T_INT: 'INT', T_RD: 'RD', T_WR: 'WR', T_RST: 'RST', T_TMO: 'TMO', T_MARK: 'MARK'}
F_INT_LOW, F_FAIL, F_BYTES, F_DELAYED = 1, 2, 4, 8
MK_PHASE, MK_INIT_DONE, MK_PERIOD, MK_RESET, MK_HOST_DELAY, MK_END = 1, 2, 3, 4, 5, 6
MK_RESET_HOST, MK_WRITE_IDLE, MK_WRITE_PEND, MK_INIT_MS, MK_RESET_REQ, MK_RESET_HOST_REQ, MK_WRITE_DONE = \
    7, 8, 9, 10, 11, 12, 13
HOLD_FAILED = 0xFFFF

CH_COMMAND, CH_EXEC, CH_CONTROL, CH_INPUT = 0, 1, 2, 3
INPUT_CHANNELS = (3, 4, 5)
RPT = {0x01: ('accel', 8, 3), 0x02: ('gyro', 9, 3), 0x08: ('game_rv', 14, 4)}     # id: (loại, Q, số trục)
KIND_ID = {v[0]: k for k, v in RPT.items()}
PROD_ID_REQ, PROD_ID_RESP, SET_FEATURE, GET_FEATURE_REQ, GET_FEATURE_RESP = 0xF9, 0xF8, 0xFD, 0xFE, 0xFC
CMD_REQ, CMD_RESP = 0xF2, 0xF1
RESP_OF = {PROD_ID_REQ: PROD_ID_RESP, SET_FEATURE: GET_FEATURE_RESP, GET_FEATURE_REQ: GET_FEATURE_RESP,
           CMD_REQ: CMD_RESP}
TAG_GUID, TAG_NORMAL_CHANNEL, TAG_WAKE_CHANNEL, TAG_APP_NAME, TAG_CHANNEL_NAME, TAG_SH2_REPORT_LENGTHS = \
    1, 6, 7, 8, 9, 0x81

B_LIMIT = 0.006                  # (b): 0,6 % (spec dòng 125, khóa §3), không nới
B_WINDOW_US = 60e6               # (b): cửa sổ 60 s
WRAP = 256                       # quay vòng 255 → 0 cần ≥ 257 report (TS-7)
T_AGE_PERIODS = 2.5              # imu_fusion.h:24 (spec dòng 125, chỉ báo)
G0 = 9.81                        # khóa F3: |a| / 9,81 m/s²
NORM_LO, NORM_HI = 1.0 / math.sqrt(2.0), math.sqrt(2.0)
B_SHOWN = 1000                   # BNO08xTrace.cpp: dòng B in tối đa 1000 byte


class InputError(Exception):
    """Lỗi đầu vào (mã 2): nhầm file, nhầm phía, nhầm env, N khác định trước."""


# ── 1. đọc một lượt ──────────────────────────────────────────────────────────────────────────────

def kv(line):
    return dict(p.split('=', 1) for p in line.split() if '=' in p)


def read_meta(path):
    """meta.yaml của bno_trace_capture.py: `khóa: giá trị` một dòng (giá trị JSON hoặc chữ trần)."""
    out = {}
    if not os.path.exists(path):
        return out
    with open(path, encoding='utf-8') as fh:
        for raw in fh:
            line = raw.rstrip('\n')
            if not line.strip() or line.lstrip().startswith('#') or ':' not in line or line[0] in ' \t-':
                continue
            k, v = line.split(':', 1)
            v = v.strip()
            try:
                out[k.strip()] = json.loads(v)
                continue
            except ValueError:
                pass
            if ' #' in v:
                v = v.split(' #', 1)[0].strip()
            low = v.lower()
            out[k.strip()] = True if low == 'true' else False if low == 'false' else None if low in ('null', '~') else v
    return out


def parse_raw(lines):
    """raw.txt → READY, các kịch bản (BEGIN, STAT, END, bản ghi R, byte đầy đủ B), COUNTS, INIT, DONE.
    Dòng R/B hỏng (cắt giữa chừng) hay nằm ngoài kịch bản được đếm `bad_lines`."""
    out = dict(ready=None, version=None, done=False, phases={}, order=[], counts={}, init={}, bad_lines=0,
               wait_lines=0, dup_phase=[])
    cur = None
    for raw in lines:
        line = raw.strip()
        if not line:
            continue
        if line.startswith('TRACE WAIT'):
            out['wait_lines'] += 1
        elif line.startswith('TRACE READY'):
            out['ready'] = kv(line)
            out['version'] = 2 if line.split()[2:3] == ['v2'] else 1
        elif line.startswith('TRACE BEGIN'):
            h = kv(line)
            name = h.get('phase', '?')
            if name in out['phases']:
                out['dup_phase'].append(name)
            cur = dict(begin=h, stat=None, end=False, records=[], bytes={})
            out['phases'][name] = cur
            out['order'].append(name)
        elif line.startswith('TRACE STAT'):
            h = kv(line)
            if h.get('phase') in out['phases']:
                out['phases'][h['phase']]['stat'] = h
            else:
                out['bad_lines'] += 1
        elif line.startswith('TRACE END'):
            name = kv(line).get('phase')
            if cur is not None and name in out['phases'] and out['phases'][name] is cur:
                cur['end'] = True
            else:
                out['bad_lines'] += 1
            cur = None
        elif line.startswith('TRACE COUNTS'):
            c = kv(line)
            out['counts'][c.pop('phase', '?')] = c
        elif line.startswith('TRACE INIT'):
            c = kv(line)
            out['init'][c.pop('phase', '?')] = c
        elif line.startswith('TRACE DONE'):
            out['done'] = True
        elif line.startswith('R,'):
            p = line.split(',')
            try:
                if cur is None or len(p) < 7 or len(p) > 8:
                    raise ValueError(line)
                d = bytes.fromhex(p[7]) if len(p) > 7 and p[7] else b''
                typ = int(p[2])
                if typ in (T_RD, T_WR) and len(d) != 12:
                    raise ValueError('d')
                cur['records'].append(dict(i=int(p[1]), type=typ, t=int(p[3]), a=int(p[4]), b=int(p[5]),
                                           flags=int(p[6]), d=d))
            except ValueError:
                out['bad_lines'] += 1
        elif line.startswith('B,'):
            try:
                if cur is None:
                    raise ValueError(line)
                _, i, n, hx = line.split(',', 3)
                bb = bytes.fromhex(hx)
                if len(bb) != min(int(n), B_SHOWN) or int(n) > B_SHOWN:
                    raise ValueError('B')
                cur['bytes'][int(i)] = bb
            except ValueError:
                out['bad_lines'] += 1
    return out


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


class Run:
    """Một lượt (một lần khởi động ESP32) của một phía."""

    def __init__(self, path, side, frames_name='frames.npz'):
        self.dir, self.side = path, side
        self.name = os.path.basename(os.path.normpath(path))
        raw = os.path.join(path, 'raw.txt')
        if not os.path.isfile(raw):
            raise InputError(f'{path}: không có raw.txt')
        self.raw_sha256 = sha256_file(raw)
        self.meta = read_meta(os.path.join(path, 'meta.yaml'))
        if self.meta.get('raw_sha256') and self.meta['raw_sha256'] != self.raw_sha256:
            raise InputError(f'{path}: SHA-256 raw.txt khác meta.yaml (file bị sửa hay chép nhầm)')
        board = self.meta.get('board')
        if board and board != BOARD[side]:
            raise InputError(f'{path}: meta board={board}, đưa vào phía {side} (cần {BOARD[side]})')
        with open(raw, encoding='utf-8', errors='replace') as fh:
            self.p = parse_raw(fh.read().splitlines())
        rd = self.p['ready']
        if rd is None:
            raise InputError(f'{path}: không có dòng TRACE READY (không phải vết imu_trace)')
        try:
            self.period_us = int(rd['period_us'])
        except (KeyError, ValueError):
            raise InputError(f'{path}: TRACE READY không có period_us')
        env = rd.get('env') or self.meta.get('ready_env')
        if env is None:
            env = next((e for e, p in ENVS.items() if p == self.period_us), None)
        if env not in ENVS or ENVS[env] != self.period_us:
            raise InputError(f'{path}: env {env} / period_us {self.period_us} không phải imu_trace_20/100')
        if self.meta.get('expect_env') and self.meta['expect_env'] != env:
            raise InputError(f'{path}: meta expect_env={self.meta["expect_env"]}, vết là {env}')
        self.env = env
        self.fw = rd.get('fw')
        self.cold = bool(self.meta.get('cold_boot'))
        self.frames = os.path.join(path, frames_name) if side == 'ban' else None
        self.phase_names = (BOOT_PHASE[env], 'S3', 'S4', 'S5')
        self._build()

    def label(self):
        return f'{self.side}:{self.name}'

    # bản ghi của cả lượt theo thứ tự in (vết v2 ghi liên tục qua các kịch bản)
    def _build(self):
        recs = []
        for ph in self.p['order']:
            P = self.p['phases'][ph]
            for r in P['records']:
                r = dict(r, phase=ph)
                full = P['bytes'].get(r['i'])
                r['full'] = full
                recs.append(r)
        for k, r in enumerate(recs):
            r['k'] = k
        self.recs = recs


# ── 2. luồng vết đủ không (§4.3 điều 6) ─────────────────────────────────────────────────────────

def stream_check(run):
    """Mất dữ liệu vết → danh sách lý do (rỗng = đủ) và hàng streams_check.csv."""
    p, why = run.p, []
    for ph in run.phase_names:
        P = p['phases'].get(ph)
        if P is None:
            why.append(f'thiếu kịch bản {ph}')
            continue
        if not P['end']:
            why.append(f'{ph}: thiếu TRACE END')
        if p['version'] == 2:
            st = P['stat']
            if st is None:
                why.append(f'{ph}: thiếu TRACE STAT')
            else:
                for key in ('lost', 'bytes_lost'):
                    if st.get(key, '0') != '0':
                        why.append(f'{ph}: {key}={st.get(key)}')
                if st.get('drained', '1') != '1':
                    why.append(f'{ph}: drained={st.get("drained")}')
                if st.get('n') is not None and int(st['n']) != len(P['records']):
                    why.append(f'{ph}: STAT n={st["n"]}, nhận {len(P["records"])} bản ghi')
        else:
            if P['begin'].get('lost', '0') != '0':
                why.append(f'{ph}: lost={P["begin"].get("lost")}')
            if P['begin'].get('n') is not None and int(P['begin']['n']) != len(P['records']):
                why.append(f'{ph}: BEGIN n={P["begin"]["n"]}, nhận {len(P["records"])} bản ghi')
        for r in P['records']:
            if (r['flags'] & F_BYTES) and r['i'] not in P['bytes']:
                why.append(f'{ph}: bản ghi {r["i"]} báo có byte đầy đủ mà thiếu dòng B')
                break
    if p['dup_phase']:
        why.append(f'kịch bản lặp {p["dup_phase"]}')
    if p['bad_lines']:
        why.append(f'{p["bad_lines"]} dòng R/B hỏng hay ngoài kịch bản')
    if not p['done']:
        why.append('thiếu TRACE DONE (vết cắt giữa chừng)')
    # chỉ số bản ghi: v2 liên tục cả lượt; v1 bắt đầu lại từ 0 mỗi kịch bản
    gaps = dups = 0
    received = len(run.recs)
    if p['version'] == 2:
        idx = [r['i'] for r in run.recs]
        expected = (idx[-1] - idx[0] + 1) if idx else 0
        dups = len(idx) - len(set(idx))
        gaps = expected - len(set(idx))
        back = sum(1 for a, b in zip(idx, idx[1:]) if b <= a)
        if back:
            why.append(f'chỉ số bản ghi đi lùi {back} lần')
    else:
        expected = 0
        for ph in p['order']:
            idx = [r['i'] for r in p['phases'][ph]['records']]
            expected += (idx[-1] + 1) if idx else 0
            dups += len(idx) - len(set(idx))
            gaps += ((idx[-1] + 1) if idx else 0) - len(set(idx))
    if gaps:
        why.append(f'chỉ số bản ghi hở {gaps}')
    if dups:
        why.append(f'chỉ số bản ghi trùng {dups}')
    overflow = 0
    for ph in p['order']:
        P = p['phases'][ph]
        src = P['stat'] if p['version'] == 2 and P['stat'] else P['begin']
        overflow += int(src.get('lost', 0) or 0) + int(src.get('bytes_lost', 0) or 0)
    row = dict(stream=f'{run.label()} vết SPI', expected=expected, received=received, gaps=gaps, dups=dups,
               overflow=overflow, ok=not why)
    return why, row


# ── 3. phân tích một lượt ────────────────────────────────────────────────────────────────────────

def u16le(b, o):
    return b[o] | b[o + 1] << 8


def packet_bytes(r):
    """Byte của gói SHTP một lần đọc/ghi: dòng B nếu có, không thì d (đủ khi gói ≤ 12 byte); None = thiếu."""
    n = r['b'] & 0x7FFF
    if r['full'] is not None:
        return r['full'][:n]
    if n <= 12:
        return r['d'][:n]
    return None


def parse_advert(payload):
    """Advertisement (payload sau header, byte 0 = 0x00): bảng kênh (GUID, app, tên kênh, số kênh, wake) và độ
    dài report (TAG 0x81), như shtp.c processAdvertisement và sh2.c sensorhubAdvertHdlr."""
    if not payload or payload[0] != 0:
        return None
    chans, lengths = set(), {}
    guid, app, chan_no, wake, c = None, '', None, False, 1
    ok = True
    while c < len(payload):
        if c + 2 > len(payload):
            ok = False
            break
        tag, ln = payload[c], payload[c + 1]
        val = payload[c + 2:c + 2 + ln]
        if len(val) != ln:
            ok = False
            break
        c += 2 + ln
        if tag == TAG_GUID and ln >= 4:
            guid, app = struct.unpack('<I', val[:4])[0], ''
        elif tag == TAG_APP_NAME:
            app = val.split(b'\0', 1)[0].decode(errors='replace')
        elif tag in (TAG_NORMAL_CHANNEL, TAG_WAKE_CHANNEL) and ln >= 1:
            chan_no, wake = val[0], tag == TAG_WAKE_CHANNEL
        elif tag == TAG_CHANNEL_NAME:
            chans.add((guid, app, val.split(b'\0', 1)[0].decode(errors='replace'), chan_no, wake))
        elif tag == TAG_SH2_REPORT_LENGTHS:
            for j in range(0, ln - 1, 2):
                lengths[val[j]] = val[j + 1]
    return dict(channels=tuple(sorted(chans, key=repr)), lengths=lengths, ok=ok)


def quat_euler_deg(q):
    """(i, j, k, real) → (roll, pitch, yaw) độ, công thức ZYX thường dùng (như get_euler của thư viện)."""
    i, j, k, r = q
    roll = math.atan2(2.0 * (r * i + j * k), 1.0 - 2.0 * (i * i + j * j))
    s = max(-1.0, min(1.0, 2.0 * (r * j - k * i)))
    pitch = math.asin(s)
    yaw = math.atan2(2.0 * (r * k + i * j), 1.0 - 2.0 * (j * j + k * k))
    return tuple(math.degrees(x) for x in (roll, pitch, yaw))


def stats(xs):
    if not xs:
        return None
    return dict(n=len(xs), mean=round(statistics.fmean(xs), 1), min=min(xs), max=max(xs))


class Analysis:
    """Mọi sự kiện của một lượt: gói chip, lần ghi của host, reset, report đã tách; luật F4, F5, F6."""

    def __init__(self, run):
        self.run = run
        R = run.recs
        self.loss = []                  # gói cần byte mà thiếu (mất dữ liệu)
        self.packets, self.writes, self.ints, self.marks, self.resets = [], [], [], [], []
        for r in R:
            if r['type'] == T_RD and (r['b'] & 0x7FFF) > 0:
                d = r['d']
                pk = dict(k=r['k'], t=r['t'], phase=r['phase'], chan=d[2], seq=d[3], cont=bool(d[1] & 0x80),
                          n=r['b'] & 0x7FFF, flags=r['flags'], fail=bool(r['flags'] & F_FAIL), bytes=None)
                if not pk['fail']:
                    pk['bytes'] = packet_bytes(r)
                self.packets.append(pk)
            elif r['type'] == T_WR:
                b = packet_bytes(r)
                pl = b[4:] if b is not None else r['d'][4:]
                w = dict(k=r['k'], t=r['t'], phase=r['phase'], chan=r['d'][2], payload=pl, n=r['b'],
                         fail=bool(r['flags'] & F_FAIL))
                self.writes.append(w)
                if w['chan'] == CH_EXEC and pl[:1] == b'\x01' and not w['fail']:
                    self.resets.append(dict(k=r['k'], t=r['t'], phase=r['phase'], kind='host'))
            elif r['type'] == T_INT:
                self.ints.append(r)
            elif r['type'] == T_RST:
                self.resets.append(dict(k=r['k'], t=r['t'], phase=r['phase'], kind='pin'))
            elif r['type'] == T_MARK:
                self.marks.append(r)
        self.reset_k = [x['k'] for x in self.resets]
        self.tmo = [r for r in R if r['type'] == T_TMO]
        self.trans = sorted((r for r in R if r['type'] in (T_RD, T_WR)), key=lambda r: r['t'])
        self.int_t = sorted(r['t'] for r in self.ints)
        self._adverts()
        self._reports()
        self._epochs()

    # advertisement: gói kênh 0 bắt đầu bằng 0x00 cộng các gói nối tiếp
    def _adverts(self):
        self.adverts, cur = [], None
        for pk in self.packets:
            if pk['chan'] != CH_COMMAND or pk['fail']:
                cur = None if pk['chan'] == CH_COMMAND else cur
                continue
            if pk['bytes'] is None:
                self.loss.append(f'{pk["phase"]}: gói kênh 0 (k {pk["k"]}) thiếu byte')
                cur = None
                continue
            pl = pk['bytes'][4:]
            if pk['cont'] and cur is not None:
                cur['payload'] += pl
            elif pl[:1] == b'\x00':
                cur = dict(k=pk['k'], phase=pk['phase'], payload=bytearray(pl))
                self.adverts.append(cur)
            else:
                cur = None
        for a in self.adverts:
            a.update(parse_advert(bytes(a['payload'])) or dict(channels=(), lengths={}, ok=False))
        self.advert_k = [a['k'] for a in self.adverts]

    def lengths_at(self, k):
        i = bisect.bisect_right(self.advert_k, k) - 1
        return self.adverts[i]['lengths'] if i >= 0 else None

    # tách report từ gói input theo độ dài của advertisement gần nhất trước gói (sh2.c sensorhubInputHdlr)
    def _reports(self):
        self.reports, self.f2_bad = [], []
        for pk in self.packets:
            if pk['chan'] not in INPUT_CHANNELS or pk['fail']:
                continue
            if pk['bytes'] is None:
                self.loss.append(f'{pk["phase"]}: gói input (k {pk["k"]}, dài {pk["n"]}) thiếu byte')
                continue
            L = self.lengths_at(pk['k'])
            pl = pk['bytes'][4:]
            if L is None:
                self.f2_bad.append((pk['phase'], pk['k'], 'gói input trước advertisement nào'))
                continue
            c = 0
            while c < len(pl):
                rid = pl[c]
                ln = L.get(rid, 0)
                if ln == 0:
                    self.f2_bad.append((pk['phase'], pk['k'], f'ID lạ 0x{rid:02X} ở byte {c}'))
                    break
                if c + ln > len(pl):
                    self.f2_bad.append((pk['phase'], pk['k'], f'report 0x{rid:02X} thiếu {c + ln - len(pl)} byte'))
                    break
                rep = pl[c:c + ln]
                if rid in RPT:
                    kind, q, nax = RPT[rid]
                    if ln < 4 + 2 * nax:
                        self.f2_bad.append((pk['phase'], pk['k'], f'report 0x{rid:02X} dài {ln}'))
                    else:
                        raw = struct.unpack('<' + 'h' * nax, rep[4:4 + 2 * nax])
                        self.reports.append(dict(k=pk['k'], t=pk['t'], phase=pk['phase'], id=rid, kind=kind,
                                                 seq=rep[1], status=rep[2] & 3, raw=raw,
                                                 v=tuple(x / float(1 << q) for x in raw), len=ln))
                c += ln

    # epoch = số gói reset complete (kênh 1, payload 0x01) chip đã gửi tới trước gói đó
    def _epochs(self):
        rc = [pk['k'] for pk in self.packets if pk['chan'] == CH_EXEC and pk['bytes'] is not None
              and pk['bytes'][4:5] == b'\x01' and not pk['cont']]
        self.reset_complete_k = rc
        for r in self.reports:
            r['epoch'] = bisect.bisect_left(rc, r['k'])
        last, n = {}, {}
        for r in self.reports:
            key = (r['epoch'], r['kind'])
            if key not in last:
                n[key] = r['seq']
            else:
                n[key] += (r['seq'] - last[key]) % WRAP or WRAP
            last[key] = r['seq']
            r['n'] = n[key]

    def reset_between(self, k0, k1):
        """Lần reset cuối trong (k0, k1), None nếu không có."""
        i = bisect.bisect_left(self.reset_k, k1) - 1
        if i >= 0 and self.reset_k[i] > k0:
            return self.resets[i]
        return None

    def reset_ordinal(self, ev):
        same = [x for x in self.resets if x['phase'] == ev['phase'] and x['kind'] == ev['kind']]
        return same.index(ev)

    def seq_rule(self, items, key_of):
        """F4/F5: items theo thứ tự vết. Trả (vi phạm, hành vi tại reset, số lần quay vòng theo (kịch bản, khóa))."""
        bad, behave, wraps = [], [], Counter()
        prev = {}
        for it in items:
            key = key_of(it)
            if key in prev:
                p = prev[key]
                ev = self.reset_between(p['k'], it['k'])
                nxt = (p['seq'] + 1) % WRAP
                if ev is None:
                    if it['seq'] != nxt:
                        bad.append(dict(phase=it['phase'], key=key, k=it['k'], prev=p['seq'], cur=it['seq']))
                    elif it['seq'] == 0:
                        wraps[(it['phase'], key)] += 1
                else:
                    b = 've_0' if it['seq'] == 0 else 'tiep' if it['seq'] == nxt else 'khac'
                    behave.append(dict(phase=ev['phase'], reset=ev['kind'], nth=self.reset_ordinal(ev), key=key,
                                       behaviour=b, prev=p['seq'], cur=it['seq'], at_phase=it['phase']))
            prev[key] = it
        return bad, behave, wraps

    def f4(self):
        return self.seq_rule(self.packets, lambda p: f'kenh{p["chan"]}')

    def f5(self):
        return self.seq_rule(self.reports, lambda r: r['kind'])

    def f6_f9(self, phase):
        """F6: mỗi lần đọc có dữ liệu có cạnh INT trong (CS giao dịch trước; CS lần này]. F9: INT → CS (µs)."""
        bad, delays = [], []
        prev_t = None
        for r in self.trans:
            if r['phase'] == phase and r['type'] == T_RD:
                lo = prev_t if prev_t is not None else -math.inf
                j = bisect.bisect_right(self.int_t, r['t']) - 1
                has = j >= 0 and self.int_t[j] > lo
                if has:
                    delays.append(r['t'] - self.int_t[j])
                if (r['b'] & 0x7FFF) > 0 and not has:
                    bad.append(r['k'])
            prev_t = r['t']
        return bad, delays

    def phase_recs(self, phase):
        return [r for r in self.run.recs if r['phase'] == phase]

    def phase_marks(self, phase, code=None):
        return [m for m in self.marks if m['phase'] == phase and (code is None or m['a'] == code)]

    # F1: chuỗi gói kênh 0–2 theo đoạn giữa hai lần reset
    def control_signature(self, phase):
        items = []
        for r in self.run.recs:
            if r['phase'] != phase:
                continue
            if r['type'] == T_RST:
                items.append(('RST',))
            elif r['type'] == T_TMO:
                items.append(('H', 'TMO'))
            elif r['type'] == T_RD and (r['b'] & 0x7FFF) > 0 and r['d'][2] <= CH_CONTROL:
                if r['flags'] & F_FAIL:
                    items.append(('C', r['d'][2], 'loi_doc'))
                    continue
                if r['d'][1] & 0x80:
                    continue                                    # gói nối tiếp: thuộc gói trước
                b = packet_bytes(r)
                pl = b[4:] if b is not None else r['d'][4:]
                typ = pl[0] if pl else None
                sub = pl[1] if typ == GET_FEATURE_RESP and len(pl) > 1 else None
                items.append(('C', r['d'][2], typ, sub))
            elif r['type'] == T_WR and r['d'][2] <= CH_CONTROL:
                b = packet_bytes(r)
                pl = b[4:] if b is not None else r['d'][4:]
                typ = pl[0] if pl else None
                if r['d'][2] == CH_EXEC and typ == 0x01:
                    items.append(('RST_HOST',))
                    continue
                sub = pl[1] if typ in (SET_FEATURE, GET_FEATURE_REQ) and len(pl) > 1 else None
                items.append(('H', r['d'][2], typ, sub))
        # D10 (bốn phản hồi product ID một gói hay nhiều gói): gói chip liền nhau cùng loại gộp làm một
        merged = [x for j, x in enumerate(items) if j == 0 or x[0] != 'C' or x != items[j - 1]]
        segs, cur = [], []
        for x in merged:
            if x[0] in ('RST', 'RST_HOST'):
                segs.append(cur)
                cur = [x]
            else:
                cur.append(x)
        segs.append(cur)
        out = []
        for seg in segs:
            unsol, units, pend = [], Counter(), []
            for x in seg:
                if x[0] == 'H' and x[1] != 'TMO':
                    pend.append(x)
                    continue
                if x[0] == 'C':
                    want = None
                    for w in pend:
                        exp = RESP_OF.get(w[2])
                        if w[1] == CH_COMMAND and w[2] == 0x00 and x[1] == CH_COMMAND and x[2] == 0x00:
                            want = w
                        elif exp is not None and x[1] == w[1] and x[2] == exp and \
                                (exp != GET_FEATURE_RESP or x[3] == w[3]):
                            want = w
                        if want:
                            break
                    if want:
                        pend.remove(want)
                        units[(want[1:], x[1:])] += 1
                        continue
                unsol.append(x)
            for w in pend:
                units[(w[1:], None)] += 1
            out.append((tuple(unsol), tuple(sorted(units.items(), key=repr))))
        return tuple(out)


# ── 4. kiểm từng lượt cho một kịch bản ───────────────────────────────────────────────────────────

def init_info(run, A, phase):
    i = run.p['init'].get(phase)
    rc = ms = None
    if i:
        try:
            rc, ms = int(i['rc']), int(i['init_ms'])
        except (KeyError, ValueError):
            pass
    if rc is None:
        m = A.phase_marks(phase, MK_INIT_DONE)
        mm = A.phase_marks(phase, MK_INIT_MS)
        if m and mm and run.p['version'] == 2:
            rc = m[0]['b'] - 65536 if m[0]['b'] >= 32768 else m[0]['b']
            ms = mm[0]['b']
    return rc, ms


def stimuli(run, A, phase, f4w, f5w):
    """Kích thích bắt buộc (L7-15) có trong vết của lượt: {tên: bool}."""
    s = {}
    recs = A.phase_recs(phase)
    if phase in ('S1', 'S2'):
        first_pk = next((p['k'] for p in A.packets if p['phase'] == phase), None)
        s['reset_khoi_tao'] = any(r['phase'] == phase and r['kind'] == 'pin' and
                                  (first_pk is None or r['k'] < first_pk) for r in A.resets)
        s['quay_vong_kenh_input'] = f4w.get((phase, f'kenh{CH_INPUT}'), 0) >= 1
        for kind in KIND_ID:
            s[f'quay_vong_{kind}'] = f5w.get((phase, kind), 0) >= 1
    elif phase == 'S3':
        s['doi_chu_ky_2_lan'] = len(A.phase_marks(phase, MK_PERIOD)) >= 2
    elif phase == 'S4':
        s['reset_chan_RST'] = any(r['phase'] == phase and r['kind'] == 'pin' for r in A.resets)
        s['reset_lenh_host'] = any(r['phase'] == phase and r['kind'] == 'host' for r in A.resets)
    elif phase == 'S5':
        s['doc_tre'] = any(r['type'] == T_RD and r['flags'] & F_DELAYED for r in recs)
        s['ghi_luc_ranh'] = any(x['ok'] for x in write_stimuli(A, phase) if x['kind'] == 'ranh')
        s['ghi_luc_co_goi_cho'] = any(x['ok'] for x in write_stimuli(A, phase) if x['kind'] == 'co_goi_cho')
    return s


def write_stimuli(A, phase):
    """S5: mỗi mốc ghi (MK_WRITE_IDLE / MK_WRITE_PEND): trạng thái chip lúc ra lệnh đọc từ vết (rảnh = không cạnh
    INT nào sau giao dịch cuối; có gói chờ = có cạnh INT chưa được phục vụ), lần ghi Set Feature theo sau, gói kênh
    2 đầu tiên của chip sau lần ghi (F7: 0xFC đúng cảm biến)."""
    out = []
    marks = [m for m in A.marks if m['phase'] == phase and m['a'] in (MK_WRITE_IDLE, MK_WRITE_PEND)]
    for m in marks:
        kind = 'ranh' if m['a'] == MK_WRITE_IDLE else 'co_goi_cho'
        last = None
        for r in A.trans:
            if r['t'] <= m['t'] and r['k'] < m['k']:
                last = r
        t_last_end = (last['t'] + last['a']) if last else -math.inf
        pending = any(t_last_end < r['t'] <= m['t'] and r['k'] < m['k'] for r in A.ints)   # cạnh INT ghi trước mốc
        state_ok = (not pending) if kind == 'ranh' else (pending and m['b'] != HOLD_FAILED)
        nxt_mark = next((x['k'] for x in A.marks if x['k'] > m['k'] and x['a'] in (MK_WRITE_IDLE, MK_WRITE_PEND)),
                        math.inf)
        wr = next((w for w in A.writes if m['k'] < w['k'] < nxt_mark and w['chan'] == CH_CONTROL
                   and w['payload'][:1] == bytes([SET_FEATURE]) and not w['fail']), None)
        resp = None
        if wr is not None:
            resp = next((p for p in A.packets if p['k'] > wr['k'] and p['chan'] == CH_CONTROL and not p['cont']), None)
        if resp is not None and resp['bytes'] is not None:
            rp = resp['bytes'][4:6]
            resp_ok = len(rp) == 2 and rp[0] == GET_FEATURE_RESP and rp[1] == wr['payload'][1]
        else:
            resp_ok = False
        out.append(dict(kind=kind, k=m['k'], state_ok=state_ok, write=wr is not None, ok=state_ok and wr is not None,
                        resp_ok=resp_ok, resp=None if resp is None else (resp['bytes'] or b'')[4:6].hex()))
    return out


def s3_order(run, A):
    """S3 (khóa §3): với mỗi lần đổi chu kỳ (MK_PERIOD), mỗi loại: ghi Set Feature của loại đó < 0xFC của loại đó ≤
    report đầu tiên có khoảng (tới report trước cùng loại) gần chu kỳ mới hơn chu kỳ cũ. Trả danh sách dòng."""
    out = []
    marks = A.phase_marks('S3', MK_PERIOD)
    old = run.period_us
    for j, m in enumerate(marks):
        new = m['b'] * 100
        end_k = marks[j + 1]['k'] if j + 1 < len(marks) else math.inf
        for rid, (kind, _, _) in RPT.items():
            wr = next((w for w in A.writes if m['k'] < w['k'] < end_k and w['chan'] == CH_CONTROL
                       and w['payload'][:2] == bytes([SET_FEATURE, rid])), None)
            fc = None if wr is None else next(
                (p for p in A.packets if p['k'] > wr['k'] and p['chan'] == CH_CONTROL and p['bytes'] is not None
                 and p['bytes'][4:6] == bytes([GET_FEATURE_RESP, rid])), None)
            first_new, prev_t = None, None
            if wr is not None:
                for r in A.reports:
                    if r['kind'] != kind or r['k'] <= m['k']:
                        if r['kind'] == kind:
                            prev_t = r['t']
                        continue
                    if r['k'] >= end_k:
                        break
                    if prev_t is not None and r['k'] > wr['k']:
                        d = r['t'] - prev_t
                        if abs(d - new) < abs(d - old):
                            first_new = r
                            break
                    prev_t = r['t']
            ok = wr is not None and fc is not None and first_new is not None and wr['k'] < fc['k'] <= first_new['k']
            out.append(dict(change=j, kind=kind, old_us=old, new_us=new, write=wr is not None, fc=fc is not None,
                            new_period=first_new is not None, ok=ok,
                            t_cmd_to_new_ms=round((first_new['t'] - wr['t']) / 1000.0, 3) if ok else None))
        old = new
    return out


def s4_resume(A):
    """S4: sau mỗi reset trong kịch bản, cả 3 loại report có lại trước reset kế hoặc hết kịch bản."""
    out = []
    evs = [e for e in A.resets if e['phase'] == 'S4']
    for j, e in enumerate(evs):
        end = evs[j + 1]['k'] if j + 1 < len(evs) else math.inf
        got = {r['kind'] for r in A.reports if e['k'] < r['k'] < end and r['phase'] == 'S4'}
        out.append(dict(reset=e['kind'], nth=A.reset_ordinal(e), ok=set(KIND_ID) <= got, missing=sorted(set(KIND_ID) - got)))
    return out


def period_b(run, A, phase):
    """(b) F8: mỗi loại, report từ report đầu sau MK_INIT_DONE, trong 60 s. Giờ report = CS lần đọc mang nó; bất
    định mỗi đầu mút = INT → CS của lần đọc đó (report có trong khoảng [INT; CS])."""
    m = A.phase_marks(phase, MK_INIT_DONE)
    k0 = m[0]['k'] if m else -1
    rows = []
    rd_delay = {}
    for r in A.trans:
        if r['type'] == T_RD:
            j = bisect.bisect_right(A.int_t, r['t']) - 1
            rd_delay[r['k']] = (r['t'] - A.int_t[j]) if j >= 0 else 0
    for rid, (kind, _, _) in RPT.items():
        rr = [r for r in A.reports if r['phase'] == phase and r['kind'] == kind and r['k'] > k0]
        row = dict(report=kind, set_us=run.period_us, n=0, span_s=None, mean_us=None, err_pct=None, u_pct=None,
                   verdict='khong_du')
        if rr:
            t0 = rr[0]['t']
            win = [r for r in rr if r['t'] <= t0 + B_WINDOW_US]
            last_t = rr[-1]['t']
            row['n'] = len(win)
            if len(win) >= 2 and last_t >= t0 + B_WINDOW_US - run.period_us:
                span = win[-1]['t'] - win[0]['t']
                mean = span / (len(win) - 1)
                err = mean / run.period_us - 1.0
                u = (rd_delay.get(win[0]['k'], 0) + rd_delay.get(win[-1]['k'], 0)) / span
                row.update(span_s=round(span / 1e6, 3), mean_us=round(mean, 3), err_pct=round(100 * err, 4),
                           u_pct=round(100 * u, 4))
                row['verdict'] = ('dat' if abs(err) + u <= B_LIMIT else 'khong_dat' if abs(err) - u > B_LIMIT
                                  else 'chua_ket_luan')
        rows.append(row)
    return rows


def gyro_gap(run, A, phase):
    m = A.phase_marks(phase, MK_INIT_DONE)
    k0 = m[0]['k'] if m else -1
    ts = [r['t'] for r in A.reports if r['phase'] == phase and r['kind'] == 'gyro' and r['k'] > k0]
    gap = max((b - a for a, b in zip(ts, ts[1:])), default=None)
    return dict(max_gap_us=gap, t_age_us=T_AGE_PERIODS * run.period_us)


def f3_car(A, phase):
    bad = []
    for r in A.reports:
        if r['phase'] != phase or r['kind'] == 'gyro':
            continue
        norm = math.sqrt(sum(x * x for x in r['v']))
        x = norm / G0 if r['kind'] == 'accel' else norm
        if not (NORM_LO <= x <= NORM_HI):
            bad.append(dict(k=r['k'], kind=r['kind'], value=round(x, 4)))
    return bad


# ── 5. F3 phía bàn: ghép frame nguồn qua luồng log H7 ────────────────────────────────────────────

def h7_source(path):
    """frames.npz → (báo cáo H7 theo (epoch, loại, n), mosi, manifest, vấn đề giải mã). Dùng nguyên bộ giải mã
    S06 (s06_frames_decode.decode): report H7, chuỗi số thứ tự mở vòng theo (epoch, loại)."""
    import numpy as np
    import s06_frames_decode as dec
    z = np.load(path)
    t, mosi, miso = z['t_send_ns'], z['mosi'], z['miso']
    res = dec.decode(t, mosi, miso)
    man = dec.load_manifest(z)
    reps = {}
    for r in res['_reports']:
        if r['src_frame'] is None or r['src_before_log']:
            continue
        reps.setdefault((r['epoch'], r['kind'], r['n']), r)
    probs = dec.problems(res) + dec.manifest_check(man, t, mosi, miso)
    return dict(reports=reps, mosi=np.asarray(mosi), t_send_ns=np.asarray(t), manifest=man, problems=probs)


def f3_bench(A, phase, src, offset):
    """Giá trị report bàn so với frame nguồn (s06_t4_values: expected, errors, TOL). Trả (hàng, tóm tắt)."""
    import s06_t4_values as t4v
    from protocol import decode_imu
    rows, bad, unmatched, cover, srcs = [], 0, 0, defaultdict(set), []
    period_us = float(src['manifest'].get('period_us') or 1000.0) if src['manifest'] else 1000.0
    for r in A.reports:
        if r['phase'] != phase:
            continue
        h = src['reports'].get((r['epoch'] + offset, r['kind'], r['n'])) if offset is not None else None
        row = dict(scenario=phase, report=r['kind'], seq=r['seq'], epoch=r['epoch'], n=r['n'],
                   v=';'.join(f'{x:.6g}' for x in r['v']))
        if h is None:
            unmatched += 1
            row.update(ok=False, note='không ghép được frame nguồn')
            rows.append(row)
            continue
        imu = decode_imu(bytes(src['mosi'][h['src_frame']]))
        exp = t4v.expected(r['kind'], imu)
        got = quat_euler_deg(r['v']) if r['kind'] == 'game_rv' else r['v']
        err, _ = t4v.errors(r['kind'], got, exp)
        finite = all(math.isfinite(x) for x in tuple(got) + tuple(exp) + tuple(err))
        ok = finite and max(abs(e) for e in err) <= t4v.TOL[r['kind']]
        bad += 0 if ok else 1
        if ok:
            p = t4v.stimulus_point(r['kind'], h['src_frame'], period_us)
            if p:
                cover[r['kind']].add(p)
        srcs.append(h['src_frame'])
        row.update(src_frame=h['src_frame'], exp=';'.join(f'{x:.6g}' for x in exp),
                   err=';'.join(f'{x:.3g}' for x in err), tol=t4v.TOL[r['kind']], ok=ok, note='' if finite else 'NaN/Inf')
        rows.append(row)
    missing = {k: sorted(t4v.required_points(k) - cover[k]) for k in t4v.TOL if t4v.required_points(k) - cover[k]}
    n_chk, n_diff, first = t4v.stimulus_check(src['t_send_ns'] / 1e3, src['mosi'], None, srcs, period_us)
    return rows, dict(bad=bad, unmatched=unmatched, coverage_missing=missing, frames_checked=n_chk,
                      frames_differ=n_diff, first_differ=first)


def epoch_offset(A, src):
    """Độ lệch epoch H7 − vết chọn theo số khóa report khớp nhiều nhất (như s06_frames_decode.epoch_offset)."""
    keys = [(r['epoch'], r['kind'], r['n']) for r in A.reports]
    h7_ep = {k[0] for k in src['reports']}
    tr_ep = {k[0] for k in keys}
    best, best_n = None, 0
    for off in sorted({h - t for h in h7_ep for t in tr_ep}):
        n = sum(1 for e, k, n_ in keys if (e + off, k, n_) in src['reports'])
        if n > best_n:
            best, best_n = off, n
    return best, best_n


# ── 6. chấm ──────────────────────────────────────────────────────────────────────────────────────

class Scenario:
    def __init__(self, name):
        self.name = name
        self.fail, self.not_ok = [], []         # mã 1, mã 3 (kèm lý do của bảng mã)
        self.rows = []

    def add(self, side, run, field, status, detail=''):
        self.rows.append(dict(scenario=self.name, side=side, run=run, field=field, status=status, detail=detail))
        if status == 'khong_dat':
            self.fail.append(f'{side}:{run} {field}: {detail}')
        elif status in ('khong_du_dieu_kien', 'thieu_bang_chung', 'chua_ket_luan'):
            self.not_ok.append((status, f'{side}:{run} {field}: {detail}'))

    def code(self):
        return 1 if self.fail else 3 if self.not_ok else 0


def side_rule(sc, side, run, field, ok, detail, ref_bad_status='khong_du_dieu_kien'):
    """Luật bắt buộc áp lên một phía: bàn sai → không đạt; xe sai → chuẩn so không dùng được (mã 3)."""
    if ok:
        sc.add(side, run, field, 'dat', detail)
    elif side == 'ban':
        sc.add(side, run, field, 'khong_dat', detail)
    else:
        sc.add(side, run, field, ref_bad_status, 'chip thật không theo luật: ' + detail)


def check(runs, out_dir=None):
    """runs: {'xe': [Run], 'ban': [Run]}. Trả (mã, lý do, tóm tắt, bảng)."""
    tables = defaultdict(list)
    loss = {}
    for side in SIDES:
        for run in runs[side]:
            why, row = stream_check(run)
            loss[run.label()] = why
            tables['streams'].append(row)
    ana = {run.label(): Analysis(run) for side in SIDES for run in runs[side]}
    for lab, A in ana.items():
        if A.loss:
            loss[lab] = loss[lab] + A.loss
    seqs = {lab: (A.f4(), A.f5()) for lab, A in ana.items()}
    sources = {}
    for run in runs['ban']:
        if run.frames and os.path.isfile(run.frames):
            sources[run.label()] = h7_source(run.frames)
    scen = {}
    for name in SCENARIOS:
        sc = Scenario(name)
        scen[name] = sc
        env = SCEN_ENV[name]
        per = {side: [r for r in runs[side] if r.env == env] for side in SIDES}
        for side in SIDES:
            n = len(per[side])
            if n == 0:
                sc.add(side, '-', 'so_luot', 'thieu_bang_chung', f'không có lượt {env} phía {side}')
            elif n < N_RUNS:
                sc.add(side, '-', 'so_luot', 'khong_du_dieu_kien', f'{n}/{N_RUNS} lượt {env}')
        for side in SIDES:
            for run in per[side]:
                if loss[run.label()]:
                    sc.add(side, run.name, 'mat_du_lieu', 'khong_dat', '; '.join(loss[run.label()][:4]))
        if name in ('S1', 'S2'):
            for side in SIDES:
                if per[side] and not any(r.cold for r in per[side]):
                    sc.add(side, '-', 'khoi_tao_tu_bat_nguon', 'khong_du_dieu_kien',
                           'không lượt nào khởi động nguội (meta cold_boot)')
        facts = {}
        for side in SIDES:
            for run in per[side]:
                A = ana[run.label()]
                (b4, h4, w4), (b5, h5, w5) = seqs[run.label()]
                f = facts[run.label()] = {}
                if name not in run.p['phases']:
                    continue
                st = stimuli(run, A, name, w4, w5)
                missing = [k for k, v in st.items() if not v]
                f['stim_ok'] = not missing          # thiếu kích thích: lượt không vào phép so hai phía
                sc.add(side, run.name, 'kich_thich', 'khong_du_dieu_kien' if missing else 'dat',
                       'thiếu ' + ', '.join(missing) if missing else ', '.join(st))
                bad4 = [x for x in b4 if x['phase'] == name]
                bad5 = [x for x in b5 if x['phase'] == name]
                side_rule(sc, side, run.name, 'F4', not bad4, f'{len(bad4)} chỗ sai' +
                          (f', đầu tiên {bad4[0]}' if bad4 else ''))
                side_rule(sc, side, run.name, 'F5', not bad5, f'{len(bad5)} chỗ sai' +
                          (f', đầu tiên {bad5[0]}' if bad5 else ''))
                hb = [x for x in h4 + h5 if x['phase'] == name]
                other = [x for x in hb if x['behaviour'] == 'khac']
                side_rule(sc, side, run.name, 'F4_F5_reset', not other,
                          f'{len(hb)} điểm qua reset' + (f', sai {other[0]}' if other else ''))
                f['behave'] = {(x['reset'], x['nth'], x['key']): x['behaviour'] for x in hb}
                f6, delays = A.f6_f9(name)
                side_rule(sc, side, run.name, 'F6', not f6, f'{len(f6)} lần đọc có dữ liệu không có INT trước')
                f['f9'] = stats(delays)
                f['ctrl'] = A.control_signature(name)
                # F2
                f2 = [x for x in A.f2_bad if x[0] == name]
                side_rule(sc, side, run.name, 'F2_tach_goi', not f2, f'{len(f2)} gói tách sai' +
                          (f', đầu tiên {f2[0]}' if f2 else ''))
                adv = [a for a in A.adverts if a['phase'] == name]
                f['adv'] = sorted({(a['channels'], tuple(sorted((i, a['lengths'].get(i)) for i in RPT)))
                                   for a in adv}, key=repr)
                if adv and not all(a['ok'] for a in adv):
                    side_rule(sc, side, run.name, 'F2_advertisement', False, 'TLV advertisement hỏng')
                kinds = {r['kind'] for r in A.reports if r['phase'] == name}
                if name in ('S1', 'S2'):
                    side_rule(sc, side, run.name, 'F2_du_3_report', set(KIND_ID) <= kinds,
                              f'có {sorted(kinds)}')
                    rc, ms = init_info(run, A, name)
                    f['init'] = (rc, ms)
                    if rc is None:
                        sc.add(side, run.name, 'F1_khoi_tao', 'thieu_bang_chung', 'vết không ghi kết quả imu_init')
                    else:
                        side_rule(sc, side, run.name, 'F1_khoi_tao', rc == 0, f'imu_init rc={rc}, init_ms={ms}')
                    pr = period_b(run, A, name)
                    f['period'] = pr
                    for row in pr:
                        tables['period'].append(dict(side=side, run=run.name, scenario=name, **row))
                        if side == 'ban':
                            st_b = {'dat': 'dat', 'khong_dat': 'khong_dat', 'chua_ket_luan': 'chua_ket_luan',
                                    'khong_du': 'khong_du_dieu_kien'}[row['verdict']]
                            sc.add(side, run.name, f'F8_{row["report"]}', st_b,
                                   f'sai số {row["err_pct"]} %, bất định {row["u_pct"]} %, n {row["n"]}')
                    f['gyro_gap'] = gyro_gap(run, A, name)
                if name == 'S3':
                    od = s3_order(run, A)
                    f['s3'] = od
                    bad = [x for x in od if not x['ok']]
                    side_rule(sc, side, run.name, 'S3_thu_tu', bool(od) and not bad,
                              f'{len(od)} cặp (lần đổi, loại), sai {bad[:2]}')
                if name == 'S4':
                    rs = s4_resume(A)
                    bad = [x for x in rs if not x['ok']]
                    side_rule(sc, side, run.name, 'F1_chay_lai_sau_reset', bool(rs) and not bad,
                              f'{len(rs)} reset, thiếu {bad[:2]}')
                if name == 'S5':
                    ws = write_stimuli(A, name)
                    f['f7'] = ws
                    bad = [x for x in ws if x['ok'] and not x['resp_ok']]
                    side_rule(sc, side, run.name, 'F7_tra_loi', not bad,
                              f'{sum(1 for x in ws if x["ok"])} lần ghi, trả lời sai {bad[:2]}')
                # F3
                if side == 'xe':
                    bad = f3_car(A, name)
                    sc.add(side, run.name, 'F3', 'dat' if not bad else 'khong_dat',
                           f'{len(bad)} report ngoài [1/√2; √2]' + (f', đầu tiên {bad[0]}' if bad else ''))
                else:
                    src = sources.get(run.label())
                    if src is None:
                        sc.add(side, run.name, 'F3', 'thieu_bang_chung', f'không có {os.path.basename(run.frames)}')
                    else:
                        man = src['manifest']
                        off, nmatch = epoch_offset(A, src)
                        rows, s3 = f3_bench(A, name, src, off)
                        for row in rows:
                            tables['values'].append(dict(run=run.name, **row))
                        if src['problems']:
                            sc.add(side, run.name, 'F3_nguon', 'khong_dat', '; '.join(src['problems'][:3]))
                        if man is None or man.get('imu_source') != 't4':
                            sc.add(side, run.name, 'F3_ho_so', 'khong_du_dieu_kien',
                                   f'manifest imu_source={None if man is None else man.get("imu_source")}, cần t4 (TS-9)')
                        elif s3['frames_differ']:
                            sc.add(side, run.name, 'F3_ho_so', 'khong_dat',
                                   f'{s3["frames_differ"]} frame nguồn khác lịch t4, đầu tiên {s3["first_differ"]}')
                        sc.add(side, run.name, 'F3', 'dat' if not (s3['bad'] or s3['unmatched']) else 'khong_dat',
                               f'{len(rows)} report, sai {s3["bad"]}, không ghép {s3["unmatched"]}, epoch lệch {off}')
                        if name in ('S1', 'S2') and s3['coverage_missing']:
                            sc.add(side, run.name, 'F3_phu_ho_so', 'khong_du_dieu_kien',
                                   f'chưa phủ {s3["coverage_missing"]}')
        # so hai phía: F1 chuỗi kênh 0–2, F2 advertisement, F4/F5 hành vi tại reset
        car = [facts[r.label()] for r in per['xe'] if facts.get(r.label()) and facts[r.label()].get('stim_ok')]
        if car:
            for fld, get in (('F1_chuoi_kenh_0_2', lambda f: f['ctrl']), ('F2_advertisement', lambda f: f['adv'])):
                vals = {repr(get(f)) for f in car}
                if len(vals) > 1:
                    sc.add('xe', '-', fld, 'khong_du_dieu_kien', f'{len(vals)} kiểu khác nhau giữa các lượt xe')
                    continue
                ref = get(car[0])
                for run in per['ban']:
                    f = facts.get(run.label())
                    if f and f.get('stim_ok'):
                        same = get(f) == ref
                        sc.add('ban', run.name, fld, 'dat' if same else 'khong_dat',
                               '' if same else f'bàn {get(f)} | xe {ref}')
            keys = set().union(*(f['behave'] for f in car)) if car else set()
            for run in per['ban']:
                f = facts.get(run.label())
                if not f or not f.get('stim_ok'):
                    continue
                keys_b = set(f['behave']) | keys
                for key in sorted(keys_b, key=repr):
                    cv = {c['behave'].get(key) for c in car}
                    bv = f['behave'].get(key)
                    label = f'F4_F5_tai_reset {key}'
                    if None in cv or bv is None:
                        sc.add('ban', run.name, label, 'khong_du_dieu_kien', f'bàn {bv}, xe {sorted(map(str, cv))}')
                    elif len(cv) > 1:
                        sc.add('xe', '-', label, 'khong_du_dieu_kien', f'xe không cùng hành vi {sorted(cv)}')
                    else:
                        c = cv.pop()
                        sc.add('ban', run.name, label, 'dat' if bv == c else 'khong_dat', f'bàn {bv}, xe {c}')
        for r in sc.rows:
            tables['checks'].append(r)
    # F10: init_ms cạnh nhau (chỉ báo); khoá: 3 lần khởi động nguội mỗi phía
    init_rows = []
    for side in SIDES:
        for run in runs[side]:
            A = ana[run.label()]
            ph = BOOT_PHASE[run.env]
            rc, ms = init_info(run, A, ph)
            init_rows.append(dict(side=side, run=run.name, env=run.env, cold_boot=run.cold, init_rc=rc, init_ms=ms))
    tables['init'] = init_rows
    extra_not_ok = []
    for side in SIDES:
        n_cold = sum(1 for r in init_rows if r['side'] == side and r['cold_boot'] and r['init_ms'] is not None)
        if n_cold < N_RUNS:
            extra_not_ok.append(('thieu_bang_chung', f'F10: {n_cold}/{N_RUNS} lần khởi động nguội phía {side}'))
    codes = {n: s.code() for n, s in scen.items()}
    reasons = [st for s in scen.values() for st, _ in s.not_ok] + [st for st, _ in extra_not_ok]
    code = 1 if 1 in codes.values() else 3 if (3 in codes.values() or extra_not_ok) else 0
    summary = dict(
        tool='s06_t7_check.py', scenarios={n: dict(ma=codes[n], khong_dat=s.fail[:20],
                                                   chua_du=[x[1] for x in s.not_ok][:20]) for n, s in scen.items()},
        f10_init_ms=init_rows, f10_note=[x[1] for x in extra_not_ok],
        runs={lab: dict(env=ana[lab].run.env, fw=ana[lab].run.fw, cold_boot=ana[lab].run.cold,
                        trace_version=ana[lab].run.p['version'], raw_sha256=ana[lab].run.raw_sha256,
                        mat_du_lieu=loss[lab][:6]) for lab in ana},
        indicators=indicators(runs, ana),
        exit_code=code, reasons=sorted(set(reasons)))
    return code, reasons, summary, tables


def indicators(runs, ana):
    """F9 INT → CS, khoảng lớn nhất giữa hai report gyro so T_age, chu kỳ trung bình xe (bối cảnh), TMO: cạnh nhau."""
    out = defaultdict(dict)
    for side in SIDES:
        for run in runs[side]:
            A = ana[run.label()]
            for ph in run.phase_names:
                if ph not in run.p['phases']:
                    continue
                _, d = A.f6_f9(ph)
                o = dict(int_to_cs_us=stats(d), tmo=sum(1 for r in A.tmo if r['phase'] == ph))
                if ph in ('S1', 'S2'):
                    o['gyro_gap'] = gyro_gap(run, A, ph)
                if ph == 'S3':
                    o['s3_lenh_toi_chu_ky_moi_ms'] = [x['t_cmd_to_new_ms'] for x in s3_order(run, A)]
                out[f'{side}:{run.name}'][ph] = o
    return out


# ── 7. ghi đầu ra ────────────────────────────────────────────────────────────────────────────────

def write_csv(path, rows, cols):
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        w = csv.DictWriter(fh, fieldnames=['idx'] + cols, extrasaction='ignore')
        w.writeheader()
        for i, r in enumerate(rows):
            w.writerow(dict(r, idx=i))


def write_outputs(out, summary, tables, runs):
    os.makedirs(out, exist_ok=True)
    write_csv(os.path.join(out, 'T7_kiem.csv'), tables['checks'], ['scenario', 'side', 'run', 'field', 'status', 'detail'])
    write_csv(os.path.join(out, 'T7_chu_ky_b.csv'), tables['period'],
              ['side', 'run', 'scenario', 'report', 'n', 'span_s', 'mean_us', 'set_us', 'err_pct', 'u_pct', 'verdict'])
    write_csv(os.path.join(out, 'T7_init_ms.csv'), tables['init'], ['side', 'run', 'env', 'cold_boot', 'init_rc', 'init_ms'])
    write_csv(os.path.join(out, 'T7_gia_tri_ban.csv'), tables['values'],
              ['run', 'scenario', 'report', 'seq', 'epoch', 'n', 'src_frame', 'v', 'exp', 'err', 'tol', 'ok', 'note'])
    write_csv(os.path.join(out, 'streams_check.csv'), tables['streams'],
              ['stream', 'expected', 'received', 'gaps', 'dups', 'overflow', 'ok'])
    scen_rows = [dict(scenario=n, ma=s['ma'], khong_dat=' | '.join(s['khong_dat'][:5]),
                      chua_du=' | '.join(s['chua_du'][:5])) for n, s in summary['scenarios'].items()]
    write_csv(os.path.join(out, 'T7_kich_ban.csv'), scen_rows, ['scenario', 'ma', 'khong_dat', 'chua_du'])
    with open(os.path.join(out, 'T7_summary.json'), 'w', encoding='utf-8') as fh:
        json.dump(summary, fh, indent=1, ensure_ascii=False, default=str)


def report_text(summary):
    L = []
    for n, s in summary['scenarios'].items():
        L.append(f'{n}: mã {s["ma"]}')
        L += [f'   không đạt: {x}' for x in s['khong_dat'][:6]]
        L += [f'   chưa đủ:   {x}' for x in s['chua_du'][:6]]
    L.append('F10 init_ms (chỉ báo, D6): ' + ', '.join(
        f'{r["side"]}:{r["run"]}={r["init_ms"]}{"*" if r["cold_boot"] else ""}' for r in summary['f10_init_ms'])
             + '   (* khởi động nguội)')
    L += [f'   {x}' for x in summary['f10_note']]
    return '\n'.join(L)


def load_runs(xe, ban, frames_name='frames.npz'):
    runs = {'xe': [Run(p, 'xe') for p in xe], 'ban': [Run(p, 'ban', frames_name) for p in ban]}
    seen = {}
    for side in SIDES:
        for r in runs[side]:
            if r.raw_sha256 in seen:
                raise InputError(f'{r.dir} và {seen[r.raw_sha256]}: cùng một raw.txt')
            seen[r.raw_sha256] = r.dir
        for env in ENVS:
            n = sum(1 for r in runs[side] if r.env == env)
            if n > N_RUNS:
                raise InputError(f'phía {side}: {n} lượt {env}, N định trước là {N_RUNS} (không thêm lượt)')
    fws = {r.fw for side in SIDES for r in runs[side] if r.fw}
    if len(fws) > 1:
        raise InputError(f'các lượt chạy firmware khác nhau: {sorted(fws)}')
    for env in ENVS:
        bins = {r.meta.get('firmware_bin_sha256') for side in SIDES for r in runs[side]
                if r.env == env and r.meta.get('firmware_bin_sha256')}
        if len(bins) > 1:
            raise InputError(f'{env}: SHA-256 binary khác nhau giữa các lượt {sorted(bins)}')
    return runs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Chấm S06 T7: IMU giả lập (bàn) so với BNO085 thật (xe)')
    ap.add_argument('--xe', nargs='*', default=[], help='thư mục lượt phía xe (chip thật)')
    ap.add_argument('--ban', nargs='*', default=[], help='thư mục lượt phía bàn (H7), có frames.npz')
    ap.add_argument('--frames-name', default='frames.npz', help='tên frame log của Pi trong thư mục lượt bàn')
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    for st in (sys.stdout, sys.stderr):
        if hasattr(st, 'reconfigure'):
            st.reconfigure(encoding='utf-8')
    if not a.xe and not a.ban:
        print('lỗi đầu vào: không có lượt nào', file=sys.stderr)
        return 2
    try:
        runs = load_runs(a.xe, a.ban, a.frames_name)
        code, reasons, summary, tables = check(runs)
    except InputError as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return 2
    write_outputs(a.out, summary, tables, runs)
    print(report_text(summary))
    return stm.report_result(code, reasons)


if __name__ == '__main__':
    sys.exit(main())
