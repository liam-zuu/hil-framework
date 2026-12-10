"""tools/s06_t7_check.py (S06 T7) trên vết tổng hợp định dạng v2 của env imu_trace_20/100 (AGV
src/tests/test_imu_trace.c, BNO08xTrace.cpp): phía bàn như bno_emu.c (một gói cho 3 report, bốn phản hồi
product ID một gói, accuracy 3, part number giả), phía xe như chip thật (gyro + game RV một gói, accel riêng
ở 1,6 lần tần số đặt (D4), product ID bốn gói, accuracy 1). Cặp khớp → 0; các lỗi spec nêu → 1 / 3 / 2."""
import csv
import json
import math
import os
import shutil
import struct
import sys
import types

import pytest

HERE = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [HERE, os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
import s06_t7_check as t7  # noqa: E402

RIDS = (0x01, 0x02, 0x08)
RATE_PPM = -2240                     # khóa D4 TS-13 (= t7.RATE_PPM; hằng riêng để file test chạy được trên bản head)
LEN = {0x01: 10, 0x02: 10, 0x08: 12}
CHANNELS = [(0, None, 'command'), (1, 'executable', 'device'), (2, 'sensorhub', 'control'),
            (3, 'sensorhub', 'inputNormal'), (4, 'sensorhub', 'inputWake'), (5, 'sensorhub', 'inputGyroRv')]


def tlv(tag, val):
    return bytes([tag, len(val)]) + val


F1_TU_PHAT = bytes.fromhex('F1008400000001') + bytes(9)    # TS-17 D15: gói F1 chip thật tự phát sau reset (16 byte)


def advert(lengths, extra=b'', channels=None):
    a = bytearray(b'\x00')
    guid = None
    for ch, app, name in (channels or CHANNELS):
        g = 0 if ch == 0 else 1 if ch == 1 else 2
        if g != guid:
            a += tlv(1, struct.pack('<I', g))
            if app:
                a += tlv(8, app.encode() + b'\0')
            guid = g
        a += tlv(7 if name == 'inputWake' else 6, bytes([ch])) + tlv(9, name.encode() + b'\0')
    pairs = [0xF1, 16, 0xF8, 16, 0xFC, 17, 0xFB, 5, 0xFA, 5]
    for rid in RIDS:
        pairs += [rid, lengths[rid]]
    a += tlv(0x81, bytes(pairs)) + extra
    return bytes(a)


class Trace:
    """Người viết vết v2: số bản ghi i liên tục cả lượt, B khi gói > 12 byte."""

    def __init__(self, side, period, opt):
        self.side, self.P, self.o = side, period, opt
        self.lines, self.i, self.t = [], 0, 2_000_000
        self.cseq = [0] * 6
        self.rseq = {r: 0 for r in RIDS}
        self.phase_recs = 0
        self.first = None
        self.next_due = {}
        self.last_cs = 0
        self.n_kind, self.gap_done = {}, set()

    def rec(self, typ, t, a=0, b=0, flags=0, data=b''):
        d = (data + bytes(12))[:12] if typ in (2, 3) else b''
        if len(data) > 12:
            flags |= 4
        if typ in (2, 3):
            self.last_cs = t
        self.lines.append(f'R,{self.i},{typ},{t & 0xFFFFFFFF},{a},{b},{flags},{d.hex().upper()}')
        if len(data) > 12:
            self.lines.append(f'B,{self.i},{len(data)},{data.hex().upper()}')
        if self.first is None:
            self.first = self.i
        self.i += 1
        self.phase_recs += 1

    def mark(self, code, arg=0):
        self.rec(6, self.t, code, arg)

    def chip(self, chan, payload, delay=0, flags=1, adv_t=40):
        """INT then host read of one chip packet (header + payload + 4 bytes clocked past it)."""
        self.rec(1, self.t)
        if delay > 11_000 and self.o.get('retry_int'):
            self.rec(1, self.t + 11_000)                            # S6T7-20: chip nhả INT rồi dò lại
        n = len(payload) + 4
        pkt = bytes([n & 0xFF, n >> 8, chan, self.cseq[chan]]) + payload
        self.cseq[chan] = (self.cseq[chan] + 1) % 256
        self.rec(2, self.t + adv_t + delay, 60, n, flags, pkt + bytes(4))
        self.t += adv_t + delay + 100

    def write(self, chan, payload, need_int=True):
        if need_int:
            self.rec(1, self.t)
        n = len(payload) + 4
        self.rec(3, self.t + 30, 40, n, 1, bytes([n & 0xFF, n >> 8, chan, 0]) + payload)
        self.t += 130

    def reset_seqs(self):
        if self.o.get('zero_at_reset', True):
            self.cseq = [0] * 6
            self.rseq = {r: 0 for r in RIDS}

    def real(self):
        """TS-17: phía xe mang hành vi chip thật với thư viện host hiện tại (D12–D15)."""
        return self.side == 'xe' and bool(self.o.get('real_chip'))

    def lose(self, rids):
        """D12: gói input đang chờ bị đẩy ra MISO trong lần ghi của host — host không thấy, số thứ tự vẫn tăng."""
        for r in rids:
            self.rseq[r] = (self.rseq[r] + 1) % 256
        self.cseq[3] = (self.cseq[3] + 1) % 256

    def gap(self, rid):
        """TS-17 D17 / đối chứng: opt gaps = [(kịch bản, id, n)] — report thứ n của loại đó trong kịch bản đến
        muộn một chu kỳ (bỏ một nhịp, số thứ tự không nhảy). True khi phải bỏ nhịp này."""
        key = (self.cur, rid, self.n_kind.get(rid, 0))
        if key in [tuple(g) for g in self.o.get('gaps', ())] and key not in self.gap_done:
            self.gap_done.add(key)
            return True
        self.n_kind[rid] = self.n_kind.get(rid, 0) + 1
        return False

    def report(self, rid):
        seq = self.rseq[rid]
        self.rseq[rid] = (seq + 1) % 256
        status = 3 if self.side == 'ban' else 1                     # D2: accuracy
        if rid == 0x01:
            raw = (0, 0, round(9.81 * 256 * self.o.get('accel_scale', 1.0)))   # S6T7-14: xe không đứng yên
        elif rid == 0x02:
            raw = (0, 0, 0)
        else:
            raw = (0, 0, 0, 16384)
        body = struct.pack('<' + 'h' * len(raw), *raw)
        rep = bytes([rid, seq, status, 0]) + body
        return rep + bytes(max(0, self.lengths()[rid] - len(rep)))

    def lengths(self):
        L = dict(LEN)
        if self.side == 'ban' and self.o.get('gyro_len'):
            L[0x02] = self.o['gyro_len']
        return L

    def input_packet(self, rids, delayed=False):
        pl = b'\xFB' + bytes(4) + b''.join(self.report(r) for r in rids)
        if self.o.get('jump') and self.o['jump'][0] == self.cur and self.o['jump'][1] == self.n_pk:
            self.cseq[3] = (self.cseq[3] + 1) % 256                     # một gói kênh input bị bỏ số
        self.n_pk += 1
        self.chip(3, pl, delay=self.o.get('delay_us', 20000) if delayed else 0,
                  flags=1 | (8 if delayed else 0))

    def run_reports(self, dur_us, period=None, delayed_n=0, adiv=None, gp=None):
        """Report trong dur_us. Bàn: 3 report một gói mỗi chu kỳ (lịch chung, chu kỳ × (1 + lệch)).
        Xe: gyro + game RV một gói mỗi chu kỳ, accel riêng ở tỷ số tần số khai báo (D4: 1,6015 / 1,2804);
        adiv thay tỷ số đó cho một đoạn (S6T7-10: accel xe lệch số khai báo); gp thay chu kỳ gyro+RV
        (S6T7-04 vòng 4: nhịp xe không đều theo chu kỳ đặt)."""
        P = period or self.cur_period
        t_end = self.t + dur_us
        if self.side == 'ban':
            step = P * (1.0 + self.o.get('period_err', RATE_PPM * 1e-6))      # H7 rate_ppm −2240
            tt = float(self.t)
            while tt < t_end:
                self.t = max(self.t, int(tt))
                if self.o.get('split_pkt'):                               # S6T7-10 D9: accel riêng một gói
                    self.input_packet((0x01,))
                    self.input_packet((0x02, 0x08), delayed=delayed_n > 0)
                else:
                    self.input_packet(RIDS, delayed=delayed_n > 0)
                delayed_n -= 1
                tt += step
                if tt - self.t > 10000:                                 # D3: INT rỗng mỗi 10 ms
                    self.idle(int(tt))
        else:
            ta, tg = float(self.t), float(self.t)
            pa = P / (adiv or (1.6015 if P == 50000 else 1.2804))         # D4: 32,03/128,04 Hz khai báo
            while min(ta, tg) < t_end:
                if ta <= tg:
                    if self.gap(0x01):
                        ta += pa
                        continue
                    self.t = max(self.t, int(ta))
                    self.input_packet((0x01,), delayed=False)
                    ta += pa
                else:
                    if self.gap(0x02):
                        tg += gp or P
                        continue
                    self.t = max(self.t, int(tg))
                    self.input_packet((0x02, 0x08), delayed=delayed_n > 0)
                    delayed_n -= 1
                    tg += gp or P
        self.t = max(self.t, int(t_end))

    def idle(self, t_next):
        step = self.o.get('idle_us', 10000)
        st = self.o.pop('idle_first_us', None) or step          # S6T7-10 vòng 4: một khoảng INT rỗng chậm
        while self.last_cs + st < t_next:
            self.t = self.last_cs + st
            self.rec(1, self.t)
            self.rec(2, self.t + 30, 10, 0, 1 | 2, bytes(4))           # độ dài 0: lần đọc rỗng (cờ FAIL)
            self.t += 50
            st = step

    def begin(self, ph):
        self.cur, self.n_pk = ph, 0
        self.n_kind = {}
        self.phase_recs, self.first = 0, None
        self.lines.append(f'TRACE BEGIN phase={ph} stream=1 cap=4096 pool=49152 rec_bytes=32')

    def end(self, ph, counts=True):
        self.mark(6)
        first, last = self.first, self.i - 1
        self.lines.append(f'TRACE STAT phase={ph} first={first} last={last} n={self.phase_recs} lost=0 '
                          f'bytes_lost=0 hwm=12 drained=1 out_err=0')
        self.lines.append(f'TRACE END phase={ph}')
        if counts:
            self.lines.append(f'TRACE COUNTS phase={ph} valid=1 A=1 G=1 R=1')

    def boot_sequence(self, prod_req=True, prod_last=False):
        """Sau reset: advertisement, reset complete; host hỏi product ID; bật 3 report. prod_last (TS-19 D18):
        bật 3 report trước rồi mới hỏi product ID."""
        if prod_last:
            self.boot_sequence(prod_req=False)
            self.prod_id()
            return
        extra = tlv(0x80, b'3.7.2\0') if self.side == 'xe' else b''          # D8: TLV khác
        adv = advert(self.lengths(), extra, self.o.get('channels'))         # TS-17 D8: tên kênh được miễn
        if self.real():
            # TS-17 D14, D15: sau reset chip gửi advertisement, gói F1 tự phát, Reset Complete rồi im (không hạ
            # INT khi rảnh); thư viện chờ INT 500 ms, hết hạn (TMO) thì tự reset chip thêm một lần
            self.chip(0, adv)
            self.chip(2, F1_TU_PHAT)
            self.chip(1, b'\x01')
            self.t += 494_000
            self.rec(5, self.t)
            self.rec(4, self.t + 4)
            self.t += 200_000
            self.reset_seqs()
        self.chip(0, adv)
        self.chip(1, b'\x01')
        if prod_req:
            self.prod_id()
        self.enable_all(self.cur_period)

    def prod_id(self):
        self.write(2, bytes([0xF9, 0x00]))
        entries = [bytes([0xF8, 1 if self.side == 'ban' else 4, 3, 2]) + struct.pack(
            '<III', (90000000 if self.side == 'ban' else 10003606) + j, 1 if self.side == 'ban' else 37 + j, 0)
            for j in range(4)]                                                 # D1: nội dung product ID
        if self.side == 'ban':
            self.chip(2, b''.join(entries))                                    # D10: một gói
        else:
            for e in entries:
                self.chip(2, e)

    def enable_all(self, period):
        rids = (0x02, 0x01, 0x08) if self.o.get('swap_fd') else RIDS     # S6T7-05: thứ tự ghi có nghĩa
        fd_us = self.o.get('fd_period', period)                        # S6T7-08: chu kỳ ra lệnh lấy từ ghi FD
        for rid in rids:
            fd = bytes([0xFD, rid, 0, 0, 0]) + struct.pack('<I', fd_us) + bytes(8)
            self.write(2, fd)
            fc = bytes([0xFC, rid]) + (fd[2:] if self.side == 'ban' else bytes(15))   # D11: nội dung 0xFC
            self.chip(2, fc)
            self.t += 30000


ELF = 'ab' * 32                                                     # elf= READY / firmware_bin_elf_sha256


def make_run(side, env, opt=None, cold=False, j=0):
    opt = dict(opt or {})
    P = t7.ENVS[env]
    tr = Trace(side, P, opt)
    tr.t += 1237 * j                                                   # mỗi lượt một vết khác
    tr.cur_period = P
    L = tr.lines
    L += ['ESP-ROM boot junk', f'TRACE WAIT v2 env={env} period_us={P}',
          f'TRACE READY v2 period_us={P} alt_us={10000 if P == 50000 else 50000} boot_s=65 cap=4096 pool=49152 '
          f'fw=abc123def456 dirty=0 env={env} rst=1 up_ms=1200 elf={ELF} start=go']
    boot = 'S1' if P == 50000 else 'S2'
    tr.begin(boot)
    tr.mark(1, 1 if boot == 'S1' else 2)
    tr.rec(4, tr.t)
    tr.t += 200_000
    tr.boot_sequence(prod_req=not opt.get('no_prod'))   # S6T7-14: bỏ cặp hỏi/trả product ID
    tr.mark(2, 0)
    tr.mark(10, 700 if side == 'xe' else 160)
    L.append(f'TRACE INIT phase={boot} rc=0 init_ms={700 if side == "xe" else 160} status=0')
    if opt.get('boot_pause'):
        # S6T7-04: vết xe ngừng giữa chừng — không có đoạn report đều 60 s
        tr.run_reports(20e6)
        tr.t += 20_000_000
        tr.run_reports(21e6)
    elif opt.get('boot_gyro_us'):
        # S6T7-04 vòng 4: gyro+RV xe chạy nhịp khác chu kỳ đặt → đoạn không đều
        tr.run_reports(opt.get('boot_s', 61.5) * 1e6, adiv=opt.get('accel_div'), gp=opt['boot_gyro_us'])
    else:
        tr.run_reports(opt.get('boot_s', 61.5) * 1e6, adiv=opt.get('accel_div'))
    tr.end(boot)
    # S3
    tr.begin('S3')
    tr.mark(1, 3)
    tr.run_reports(5e6)
    alt = 10000 if P == 50000 else 50000
    tr.mark(3, alt // 100)
    tr.cur_period = alt
    if opt.get('s3_early'):
        # S6T7-09 vòng 4: report nhịp mới xuất hiện giữa ghi FD và 0xFC → sai thứ tự FD → FC → report;
        # khoảng giữa hai đợt < 30 000 µs (giữa 10 000 và 50 000) để bản base cũng xếp chúng 'mới'
        fd_us = opt.get('fd_period', alt)
        for rid in RIDS:
            fd = bytes([0xFD, rid, 0, 0, 0]) + struct.pack('<I', fd_us) + bytes(8)
            tr.write(2, fd)
            tr.run_reports(200_000)
            fc = bytes([0xFC, rid]) + (fd[2:] if side == 'ban' else bytes(15))
            tr.chip(2, fc)
            tr.t += 5000
    elif opt.get('s3_late_old'):
        # R4-2 (Sol vòng 4): đổi 50 → 10 ms — report cũ đọc muộn, ghi FD lúc report cũ kế tiếp đang chờ (cạnh
        # INT chưa phục vụ, INT_LOW), report cũ đó đọc ngay sau FD (khoảng đọc ≈ 10 ms), rồi 0xFC; nhịp mới
        # chỉ đến sau 0xFC (H7 giữ gói chờ khi host ghi)
        t_a = tr.t
        tr.input_packet(RIDS if side == 'ban' else (0x02, 0x08))      # report cũ đọc muộn
        tr.t = t_a + 9_810
        tr.rec(1, tr.t)                                                 # report cũ kế tiếp đang chờ
        tr.t += 10
        for n, rid in enumerate(RIDS):
            fd = bytes([0xFD, rid, 0, 0, 0]) + struct.pack('<I', alt) + bytes(8)
            tr.write(2, fd, need_int=n > 0)
            if n == 0:
                tr.input_packet(RIDS if side == 'ban' else (0x02, 0x08))  # gói chờ giao trước 0xFC
            tr.chip(2, bytes([0xFC, rid]) + (fd[2:] if side == 'ban' else bytes(15)))
    elif opt.get('s3_two_new'):
        # S6T7-R5-1 (Sol vòng 5): bàn ghi FD accel ở một cạnh INT (bản 'int_rong': cạnh INT rỗng, cách CS của
        # lần đọc rỗng trước đúng 10 ms như D3; bản 'lien': cạnh INT ngay sau lần đọc trước); hai report accel
        # nhịp mới đọc ở +10 018 và +19 996 µs tính từ CS xuống của FD (cách nhau 9 978 µs), 0xFC accel chỉ
        # đến ở +20 136 µs → nhịp mới trước 0xFC
        if opt['s3_two_new'] == 'int_rong':
            tr.t = max(tr.t, tr.last_cs + 10000)
        for rid in RIDS:
            fd = bytes([0xFD, rid, 0, 0, 0]) + struct.pack('<I', alt) + bytes(8)
            tr.write(2, fd)
            if rid == 0x01:
                tr.t += 9878
                first = tr.t
                tr.input_packet((rid,))
                tr.t = first + 9978
                tr.input_packet((rid,))
            tr.chip(2, bytes([0xFC, rid]) + (fd[2:] if side == 'ban' else bytes(15)))
    elif opt.get('s3_pend_old'):
        # phía xe (TS-12, D3 chip chỉ hạ INT khi có gói): gói gyro+RV cũ đã chờ lúc ghi FD gyro (cạnh INT chưa
        # phục vụ, INT_LOW), đọc ngay sau FD; n report gyro+RV nữa cách nhau 10 ms đọc TRƯỚC 0xFC gyro. n = 1:
        # khoảng duy nhất bắt đầu ở gói đã chờ (nguồn trước FD) → không chứng minh nhịp mới; n = 2: hai report
        # cuối đều có nguồn sau FD và cách nhau một kỳ mới → nhịp mới trước 0xFC
        for rid in RIDS:
            fd = bytes([0xFD, rid, 0, 0, 0]) + struct.pack('<I', alt) + bytes(8)
            if rid == 0x02:
                tr.rec(1, tr.t)                                     # gói gyro+RV cũ đang chờ
                tr.t += 10
                tr.write(2, fd, need_int=False)
                tr.input_packet((0x02, 0x08))                       # gói chờ giao ngay sau FD
                for _ in range(opt['s3_pend_old']):
                    tr.t += 10_000 - 140
                    tr.input_packet((0x02, 0x08))
            else:
                tr.write(2, fd)
            tr.chip(2, bytes([0xFC, rid]) + bytes(15))
            tr.t += 30000
    else:
        tr.enable_all(alt)
    if opt.get('s3_gap') and alt < P:
        tr.run_reports(1e6)
        tr.t += P                                # một khoảng theo chu kỳ cũ sau khoảng mới đầu (S6T7-09)
    s3a = opt.get('s3_actual')                                        # S6T7-09: chu kỳ report thực ≠ lệnh
    # Mỗi đoạn S3 sau lần đổi chu kỳ dài s3_s giây. Firmware vết AGV 941fb65 chạy 5 s (test_imu_trace.c:
    # wait_s(5)); với 5 s, phía xe ở chu kỳ 50 ms có bất định (w0 + w1)/độ trải ≈ 0,7–1,3 % > 0,6 % nên S3 xe
    # 'chưa kết luận' theo §4 (test_v6_s6t7_09_s3_xe_so_khai_bao_ba_muc, ca s3_s=5). Mặc định 20 s để cặp vết chuẩn
    # kết luận được; bốn test S3 bàn vòng 3–5 (s3_actual) ghi s3_s=5 để giữ nguyên vết cũ.
    s3_us = opt.get('s3_s', 20) * 1e6
    tr.run_reports(s3_us, period=s3a[0] if s3a else None, adiv=opt.get('s3_accel_div'))   # S6T7-09 vòng 6
    tr.mark(3, P // 100)
    tr.cur_period = P
    tr.enable_all(P)
    tr.run_reports(s3_us, period=s3a[1] if s3a else None)
    tr.end('S3')
    # S4: reset chân RST rồi reset bằng lệnh host
    tr.begin('S4')
    tr.mark(1, 4)
    tr.run_reports(2e6)
    if opt.get('unconf_reset'):
        # S6T7-03 phản ví dụ: yêu cầu reset host NHƯNG không có Reset Complete sau đó → reset không
        # xác nhận; seq về 0 ngay sau phải vẫn là vi phạm F4/F5 (không được ngoại lệ)
        tr.mark(12)
        tr.write(1, b'\x01')
        tr.t += 50_000
        tr.reset_seqs()
        tr.run_reports(1e6)
    tr.mark(11)
    if opt.get('ff_reset'):
        # kéo seq mỗi loại về đúng 0 (report cuối 255) trước RST: cặp qua reset xác nhận = 255 → 0
        # ('mo_ho', S6T7-03); kênh input kết ở seq 0 → cặp qua reset 've_0' rõ ràng
        if side == 'xe':
            while tr.rseq[0x01] != 0:
                tr.input_packet((0x01,))
        while tr.rseq[0x02] != 0:
            tr.input_packet((0x02, 0x08) if side == 'xe' else RIDS)
        tr.cseq[3] = 1
    if opt.get('tmo_reset'):
        tr.rec(5, tr.t)                          # TMO ngay trước RST: reset thư viện, không phải yêu cầu
        tr.t += 100
    tr.rec(4, tr.t)
    tr.t += 200_000
    tr.reset_seqs()
    # TS-19 D18: s4_pin = 'prod_last' (bật report rồi mới hỏi product ID) / 'no_prod' (không hỏi product ID)
    tr.boot_sequence(prod_req=opt.get('s4_pin') != 'no_prod', prod_last=opt.get('s4_pin') == 'prod_last')
    tr.mark(4, 0)
    tr.run_reports(4e6)
    if not opt.get('no_host_reset'):
        tr.mark(12)
        tr.write(1, b'\x01')
        if tr.real():
            for rid in (0x08, 0x01, 0x02):               # TS-17 D15: còn 3 gói FC rồi mới khởi động lại
                tr.chip(2, bytes([0xFC, rid]) + bytes(15))
        tr.t += 50_000
        tr.reset_seqs()
        tr.boot_sequence(prod_last=opt.get('s4_host') == 'prod_last')
        tr.mark(7, 0)
    tr.run_reports(4e6)
    tr.end('S4')
    # S5: đọc trễ 20 ms, ghi lúc rảnh, ghi lúc có gói chờ
    tr.begin('S5')
    tr.mark(1, 5)
    tr.run_reports(2e6)
    tr.mark(5, 20)
    tr.run_reports(5e6, delayed_n=50)
    for it in range(5):
        tr.input_packet((0x02, 0x08) if side == 'xe' else RIDS)
        tr.t += 1000
        hold_fail = opt.get('wr_hold_fail')                          # R2-3: mọi mốc ghi b = 0xFFFF
        no_idle = opt.get('no_idle_write')                           # R3-1: xe không có ca ghi lúc rảnh
        tr.mark(8, 0xFFFF if (hold_fail or no_idle) else 0)           # rảnh: không INT sau lần đọc cuối
        fd = bytes([0xFD, 0x02, 0, 0, 0]) + struct.pack('<I', P) + bytes(8)
        fc2 = bytes([0xFC, 0x02]) + (b'' if opt.get('fc_short') else bytes(15))
        if not (hold_fail or no_idle):
            tr.write(2, fd)
            if it == 0 and opt.get('idle_pend'):
                # R4-1: mốc MK_WRITE_IDLE nhưng lúc ghi chip có gói chờ (cạnh INT + INT_LOW, gói chờ giao trước
                # 0xFC) → trạng thái chứng minh 'có gói chờ' (TS-12), không phải 'rảnh'
                tr.input_packet((0x02, 0x08) if side == 'xe' else RIDS)
            if not tr.real():                            # TS-17 D13: chip thật không trả FC khi không đổi gì
                tr.chip(2, fc2)
            tr.mark(13, 1)
        tr.run_reports(300_000)
        if opt.get('pend_empty_int'):                                 # S6T7-02: cạnh INT là INT rỗng (D3)
            tr.t += 10_500
        else:
            tr.input_packet((0x02, 0x08) if side == 'xe' else RIDS)
            tr.t += 2000                                              # INT có gói: cách cạnh trước ≈ 2 100 µs
        tr.rec(1, tr.t)                                               # chip có gói chờ: INT chưa phục vụ
        tr.mark(9, 0xFFFF if hold_fail else 0)
        if not hold_fail:
            tr.write(2, fd, need_int=False)
            if tr.real():
                tr.lose((0x02, 0x08))                                    # TS-17 D12: gói chờ mất, D13: không FC
            elif not opt.get('pend_drop'):
                tr.input_packet((0x02, 0x08) if side == 'xe' else RIDS)  # gói chờ vẫn giao, thứ tự liền
                tr.chip(2, fc2)                                          # S6T7-02: bỏ cả hai = gói chờ mất
            tr.mark(13, 0xFFFE if opt.get('wr_timeout') else 1)          # S6T7-16: tác vụ ghi hết hạn
        tr.run_reports(300_000)
    tr.run_reports(2e6)
    tr.end('S5')
    L.append('TRACE DONE')
    meta = dict(board=t7.BOARD[side], cold_boot=cold, expect_env=env, trace_format='v2',
                ready_fw='abc123def456', firmware_bin_sha256='bin' + '0' * 60,
                firmware_bin_elf_sha256=ELF, firmware_bin_matches_ready=True, reset='none',
                car_stationary=True if side == 'xe' else None)       # S6T7-14 vòng 4: xe đứng yên
    if side == 'ban':
        meta.update(h7_firmware='h7abc123', pi_mono_ns_ready=0, pi_mono_ns_done=10**15,
                    frames_sha256=None, host_uptime_ms=1000)
    return L, meta


def write_run(d, lines, meta, frames=False):
    os.makedirs(d, exist_ok=True)
    raw = os.path.join(d, 'raw.txt')
    with open(raw, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write('\n'.join(lines) + '\n')
    meta = dict(meta)
    meta['raw_sha256'] = t7.sha256_file(raw)
    if frames:
        fp = os.path.join(d, 'frames.npz')
        open(fp, 'wb').close()
        meta['frames_sha256'] = t7.sha256_file(fp)                      # collector băm file nó ghi (S6T7-06)
    with open(os.path.join(d, 'meta.yaml'), 'w', encoding='utf-8') as fh:
        for k, v in meta.items():
            fh.write(f'{k}: {json.dumps(v)}\n')
    return d


def cold_of(env, j):
    """3 lần khởi động nguội mỗi phía (F10): lượt 0 của imu_trace_20, lượt 0 và 1 của imu_trace_100."""
    return j == 0 or (env == 'imu_trace_100' and j == 1)


@pytest.fixture(scope='module')
def base(tmp_path_factory):
    """3 lượt imu_trace_20 + 3 lượt imu_trace_100 mỗi phía."""
    root = tmp_path_factory.mktemp('t7')
    out = {}
    for side in t7.SIDES:
        for env in t7.ENVS:
            for j in range(3):
                lines, meta = make_run(side, env, cold=cold_of(env, j), j=j)
                out[(side, env, j)] = (lines, meta)
    return root, out


def build_dirs(tmp_path, base, change=None):
    """Thư mục lượt; change(side, env, j) → (lines, meta) thay cho lượt đó (None = giữ)."""
    _, runs = base
    dirs = {'xe': [], 'ban': []}
    for (side, env, j), (lines, meta) in runs.items():
        if change:
            new = change(side, env, j)
            if new is not None:
                lines, meta = new
        dirs[side].append(write_run(str(tmp_path / f'{side}_{env}_{j}'), lines, meta, frames=side == 'ban'))
    return dirs


@pytest.fixture
def f3_ok(monkeypatch):
    """F3 phía bàn qua frames.npz thật có test riêng (test_f3_bench_*); ở đây nguồn coi như khớp."""
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='t4'),
                                                      problems=[], t_send_ns=[0, 10**15]))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0, first_differ=None, zero_axes_bad=0)))
    monkeypatch.setattr(t7, 'epoch_offset', lambda A, src: (0, ''))


def run_cli(tmp_path, dirs, capsys, extra=None, cost=True):
    """cost=True (mặc định): ghi file hiệu chuẩn chi phí ghi vết 0 (with_us == without_us = chu kỳ env)
    và truyền --trace-cost (S6T7-15)."""
    if cost:
        tc = tmp_path / 'trace_cost.json'
        tc.write_text(json.dumps({'imu_trace_20': {'with_us': 50000, 'without_us': 50000},
                                  'imu_trace_100': {'with_us': 10000, 'without_us': 10000}}),
                      encoding='utf-8')
        extra = ['--trace-cost', str(tc)] + list(extra or [])
    code = t7.main(['--xe', *dirs['xe'], '--ban', *dirs['ban'], '--out', str(tmp_path / 'out'),
                    *(extra or [])])
    cap = capsys.readouterr()
    text = cap.out + cap.err
    summ = None
    p = tmp_path / 'out' / 'T7_summary.json'
    if p.exists():
        summ = json.loads(p.read_text(encoding='utf-8'))
    return code, text, summ


def test_matching_pair_passes(tmp_path, base, f3_ok, capsys):
    assert t7.RATE_PPM == RATE_PPM
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys)
    assert code == 0, text
    assert text.strip().splitlines()[-1] == '#ket_qua,ma=0'
    for f in ('T7_kiem.csv', 'T7_chu_ky_b.csv', 'T7_init_ms.csv', 'streams_check.csv', 'T7_kich_ban.csv'):
        assert (tmp_path / 'out' / f).read_text(encoding='utf-8').startswith('idx,')
    rows = (tmp_path / 'out' / 'T7_chu_ky_b.csv').read_text(encoding='utf-8')
    assert 'ban' in rows and 'dat' in rows


def test_declared_differences_do_not_fail(tmp_path, base, f3_ok, capsys):
    # product ID (D1, D10: một gói ở bàn, bốn gói ở xe), accuracy (D2), TLV thêm (D8), nội dung 0xFC (D11),
    # accel xe theo số khai báo (D4), INT rỗng 10 ms ở bàn (D3) đều có trong cặp vết mặc định
    _, runs = base
    car, bench = runs[('xe', 'imu_trace_20', 0)][0], runs[('ban', 'imu_trace_20', 0)][0]
    assert any('F8' in l and l.startswith('B,') for l in bench) and any(',4,3,2' in l or 'F80403' in l for l in car)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys)
    assert code == 0, text


def test_seq_jump_not_at_reset_fails(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 1:
            return make_run(side, env, dict(jump=('S3', 30)), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1 and text.strip().endswith('#ket_qua,ma=1')
    assert s['scenarios']['S3']['ma'] == 1 and any('F4' in x for x in s['scenarios']['S3']['khong_dat'])
    assert not s['scenarios']['S1']['khong_dat']


def test_zero_at_reset_where_chip_does_not_fails(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'xe':
            return make_run(side, env, dict(zero_at_reset=False), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    s4 = s['scenarios']['S4']
    assert s4['ma'] == 1 and any('F4_F5_tai_reset' in x and 've_0' in x and 'tiep' in x
                                for x in s4['khong_dat'])


def test_undeclared_difference_report_length_fails(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'ban':
            return make_run(side, env, dict(gyro_len=12), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F2_advertisement' in x for x in s['scenarios']['S1']['khong_dat'])


def test_missing_host_reset_is_not_measurable(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 2:
            return make_run(side, env, dict(no_host_reset=True), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3 and text.strip().endswith('#ket_qua,ma=3,ly_do=khong_du_dieu_kien')
    assert s['scenarios']['S4']['ma'] == 3 and any('reset_lenh_host' in x for x in s['scenarios']['S4']['chua_du'])


def test_mean_period_off_0_7_percent_fails(tmp_path, base, f3_ok, capsys):
    # 100 Hz: bất định đầu mút nhỏ (u ≈ 0,03 %) nên lệch 0,7 % chắc chắn ngoài ±0,6 %
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_100' and j == 0:
            return make_run(side, env, dict(period_err=0.007), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F8_gyro' in x for x in s['scenarios']['S2']['khong_dat'])
    rows = (tmp_path / 'out' / 'T7_chu_ky_b.csv').read_text(encoding='utf-8')
    assert '0.7' in rows and 'khong_dat' in rows


def test_mean_period_off_0_3_percent_passes(tmp_path, base, f3_ok, capsys):
    # lệch −0,3 % so chu kỳ đặt: vòng 4 D4 bàn so −0,224 % khai báo trong bất định F8 → vẫn đạt
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(period_err=-0.003), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text


def test_cut_trace_is_lost_data(tmp_path, base, f3_ok, capsys):
    # READY có, vết dừng giữa S4: mất dữ liệu đo → 1 (không phải lỗi đầu vào)
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 1:
            lines, meta = base[1][(side, env, j)]
            cut = next(k for k, l in enumerate(lines) if l.startswith('TRACE BEGIN phase=S4')) + 500
            return lines[:cut] + [lines[cut][:9]], meta
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('mat_du_lieu' in x for x in s['scenarios']['S4']['khong_dat'])
    assert any('mat_du_lieu' in x for x in s['scenarios']['S1']['khong_dat'])


def test_not_a_trace_is_input_error(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_100' and j == 0:
            return ['boot junk only', 'ets Jun  8 2016'], base[1][(side, env, j)][1]
    code, text, _ = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 2 and '#ket_qua' not in text


def test_wrong_side_and_fourth_run_are_input_errors(tmp_path, base, f3_ok, capsys):
    dirs = build_dirs(tmp_path, base)
    code, text, _ = run_cli(tmp_path, dict(xe=dirs['xe'], ban=dirs['ban'] + [dirs['xe'][0]]), capsys)
    assert code == 2                                                     # meta board car ở phía bàn
    extra = write_run(str(tmp_path / 'ban_extra'), *make_run('ban', 'imu_trace_20', j=7), frames=True)
    code, text, _ = run_cli(tmp_path, dict(xe=dirs['xe'], ban=dirs['ban'] + [extra]), capsys)
    assert code == 2                                                     # N định trước = 3


def test_firmware_differs_is_input_error(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            lines, meta = base[1][(side, env, j)]
            return [l.replace('fw=abc123def456', 'fw=0000aaaa1111') for l in lines], meta
    code, text, _ = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 2


def test_no_cold_boot_is_not_measurable(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'xe' and env == 'imu_trace_100':
            return lines, dict(meta, cold_boot=False)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('khoi_tao_tu_bat_nguon' in x for x in s['scenarios']['S2']['chua_du'])


def test_f3_bad_on_bench_fails_scenario(tmp_path, base, monkeypatch, capsys):
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='t4'),
                                                      problems=[], t_send_ns=[0, 10**15]))
    monkeypatch.setattr(t7, 'epoch_offset', lambda A, src: (0, ''))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=3 if ph == 'S2' else 0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0,
        first_differ=None, zero_axes_bad=0)))
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys)
    assert code == 1 and s['scenarios']['S2']['ma'] == 1 and not s['scenarios']['S1']['khong_dat']


def test_bench_without_frames_or_t4_profile_is_not_concluded(tmp_path, base, monkeypatch, capsys):
    dirs = build_dirs(tmp_path, base)
    os.remove(os.path.join(dirs['ban'][0], 'frames.npz'))
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='static'),
                                                      problems=[], t_send_ns=[0, 10**15]))
    monkeypatch.setattr(t7, 'epoch_offset', lambda A, src: (0, ''))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0, first_differ=None, zero_axes_bad=0)))
    code, text, s = run_cli(tmp_path, dirs, capsys)
    assert code == 3
    assert any('F3_ho_so' in x for x in s['scenarios']['S1']['chua_du'] + s['scenarios']['S2']['chua_du'])


# ── F3 phía bàn qua frames.npz thật (bộ giải mã S06) ──

def _bench_frames(tmp_path):
    from test_s06_frames_decode import build
    import numpy as np
    import t4_imu_profile as prof
    t, mosi, miso, seqs = build(n=30_500, imu_fn=lambda k: prof.sample(k / 1000.0))
    man = dict(step_first=0, step_last=len(t) - 1, steps=len(t), period_us=1000, max_steps=len(t),
               stop_reason='max_steps', imu_source='t4', imu_profile='t4', imu_static=None)
    p = tmp_path / 'frames.npz'
    np.savez(p, t_send_ns=t, mosi=mosi, miso=miso, manifest=json.dumps(man))
    return str(p), mosi, seqs


def _bench_trace_from_frames(mosi, nrep, gyro_scale=1.0, swap_xy_accel=False, rv_zero=False,
                             gx_nonzero=False, qi_raw=0):
    """Một kịch bản S2 phía bàn: report thứ n của mỗi loại dựng từ frame 30 + 10 n − 3 (build()),
    mã hóa Q8/Q9/Q14 như bno_emu.c build_report (gx = gy = 0, quaternion (0, 0, sin ψ/2, cos ψ/2)).
    gx_nonzero: gyro raw x = 50 ở n == 0; qi_raw: quaternion raw i ở n == 0 (TS-11)."""
    from protocol import decode_imu
    tr = Trace('ban', 10000, {})
    tr.cur_period = 10000
    lines = tr.lines
    lines.append('TRACE READY v2 period_us=10000 alt_us=50000 boot_s=65 cap=4096 pool=49152 fw=a dirty=0 '
                 f'env=imu_trace_100 rst=1 up_ms=1 elf={ELF} start=go')
    tr.begin('S2')
    tr.mark(1, 2)
    tr.rec(4, tr.t)
    tr.chip(0, advert(LEN))
    tr.chip(1, b'\x01')
    for n in range(nrep):
        gz, ax, ay, az, yaw = decode_imu(bytes(mosi[30 + 10 * n - 3]))[:5]
        if swap_xy_accel:
            ax, ay = ay, ax
        acc = tuple(round(v * 256) for v in (ax, ay, az))
        gyr = (50 if gx_nonzero and n == 0 else 0, 0, round(gz * gyro_scale * 512))
        q = (qi_raw if n == 0 else 0, 0,
             round(math.sin(yaw / 2) * 16384), round(math.cos(yaw / 2) * 16384))
        if rv_zero and n == 0:
            q = (0, 0, 0, 0)                                             # frame yaw ≈ 0: kỳ vọng (0,0,0,1)
        pl = b'\xFB' + bytes(4)
        for rid, raw in ((1, acc), (2, gyr), (8, q)):
            pl += bytes([rid, n % 256, 3, 0]) + struct.pack('<' + 'h' * len(raw), *raw)
        tr.chip(3, pl)
        tr.t += 9800
    tr.end('S2')
    lines.append('TRACE DONE')
    return lines


def _f3(tmp_path, **kw):
    path, mosi, seqs = _bench_frames(tmp_path)
    nrep = min(seqs) - 2
    meta = dict(board='hil', cold_boot=False, expect_env='imu_trace_100', trace_format='v2',
                ready_fw='a', firmware_bin_sha256='bin' + '0' * 60, firmware_bin_matches_ready=True,
                firmware_bin_elf_sha256=ELF, reset='none', h7_firmware='h7abc123', pi_mono_ns_ready=0,
                pi_mono_ns_done=10**15, frames_sha256=None)
    d = write_run(str(tmp_path / 'b'), _bench_trace_from_frames(mosi, nrep, **kw), meta)
    run = t7.Run(d, 'ban')
    run.phase_names = ('S2',)
    A = t7.Analysis(run)
    src = t7.h7_source(path)
    off, note = t7.epoch_offset(A, src)
    rows, s = t7.f3_bench(A, 'S2', src, off)
    return rows, s, nrep, (off, note), src


def test_f3_bench_matches_source_frames(tmp_path):
    rows, s, nrep, (off, note), src = _f3(tmp_path)
    assert not src['problems'], src['problems']
    assert off == 0 and note == '' and s['unmatched'] == 0 and s['bad'] == 0, s
    assert not s['coverage_missing'] and s['frames_differ'] == 0


def test_f3_bench_gyro_scale_error_fails(tmp_path):
    rows, s, nrep, _, _ = _f3(tmp_path, gyro_scale=2.0)
    bad = [r for r in rows if not r['ok']]
    assert s['bad'] > 0 and all(r['report'] == 'gyro' for r in bad)


def test_f3_bench_axis_swap_fails(tmp_path):
    rows, s, _, _, _ = _f3(tmp_path, swap_xy_accel=True)
    assert any(not r['ok'] and r['report'] == 'accel' for r in rows)


# ── test mới vòng 1 (mỗi Sol ID một test; mọi test phải sai trên bản head) ──

def test_s6t7_01_ts11_truc_khong_mang_kiem_bang_0(tmp_path, base, f3_ok, capsys):
    # (a) cặp chuẩn (có cost): không còn hàng chờ THESIS; F3_truc_khong_mang 'dat' ở mọi kịch bản có F3
    # bàn; gioi_han có TS-11. (b) gx ≠ 0 → zero_axes_bad ≥ 1 trong tóm tắt f3_bench
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys)
    assert 'cho_thesis' not in s or not s['cho_thesis']
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    rows = [r for r in kiem if r['field'] == 'F3_truc_khong_mang']
    assert {r['scenario'] for r in rows} == {'S1', 'S2', 'S3', 'S4', 'S5'}
    assert all(r['status'] == 'dat' for r in rows)
    assert any('TS-11' in g for g in s['gioi_han'])


def test_s6t7_01_ts11_gx_khac_0_bi_bat(tmp_path):
    # (b) gyro x ≠ 0 trên bàn (frame không mang gx, phải bằng 0) → zero_axes_bad ≥ 1 trong tóm tắt f3_bench
    _, s3, _, _, _ = _f3(tmp_path, gx_nonzero=True)
    assert s3['zero_axes_bad'] >= 1
    (tmp_path / 'ok').mkdir()
    _, s0, _, _, _ = _f3(tmp_path / 'ok')
    assert s0['zero_axes_bad'] == 0


def test_s6t7_02_fc_hai_byte_la_loi(tmp_path, base, f3_ok, capsys):
    # phản hồi 0xFC 02 chỉ 2 byte (thiếu theo advertisement) → F7_tra_loi không đạt
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(fc_short=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F7_tra_loi' in x for x in s['scenarios']['S5']['khong_dat'])


def test_s6t7_02_ts12_xe_ranh_la_gioi_han(tmp_path, base, f3_ok, capsys):
    # chip thật không có ca ghi lúc rảnh (TS-12): xe chỉ cần 'có gói chờ' → kich_thich đạt,
    # không có hàng F7_trang_thai_*
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys)
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    xe_s5 = [r for r in kiem if r['scenario'] == 'S5' and r['side'] == 'xe' and r['field'] == 'kich_thich']
    assert xe_s5 and all(r['status'] == 'dat' for r in xe_s5), xe_s5
    assert not any('F7_trang_thai' in r['field'] for r in kiem)
    assert any('TS-12' in g for g in s['gioi_han'])


def test_s6t7_16_write_done_het_han(tmp_path, base, f3_ok, capsys):
    # WRITE_DONE = 0xFFFE (tác vụ ghi hết hạn, S6T7-16): không tính lần ghi → thiếu kích thích 'có gói chờ'
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20':
            return make_run(side, env, dict(wr_timeout=True), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('ghi_luc_co_goi_cho' in x for x in s['scenarios']['S5']['chua_du'])
    assert 'hết hạn' in text or 'hết hạn' in (tmp_path / 'out' / 'T7_kiem.csv').read_text(encoding='utf-8')


def test_s6t7_03_rst_sau_tmo_khong_la_pin_reset(tmp_path, base, f3_ok, capsys):
    # RST ngay sau TMO = reset thư viện: không tính reset_chan_RST yêu cầu → kịch bản S4 không đủ điều kiện
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(tmo_reset=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('reset_chan_RST' in x for x in s['scenarios']['S4']['chua_du'])


def test_s6t7_04_thoi_luong_60s(tmp_path, base, f3_ok, capsys):
    # mọi lượt bàn ngắn hơn 60 s → kích thích thoi_luong_60s không có trên bất kỳ lượt nào
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20':
            return make_run(side, env, dict(boot_s=30.0), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('thoi_luong_60s' in x for x in s['scenarios']['S1']['chua_du'])


def test_s6t7_05_f1_order_matters(tmp_path, base, f3_ok, capsys):
    # đổi thứ tự hai ghi Set Feature trên bàn: chữ ký có thứ tự khác xe → không đạt
    def ch(side, env, j):
        if side == 'ban':
            return make_run(side, env, dict(swap_fd=True), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F1_chuoi_kenh_0_2' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_06_frames_binding(tmp_path, base, monkeypatch, capsys):
    # frames.npz không phủ lượt [ready, done] → F3_rang_buoc_luot không đạt; ngoài hẳn → lỗi đầu vào
    dirs = build_dirs(tmp_path, base)
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='t4'),
                                                      problems=[], t_send_ns=[100, 5 * 10**14]))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0, first_differ=None, zero_axes_bad=0)))
    monkeypatch.setattr(t7, 'epoch_offset', lambda A, src: (0, ''))
    code, text, s = run_cli(tmp_path, dirs, capsys)
    assert code == 1 and any('F3_rang_buoc_luot' in x for x in s['scenarios']['S1']['khong_dat'])
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='t4'),
                                                      problems=[], t_send_ns=[2 * 10**15, 3 * 10**15]))
    code, text, _ = run_cli(tmp_path, dirs, capsys)
    assert code == 2 and 'không thuộc lượt' in text


def test_s6t7_07_game_rv_khong_quaternion(tmp_path):
    rows, s, _, _, _ = _f3(tmp_path, rv_zero=True)
    assert any(not r['ok'] and r['report'] == 'game_rv' for r in rows)


def test_s6t7_08_set_us_from_fd_write(tmp_path, base, f3_ok, capsys):
    # ghi FD đặt 0,995·P còn READY period_us = P; bàn chạy theo lệnh FD × (1 + RATE_PPM·1e-6) (D4 TS-13):
    # sai số đo theo interval của ghi FD (−0,224 %), không theo READY (sẽ là −0,72 %)
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(fd_period=49750,
                                            period_err=0.995 * (1 + RATE_PPM * 1e-6) - 1.0), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    rows = list(csv.DictReader(open(tmp_path / 'out' / 'T7_chu_ky_b.csv', encoding='utf-8')))
    r = next(x for x in rows if x['side'] == 'ban' and x['run'].endswith('ban_imu_trace_20_0')
             and x['scenario'] == 'S1' and x['report'] == 'accel')
    assert r['set_us'] == '49750' and abs(float(r['err_pct']) + 0.224) < 0.01 and r['verdict'] == 'dat', r
    assert not s['scenarios']['S1']['khong_dat']


def test_s6t7_09_s3_khoang_cu_sau_khoang_moi(tmp_path, base, f3_ok, capsys):
    # đổi 50→10 ms có một khoảng ~chu kỳ cũ sau khoảng mới đầu → sai thứ tự S3
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_gap=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('S3_thu_tu' in x for x in s['scenarios']['S3']['khong_dat'])


def test_s6t7_10_d3_int_rong_nhanh_hon_khai_bao(tmp_path, base, f3_ok, capsys):
    # INT rỗng bàn nhanh hơn tick 10 ms khai báo → khác khai báo không khai báo → không đạt
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(idle_us=9000), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('D3_INT_rong' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_11_stat_thieu_truong_la_mat_du_lieu(tmp_path, base, f3_ok, capsys):
    # STAT thiếu trường out_err (bản ghi đủ): bản head không kiểm → sạch; bản mới → mất dữ liệu
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            lines, meta = base[1][(side, env, j)]
            lines = [l.replace(' out_err=0', '') if l.startswith('TRACE STAT') else l for l in lines]
            return lines, meta
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1 and any('mat_du_lieu' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_12_cung_ten_khac_thu_muc(tmp_path, base, f3_ok, capsys):
    # hai lượt xe cùng basename trial_* khác thư mục cha: mất dữ liệu của 100 Hz không sang lượt 20 Hz
    _, runs = base
    dirs = {'xe': [], 'ban': []}
    for (side, env, j), (lines, meta) in runs.items():
        sub = '20hz' if env == 'imu_trace_20' else '100hz'
        d = write_run(str(tmp_path / side / sub / f'trial_{j}'), lines, meta, frames=side == 'ban')
        dirs[side].append(d)
    lines, meta = runs[('xe', 'imu_trace_100', 0)]
    write_run(dirs['xe'][3], lines[:-1], meta)                     # bỏ TRACE DONE → mất dữ liệu
    code, text, s = run_cli(tmp_path, dirs, capsys)
    assert code == 1
    assert not any('mat_du_lieu' in x for x in s['scenarios']['S1']['khong_dat'])
    assert any('mat_du_lieu' in x for x in s['scenarios']['S2']['khong_dat'])


def test_s6t7_13_cold_boot_can_rst_none(tmp_path, base, f3_ok, capsys):
    # cold_boot trong meta nhưng reset=gpio27 → không tính nguội → F10 thiếu lượt nguội phía xe
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'xe':
            return lines, dict(meta, reset='gpio27')
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('nguội' in x for x in s['f10_note'])
    assert any('khoi_tao_tu_bat_nguon' in x for x in s['scenarios']['S1']['chua_du'])


def test_s6t7_14_xe_vi_pham_luat_la_khong_dat(tmp_path, base, f3_ok, capsys):
    # xe nhảy số thứ tự kênh ngoài reset: chip thật vi phạm luật bắt buộc (Z13) → không đạt, không phải mã 3
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(jump=('S3', 30)), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('Z13' in x for x in s['scenarios']['S3']['khong_dat'])


def test_s6t7_15_trace_cost_file(tmp_path, base, f3_ok, capsys):
    tc = tmp_path / 'cost.json'
    tc.write_text(json.dumps({'imu_trace_20': {'with_us': 51000, 'without_us': 50000},
                              'imu_trace_100': {'with_us': 10100, 'without_us': 10000}}),
                  encoding='utf-8')
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys,
                            extra=['--trace-cost', str(tc)])
    assert s['trace_cost']['imu_trace_20']['with_us'] == 51000
    rows = (tmp_path / 'out' / 'T7_chu_ky_b.csv').read_text(encoding='utf-8')
    assert 'chưa có hiệu chuẩn' not in rows


def test_s6t7_18_meta_thieu_truong_bat_buoc(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'ban' and j == 0:
            meta = dict(meta)
            meta.pop('trace_format')
            return lines, meta
    code, text, _ = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 2 and 'trace_format' in text


def test_s6t7_20_doc_tre_ngan_hon_mark(tmp_path, base, f3_ok, capsys):
    # đọc trễ chỉ 15 ms < mốc MK_HOST_DELAY 20 ms → kích thích doc_tre không đủ
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(delay_us=15000), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('doc_tre' in x for x in s['scenarios']['S5']['chua_du'])


# ── test vòng 2 (phản ví dụ Sol trong tra_loi.md; head-fail không bắt buộc) ──

def test_s6t7_06_neo_epoch_cung_khoa_khac_khung():
    # cùng khóa (loại, n) ở epoch 4 và 5 của nguồn H7; epoch 4 nằm TRƯỚC khung lượt [pi_us], epoch 5
    # trong khung; report vết ở epoch 1 → neo phải cho 1 → 5 (thuật toán max-match cũ sẽ chọn 4)
    A = types.SimpleNamespace(reports=[dict(epoch=1, t=t) for t in range(0, 100, 10)])
    reps = {}
    for n in range(8):
        reps[(4, 'accel', n)] = dict(epoch=4, kind='accel', n=n, t_pi_us=100 + n)
        reps[(5, 'accel', n)] = dict(epoch=5, kind='accel', n=n, t_pi_us=5_000 + n)
    src = dict(reports=reps, pi_us=(4_000.0, 9_000.0))
    off, note = t7.epoch_offset(A, src)
    assert off == -4 and note == ''
    assert src['reports'][(1 - off, 'accel', 3)] is reps[(5, 'accel', 3)]


def test_s6t7_14_xe_khac_chu_ky_va_ban_khac_het(tmp_path, base, f3_ok, capsys):
    # ba lượt xe ba chữ ký F1 khác nhau và bàn khác cả ba → không đạt (không phải mã 3)
    def ch(side, env, j):
        if side == 'xe':
            return make_run(side, env, {0: dict(swap_fd=True), 1: dict(no_prod=True)}.get(j, {}),
                            cold=cold_of(env, j), j=j)
        return make_run(side, env, dict(swap_fd=True, no_prod=True), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F1_chuoi_kenh_0_2' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_03_255_ve_0_qua_reset_la_mo_ho(tmp_path, base, f3_ok, capsys):
    # cặp 255→0 qua reset xác nhận không phân biệt được 'về 0' với 'đi tiếp' → không đủ điều kiện
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(ff_reset=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    rows = [x for x in s['scenarios']['S4']['chua_du'] if 'F4_F5_tai_reset' in x]
    assert any('không phân biệt' in x for x in rows), s['scenarios']['S4']


def test_s6t7_03_reset_khong_xac_nhan_van_vi_pham(tmp_path, base, f3_ok, capsys):
    # reset host KHÔNG xác nhận đứng trước reset pin xác nhận: seq về 0 ngay sau lệnh reset không
    # được ngoại lệ → F4/F5 không đạt; hành vi qua reset pin vẫn phải gán đúng sự kiện 'pin' (không
    # nhầm sang sự kiện host chưa xác nhận đứng trước nó — lỗi chỉ số reset cũ)
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(unconf_reset=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    kd = s['scenarios']['S4']['khong_dat']
    assert any(' F4:' in x or ' F5:' in x for x in kd), kd
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    pin = [r for r in kiem if r['field'].startswith("F4_F5_tai_reset ('pin', 0")]
    assert pin and all(r['status'] == 'dat' for r in pin), pin


def test_s6t7_11_bo_ghi_dau_va_stat_cut_la_mat_du_lieu(tmp_path, base, f3_ok, capsys):
    # bỏ bản ghi R,0 của S1 và cắt dòng STAT S1 ngay sau 'first=… last=…' → mất dữ liệu (phản ví dụ)
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            lines, meta = base[1][(side, env, j)]
            lines = [l for l in lines if not l.startswith('R,0,')]
            lines = [l.split(' n=')[0] if l.startswith('TRACE STAT phase=S1 ') else l for l in lines]
            return lines, meta
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1 and any('mat_du_lieu' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_15_chi_phi_ghi_vet_cong_vao_bat_dinh(tmp_path, base, f3_ok, capsys):
    # cost 2 % cho imu_trace_20: u_pct của F8 S1 phải cộng thêm ~2 → hàng F8 không còn 'dat';
    # file thiếu một env → lỗi đầu vào (cả hai env bắt buộc khi có file)
    tc = tmp_path / 'cost.json'
    tc.write_text(json.dumps({'imu_trace_20': {'with_us': 51000, 'without_us': 50000},
                              'imu_trace_100': {'with_us': 10000, 'without_us': 10000}}),
                  encoding='utf-8')
    dirs = build_dirs(tmp_path, base)
    code, text, s = run_cli(tmp_path, dirs, capsys, extra=['--trace-cost', str(tc)])
    assert code == 3
    rows = list(csv.DictReader(open(tmp_path / 'out' / 'T7_chu_ky_b.csv', encoding='utf-8')))
    s1 = [r for r in rows if r['side'] == 'ban' and r['scenario'] == 'S1']
    assert s1 and all(r['verdict'] != 'dat' and float(r['u_pct']) >= 2.0 for r in s1), s1
    tc.write_text(json.dumps({'imu_trace_20': {'with_us': 51000, 'without_us': 50000}}), encoding='utf-8')
    code, text, _ = run_cli(tmp_path, dirs, capsys, extra=['--trace-cost', str(tc)])
    assert code == 2


class _StubA:
    """Analysis tối thiểu cho period_b: trans / reports / writes / marks."""

    def __init__(self, trans, reports, writes, marks):
        self.trans, self.reports, self.writes = trans, reports, writes
        self._marks = marks

    def phase_marks(self, ph, code=None):
        return [m for m in self._marks if code is None or m['a'] == code]


def test_s6t7_15_can_bat_dinh_tu_end_doc_truoc():
    # u = (w0 + w1)/span với w = t(report) − END(lần đọc chan-3 có dữ liệu trước): kiểm công thức cận
    # đầu đo từ END (t + a) của lần đọc trước, không phải từ CS hay INT
    fd = bytes([0xFD, 0x01, 0, 0, 0]) + struct.pack('<I', 50000) + bytes(8)
    wr = dict(k=1, t=10, phase='S1', chan=2, payload=fd, flags=1, fail=False)
    tr = [dict(k=5, type=2, phase='S1', t=100, a=60, b=40, d=[0, 0, 3, 0], flags=1),
          dict(k=10, type=2, phase='S1', t=1000, a=60, b=40, d=[0, 0, 3, 0], flags=1),
          dict(k=20, type=2, phase='S1', t=60_001_000, a=80, b=40, d=[0, 0, 3, 0], flags=1)]
    reps = [dict(k=10, t=1000, phase='S1', kind='accel'),
            dict(k=20, t=60_001_000, phase='S1', kind='accel')]
    A = _StubA(tr, reps, [wr], [dict(k=0, a=t7.MK_INIT_DONE)])
    # w0 = 1000 − (100 + 60) = 840; w1 = 60 001 000 − (1000 + 60) = 59 999 940; span = 60 000 000
    row = next(r for r in t7.period_b(None, A, 'S1') if r['report'] == 'accel')
    assert row['u_pct'] == pytest.approx((840 + 59_999_940) / 60_000_000 * 100, abs=1e-3)
    row = next(r for r in t7.period_b(None, A, 'S1', cost=0.02) if r['report'] == 'accel')
    assert row['u_pct'] == pytest.approx((840 + 59_999_940) / 60_000_000 * 100 + 2.0, abs=1e-3)


def test_s6t7_02_goi_cho_khong_bao_gio_duoc_giao(tmp_path, base, f3_ok, capsys):
    # phản ví dụ Sol: gói chờ được báo bằng INT trước lần ghi PEND nhưng không bao giờ được giao
    # (bỏ cả gói input lẫn phản hồi 0xFC sau lần ghi) → F7 không được đạt
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(pend_drop=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F7_tra_loi' in x for x in s['scenarios']['S5']['khong_dat']), s['scenarios']['S5']


def test_s6t7_10_accel_xe_64hz_khong_dat(tmp_path, base, f3_ok, capsys):
    # accel xe ~64 Hz khi đặt 20 Hz (pa = 50 000/3,2 = 15 625 µs) → khác số khai báo D4 (TS-13) → không đạt
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(accel_div=3.2), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('D4_accel_xe' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_10_d3_int_rong_thua_hon_khai_bao(tmp_path, base, f3_ok, capsys):
    # S1 bàn không còn lần đọc rỗng nào (idle_us 100 ms > nhịp INT rỗng) → khóa D3 bị vi phạm
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(idle_us=100000), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('D3_INT_rong' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_10_d9_ban_tach_goi(tmp_path, base, f3_ok, capsys):
    # bàn gửi accel riêng một gói (gyro + game RV một gói) → khác khai báo D9 → không đạt
    def ch(side, env, j):
        if side == 'ban':
            return make_run(side, env, dict(split_pkt=True), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('D9_gom_goi' in x for x in s['scenarios']['S1']['khong_dat'])


def test_parse_marks_bad_lines_and_v1():
    p = t7.parse_raw(['TRACE READY v1 period_us=10000 alt_us=50000 boot_s=20 cap=8874',
                      'TRACE BEGIN phase=S2 cap=8874 n=2 lost=0 pool_used=0 rec_bytes=24',
                      'R,0,4,100,0,0,0,', 'R,1,2,200,50,19,5,13000300FB04000000010003', 'R,2,2,30',
                      'TRACE END phase=S2', 'TRACE DONE'])
    assert p['version'] == 1 and p['bad_lines'] == 1 and len(p['phases']['S2']['records']) == 2


# ── test mới vòng 3 (TS-11…TS-14, R2-1…R2-4; mọi test phải sai trên bản head) ──

def test_s6t7_03_d7_ca_hai_di_tiep_la_khong_dat(tmp_path, base, f3_ok, capsys):
    # D7: bộ giả lập phải về 0 tại reset — cả hai phía 'đi tiếp' vẫn là không đạt (không phải 'khớp nhau')
    def ch(side, env, j):
        return make_run(side, env, dict(zero_at_reset=False), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F4_F5_tai_reset' in x for x in s['scenarios']['S4']['khong_dat'])


@pytest.mark.parametrize('opt', [dict(boot_pause=True), dict(boot_s=30.0)])
def test_s6t7_04_vet_xe_ngung_giua_chung(tmp_path, base, f3_ok, capsys, opt):
    # vết xe ngừng 20 s giữa S2 (hay chỉ dài 30 s): không có đoạn report gyro / game RV đều trải đủ 60 s → thiếu
    # kích thích. TS-17 (D17) + TS-19 (v): accel xét tần số trung bình 60 s, nhưng vết ngắn hơn thời lượng xét
    # (không có 60 s chạy liên tục) thì D4_accel_xe 'không đủ điều kiện' — mã 3, không chấm 'không đạt'
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_100' and j == 0:
            return make_run(side, env, opt, cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3, text
    assert any('thoi_luong_60s' in x for x in s['scenarios']['S2']['chua_du'])
    assert not s['scenarios']['S2']['khong_dat']
    r = _kiem(tmp_path, 'S2', 'D4_accel_xe', 'xe_imu_trace_100_0')
    assert [x['status'] for x in r] == ['khong_du_dieu_kien'], r


def test_s6t7_05_ts17_chu_ky_chi_gom_goi_host_yeu_cau():
    # TS-17 (thay test D10 '_chan2_items' của vòng 3): chữ ký F1 chỉ gồm reset được yêu cầu và lần ghi của host;
    # gói chip (bàn: 4 phản hồi product ID một gói, xe: bốn gói — D10; phản hồi 0xFC — D11, D15) không vào chữ ký
    want = ((('RST', 'pin'), ('H', 2, 0xF9, None), ('H', 2, 0xFD, 1), ('H', 2, 0xFD, 2), ('H', 2, 0xFD, 8)),)
    for side in ('ban', 'xe'):
        lines, _ = make_run(side, 'imu_trace_20', j=0)
        r = types.SimpleNamespace(p=t7.parse_raw(lines), side=side, env='imu_trace_20', period_us=50000)
        t7.Run._build(r)
        assert t7.Analysis(r).control_signature('S1') == want


def test_s6t7_06_frames_sha_khac_meta(tmp_path, base, f3_ok, capsys):
    # frames.npz không phải file collector đã băm (frames_sha256) → lỗi đầu vào
    dirs = build_dirs(tmp_path, base)
    with open(os.path.join(dirs['ban'][0], 'frames.npz'), 'wb') as fh:
        fh.write(b'khac')
    code, text, _ = run_cli(tmp_path, dirs, capsys)
    assert code == 2 and 'frames_sha256' in text


def test_s6t7_08_doi_lenh_trong_cua_so():
    # host đổi chu kỳ giữa cửa sổ 60 s → F8 không đủ điều kiện (không phải chấm theo lệnh cuối)
    fd50 = bytes([0xFD, 0x01, 0, 0, 0]) + struct.pack('<I', 50000) + bytes(8)
    fd10 = bytes([0xFD, 0x01, 0, 0, 0]) + struct.pack('<I', 10000) + bytes(8)
    tr = [dict(k=5, type=2, phase='S1', t=100, a=60, b=40, d=[0, 0, 3, 0], flags=1)]
    reps = []
    for n in range(0, 1221):                                    # report mỗi 50 ms đủ 61 s, một lần đọc mỗi report
        k, t = 10 + 2 * n, 1000 + n * 50_000
        reps.append(dict(k=k, t=t, phase='S1', kind='accel'))
        tr.append(dict(k=k, type=2, phase='S1', t=t, a=60, b=40, d=[0, 0, 3, 0], flags=1))
    wrs = [dict(k=1, t=10, phase='S1', chan=2, payload=fd50, flags=1, fail=False),
           dict(k=611, t=1000 + 30_000_000 + 10, phase='S1', chan=2, payload=fd10, flags=1, fail=False)]
    A = _StubA(tr, reps, wrs, [dict(k=0, a=t7.MK_INIT_DONE)])
    row = next(r for r in t7.period_b(None, A, 'S1', cost=0.0) if r['report'] == 'accel')
    assert row['verdict'] == 'khong_du' and 'đổi chu kỳ' in row['note']


def test_r2_4_set_us_0_khong_nem_loi():
    # chu kỳ đặt 0 (tắt cảm biến) → không đủ điều kiện, không chia cho 0
    fd0 = bytes([0xFD, 0x01, 0, 0, 0]) + struct.pack('<I', 0) + bytes(8)
    tr = [dict(k=5, type=2, phase='S1', t=100, a=60, b=40, d=[0, 0, 3, 0], flags=1)]
    reps = [dict(k=10, t=1000, phase='S1', kind='accel'),
            dict(k=20, t=60_001_000, phase='S1', kind='accel')]
    A = _StubA(tr, reps, [dict(k=1, t=10, phase='S1', chan=2, payload=fd0, flags=1, fail=False)],
               [dict(k=0, a=t7.MK_INIT_DONE)])
    row = next(r for r in t7.period_b(None, A, 'S1', cost=0.0) if r['report'] == 'accel')
    assert row['verdict'] == 'khong_du' and 'chu kỳ đặt 0' in row['note']


def test_s6t7_09_s3_chu_ky_moi_sai_van_gan_hon(tmp_path, base, f3_ok, capsys):
    # report chạy 20 ms/40 ms nhưng gần kỳ lệnh (10 ms/50 ms) hơn kỳ cũ → sai chu kỳ mới → không đạt
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_actual=(20000, 40000), s3_s=5), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('S3_thu_tu' in x for x in s['scenarios']['S3']['khong_dat'])


def test_s6t7_13_ban_bam_en_khong_la_nguoi(tmp_path, base, f3_ok, capsys):
    # host_uptime_ms lớn hơn up_ms + slack (Pi đã chạy lâu → bấm EN, không phải bật nguồn)
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'ban':
            return lines, dict(meta, host_uptime_ms=3_600_000)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('khoi_tao_tu_bat_nguon' in x for x in s['scenarios']['S1']['chua_du'])
    assert any('khoi_tao_tu_bat_nguon' in x for x in s['scenarios']['S2']['chua_du'])


def test_s6t7_14_xe_khong_dung_yen_khong_la_loi_F3(tmp_path, base, f3_ok, capsys):
    # |a| ≈ 2 g nhưng không có bằng chứng xe đứng yên (bỏ car_stationary, mặc định True từ vòng 4) →
    # F3 không đủ điều kiện (không phải không đạt); có meta car_stationary → không đạt (Z13)
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            lines, meta = make_run(side, env, dict(accel_scale=2.0), cold=True, j=j)
            meta = dict(meta)
            meta.pop('car_stationary')
            return lines, meta
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert not any(' F3:' in x for x in s['scenarios']['S1']['khong_dat'])
    assert any(' F3:' in x for x in s['scenarios']['S1']['chua_du'])

    def ch2(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            lines, meta = make_run(side, env, dict(accel_scale=2.0), cold=True, j=j)
            return lines, dict(meta, car_stationary=True)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch2), capsys)
    assert code == 1
    assert any(' F3:' in x for x in s['scenarios']['S1']['khong_dat'])


def test_s6t7_15_khong_co_chi_phi_thi_F8_thieu_bang_chung(tmp_path, base, f3_ok, capsys):
    # không có --trace-cost → mọi hàng F8 bàn thiếu bằng chứng (TS-14)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys, cost=False)
    assert code == 3
    rows = list(csv.DictReader(open(tmp_path / 'out' / 'T7_chu_ky_b.csv', encoding='utf-8')))
    ban = [r for r in rows if r['side'] == 'ban' and r['verdict']]
    assert ban and all(r['verdict'] == 'thieu_bang_chung' for r in ban)


def test_s6t7_15_json_rong_la_loi_dau_vao(tmp_path, base, f3_ok, capsys):
    tc = tmp_path / 'cost.json'
    tc.write_text('{}', encoding='utf-8')
    code, text, _ = run_cli(tmp_path, build_dirs(tmp_path, base), capsys,
                            extra=['--trace-cost', str(tc)], cost=False)
    assert code == 2


def test_s6t7_18_elf_meta_khac_ready(tmp_path, base, f3_ok, capsys):
    # firmware_bin_elf_sha256 trong meta khác elf= trên dòng READY → lỗi đầu vào
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return lines, dict(meta, firmware_bin_elf_sha256='cd' * 32)
    code, text, _ = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 2 and 'elf' in text


def test_s6t7_20_nha_thu_lai_khac_xe(tmp_path, base, f3_ok, capsys):
    # bàn nhả INT rồi dò lại (≥ 2 cạnh INT trước lần đọc trễ), xe giữ INT → S5_INT_doc_tre không đạt
    def ch(side, env, j):
        if side == 'ban':
            return make_run(side, env, dict(retry_int=True), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('S5_INT_doc_tre' in x for x in s['scenarios']['S5']['khong_dat'])


def test_r2_1_ban_mat_done_la_mat_du_lieu(tmp_path, base, f3_ok, capsys):
    # vết bàn thiếu TRACE DONE: meta pi_mono_ns_done được null, mất DONE là mất dữ liệu → mã 1
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'ban' and env == 'imu_trace_20' and j == 1:
            return [l for l in lines if l != 'TRACE DONE'], dict(meta, pi_mono_ns_done=None)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1, text
    assert any('mat_du_lieu' in x for x in s['scenarios']['S1']['khong_dat'])


def test_r2_3_s5_chi_0xffff_khong_so_F1(tmp_path, base, f3_ok, capsys):
    # vết bàn S5 chỉ có mốc ghi 0xFFFF (không ghi được): thiếu kích thích → không so F1 với xe
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20':
            return make_run(side, env, dict(wr_hold_fail=True), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert s['scenarios']['S5']['ma'] == 3, text
    assert not any('F1_chuoi_kenh_0_2' in x for x in s['scenarios']['S5']['khong_dat'])
    assert any('ghi_luc_ranh' in x for x in s['scenarios']['S5']['chua_du'])


# ── test vòng 4 (Sol vòng 3; mọi test phải sai trên bản base_v3) ──

def test_v4_s6t7_01_qi_1_raw_bi_bat(tmp_path):
    # quaternion raw i ≠ 0 (frame chỉ mang yaw): bắt nguyên raw, không qua dung sai
    _, s, _, _, _ = _f3(tmp_path, qi_raw=1)
    assert s['zero_axes_bad'] >= 1


def test_v4_s6t7_02_int_rong_roi_goi_cho_van_la_co_goi_cho(tmp_path, base, f3_ok, capsys):
    # cạnh INT trước lần ghi PEND đứng sau khoảng INT rỗng (10,5 ms) vẫn chứng minh 'có gói chờ' (TS-12)
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(pend_empty_int=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    rows = [r for r in kiem if r['scenario'] == 'S5' and r['field'] == 'kich_thich'
            and r['run'].endswith('ban_imu_trace_20_0')]
    assert rows and all(r['status'] == 'dat' for r in rows), rows


def test_v4_s6t7_04_s2_50hz_khong_deu(tmp_path, base, f3_ok, capsys):
    # gyro+RV xe chạy nhịp 20 ms khi đặt 10 ms → không có đoạn đều 60 s theo chu kỳ host đặt
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_100' and j == 0:
            return make_run(side, env, dict(boot_gyro_us=20000), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any('thoi_luong_60s' in x for x in s['scenarios']['S2']['chua_du'])


def test_v4_s6t7_09_nhip_moi_truoc_fc(tmp_path, base, f3_ok, capsys):
    # report nhịp mới xuất hiện giữa ghi FD và 0xFC → sai thứ tự FD → FC → report nhịp mới
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_early=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('S3_thu_tu' in x for x in s['scenarios']['S3']['khong_dat'])


def test_v5_s6t7_09_lech_trong_bat_dinh_khong_truot_s3(tmp_path, base, f3_ok, capsys):
    # vòng 5 (thay test 'lệch 1 %' của vòng 4): report lệch lệnh 0,1 % / 0,2 % (10,01 ms / 50,1 ms) nằm trong
    # bất định đo của đoạn S3 (≈ 0,4 % / 2 %) → khớp chu kỳ mới → đạt; không có ngưỡng 0,6 % riêng cho bàn
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_actual=(10010, 50100), s3_s=5), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text


def test_v4_s6t7_10_d4_ban_50000_khong_dat(tmp_path, base, f3_ok, capsys):
    # bàn chạy đúng chu kỳ đặt (thiếu −2240 ppm của H7) → sai số +0,224 % lớn hơn bất định F8
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(period_err=0.0), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('D4_accel_ban' in x for x in s['scenarios']['S1']['khong_dat'])


def _d3_row(tmp_path, run_suffix):
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    return next(r for r in kiem if r['scenario'] == 'S1' and r['field'] == 'D3_INT_rong'
                and r['run'].endswith(run_suffix))


def test_v5_s6t7_10_d3_khoang_cham_chi_bao(tmp_path, base, f3_ok, capsys):
    # vòng 5 (thay test vòng 4 'một khoảng chậm 15 ms không đạt'): TS-13 chỉ khóa cận dưới → khoảng INT rỗng
    # 15 ms (không dò lại) chỉ báo, không làm trượt D3
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(idle_first_us=15000), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text
    r = _d3_row(tmp_path, 'ban_imu_trace_20_0')
    assert r['status'] == 'dat' and 'chỉ báo' in r['detail'] and '15000' in r['detail'], r


def test_v4_s6t7_14_xe_thieu_stationary_khong_du(tmp_path, base, f3_ok, capsys):
    # thiếu meta car_stationary → |a|/9,81 không kết luận được → F3 không đủ điều kiện, không đạt
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            lines, meta = make_run(side, env, cold=True, j=j)
            meta = dict(meta)
            meta.pop('car_stationary')
            return lines, meta
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    assert any(' F3:' in x for x in s['scenarios']['S1']['chua_du'])
    assert not any(' F3:' in x for x in s['scenarios']['S1']['khong_dat'])


def test_v4_r2_1_mat_done_van_neo_epoch(tmp_path, base, monkeypatch, capsys):
    # mất TRACE DONE → khung neo epoch tới frame cuối của frames.npz (epoch vết 1,2,3 khớp nguồn)
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(
        reports={(e, 'accel', 0): dict(epoch=e, kind='accel', n=0, t_pi_us=5000.0 + e)
                 for e in (1, 2, 3)},
        manifest=dict(imu_source='t4'), problems=[], t_send_ns=[0, 10**15]))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0, first_differ=None,
        zero_axes_bad=0)))
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'ban' and env == 'imu_trace_20' and j == 1:
            return [l for l in lines if l != 'TRACE DONE'], dict(meta, pi_mono_ns_done=None)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1        # mất TRACE DONE = mất dữ liệu; nhưng epoch vẫn neo được
    assert not any('không neo được epoch' in x for sc in s['scenarios'].values() for x in sc['khong_dat'])


def test_v4_r3_1_ca_ranh_rieng_ban_khong_vao_F1(tmp_path, base, f3_ok, capsys):
    # xe không có ca ghi lúc rảnh (mốc 0xFFFF, không ghi): ca rảnh của bàn bỏ khỏi chữ ký F1 → khớp
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20':
            return make_run(side, env, dict(no_idle_write=True), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text


# ── test vòng 5 (Sol vòng 4; mọi test phải sai trên bản base_v4) ──

def test_v5_s6t7_04_s2_gyro_14ms_khong_deu(tmp_path, base, f3_ok, capsys):
    # gyro+RV xe chạy đều 14 ms (~71,4 Hz) khi đặt 10 ms, sequence liên tục, accel đúng 128,04 Hz: luật đếm
    # [0,5T; 1,5T) cho qua nhưng chu kỳ trung bình không khớp chu kỳ đặt → thiếu đoạn đều 60 s
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_100' and j == 0:
            return make_run(side, env, dict(boot_gyro_us=14000), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3, text
    assert any('thoi_luong_60s' in x and 'xe_imu_trace_100_0' in x for x in s['scenarios']['S2']['chua_du'])


def test_v5_s6t7_09_ky_moi_50ms_chay_40ms(tmp_path, base, f3_ok, capsys):
    # Sol vòng 4: lệnh 50 → 10 → 50 ms, bàn phát 10 → 40 ms; 40 ms gần 50 hơn 10 nhưng không phải chu kỳ mới
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_actual=(None, 40000), s3_s=5), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1, text
    assert any('S3_thu_tu' in x for x in s['scenarios']['S3']['khong_dat'])


def test_v5_s6t7_09_lech_1pct_10ms_ngoai_bat_dinh(tmp_path, base, f3_ok, capsys):
    # bàn chạy 10,1 ms khi lệnh 10 ms: lệch ≈ 1 % so kỳ vọng D4 9 978 µs, bất định đoạn S3 ≈ 0,4 % → không
    # theo chu kỳ mới (vòng 4 cho đạt)
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_actual=(10100, None), s3_s=5), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1, text
    assert any('S3_thu_tu' in x for x in s['scenarios']['S3']['khong_dat'])


def test_v5_s6t7_10_d3_tick_tre_10108_khong_truot(tmp_path, base, f3_ok, capsys):
    # Sol vòng 4: H7 xử lý CS sau mốc ESP32, tick 10 008 µs còn sớm, tick kế 10 108 µs hạ INT rỗng — đúng lịch;
    # TS-13 chỉ khóa cận dưới → D3 đạt, khoảng > 10 100 µs chỉ báo
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(idle_first_us=10108), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text
    r = _d3_row(tmp_path, 'ban_imu_trace_20_0')
    assert r['status'] == 'dat' and '10108' in r['detail'], r


def test_v5_r4_1_ghi_moc_ranh_co_goi_cho_giu_trong_F1(tmp_path, base, f3_ok, capsys):
    # Sol vòng 4: lần ghi đầu của bàn mang mốc MK_WRITE_IDLE nhưng chứng minh 'có gói chờ' (TS-12) → cặp FD/FC
    # đó giữ trong chữ ký F1; bàn còn 6 cặp, xe 5 cặp (ca 'giới hạn' bỏ) → F1 S5 không đạt (vòng 4 báo khớp)
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(idle_pend=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1, text
    assert any('F1_chuoi_kenh_0_2' in x for x in s['scenarios']['S5']['khong_dat'])
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    st = [r for r in kiem if r['scenario'] == 'S5' and r['field'] in ('kich_thich', 'F7_tra_loi')
          and r['run'].endswith('ban_imu_trace_20_0')]
    assert st and all(r['status'] == 'dat' for r in st), st          # đủ kích thích, phản hồi đúng


def test_v5_r4_2_hai_report_cu_doc_lien_khong_la_som(tmp_path, base, f3_ok, capsys):
    # Sol vòng 4: report cũ đọc muộn, FD, report cũ đang chờ đọc ngay sau FD (khoảng 10 ms), rồi 0xFC; nhịp mới
    # chỉ sau 0xFC → không phải nhịp mới sớm → S3 đạt (vòng 4 đánh trượt)
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_late_old=True), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text


# ── test vòng 6 (Sol vòng 5: S6T7-04, S6T7-09, S6T7-R5-1; test đánh dấu "base hỏng" phải sai trên a3b1d14) ──

def _kiem(tmp_path, scenario, field, run_suffix):
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    return [r for r in kiem if r['scenario'] == scenario and r['field'] == field
            and r['run'].endswith(run_suffix)]


@pytest.mark.parametrize('div, ma, d4, kt', [
    (1.00599, 3, 'chua_ket_luan', 'chua_ket_luan'),    # Sol vòng 5: +0,599 %, bất định ≈ 0,02 % (base hỏng: mã 0)
    (1.0050, 0, 'dat', 'dat'),                         # đối chứng: 0,50 % + 0,02 % ≤ 0,6 %
    (1.0070, 1, 'khong_dat', 'khong_du_dieu_kien'),    # đối chứng: 0,70 % − 0,02 % > 0,6 %
])
def test_v6_s6t7_04_s2_accel_xe_so_khai_bao_ba_muc(tmp_path, base, f3_ok, capsys, div, ma, d4, kt):
    # accel xe ở S2 lệch số khai báo D4 128,04 Hz: §4 — khoảng [sai số − bất định; sai số + bất định] chứa ngưỡng
    # 0,6 % → chưa kết luận (mã 3), không phải đạt; chỉ đạt khi |sai số| + bất định ≤ 0,6 %
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_100' and j == 0:
            return make_run(side, env, dict(accel_div=1.2804 * div), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == ma, text
    assert s['scenarios']['S2']['ma'] == ma
    r = _kiem(tmp_path, 'S2', 'D4_accel_xe', 'xe_imu_trace_100_0')
    assert [x['status'] for x in r] == [d4], r
    r = _kiem(tmp_path, 'S2', 'kich_thich', 'xe_imu_trace_100_0')
    assert [x['status'] for x in r] == [kt], r
    if ma == 3:
        assert text.strip().splitlines()[-1] == '#ket_qua,ma=3,ly_do=chua_ket_luan'
        assert not s['scenarios']['S2']['khong_dat']


@pytest.mark.parametrize('gyro_us, kt', [
    (10060.5, 'chua_ket_luan'),          # Sol vòng 5: −0,601 %, bất định ≈ 0,006 % (base hỏng: mã 0)
    (10065, 'khong_du_dieu_kien'),       # đối chứng: 0,646 % − 0,007 % > 0,6 % → không có đoạn đều theo chu kỳ đặt
])
def test_v6_s6t7_04_s2_gyro_xe_sat_nguong(tmp_path, base, f3_ok, capsys, gyro_us, kt):
    # gyro + game RV xe ở S2 (đặt 10 ms) lệch chu kỳ đặt quanh 0,6 %: khoảng bất định chứa ngưỡng → hàng
    # kich_thich 'chua_ket_luan' (§4); ngoài hẳn ngưỡng → thiếu kích thích như vòng 5
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_100' and j == 0:
            return make_run(side, env, dict(boot_gyro_us=gyro_us), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3, text
    r = _kiem(tmp_path, 'S2', 'kich_thich', 'xe_imu_trace_100_0')
    assert [x['status'] for x in r] == [kt], r
    assert any('thoi_luong_60s' in x and 'xe_imu_trace_100_0' in x for x in s['scenarios']['S2']['chua_du'])


@pytest.mark.parametrize('opt, ma, st', [
    (dict(s3_accel_div=1.2804 * 1.0065), 3, 'chua_ket_luan'),   # Sol vòng 5: 128,872 Hz, +0,65 % (base hỏng: mã 0)
    (dict(s3_s=5), 3, 'chua_ket_luan'),    # đoạn 5 s như firmware 941fb65: bất định 50 ms > 0,6 % (base hỏng: mã 0)
    (dict(s3_accel_div=1.2804 * 1.0050), 0, 'dat'),             # đối chứng: 0,50 % + bất định ≤ 0,6 %
    (dict(s3_accel_div=1.2804 * 1.02), 1, 'khong_dat'),         # đối chứng: 2 % − bất định > 0,6 %
])
def test_v6_s6t7_09_s3_xe_so_khai_bao_ba_muc(tmp_path, base, f3_ok, capsys, opt, ma, st):
    # S3 phía xe: tần số mới sau 0xFC so số khai báo D4 theo cùng luật §4 như S2 — khoảng bất định chứa ngưỡng
    # 0,6 % → S3 chưa kết luận (mã 3), không phải đạt; thứ tự FD → FC → nhịp mới vẫn đúng
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, opt, cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == ma, text
    assert s['scenarios']['S3']['ma'] == ma
    r = _kiem(tmp_path, 'S3', 'S3_thu_tu', 'xe_imu_trace_20_0')
    assert [x['status'] for x in r] == [st], r
    if ma == 3:
        assert not s['scenarios']['S3']['khong_dat']
        assert text.strip().splitlines()[-1] == '#ket_qua,ma=3,ly_do=chua_ket_luan'
    if ma == 1:
        assert any('Z13' in x for x in s['scenarios']['S3']['khong_dat'])


def test_v6_s6t7_04_09_tol_verdict_va_period_match_xe():
    # luật §4 dùng chung (F8, D4 xe): biên |sai số| + u = ngưỡng là đạt; |sai số| − u = ngưỡng chưa phải không đạt
    assert t7.tol_verdict(0.0050, 0.0009) == 'dat'
    assert t7.tol_verdict(-0.0040, 0.0030) == 'chua_ket_luan'
    assert t7.tol_verdict(0.0061, 0.0002) == 'chua_ket_luan'
    assert t7.tol_verdict(-0.0070, 0.0005) == 'khong_dat'
    assert t7.tol_verdict(0.0, 0.0125) == 'chua_ket_luan'          # bất định lớn hơn ngưỡng: không kết luận được
    assert t7.tol_verdict(0.5, 0.25, limit=0.75) == 'dat' and t7.tol_verdict(1.0, 0.25, limit=0.75) == 'chua_ket_luan'
    # period_match: xe tính sai số theo tần số (D4 khai báo bằng Hz) và trả verdict ba mức; bàn |err| ≤ u
    reps = [dict(k=10 + i, t=1_000_000 + i * 9940) for i in range(1001)]     # 100,604 Hz khi đặt 100 Hz
    p3 = {r['k']: r['t'] - 3000 for r in reps}                                # w = 3 000 µs mỗi đầu mút
    pm = t7.period_match(None, reps, 'xe', 'gyro', 10000, 0.0, p3)       # +0,604 %, u 0,060 %
    assert pm['verdict'] == 'chua_ket_luan' and not pm['ok']
    assert abs(pm['err'] - (10000 / 9940 - 1)) < 1e-12 and abs(pm['u'] - 6000 / 9_940_000) < 1e-12
    assert t7.period_match(None, reps, 'xe', 'gyro', 10000, 0.001, p3)['verdict'] == 'chua_ket_luan'
    reps2 = [dict(k=10 + i, t=1_000_000 + i * 9960) for i in range(1001)]    # +0,402 %, u 0,060 %
    p3b = {r['k']: r['t'] - 3000 for r in reps2}
    assert t7.period_match(None, reps2, 'xe', 'gyro', 10000, 0.0, p3b)['verdict'] == 'dat'
    assert t7.period_match(None, reps2, 'xe', 'gyro', 10000, 0.0025, p3b)['verdict'] == 'chua_ket_luan'   # + chi phí ghi vết
    pb = t7.period_match(None, reps2, 'ban', 'gyro', 10000, 0.0, p3b)        # bàn: kỳ vọng 9 978, lệch −0,18 % > u
    assert pb['verdict'] == 'khong_dat' and not pb['ok']


@pytest.mark.parametrize('kieu', ['int_rong', 'lien'])
def test_v6_r5_1_hai_report_nhip_moi_truoc_fc_ban(tmp_path, base, f3_ok, capsys, kieu):
    # Sol vòng 5 (base hỏng: mã 0): bàn ghi FD accel 50 → 10 ms ở một cạnh INT (rỗng theo D3 hay ngay sau lần đọc
    # trước); hai report accel đọc ở +10 018 và +19 996 µs từ CS của FD (cách 9 978 µs = kỳ mới), 0xFC chỉ ở
    # +20 136 µs → nhịp mới trước 0xFC, S3 không đạt; cạnh INT trước lần ghi không quy report đầu về lịch cũ
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_two_new=kieu), cold=True, j=j)
    lines, _ = make_run('ban', 'imu_trace_20', dict(s3_two_new=kieu), cold=True, j=0)
    r = types.SimpleNamespace(p=t7.parse_raw(lines), side='ban', env='imu_trace_20', period_us=50000)
    t7.Run._build(r)
    A = t7.Analysis(r)
    m = A.phase_marks('S3', t7.MK_PERIOD)[0]
    w = next(x for x in A.writes if x['k'] > m['k'])
    fc = next(p for p in A.packets if p['k'] > w['k'] and t7.fc_ok(A, p, 0x01))
    assert [x['t'] - w['t'] for x in A.reports if x['kind'] == 'accel' and w['k'] < x['k'] < fc['k']] == [10018, 19996]
    assert fc['t'] - w['t'] == 20136
    prev_cs = max(x['t'] for x in A.trans if x['k'] < w['k'])
    e_w = max(x['t'] for x in A.ints if x['k'] < w['k'])
    assert (e_w - prev_cs == 10000) if kieu == 'int_rong' else (e_w - prev_cs < 9900)
    row = t7.s3_order(r, A, cost=0.0)[0]
    assert row['kind'] == 'accel' and row['early'] and not row['ok'] and not row['chua_ket_luan'], row
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1, text
    assert s['scenarios']['S3']['ma'] == 1
    assert any('S3_thu_tu' in x and 'ban_imu_trace_20_0' in x for x in s['scenarios']['S3']['khong_dat'])


@pytest.mark.parametrize('n, ma', [(1, 0), (2, 1)])
def test_v6_r5_1_xe_goi_da_cho_luc_ghi_la_lich_cu(tmp_path, base, f3_ok, capsys, n, ma):
    # giữ luật R4-2 ở phía xe (chip thật chỉ hạ INT khi có gói, D3): gói gyro cũ đã chờ lúc ghi FD, đọc ngay sau
    # FD, rồi một report nữa cách 10 ms trước 0xFC → khoảng bắt đầu ở gói đã chờ không phải nhịp mới (n = 1, đạt);
    # thêm một report nữa (n = 2): hai report cuối đều có nguồn sau FD, cách một kỳ mới → nhịp mới trước 0xFC
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(s3_pend_old=n), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == ma, text
    r = _kiem(tmp_path, 'S3', 'S3_thu_tu', 'xe_imu_trace_20_0')
    assert [x['status'] for x in r] == ['dat' if ma == 0 else 'khong_dat'], r


# ── TS-17 (khóa sửa 10/12/2026 theo chip thật; mọi test có dấu "base hỏng" phải sai trên ed13b59) ──
# Trích vết thật của lượt 05_DATA/results/S06/2026-12-10a_T7 nằm ở tools/tests/data/s06_t7/ (dòng R/B nguyên văn).

DATA_T7 = os.path.join(HERE, 'data', 's06_t7')


def _real(name, side, phase_of, drop=()):
    """Analysis trên một trích vết thật: phase_of(i) → tên kịch bản của bản ghi i; drop = các i bỏ đi.
    Trả (run, A, k_of) với k_of[i] = chỉ số k của bản ghi i."""
    out = [f'TRACE READY v2 period_us=50000 alt_us=10000 boot_s=65 cap=4096 pool=49152 fw=aa7e0e5a3797 dirty=0 '
           f'env=imu_trace_20 rst=1 up_ms=36 start=go elf={ELF}']
    cur = None
    with open(os.path.join(DATA_T7, name), encoding='utf-8') as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            i = int(line.split(',', 2)[1])
            if i in drop:
                continue
            if phase_of(i) != cur:
                cur = phase_of(i)
                out.append(f'TRACE BEGIN phase={cur} stream=1 cap=4096 pool=49152 rec_bytes=32')
            out.append(line)
    p = t7.parse_raw(out)
    assert p['bad_lines'] == 0
    r = types.SimpleNamespace(p=p, side=side, env='imu_trace_20', period_us=50000)
    t7.Run._build(r)
    return r, t7.Analysis(r), {x['i']: x['k'] for x in r.recs}


def test_ts17_xe_that_khoi_tao_d12_d14(tmp_path):
    # vết thật xe_1b S1 (i 0–70): reset chân, hai reset TMO của thư viện (D14), bốn lần ghi đều rơi lúc chip có
    # gói chờ (D12: gói kênh 3 seq 1 mất ở lần ghi i=36; gói F1 kênh 2 bị lần ghi 6 byte i=16 cắt, phần sau
    # là gói nối tiếp i=18). Base hỏng: F4/F5 'chip thật vi phạm' ở i=38, F4_F5_reset 'khac' kênh 2
    run, A, k = _real('xe_1b_S1_init.txt', 'xe', lambda i: 'S1')
    assert [e['kind'] for e in A.resets] == ['pin', 'tmo', 'tmo']
    assert all(e['root'] is A.resets[0] for e in A.resets)
    b4, h4, _ = A.f4()
    b5, h5, _ = A.f5()
    assert b4 == [] and b5 == []
    assert any(x['k'] == k[38] and x['why'] == 'D12' and (x['prev'], x['cur']) == (0, 2) for x in A.skips['F4'])
    assert any(x['k'] == k[38] and x['why'] == 'D12' and x['key'] == 'accel' for x in A.skips['F5'])
    assert not [x for x in h4 + h5 if x['behaviour'] != 've_0']
    assert not [x for x in h4 + h5 if x['cross']]              # không có gói nào trước reset gốc: không có gì để so
    assert A.f2_bad == [] and A.f6_f9('S1')[0] == []
    # F1: chỉ gói do host yêu cầu, reset TMO trong chuỗi không cắt đoạn
    assert A.control_signature('S1') == ((('RST', 'pin'), ('H', 2, 0xF9, None), ('H', 2, 0xFD, 1),
                                          ('H', 2, 0xFD, 2), ('H', 2, 0xFD, 8)),)
    # đối chứng: bỏ lần ghi i=36 (và cạnh INT của nó) thì cú nhảy 0 → 2 không còn lần ghi xen giữa → vi phạm
    run, A, k = _real('xe_1b_S1_init.txt', 'xe', lambda i: 'S1', drop={35, 36})
    b4, _, _ = A.f4()
    b5, _, _ = A.f5()
    assert [(x['key'], x['prev'], x['cur']) for x in b4] == [('kenh3', 0, 2)]
    assert [(x['key'], x['prev'], x['cur']) for x in b5] == [('accel', 0, 2)]


def test_ts17_xe_that_reset_chan_chay_lai_sau_tmo(tmp_path):
    # vết thật xe_1b S4 (i 38176–38232): reset chân được yêu cầu, 494 ms sau thư viện tự reset (TMO), report
    # chỉ chạy lại sau reset đó (D14). Base hỏng: F1_chay_lai_sau_reset thiếu cả 3 loại; hành vi tại reset
    # gán cho 'tmo' nên phía xe None ở khóa ('pin', 0, …)
    run, A, k = _real('xe_1b_S4_pin.txt', 'xe', lambda i: 'S1' if i < 1000 else 'S4')
    assert [(e['kind'], e['confirmed']) for e in A.resets] == [('pin', True), ('tmo', True)]
    assert A.resets[1]['root'] is A.resets[0]
    assert t7.s4_resume(A) == [dict(reset='pin', nth=0, rc=True, tmo=1, ok=True, missing=[])]
    _, h4, _ = A.f4()
    _, h5, _ = A.f5()
    cross = {(x['reset'], x['nth'], x['key']): x['behaviour'] for x in h4 + h5 if x['cross']}
    assert cross == {('pin', 0, key): 've_0' for key in ('kenh0', 'kenh3', 'accel', 'gyro', 'game_rv')}
    assert not [x for x in h4 + h5 if x['behaviour'] != 've_0']
    # TS-19 D18: đoạn sau reset chân của S4 chỉ so tập lệnh (vết thật: FD1, F9, FD2, FD8) → chữ ký đã sắp lại
    assert A.control_signature('S4') == ((('RST', 'pin'), ('H', 2, 0xF9, None), ('H', 2, 0xFD, 1),
                                          ('H', 2, 0xFD, 2), ('H', 2, 0xFD, 8)),)
    # đối chứng: reset TMO sau khi report đã chạy lại không thuộc chuỗi khởi tạo → là phần tử riêng của chữ ký
    lines, _ = make_run('xe', 'imu_trace_20', dict(tmo_reset=True), j=0)
    r = types.SimpleNamespace(p=t7.parse_raw(lines), side='xe', env='imu_trace_20', period_us=50000)
    t7.Run._build(r)
    A2 = t7.Analysis(r)
    ev = next(e for e in A2.resets if e['kind'] == 'tmo')
    assert ev['root'] is ev and ('RST', 'tmo') in [seg[0] for seg in A2.control_signature('S4')]


def test_ts17_xe_that_reset_host_d15_ff_goi_cat(tmp_path):
    # vết thật xe_1b S4 (i 38760–38800, 38990–39049): lệnh reset 5 byte cắt gói gyro đang chờ (phần sau là gói
    # nối tiếp i=38780, D12), chip còn gửi 3 gói FC rồi mới khởi động lại (D15), lúc khởi động lại host đọc ra
    # FF FF FF FF cờ FAIL (không phải gói), rồi reset TMO (D14). Base hỏng: F2 'report 0x14 thiếu 2 byte',
    # F6 có lần đọc FF, F4 'kênh 255', kênh 2 8 → 0 không qua reset, hành vi 'tiep'/'khac' tại reset host
    run, A, k = _real('xe_1b_S4_host.txt', 'xe', lambda i: 'S1' if i < 1000 else 'S4')
    assert len(A.ff_reads) == 14 and not [p for p in A.packets if p['chan'] == 255]
    assert A.cut == [('S4', k[38780], 18)] and A.f2_bad == []
    host = next(e for e in A.resets if e['kind'] == 'host')
    assert host['eff_k'] == k[39009] - 0.5 and next(e for e in A.resets if e['kind'] == 'tmo')['root'] is host
    b4, h4, _ = A.f4()
    b5, h5, _ = A.f5()
    assert b4 == [] and b5 == []
    assert any(x['k'] == k[38780] and x['why'] == 'D12' for x in A.skips['F4'])       # kênh 3: 26 → 28
    cross = {(x['reset'], x['nth'], x['key']): x['behaviour'] for x in h4 + h5 if x['cross']}
    assert cross == {('host', 0, key): 've_0' for key in ('kenh0', 'kenh2', 'kenh3', 'accel', 'gyro', 'game_rv')}
    assert A.f6_f9('S4')[0] == []
    assert t7.s4_resume(A) == [dict(reset='host', nth=0, rc=True, tmo=1, ok=True, missing=[])]


def test_ts17_xe_that_s5_doc_tre_d16_ghi_khong_doi_d13(tmp_path):
    # vết thật xe_1b S5: 50 lần đọc trễ 20 ms đều ra FF FF FF FF, rồi một gói gom 197 byte, seq report hụt
    # 18–32 (D16); lần ghi FD 02 lúc có gói chờ (i=40600) lặp đúng cấu hình của lần ghi i=39032 nên chip không
    # trả FC (D13) và gói gyro đang chờ mất (D12). Base hỏng: F4 'kênh 255', F5 nhảy 201 → 233, F7 'sai 1'
    ph = lambda i: 'S1' if i < 1000 else 'S4' if i < 39600 else 'S5'
    run, A, k = _real('xe_1b_S5.txt', 'xe', ph)
    assert A.delay_seg == [(k[39893], k[40599])]
    b4, _, _ = A.f4()
    b5, _, _ = A.f5()
    assert b4 == [] and b5 == []
    # (chỗ nối hai mảnh trích i=40010 → 40590 cũng nằm trong đoạn đọc trễ [mốc 5; mốc ghi kế] nên không xét)
    d16 = {(x['key'], x['prev'], x['cur']) for x in A.skips['F5'] if x['why'] == 'D16'}
    assert {('accel', 201, 233), ('gyro', 122, 140), ('game_rv', 121, 140)} <= d16
    assert any(x['why'] == 'D12' and x['k'] == k[40602] for x in A.skips['F4'])       # kênh 3: 217 → 219
    assert A.f6_f9('S5')[0] == []
    ws = t7.write_stimuli(A, 'S5', 'xe')
    assert [(x['code'], x['proven'], x['changes'], x['resp_ok'], x['fault']) for x in ws] == \
        [(t7.MK_WRITE_PEND, 'co_goi_cho', False, False, False)]
    assert t7.f7_bad(ws, 'xe') == []
    assert t7.f7_bad(ws, 'ban') == ws                     # bàn luôn phải trả 0xFC (D13 cột bàn)
    # đối chứng: không có lần ghi FD 02 nào trước (bỏ i=39032) → lần ghi là ĐỔI cấu hình → xe cũng cần 0xFC
    run, A, k = _real('xe_1b_S5.txt', 'xe', ph, drop={39032})
    ws = t7.write_stimuli(A, 'S5', 'xe')
    assert ws[0]['changes'] and t7.f7_bad(ws, 'xe') == ws
    # đối chứng D16: cú nhảy seq report ngoài đoạn đọc trễ (bỏ mốc MK_HOST_DELAY i=39893) vẫn là vi phạm
    run, A, k = _real('xe_1b_S5.txt', 'xe', ph, drop={39893})
    assert A.delay_seg == []
    assert {('accel', 201, 233), ('gyro', 122, 140), ('game_rv', 121, 140)} <=         {(x['key'], x['prev'], x['cur']) for x in A.f5()[0]}


def test_ts17_ban_that_d3_sau_doc_tre(tmp_path):
    # vết thật ban_1 S5 (i 33660–33700): lần đọc trễ 20 ms rơi lúc H7 đã nhả INT; INT rỗng kế cách lúc nhả 10 ms
    # tức cách CS của lần đọc trễ chưa tới 10 ms (9 776 µs ở i=33676). Base hỏng: D3 'khoảng INT rỗng < 9900'
    run, A, k = _real('ban_1_S5_doc_tre.txt', 'ban', lambda i: 'S1' if i < 1000 else 'S5')
    n, pairs = A.d3_empty('S5')
    assert n >= 10 and len(pairs) >= 10
    assert min(g for g, _ in pairs) >= t7.D3_EMPTY_US - t7.D3_TOL_US
    # đối chứng: cùng vết, bỏ cờ F_DELAYED (lần đọc thường, không thuộc vế mới của D3) → khoảng 9 776 µs lộ ra
    for r in run.recs:
        r['flags'] &= ~t7.F_DELAYED
    A2 = t7.Analysis(run)
    old = [g for g, _ in A2.d3_empty('S5')[1]]
    assert 9776 in old and min(old) < t7.D3_EMPTY_US - t7.D3_TOL_US


def test_ts17_goi_noi_tiep_ghep_roi_moi_tach():
    # F2 (mục D): gói input 29 byte bị đọc thành hai lần — 14 byte đầu rồi gói nối tiếp (bit 15) mang 15 byte
    # còn lại, không có lần ghi nào ở giữa → ghép lại rồi tách: đủ 2 report, không lỗi. Base hỏng: mỗi mảnh
    # tách riêng → 'thiếu byte' và 'ID lạ'
    tr = Trace('ban', 50000, {})
    tr.begin('S1')
    tr.chip(0, advert(LEN))
    full = b'\xFB' + bytes(4) + tr.report(0x01) + tr.report(0x02)            # 5 + 10 + 10 byte
    tr.rec(1, tr.t)
    tr.rec(2, tr.t + 40, 60, 14, 1, bytes([14, 0, 3, 0]) + full[:10])
    tr.rec(1, tr.t + 200)
    tr.rec(2, tr.t + 240, 60, 19, 1, bytes([19, 0x80, 3, 1]) + full[10:])
    r = types.SimpleNamespace(p=t7.parse_raw(tr.lines), side='ban', env='imu_trace_20', period_us=50000)
    t7.Run._build(r)
    A = t7.Analysis(r)
    assert A.f2_bad == [] and A.cut == []
    assert [(x['kind'], x['seq'], x['k']) for x in A.reports] == [('accel', 0, 5), ('gyro', 0, 5)]
    # gói nối tiếp không có gói đầu và không có lần ghi của host nào trước nó → vẫn là lỗi F2
    tr = Trace('ban', 50000, {})
    tr.begin('S1')
    tr.chip(0, advert(LEN))
    tr.rec(1, tr.t)
    tr.rec(2, tr.t + 40, 60, 19, 1, bytes([19, 0x80, 3, 0]) + full[10:])
    r = types.SimpleNamespace(p=t7.parse_raw(tr.lines), side='ban', env='imu_trace_20', period_us=50000)
    t7.Run._build(r)
    assert [x[2] for x in t7.Analysis(r).f2_bad] == ['gói nối tiếp không có gói đầu trong vết']


def test_ts17_d12_khong_mien_ve_0_hay_nhay_lon():
    # D12 chỉ miễn số phần tử hụt ≤ số lần ghi xen giữa: một lần ghi của host mà seq kênh 3 nhảy 3 (hụt 2) hay
    # về 0 vẫn là vi phạm ("về 0 chỉ tại reset hợp lệ" còn nguyên)
    def chan3_bad(seqs):
        tr = Trace('xe', 50000, {})
        tr.begin('S3')
        tr.chip(0, advert(LEN))
        for n, sq in enumerate(seqs):
            if n == 2:
                tr.write(2, bytes([0xFD, 0x02, 0, 0, 0]) + struct.pack('<I', 50000) + bytes(8))
            tr.cseq[3] = sq
            tr.chip(3, b'\xFB' + bytes(4) + tr.report(0x02))
        r = types.SimpleNamespace(p=t7.parse_raw(tr.lines), side='xe', env='imu_trace_20', period_us=50000)
        t7.Run._build(r)
        return [(x['prev'], x['cur']) for x in t7.Analysis(r).f4()[0]]
    assert chan3_bad([5, 6, 8, 9]) == []                     # hụt 1 qua 1 lần ghi: D12
    assert chan3_bad([5, 6, 9, 10]) == [(6, 9)]              # hụt 2 qua 1 lần ghi
    assert chan3_bad([5, 6, 0, 1]) == [(6, 0)]               # về 0 không qua reset


def test_ts17_f6_khong_xet_lan_doc_fail():
    # F6: lần đọc FAIL (ở đây header hợp lệ nhưng thân lỗi) không có cạnh INT mới trước nó không bị tính;
    # lần đọc có gói hợp lệ không có cạnh INT mới vẫn bị tính
    tr = Trace('xe', 50000, {})
    tr.begin('S1')
    tr.chip(0, advert(LEN))
    pl = b'\xFB' + bytes(4) + tr.report(0x02)
    tr.chip(3, pl)
    tr.rec(2, tr.t, 60, 19, 1 | 2, bytes([19, 0, 3, 1]) + bytes(8))          # FAIL, không INT trước
    tr.t += 200
    tr.rec(2, tr.t, 60, 19, 1, bytes([19, 0, 3, 2]) + pl)                    # hợp lệ, không INT trước
    r = types.SimpleNamespace(p=t7.parse_raw(tr.lines), side='xe', env='imu_trace_20', period_us=50000)
    t7.Run._build(r)
    assert t7.Analysis(r).f6_f9('S1')[0] == [r.recs[-1]['k']]


REAL_CHIP_CHANNELS = [(0, 'SHTP', 'control'), (1, 'executable', 'device'), (2, 'sensorhub', 'control'),
                      (3, 'sensorhub', 'inputNormal'), (4, 'sensorhub', 'inputWake'), (5, 'sensorhub', 'inputGyroRv')]


def test_ts17_cap_vet_chip_that_dat(tmp_path, base, f3_ok, capsys):
    # phía xe mang các khác biệt TS-17 của chip thật: tên kênh 0 khác (D8), gói F1 tự phát và reset TMO sau mỗi
    # reset (D14, D15), 3 gói FC sau lệnh reset host (D15), accel bỏ một nhịp ở S1 và S3 (D17), S5 không trả FC
    # cho lần ghi không đổi gì (D13) và mất gói đang chờ lúc ghi (D12) → cả cặp vẫn đạt. Base hỏng: mã 1
    def ch(side, env, j):
        if side == 'xe':
            return make_run(side, env, dict(real_chip=True, channels=REAL_CHIP_CHANNELS,
                                            gaps=[('S1', 0x01, 800), ('S2', 0x01, 800), ('S3', 0x01, 1000)]),
                            cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text
    kiem = list(csv.DictReader(open(tmp_path / 'out' / 'T7_kiem.csv', encoding='utf-8')))
    r = [x for x in kiem if x['scenario'] == 'S4' and x['field'] == 'F1_chay_lai_sau_reset' and x['side'] == 'xe']
    assert r and all(x['status'] == 'dat' for x in r)
    r = [x for x in kiem if x['scenario'] == 'S5' and x['field'] == 'F5' and x['side'] == 'xe']
    assert r and all(x['status'] == 'dat' and 'D12' in x['detail'] for x in r)


def test_ts17_d17_chi_accel_duoc_mien_nhip_deu(tmp_path, base, f3_ok, capsys):
    # gyro + game RV của xe bỏ một nhịp giữa S1 → không có đoạn 'đều' 60 s (luật còn nguyên cho gyro, game RV);
    # ở S3 → 'mọi khoảng đúng một chu kỳ' không đạt
    def ch(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(gaps=[('S1', 0x02, 600)]), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3, text
    assert any('thoi_luong_60s' in x and 'xe_imu_trace_20_0' in x for x in s['scenarios']['S1']['chua_du'])

    def ch2(side, env, j):
        if side == 'xe' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(gaps=[('S3', 0x02, 1000)]), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch2), capsys)
    assert code == 1, text
    assert any('S3_thu_tu' in x and 'xe_imu_trace_20_0' in x for x in s['scenarios']['S3']['khong_dat'])


def test_ts17_d8_bang_kenh_la_so_kenh(tmp_path, base, f3_ok, capsys):
    # D8: bàn thiếu kênh 5 trong advertisement → bảng kênh (tập số kênh) khác xe → không đạt; khác tên kênh thì
    # không sao (test_ts17_cap_vet_chip_that_dat)
    def ch(side, env, j):
        if side == 'ban':
            return make_run(side, env, dict(channels=CHANNELS[:5]), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F2_advertisement' in x for x in s['scenarios']['S1']['khong_dat'])


def test_ts17_cau_bao_khoi_dong_nguoi_neu_host_uptime(tmp_path, base, f3_ok, capsys):
    # mục D: câu báo khoi_tao_tu_bat_nguon phía bàn nêu điều kiện host_uptime_ms và giá trị đã thấy
    def ch(side, env, j):
        lines, meta = base[1][(side, env, j)]
        if side == 'ban':
            return lines, dict(meta, host_uptime_ms=24058.6)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 3
    row = next(x for x in s['scenarios']['S1']['chua_du'] if 'khoi_tao_tu_bat_nguon' in x)
    assert 'host_uptime_ms ≤ up_ms + 2000 ms' in row and 'host_uptime_ms=24058.6, up_ms=1200' in row


# ── TS-19 (khóa 10/12/2026: D18, cách chấm (i)–(v)) ──

def test_ts19_d18_thu_tu_lenh_sau_reset_chan_khong_xet(tmp_path, base, f3_ok, capsys):
    # D18: sau reset chân của S4 bàn bật 3 report rồi mới hỏi product ID (FD1, FD2, FD8, F9), xe hỏi trước
    # (F9, FD1, FD2, FD8) → khác biệt khai báo, F1 đạt. Base (34cefe8) hỏng: F1_chuoi_kenh_0_2 không đạt
    def ch(side, env, j):
        if side == 'ban':
            return make_run(side, env, dict(s4_pin='prod_last'), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 0, text


@pytest.mark.parametrize('opt', [dict(s4_host='prod_last'),      # sau lệnh reset HOST thứ tự vẫn so như cũ
                                 dict(s4_pin='no_prod')])        # sau reset chân vẫn so TẬP lệnh: thiếu F9
def test_ts19_d18_chi_mien_thu_tu_sau_reset_chan(tmp_path, base, f3_ok, capsys, opt):
    def ch(side, env, j):
        if side == 'ban':
            return make_run(side, env, opt, cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1, text
    assert any('F1_chuoi_kenh_0_2' in x for x in s['scenarios']['S4']['khong_dat'])


def test_ts19_i_quay_vong_hut_mot_goi_khac_ve_0():
    # (i): D12 đếm số gói hụt mod 256 — 254 → 0 qua một lần ghi là quay vòng hụt đúng gói 255 (miễn); 253 → 0
    # qua một lần ghi hụt 2 gói, 6 → 0 là về 0 ngoài reset: đều vẫn là vi phạm
    def chan3_bad(seqs):
        tr = Trace('xe', 50000, {})
        tr.begin('S3')
        tr.chip(0, advert(LEN))
        for n, sq in enumerate(seqs):
            if n == 2:
                tr.write(2, bytes([0xFD, 0x02, 0, 0, 0]) + struct.pack('<I', 50000) + bytes(8))
            tr.cseq[3] = sq
            tr.chip(3, b'\xFB' + bytes(4) + tr.report(0x02))
        r = types.SimpleNamespace(p=t7.parse_raw(tr.lines), side='xe', env='imu_trace_20', period_us=50000)
        t7.Run._build(r)
        return [(x['prev'], x['cur']) for x in t7.Analysis(r).f4()[0]]
    assert chan3_bad([253, 254, 0, 1]) == []
    assert chan3_bad([252, 253, 0, 1]) == [(253, 0)]
    assert chan3_bad([5, 6, 0, 1]) == [(6, 0)]
