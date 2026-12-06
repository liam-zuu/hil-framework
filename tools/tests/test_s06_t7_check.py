"""tools/s06_t7_check.py (S06 T7) trên vết tổng hợp định dạng v2 của env imu_trace_20/100 (AGV
src/tests/test_imu_trace.c, BNO08xTrace.cpp): phía bàn như bno_emu.c (một gói cho 3 report, bốn phản hồi
product ID một gói, accuracy 3, part number giả), phía xe như chip thật (gyro + game RV một gói, accel riêng
ở 1,6 lần tần số đặt (D4), product ID bốn gói, accuracy 1). Cặp khớp → 0; các lỗi spec nêu → 1 / 3 / 2."""
import json
import math
import os
import shutil
import struct
import sys

import pytest

HERE = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [HERE, os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
import s06_t7_check as t7  # noqa: E402

RIDS = (0x01, 0x02, 0x08)
LEN = {0x01: 10, 0x02: 10, 0x08: 12}
CHANNELS = [(0, None, 'command'), (1, 'executable', 'device'), (2, 'sensorhub', 'control'),
            (3, 'sensorhub', 'inputNormal'), (4, 'sensorhub', 'inputWake'), (5, 'sensorhub', 'inputGyroRv')]


def tlv(tag, val):
    return bytes([tag, len(val)]) + val


def advert(lengths, extra=b''):
    a = bytearray(b'\x00')
    guid = None
    for ch, app, name in CHANNELS:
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

    def rec(self, typ, t, a=0, b=0, flags=0, data=b''):
        d = (data + bytes(12))[:12] if typ in (2, 3) else b''
        if len(data) > 12:
            flags |= 4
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

    def report(self, rid):
        seq = self.rseq[rid]
        self.rseq[rid] = (seq + 1) % 256
        status = 3 if self.side == 'ban' else 1                     # D2: accuracy
        if rid == 0x01:
            raw = (0, 0, round(9.81 * 256))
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
        self.chip(3, pl, delay=20000 if delayed else 0, flags=1 | (8 if delayed else 0))

    def run_reports(self, dur_us, period=None, delayed_n=0):
        """Report trong dur_us. Bàn: 3 report một gói mỗi chu kỳ (lịch chung, chu kỳ × (1 + lệch)).
        Xe: gyro + game RV một gói mỗi chu kỳ, accel riêng ở 1,6015 lần tần số (D4)."""
        P = period or self.cur_period
        t_end = self.t + dur_us
        if self.side == 'ban':
            step = P * (1.0 + self.o.get('period_err', 0.0))
            tt = float(self.t)
            while tt < t_end:
                self.t = max(self.t, int(tt))
                self.input_packet(RIDS, delayed=delayed_n > 0)
                delayed_n -= 1
                tt += step
                if tt - self.t > 10000:                                 # D3: INT rỗng mỗi 10 ms
                    self.idle(int(tt))
        else:
            ta, tg = float(self.t), float(self.t)
            pa = P / 1.6015
            while min(ta, tg) < t_end:
                if ta <= tg:
                    self.t = max(self.t, int(ta))
                    self.input_packet((0x01,), delayed=False)
                    ta += pa
                else:
                    self.t = max(self.t, int(tg))
                    self.input_packet((0x02, 0x08), delayed=delayed_n > 0)
                    delayed_n -= 1
                    tg += P
        self.t = max(self.t, int(t_end))

    def idle(self, t_next):
        while self.t + 10000 < t_next:
            self.t += 10000
            self.rec(1, self.t)
            self.rec(2, self.t + 30, 10, 0, 1 | 2, bytes(4))           # độ dài 0: lần đọc rỗng (cờ FAIL)
            self.t += 50

    def begin(self, ph):
        self.cur, self.n_pk = ph, 0
        self.phase_recs, self.first = 0, None
        self.lines.append(f'TRACE BEGIN phase={ph} stream=1 cap=4096 pool=49152 rec_bytes=32')

    def end(self, ph, counts=True):
        self.mark(6)
        first, last = self.first, self.i - 1
        self.lines.append(f'TRACE STAT phase={ph} first={first} last={last} n={self.phase_recs} lost=0 '
                          f'bytes_lost=0 hwm=12 drained=1')
        self.lines.append(f'TRACE END phase={ph}')
        if counts:
            self.lines.append(f'TRACE COUNTS phase={ph} valid=1 A=1 G=1 R=1')

    def boot_sequence(self, prod_req=True):
        """Sau reset: advertisement, reset complete; host hỏi product ID; bật 3 report."""
        extra = tlv(0x80, b'3.7.2\0') if self.side == 'xe' else b''          # D8: TLV khác
        self.chip(0, advert(self.lengths(), extra))
        self.chip(1, b'\x01')
        if prod_req:
            self.write(2, bytes([0xF9, 0x00]))
            entries = [bytes([0xF8, 1 if self.side == 'ban' else 4, 3, 2]) + struct.pack(
                '<III', (90000000 if self.side == 'ban' else 10003606) + j, 1 if self.side == 'ban' else 37 + j, 0)
                for j in range(4)]                                             # D1: nội dung product ID
            if self.side == 'ban':
                self.chip(2, b''.join(entries))                                # D10: một gói
            else:
                for e in entries:
                    self.chip(2, e)
        self.enable_all(self.cur_period)

    def enable_all(self, period):
        for rid in RIDS:
            fd = bytes([0xFD, rid, 0, 0, 0]) + struct.pack('<I', period) + bytes(8)
            self.write(2, fd)
            fc = bytes([0xFC, rid]) + (fd[2:] if self.side == 'ban' else bytes(15))   # D11: nội dung 0xFC
            self.chip(2, fc)
            self.t += 30000


def make_run(side, env, opt=None, cold=False, j=0):
    opt = dict(opt or {})
    P = t7.ENVS[env]
    tr = Trace(side, P, opt)
    tr.t += 1237 * j                                                   # mỗi lượt một vết khác
    tr.cur_period = P
    L = tr.lines
    L += ['ESP-ROM boot junk', f'TRACE WAIT v2 env={env} period_us={P}',
          f'TRACE READY v2 period_us={P} alt_us={10000 if P == 50000 else 50000} boot_s=65 cap=4096 pool=49152 '
          f'fw=abc123def456 dirty=0 env={env} rst=1 up_ms=1200 start=go']
    boot = 'S1' if P == 50000 else 'S2'
    tr.begin(boot)
    tr.mark(1, 1 if boot == 'S1' else 2)
    tr.rec(4, tr.t)
    tr.t += 200_000
    tr.boot_sequence()
    tr.mark(2, 0)
    tr.mark(10, 700 if side == 'xe' else 160)
    L.append(f'TRACE INIT phase={boot} rc=0 init_ms={700 if side == "xe" else 160} status=0')
    tr.run_reports(opt.get('boot_s', 61.5) * 1e6)
    tr.end(boot)
    # S3
    tr.begin('S3')
    tr.mark(1, 3)
    tr.run_reports(5e6)
    alt = 10000 if P == 50000 else 50000
    tr.mark(3, alt // 100)
    tr.cur_period = alt
    tr.enable_all(alt)
    tr.run_reports(5e6)
    tr.mark(3, P // 100)
    tr.cur_period = P
    tr.enable_all(P)
    tr.run_reports(5e6)
    tr.end('S3')
    # S4: reset chân RST rồi reset bằng lệnh host
    tr.begin('S4')
    tr.mark(1, 4)
    tr.run_reports(2e6)
    tr.mark(11)
    tr.rec(4, tr.t)
    tr.t += 200_000
    tr.reset_seqs()
    tr.boot_sequence()
    tr.mark(4, 0)
    tr.run_reports(4e6)
    if not opt.get('no_host_reset'):
        tr.mark(12)
        tr.write(1, b'\x01')
        tr.t += 50_000
        tr.reset_seqs()
        tr.boot_sequence()
        tr.mark(7, 0)
    tr.run_reports(4e6)
    tr.end('S4')
    # S5: đọc trễ 20 ms, ghi lúc rảnh, ghi lúc có gói chờ
    tr.begin('S5')
    tr.mark(1, 5)
    tr.run_reports(2e6)
    tr.mark(5, 20)
    tr.run_reports(5e6, delayed_n=50)
    for _ in range(5):
        tr.input_packet((0x02, 0x08) if side == 'xe' else RIDS)
        tr.t += 1000
        tr.mark(8, 0)                                                   # rảnh: không INT sau lần đọc cuối
        fd = bytes([0xFD, 0x02, 0, 0, 0]) + struct.pack('<I', P) + bytes(8)
        tr.write(2, fd)
        tr.chip(2, bytes([0xFC, 0x02]) + bytes(15))
        tr.mark(13, 1)
        tr.run_reports(300_000)
        tr.rec(1, tr.t)                                                 # chip có gói chờ: INT chưa phục vụ
        tr.t += 2000
        tr.mark(9, 0)
        tr.write(2, fd, need_int=False)
        tr.input_packet((0x02, 0x08) if side == 'xe' else RIDS)        # gói chờ vẫn giao, số thứ tự liền
        tr.chip(2, bytes([0xFC, 0x02]) + bytes(15))
        tr.mark(13, 1)
        tr.run_reports(300_000)
    tr.run_reports(2e6)
    tr.end('S5')
    L.append('TRACE DONE')
    meta = dict(board=t7.BOARD[side], cold_boot=cold, expect_env=env)
    return L, meta


def write_run(d, lines, meta, frames=False):
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, 'raw.txt'), 'w', encoding='utf-8', newline='\n') as fh:
        fh.write('\n'.join(lines) + '\n')
    with open(os.path.join(d, 'meta.yaml'), 'w', encoding='utf-8') as fh:
        for k, v in meta.items():
            fh.write(f'{k}: {json.dumps(v)}\n')
    if frames:
        open(os.path.join(d, 'frames.npz'), 'wb').close()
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
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='t4'), problems=[]))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0, first_differ=None)))
    monkeypatch.setattr(t7, 'epoch_offset', lambda A, src: (0, 0))


def run_cli(tmp_path, dirs, capsys):
    code = t7.main(['--xe', *dirs['xe'], '--ban', *dirs['ban'], '--out', str(tmp_path / 'out')])
    cap = capsys.readouterr()
    text = cap.out + cap.err
    summ = None
    p = tmp_path / 'out' / 'T7_summary.json'
    if p.exists():
        summ = json.loads(p.read_text(encoding='utf-8'))
    return code, text, summ


def test_matching_pair_passes(tmp_path, base, f3_ok, capsys):
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys)
    assert code == 0, text
    assert text.strip().splitlines()[-1] == '#ket_qua,ma=0'
    assert all(v['ma'] == 0 for v in s['scenarios'].values())
    for f in ('T7_kiem.csv', 'T7_chu_ky_b.csv', 'T7_init_ms.csv', 'streams_check.csv', 'T7_kich_ban.csv'):
        assert (tmp_path / 'out' / f).read_text(encoding='utf-8').startswith('idx,')
    rows = (tmp_path / 'out' / 'T7_chu_ky_b.csv').read_text(encoding='utf-8')
    assert 'ban' in rows and 'dat' in rows


def test_declared_differences_do_not_fail(tmp_path, base, f3_ok, capsys):
    # product ID (D1, D10: một gói ở bàn, bốn gói ở xe), accuracy (D2), TLV thêm (D8), nội dung 0xFC (D11),
    # accel xe 1,6 lần (D4), INT rỗng 10 ms ở bàn (D3) đều có trong cặp vết mặc định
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
    assert s['scenarios']['S1']['ma'] == 0


def test_zero_at_reset_where_chip_does_not_fails(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'xe':
            return make_run(side, env, dict(zero_at_reset=False), cold=cold_of(env, j), j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    s4 = s['scenarios']['S4']
    assert s4['ma'] == 1 and any('F4_F5_tai_reset' in x and 'bàn ve_0, xe tiep' in x for x in s4['khong_dat'])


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
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(period_err=0.007), cold=True, j=j)
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base, ch), capsys)
    assert code == 1
    assert any('F8_gyro' in x for x in s['scenarios']['S1']['khong_dat'])
    rows = (tmp_path / 'out' / 'T7_chu_ky_b.csv').read_text(encoding='utf-8')
    assert '0.7' in rows and 'khong_dat' in rows


def test_mean_period_off_0_5_percent_passes(tmp_path, base, f3_ok, capsys):
    def ch(side, env, j):
        if side == 'ban' and env == 'imu_trace_20' and j == 0:
            return make_run(side, env, dict(period_err=0.005), cold=True, j=j)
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
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='t4'), problems=[]))
    monkeypatch.setattr(t7, 'epoch_offset', lambda A, src: (0, 0))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=3 if ph == 'S2' else 0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0,
        first_differ=None)))
    code, text, s = run_cli(tmp_path, build_dirs(tmp_path, base), capsys)
    assert code == 1 and s['scenarios']['S2']['ma'] == 1 and s['scenarios']['S1']['ma'] == 0


def test_bench_without_frames_or_t4_profile_is_not_concluded(tmp_path, base, monkeypatch, capsys):
    dirs = build_dirs(tmp_path, base)
    os.remove(os.path.join(dirs['ban'][0], 'frames.npz'))
    monkeypatch.setattr(t7, 'h7_source', lambda p: dict(reports={}, manifest=dict(imu_source='static'), problems=[]))
    monkeypatch.setattr(t7, 'epoch_offset', lambda A, src: (0, 0))
    monkeypatch.setattr(t7, 'f3_bench', lambda A, ph, src, off: ([], dict(
        bad=0, unmatched=0, coverage_missing={}, frames_checked=0, frames_differ=0, first_differ=None)))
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


def _bench_trace_from_frames(mosi, nrep, gyro_scale=1.0, swap_xy_accel=False):
    """Một kịch bản S2 phía bàn: report thứ n của mỗi loại dựng từ frame 30 + 10 n − 3 (build()),
    mã hóa Q8/Q9/Q14 như bno_emu.c build_report (gx = gy = 0, quaternion (0, 0, sin ψ/2, cos ψ/2))."""
    from protocol import decode_imu
    tr = Trace('ban', 10000, {})
    tr.cur_period = 10000
    lines = tr.lines
    lines.append('TRACE READY v2 period_us=10000 alt_us=50000 boot_s=65 cap=4096 pool=49152 fw=a dirty=0 '
                 'env=imu_trace_100 rst=1 up_ms=1 start=go')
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
        gyr = (0, 0, round(gz * gyro_scale * 512))
        q = (0, 0, round(math.sin(yaw / 2) * 16384), round(math.cos(yaw / 2) * 16384))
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
    d = write_run(str(tmp_path / 'b'), _bench_trace_from_frames(mosi, nrep, **kw), dict(board='hil'))
    run = t7.Run(d, 'ban')
    run.phase_names = ('S2',)
    A = t7.Analysis(run)
    src = t7.h7_source(path)
    off, nmatch = t7.epoch_offset(A, src)
    rows, s = t7.f3_bench(A, 'S2', src, off)
    return rows, s, nrep, nmatch, src


def test_f3_bench_matches_source_frames(tmp_path):
    rows, s, nrep, nmatch, src = _f3(tmp_path)
    assert not src['problems'], src['problems']
    assert nmatch == 3 * nrep and s['unmatched'] == 0 and s['bad'] == 0, s
    assert not s['coverage_missing'] and s['frames_differ'] == 0


def test_f3_bench_gyro_scale_error_fails(tmp_path):
    rows, s, nrep, _, _ = _f3(tmp_path, gyro_scale=2.0)
    bad = [r for r in rows if not r['ok']]
    assert s['bad'] > 0 and all(r['report'] == 'gyro' for r in bad)


def test_f3_bench_axis_swap_fails(tmp_path):
    rows, s, _, _, _ = _f3(tmp_path, swap_xy_accel=True)
    assert any(not r['ok'] and r['report'] == 'accel' for r in rows)


def test_parse_marks_bad_lines_and_v1():
    p = t7.parse_raw(['TRACE READY v1 period_us=10000 alt_us=50000 boot_s=20 cap=8874',
                      'TRACE BEGIN phase=S2 cap=8874 n=2 lost=0 pool_used=0 rec_bytes=24',
                      'R,0,4,100,0,0,0,', 'R,1,2,200,50,19,5,13000300FB04000000010003', 'R,2,2,30',
                      'TRACE END phase=S2', 'TRACE DONE'])
    assert p['version'] == 1 and p['bad_lines'] == 1 and len(p['phases']['S2']['records']) == 2
