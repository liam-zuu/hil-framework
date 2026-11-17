#!/usr/bin/env python3
"""
s06_t12_check.py — chấm T12 của spec S06 (iBUS giả lập của H7; Liam 31/10 "Duyệt T12", 02/11 lượt riêng).

Hướng làm Liam chọn 17/11 ở CODE_S06 (`03_CODE/docs/2026-11-15_Chuan_bi_S06_v1.md` mục 8.10 của repo luận văn):
một script, bốn lệnh con; file logic analyzer là CSV dữ liệu thô của Logic 2 (File → Export Data, CSV), script tự
giải mã UART; mốc "gói SPI cuối" của (d) lấy từ một kênh logic analyzer chỉ nghe chân CS của SPI1 (Pi → H7).

CSV thô của Logic 2 (dạng đã thấy ở `05_DATA/results/PWM_CAPTURE/2026-11-03_run04/digital.csv`): dòng đầu
`Time [s],<tên kênh>,...`, mỗi dòng một thời điểm có kênh đổi mức, dòng đầu có thể có giờ âm (mức ban đầu).
Tên kênh đưa bằng `--ch-ibus`, `--ch-en`, `--ch-cs` (tên cột đúng như trong file, ví dụ `Channel 0`).

  a  Khung (spec T12 (a)): giải mã UART 115200 8N1 trên kênh iBUS (dây PD1 H7 → GPIO18 ESP32), gom byte thành
     gói theo khoảng lặng > `BURST_GAP_S`; bỏ gói đầu và gói cuối file (có thể bị cắt ở mép file). Gói đúng:
     đủ 32 byte không lỗi khung (stop bit), tiêu đề `0x20 0x40`, tổng kiểm đúng, SWC (kênh 5) = 1000, SWA (kênh 7)
     = `--swa-expect`, 12 kênh còn lại = 1500. Logic analyzer không thấy bit SWA Pi gửi (MOSI byte 20 bit 3), nên
     file phải ghi trong một đoạn SWA giữ nguyên và người chạy nhập `--swa-expect 2000|1000`; không nhập thì SWA
     chỉ được là 1000 hoặc 2000 và kết luận tối đa mã 3. Cần ≥ 1 000 gói; 0 gói sai → mã 0, có gói sai → mã 1.
  b  Nhịp (spec T12 (b)): `P_max` cả lượt từ dòng `IBUS:` 10 s của H7 (log serial của hil_bench_session, giờ PC)
     trong cửa sổ lượt `t0..t1` của `session.json`, và `P_max` trên dây từ CSV thô ≥ 60 s (`--la`). Dòng `IBUS:`
     phải liền: cửa sổ trước `t0` có, số `win` liên tiếp, `total` cộng dồn khớp `frames`, có cửa sổ in sau `t1`;
     thiếu → mã 3. H7 không tính P qua một lần tắt iBUS (`ibus_gen.c`: `p_valid` = 0 khi tắt), nên hơn một lần
     bật (`en`) trong lượt → khoảng hở không có trong `P_max` → mã 1. Ngưỡng `P_max ≤ 8 ms` cho cả hai nguồn.
  c  Lượt dài (spec T12 (c)): binary chính (env `--main-envs`, đọc `#fw` UDP của lượt trong `session.json`),
     SWA Pi gửi bật liền ≥ 30 phút (MOSI byte 20 bit 3 trong frame log). `motor_off_count` = lớn nhất của ba
     nguồn độc lập: (1) log UDP (`pi/<lượt>.csv`, cột `motor_on`): số lần 1 → 0 mà sau đó lại 1; (2) log serial
     ESP32 trong cửa sổ lượt: số dòng `Motor enabled` − 1; (3) số `#run_end` khác nhau (`last_data_seq`) − 1;
     cộng 1 nếu motor tắt sớm: thời gian motor bật phía ESP32 ngắn hơn thời gian Pi giữ SWA bật quá `--end-tol-s`.
     0 → mã 0; > 0 → mã 1. Lỗ `log_seq` trong lúc motor bật chỉ báo (nguồn (2) phủ cả lượt).
  d  Mất liên kết (spec T12 (d)): kênh CS, EN (GPIO45 ESP32, chỉ nghe), iBUS trong cùng file. Mỗi lần CS lặng
     > `LINK_GAP_S` sau ít nhất `MIN_ACTIVE_S` hoạt động là một lần dừng Pi; mốc = cạnh CS cuối. Lần đó hợp lệ khi
     EN đang ở mức 1 lúc mốc. `t_stop_ms` = cạnh xuống đầu tiên của EN sau mốc − mốc; iBUS phải ngừng (không
     có byte sau mốc + `IBUS_STOP_MAX_S`). Cần 5 lần hợp lệ (nhiều file `--la` được); mọi lần ≤ 100 ms và iBUS
     ngừng → mã 0; có lần quá 100 ms, EN không xuống hay iBUS không ngừng → mã 1.

Căn cứ số: 8 ms, 100 ms, ≥ 1 000 gói, 60 s, 30 phút, 5 lần: spec S06 dòng T12. `BURST_GAP_S`, `LINK_GAP_S`,
`MIN_ACTIVE_S`, `IBUS_STOP_MAX_S`, `--end-tol-s` là tham số của công cụ [ĐỀ XUẤT CODE_S06, chưa vào spec].

Usage:
  python tools/s06_t12_check.py a --la ibus.csv --ch-ibus "Channel 0" --swa-expect 2000 --out <thư mục>
  python tools/s06_t12_check.py b --session <thư mục buổi> --run T12B --la ibus60s.csv --ch-ibus "Channel 0" --out ..
  python tools/s06_t12_check.py c --session <thư mục buổi> --run T12C --out <thư mục>
  python tools/s06_t12_check.py d --la stop1.csv [--la stop2.csv ...] --ch-ibus "Channel 0" --ch-en "Channel 1"
         --ch-cs "Channel 2" --out <thư mục>
Mã thoát: 0 đạt; 1 không đạt; 3 chưa đủ điều kiện hay thiếu bằng chứng (dòng `#ket_qua,ma=3,ly_do=..`);
2 lỗi đầu vào (không in `#ket_qua`).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import datetime
import glob
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_stream as stm  # noqa: E402
from protocol import CMD_SWA_ON  # noqa: E402

# ── spec S06 T12 ──
P_MAX_LIMIT_MS = 8.0
T_STOP_LIMIT_MS = 100.0
MIN_FRAMES_A = 1000
MIN_WIRE_S = 60.0
MIN_LONG_S = 30 * 60.0
REPS_D = 5
# ── H7 iBUS frame (stm32h7/Core/Inc/ibus_gen.h) ──
BAUD = 115200
FRAME_LEN = 32
NUM_CH = 14
HEADER = (0x20, 0x40)
CH_SWC, CH_SWA = 4, 6
VAL_SWC, VAL_MID = 1000, 1500
SWA_VALUES = (1000, 2000)
# ── tool parameters [ĐỀ XUẤT CODE_S06] ──
BURST_GAP_S = 1e-3        # byte 86,8 µs, gói 2,8 ms liền, khoảng giữa hai gói khoảng 4,2 ms (chu kỳ 7 ms)
LINK_GAP_S = 1.0          # Pi gửi frame 1 kHz: CS lặng 1 s = liên kết đã mất
MIN_ACTIVE_S = 1.0        # trước lần dừng phải có ≥ 1 s CS hoạt động (không lấy mép file làm lần dừng)
IBUS_STOP_MAX_S = 0.2     # iBUS phải ngừng trong 0,2 s sau mốc (H7 ngừng sau 50 ms, IBUS_LINK_TIMEOUT_MS)
END_TOL_S = 1.0
MAIN_ENVS = ('esp32-s3-devkitc-1', 'ladrc')

COLUMNS = ['part', 'rep', 'frames', 'bad_frames', 'p_max_ms', 'motor_off_count', 't_stop_ms', 'ok']


class InputError(ValueError):
    pass


# ── Logic 2 raw CSV ──
def read_la(path):
    """CSV thô Logic 2 → (tên kênh, giờ s float64, mức uint8 (n, k))."""
    with open(path, newline='', encoding='utf-8-sig') as f:
        r = csv.reader(f)
        head = next(r, None)
        if not head or not head[0].strip().startswith('Time [s]'):
            raise InputError(f'{path}: dòng đầu không phải "Time [s],..." (CSV thô của Logic 2, giờ dạng giây)')
        names = [h.strip() for h in head[1:]]
        t, v = [], []
        for k, row in enumerate(r, 2):
            if not row:
                continue
            if len(row) != len(head):
                raise InputError(f'{path}:{k}: {len(row)} cột, cần {len(head)}')
            try:
                t.append(float(row[0]))
                lv = [int(x) for x in row[1:]]
            except ValueError:
                raise InputError(f'{path}:{k}: không phải số: {row!r}')
            if any(x not in (0, 1) for x in lv):
                raise InputError(f'{path}:{k}: mức số phải là 0 hoặc 1: {row!r}')
            v.append(lv)
    if len(t) < 2:
        raise InputError(f'{path}: quá ít dòng')
    t = np.asarray(t, dtype=np.float64)
    if np.any(np.diff(t) < 0):
        raise InputError(f'{path}: giờ không tăng dần')
    return names, t, np.asarray(v, dtype=np.uint8)


def channel(la, name):
    """Một kênh: (giờ các lần đổi mức, mức sau mỗi lần), dòng đầu là mức ban đầu; kèm giờ cuối file."""
    names, t, v = la
    if name not in names:
        raise InputError(f'không có kênh {name!r} (có: {names})')
    x = v[:, names.index(name)]
    keep = np.concatenate(([True], x[1:] != x[:-1]))
    return t[keep], x[keep].astype(np.int8), float(t[-1])


def high_fraction(ch):
    """Phần thời gian kênh ở mức 1, từ lần đổi đầu tới cuối file."""
    ts, lv, t_end = ch
    d = np.diff(np.append(ts, t_end))
    return float(np.sum(d[lv == 1]) / np.sum(d)) if np.sum(d) > 0 else float(lv[-1])


def level_at(ch, t):
    ts, lv, _ = ch
    i = bisect.bisect_right(ts, t) - 1
    return int(lv[i]) if i >= 0 else int(lv[0])


def uart_decode(ch, baud=BAUD):
    """UART 8N1, LSB trước, không đảo: [(giờ cạnh start, byte, stop bit đúng)]. Byte có điểm lấy mẫu sau giờ
    cuối file thì bỏ (bị cắt ở mép)."""
    ts, lv, t_end = ch
    T = 1.0 / baud
    out, nxt = [], -np.inf
    falls = [i for i in range(1, len(ts)) if lv[i] == 0 and lv[i - 1] == 1]
    for i in falls:
        t0 = float(ts[i])
        if t0 < nxt:
            continue
        if t0 + 9.5 * T > t_end:
            break
        if level_at(ch, t0 + 0.5 * T) != 0:      # xung nhiễu ngắn hơn nửa bit: không phải start
            continue
        b = 0
        for k in range(8):
            b |= level_at(ch, t0 + (1.5 + k) * T) << k
        out.append((t0, b, level_at(ch, t0 + 9.5 * T) == 1))
        nxt = t0 + 9.5 * T
    return out


def bursts(bytes_, gap=BURST_GAP_S):
    """Gom byte thành gói: byte cách byte trước (theo cạnh start) hơn `gap` mở gói mới."""
    out = []
    for x in bytes_:
        if out and x[0] - out[-1][-1][0] <= gap:
            out[-1].append(x)
        else:
            out.append([x])
    return out


def frame_faults(burst, swa_expect=None):
    """Lỗi của một gói (danh sách rỗng = đúng)."""
    why = []
    if not all(ok for _, _, ok in burst):
        why.append('khung')
    b = [x[1] for x in burst]
    if len(b) != FRAME_LEN:
        return why + [f'dai_{len(b)}']
    if tuple(b[:2]) != HEADER:
        why.append('tieu_de')
    chk = (0xFFFF - sum(b[:FRAME_LEN - 2])) & 0xFFFF
    if chk != b[30] | (b[31] << 8):
        why.append('tong_kiem')
    ch = [b[2 + 2 * i] | (b[3 + 2 * i] << 8) for i in range(NUM_CH)]
    if ch[CH_SWC] != VAL_SWC:
        why.append('swc')
    if ch[CH_SWA] not in SWA_VALUES or (swa_expect is not None and ch[CH_SWA] != swa_expect):
        why.append('swa')
    if any(c != VAL_MID for i, c in enumerate(ch) if i not in (CH_SWC, CH_SWA)):
        why.append('kenh_khac')
    return why


def wire_frames(la, ch_name, swa_expect=None):
    """Gói trên dây (bỏ gói đầu, gói cuối file): (giờ đầu gói, lỗi), số gói bị bỏ ở mép."""
    ch = channel(la, ch_name)
    if high_fraction(ch) < 0.5:
        raise InputError(f'kênh {ch_name!r} ở mức 0 quá nửa thời gian: UART nghỉ ở mức 1 (dây, cực tính?)')
    bs = bursts(uart_decode(ch))
    inner = bs[1:-1] if len(bs) >= 2 else []
    return [(b[0][0], frame_faults(b, swa_expect)) for b in inner], len(bs) - len(inner)


def p_stats(starts):
    if len(starts) < 2:
        return None, None
    p = np.diff(np.asarray(starts, dtype=np.float64)) * 1e3
    return float(p.min()), float(p.max())


# ── hil_bench_session folder ──
LINE_RE = re.compile(r'^(\d\d):(\d\d):(\d\d)\.(\d{3}) > (.*)$')
IBUS_RE = re.compile(r'IBUS: win=(\d+) on=(\d+) frames=(\d+) P=(\d+)\.(\d\d)\.\.(\d+)\.(\d\d) ms n=(\d+) '
                     r'late=(\d+) tgap=(\d+) us en=(\d+) total=(\d+)')


def session_run(sdir, name):
    p = os.path.join(sdir, 'session.json')
    if not os.path.exists(p):
        raise InputError(f'không có {p}')
    sess = json.load(open(p, encoding='utf-8'))
    runs = [r for r in sess.get('runs', []) if r.get('name') == name]
    if len(runs) != 1:
        raise InputError(f'session.json: lượt {name!r} có {len(runs)} bản ghi, cần 1')
    r = runs[0]
    if not isinstance(r.get('t0'), (int, float)) or not isinstance(r.get('t1'), (int, float)):
        raise InputError(f'lượt {name!r} thiếu t0/t1')
    return r


def serial_lines(path, t_ref):
    """Log serial `HH:MM:SS.mmm > dòng` → [(giờ epoch, dòng)]; ngày lấy theo `t_ref` (giờ máy PC), qua nửa đêm
    thì cộng ngày."""
    day = datetime.datetime.fromtimestamp(t_ref).replace(hour=0, minute=0, second=0, microsecond=0)
    out, prev = [], None
    for s in open(path, encoding='utf-8', errors='replace'):
        m = LINE_RE.match(s.rstrip('\r\n'))
        if not m:
            continue
        t = (day + datetime.timedelta(hours=int(m[1]), minutes=int(m[2]), seconds=int(m[3]),
                                      milliseconds=int(m[4]))).timestamp()
        if prev is not None and t < prev - 12 * 3600:
            day += datetime.timedelta(days=1)
            t += 86400
        prev = t
        out.append((t, m[5]))
    return out


def one_file(sdir, pattern):
    fs = sorted(glob.glob(os.path.join(sdir, pattern)))
    if len(fs) != 1:
        raise InputError(f'{sdir}: cần đúng 1 file {pattern}, có {len(fs)}')
    return fs[0]


def ibus_windows(lines):
    out = []
    for t, s in lines:
        m = IBUS_RE.search(s)
        if m:
            g = [int(x) for x in m.groups()]
            out.append(dict(t=t, win=g[0], on=g[1], frames=g[2], p_min_ms=g[3] + g[4] / 100,
                            p_max_ms=g[5] + g[6] / 100, n=g[7], late=g[8], tgap_us=g[9], en=g[10], total=g[11]))
    return out


def h7_part(wins, t0, t1):
    """Cửa sổ `IBUS:` phủ lượt [t0; t1]: từ cửa sổ in đầu tiên sau t0 tới cửa sổ in đầu tiên ≥ t1."""
    before = [w for w in wins if w['t'] <= t0]
    after = [i for i, w in enumerate(wins) if w['t'] >= t1]
    res = dict(windows=0, frames=0, p_max_ms=None, p_min_ms=None, late=0, tgap_max_us=None, enables=0,
               gaps=[], covered=bool(before and after))
    if not res['covered']:
        return res
    i0 = wins.index(before[-1])
    span = wins[i0 + 1:after[0] + 1]
    prev = wins[i0]
    for w in span:
        if w['win'] != prev['win'] + 1 or w['total'] != prev['total'] + w['frames']:
            res['gaps'].append(dict(after_win=prev['win'], win=w['win']))
        prev = w
    withp = [w for w in span if w['n'] > 0]
    res.update(windows=len(span), frames=sum(w['frames'] for w in span), late=sum(w['late'] for w in span),
               enables=sum(w['en'] for w in span),
               p_max_ms=max((w['p_max_ms'] for w in withp), default=None),
               p_min_ms=min((w['p_min_ms'] for w in withp), default=None),
               tgap_max_us=max((w['tgap_us'] for w in span), default=None))
    return res


def swa_on_segments(t_send_ns, mosi):
    """Đoạn Pi gửi SWA bật (MOSI byte 20 bit 3): [(giờ đầu s, giờ cuối s)] theo đồng hồ Pi."""
    on = (np.asarray(mosi, dtype=np.uint8)[:, 20] & CMD_SWA_ON) != 0
    t = np.asarray(t_send_ns, dtype=np.float64) / 1e9
    seg, k = [], 0
    while k < len(on):
        if on[k]:
            j = k
            while j + 1 < len(on) and on[j + 1]:
                j += 1
            seg.append((float(t[k]), float(t[j])))
            k = j + 1
        else:
            k += 1
    return seg


def udp_motor(csv_path):
    rows = list(csv.DictReader(open(csv_path, encoding='utf-8')))
    if not rows or not {'log_seq', 'timestamp_us', 'motor_on'} <= set(rows[0]):
        raise InputError(f'{csv_path}: thiếu cột log_seq, timestamp_us, motor_on')
    rows.sort(key=lambda r: int(r['log_seq']))
    m = [int(r['motor_on']) for r in rows]
    ts = [int(r['timestamp_us']) for r in rows]
    sq = [int(r['log_seq']) for r in rows]
    on_idx = [i for i, x in enumerate(m) if x == 1]
    off_inside = sum(1 for i in range(1, len(m)) if m[i - 1] == 1 and m[i] == 0 and 1 in m[i + 1:])
    holes = 0
    if on_idx:
        a, b = on_idx[0], on_idx[-1]
        holes = sum(max(0, sq[i] - sq[i - 1] - 1) for i in range(a + 1, b + 1))
    on_s = (ts[on_idx[-1]] - ts[on_idx[0]]) / 1e6 if on_idx else 0.0
    return dict(rows=len(rows), off_inside=off_inside, on_s=on_s, seq_holes_on=holes)


def run_ends(events_path):
    seen = set()
    for s in open(events_path, encoding='utf-8', errors='replace'):
        s = s.strip()
        if s.startswith('#run_end,'):
            kv = dict(p.partition('=')[::2] for p in s.split(',')[1:])
            if 'last_data_seq' in kv:
                seen.add(kv['last_data_seq'])
    return len(seen)


# ── parts ──
def part_a(a):
    la = read_la(a.la[0])
    fr, dropped = wire_frames(la, a.ch_ibus, a.swa_expect)
    bad = [f for f in fr if f[1]]
    p_min, p_max = p_stats([f[0] for f in fr])
    kinds = {}
    for _, w in bad:
        for k in w:
            kinds[k] = kinds.get(k, 0) + 1
    code, why = (1 if bad else 0), []
    if code == 0 and len(fr) < MIN_FRAMES_A:
        code, why = 3, ['khong_du_dieu_kien']
    if code == 0 and a.swa_expect is None:
        code, why = 3, ['thieu_bang_chung']
    row = dict(part='a', rep=1, frames=len(fr), bad_frames=len(bad), p_max_ms=p_max, motor_off_count='',
               t_stop_ms='', ok=int(code == 0))
    summ = dict(frames=len(fr), bad_frames=len(bad), bad_kinds=kinds, edge_bursts_dropped=dropped,
                swa_expect=a.swa_expect, p_min_ms=p_min, p_max_ms=p_max, first_bad_s=[f[0] for f in bad[:5]])
    return code, why, [row], summ


def part_b(a):
    r = session_run(a.session, a.run)
    wins = ibus_windows(serial_lines(one_file(a.session, 'h7_*.txt'), r['t0']))
    h7 = h7_part(wins, r['t0'], r['t1'])
    wire = None
    if a.la:
        fr, _ = wire_frames(read_la(a.la[0]), a.ch_ibus)
        st = [f[0] for f in fr]
        p_min, p_max = p_stats(st)
        wire = dict(frames=len(fr), span_s=(st[-1] - st[0]) if len(st) > 1 else 0.0, p_min_ms=p_min, p_max_ms=p_max)
    fail = (h7['p_max_ms'] is not None and h7['p_max_ms'] > P_MAX_LIMIT_MS) or h7['enables'] > 1 or \
           (wire is not None and wire['p_max_ms'] is not None and wire['p_max_ms'] > P_MAX_LIMIT_MS)
    code, why = (1, []) if fail else (0, [])
    if code == 0:
        if not h7['covered'] or h7['gaps'] or h7['p_max_ms'] is None or wire is None:
            code, why = 3, ['thieu_bang_chung']
        elif wire['p_max_ms'] is None or wire['span_s'] < MIN_WIRE_S:
            code, why = 3, ['khong_du_dieu_kien']
    pm = max(x for x in (h7['p_max_ms'], wire and wire['p_max_ms']) if x is not None) \
        if (h7['p_max_ms'] is not None or (wire and wire['p_max_ms'] is not None)) else None
    row = dict(part='b', rep=1, frames=h7['frames'], bad_frames='', p_max_ms=pm, motor_off_count='',
               t_stop_ms='', ok=int(code == 0))
    return code, why, [row], dict(h7=h7, wire=wire, run=a.run)


def part_c(a):
    r = session_run(a.session, a.run)
    t0, t1 = r['t0'], r['t1']
    fws = r.get('esp32_fw') or []
    envs = sorted({f.get('env') for f in fws})
    z = np.load(os.path.join(a.session, 'frames', f'{a.run}_frames.npz'))
    seg = swa_on_segments(z['t_send_ns'], z['mosi'])
    cmd_s = sum(t_last - t_first for t_first, t_last in seg)
    udp = udp_motor(os.path.join(a.session, 'pi', f'{a.run}.csv'))
    ev = os.path.join(a.session, 'pi', f'{a.run}.csv.events.txt')
    n_end = run_ends(ev) if os.path.exists(ev) else None
    esp = [s for t, s in serial_lines(one_file(a.session, 'esp32_*.txt'), t0) if t0 <= t <= t1 + 5.0]
    ser = dict(enabled=sum('Motor enabled' in s for s in esp), disabled=sum('Motor disabled' in s for s in esp),
               ibus_gap=sum('no byte for 20 ms' in s for s in esp), failsafe=sum('FAILSAFE' in s for s in esp))
    early = int(len(seg) == 1 and cmd_s - udp['on_s'] > a.end_tol_s)
    off = max(udp['off_inside'], max(ser['enabled'] - 1, 0), max((n_end or 0) - 1, 0)) + early
    code, why = (1, []) if off else (0, [])
    if code == 0:
        if len(seg) != 1 or cmd_s < MIN_LONG_S or len(envs) != 1 or envs[0] not in a.main_envs:
            code, why = 3, ['khong_du_dieu_kien']
        elif n_end is None or ser['enabled'] == 0:
            code, why = 3, ['thieu_bang_chung']
    row = dict(part='c', rep=1, frames='', bad_frames='', p_max_ms='', motor_off_count=off, t_stop_ms='',
               ok=int(code == 0))
    return code, why, [row], dict(run=a.run, envs=envs, swa_on_segments=len(seg), swa_on_s=cmd_s, udp=udp,
                                  run_end_distinct=n_end, serial=ser, early_end=early, end_tol_s=a.end_tol_s)


def stops_in(la, ch_cs, ch_en, ch_ibus):
    cs, en, ib = channel(la, ch_cs), channel(la, ch_en), channel(la, ch_ibus)
    t_end = cs[2]
    edges = [float(x) for x in cs[0][1:]]
    ib_bytes = [x[0] for x in uart_decode(ib)]
    out, start = [], edges[0] if edges else None
    for i, t in enumerate(edges):
        nxt = edges[i + 1] if i + 1 < len(edges) else None
        quiet_to = nxt if nxt is not None else t_end
        if quiet_to - t <= LINK_GAP_S:
            continue
        active = t - start >= MIN_ACTIVE_S
        start = nxt
        if not active:
            continue
        rec = dict(t_last_cs_s=t, en_before=level_at(en, t), t_stop_ms=None, ibus_after_ms=None, ibus_stopped=None)
        falls = [float(x) for k, x in enumerate(en[0]) if k and en[1][k] == 0 and en[1][k - 1] == 1 and t < x < quiet_to]
        if falls:
            rec['t_stop_ms'] = (falls[0] - t) * 1e3
        after = [b for b in ib_bytes if t < b < quiet_to]
        if after:
            rec['ibus_after_ms'] = (after[-1] + 10.0 / BAUD - t) * 1e3
        rec['ibus_stopped'] = not any(b > t + IBUS_STOP_MAX_S for b in after)
        rec['observed_s'] = quiet_to - t
        out.append(rec)
    return out


def part_d(a):
    reps = []
    for p in a.la:
        for s in stops_in(read_la(p), a.ch_cs, a.ch_en, a.ch_ibus):
            s['file'] = os.path.basename(p)
            reps.append(s)
    valid = [s for s in reps if s['en_before'] == 1]
    rows, fail, short = [], False, False
    for k, s in enumerate(valid, 1):
        ok = s['t_stop_ms'] is not None and s['t_stop_ms'] <= T_STOP_LIMIT_MS and s['ibus_stopped']
        if not ok and s['t_stop_ms'] is None and s['observed_s'] * 1e3 <= T_STOP_LIMIT_MS:
            short = True                       # file hết trước 100 ms: chưa biết
        elif not ok:
            fail = True
        rows.append(dict(part='d', rep=k, frames='', bad_frames='', p_max_ms='', motor_off_count='',
                         t_stop_ms=s['t_stop_ms'], ok=int(ok)))
    code, why = (1, []) if fail else (0, [])
    if code == 0 and (len(valid) < REPS_D or short):
        code, why = 3, ['khong_du_dieu_kien']
    return code, why, rows, dict(stops=reps, valid=len(valid), need=REPS_D)


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Chấm T12 (spec S06): iBUS của H7')
    ap.add_argument('part', choices=('a', 'b', 'c', 'd'))
    ap.add_argument('--la', action='append', default=[], help='CSV thô Logic 2 (d: lặp lại được)')
    ap.add_argument('--ch-ibus', help='tên cột kênh iBUS trong CSV')
    ap.add_argument('--ch-en', help='tên cột kênh EN (GPIO45)')
    ap.add_argument('--ch-cs', help='tên cột kênh CS SPI1')
    ap.add_argument('--swa-expect', type=int, choices=SWA_VALUES, default=None)
    ap.add_argument('--session', help='thư mục buổi hil_bench_session')
    ap.add_argument('--run', help='tên lượt (--run TÊN=.. của hil_bench_session)')
    ap.add_argument('--end-tol-s', type=float, default=END_TOL_S)
    ap.add_argument('--main-envs', nargs='+', default=list(MAIN_ENVS))
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    need = dict(a=('la', 'ch_ibus'), b=('session', 'run'), c=('session', 'run'), d=('la', 'ch_ibus', 'ch_en', 'ch_cs'))
    miss = [k for k in need[a.part] if not getattr(a, k)]
    if a.part == 'b' and a.la and not a.ch_ibus:
        miss.append('ch_ibus')
    if a.part in ('a', 'b') and len(a.la) > 1:
        print('lỗi đầu vào: a, b nhận một file --la', file=sys.stderr)
        return 2
    if miss:
        print(f'lỗi đầu vào: thiếu {", ".join("--" + k.replace("_", "-") for k in miss)}', file=sys.stderr)
        return 2
    try:
        code, why, rows, summ = dict(a=part_a, b=part_b, c=part_c, d=part_d)[a.part](a)
    except (OSError, KeyError, ValueError) as exc:
        print(f'lỗi đầu vào: {exc}', file=sys.stderr)
        return 2
    summ = dict(part=a.part, exit_code=code, **summ)
    os.makedirs(a.out, exist_ok=True)
    write_csv(os.path.join(a.out, f'T12_{a.part}.csv'), rows)
    with open(os.path.join(a.out, f'T12_{a.part}_summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1, default=str)
    print(json.dumps(summ, ensure_ascii=False, default=str))
    return stm.report_result(code, why)


if __name__ == '__main__':
    raise SystemExit(main())
