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
     gói theo tiêu đề như bộ đọc của ESP32 (T12C-2): gói mở ở byte đầu; đóng khi đủ 32 byte, hoặc khi sau một
     khoảng lặng > `SYNC_GAP_S` gặp `0x20 0x40`, hoặc khi lặng > `RX_TIMEOUT_S` (ESP32 bỏ gói đang đọc). Gói đúng:
     đủ 32 byte không lỗi khung (stop bit), tiêu đề `0x20 0x40`, tổng kiểm đúng, SWC (kênh 5) = 1000, SWA (kênh 7)
     = `--swa-expect`, 12 kênh còn lại = 1500. Gói ở mép file chỉ bị bỏ khi **có thể bị cắt** (T12C-1): gói đầu sai
     và bắt đầu chưa tới một gói từ đầu file, gói cuối sai và kết thúc chưa tới `SYNC_GAP_S` trước cuối file.
     **Giới hạn (T12C-3, Liam 17/11 "Giữ chấm tĩnh, ghi giới hạn"):** logic analyzer không thấy bit SWA Pi gửi
     (MOSI byte 20 bit 3), nên file phải ghi trong một đoạn SWA giữ nguyên và người chạy nhập `--swa-expect`;
     việc SWA đổi theo bit và bộ lọc 3 frame kiểm qua MISO status ở hil_bench_session (I8), không trên dây.
     Không nhập `--swa-expect` thì SWA chỉ được là 1000 hoặc 2000 và kết luận tối đa mã 3. Cần ≥ 1 000 gói.
  b  Nhịp (spec T12 (b)): `--run` phải là lượt `--s06` hồ sơ `heavy` của `session.json` (tải T2, T12C-21).
     `P_max` cả lượt từ dòng `IBUS:` 10 s của H7 (log serial của hil_bench_session, giờ PC): phần chấm bắt đầu
     sau cửa sổ in cuối cùng trước `t0`, cửa sổ này phải rỗng (`frames=0`: iBUS tắt trước lượt), và kết thúc ở
     cửa sổ rỗng đầu tiên in sau `t1` (T12C-4); `win` liên tiếp, `total` cộng dồn khớp. Thiếu → mã 3. H7 không
     tính P qua một lần tắt iBUS (`ibus_gen.c`: `p_valid` = 0 khi tắt), nên hơn một lần bật (`en`) trong phần
     chấm → khoảng hở không có trong `P_max` → mã 1 (T12C-5). `P_max` trên dây: mọi đầu gói liền nhau của CSV
     thô (`--la`), file phải dài ≥ 60 s và nằm trọn trong lúc iBUS phát (khoảng lặng khi tắt cũng thành P).
     Việc file logic analyzer thuộc đúng lượt đó công cụ không kiểm được: người đo ghi vào `meta.yaml`.
  c  Lượt dài (spec T12 (c)): binary chính (env trong `MAIN_ENVS`, đọc `#fw` UDP của lượt trong `session.json`),
     SWA Pi gửi bật liền ≥ 30 phút (MOSI byte 20 bit 3, frame log; thời gian tới frame đầu tiên đã tắt). Lần tắt
     ngoài lệnh (T12C-7) đếm từ ba nguồn, lấy lớn nhất: (1) nhóm `#run_end` (theo `last_data_seq`) mà Pi **nhận**
     không muộn hơn frame cuối còn SWA bật: `pi/<lượt>.csv.raw.jsonl` (`t_mono_ns`, agv_logger) và `t_send_ns`
     của frame log cùng là `time.monotonic_ns()` trên Pi; giờ nhận luôn muộn hơn lúc tắt thật, lần tắt theo lệnh
     chỉ xảy ra sau frame đó, nên không cần miễn trừ; (2) log serial ESP32 trong `[t0; t1]`: số `Motor enabled`
     − 1; (3) log UDP (`pi/<lượt>.csv`): số lần `motor_on` 1 → 0 mà sau đó lại 1. Bằng chứng phủ cả lượt (T12C-8):
     summary logger `closed`, một đoạn, `seq_holes` = 0 (logger đã chừa chỗ footer, nên nhóm `#run_end` mất cả
     3 bản vẫn thành lỗ), `consistent`; có nhóm `#run_end` theo lệnh; serial có `Motor enabled` và `Motor
     disabled`. Thứ tự (T12C-9): lượt không đủ điều kiện → mã 3; có lần tắt ngoài lệnh → mã 1; thiếu bằng chứng
     → mã 3; còn lại mã 0.
  d  Mất liên kết (spec T12 (d)): kênh CS, EN (GPIO45 ESP32, chỉ nghe), iBUS trong cùng file. CS lặng
     > `LINK_GAP_S` sau ≥ `MIN_ACTIVE_S` hoạt động là một lần dừng Pi; mốc = cạnh **lên** cuối của CS (giao dịch
     hoàn tất cuối, T12C-11). Lần dừng hợp lệ khi EN ở 1 lúc mốc và có byte iBUS trong `IBUS_PRE_S` trước mốc
     (T12C-10). Đạt khi: EN xuống trong khoảng lặng, `t_stop_ms` = cạnh xuống − mốc ≤ 100 ms, EN giữ 0 tới hết
     khoảng lặng (T12C-12), và không có byte iBUS nào bắt đầu sau cạnh xuống của EN ("iBUS dừng", T12C-19).
     Cần 5 lần hợp lệ (nhiều file `--la` được, file trùng SHA-256 bị từ chối, T12C-14).

Căn cứ số: 8 ms, 100 ms, ≥ 1 000 gói, 60 s, 30 phút, 5 lần: spec S06 dòng T12. `SYNC_GAP_S`, `RX_TIMEOUT_S`,
`LINK_GAP_S`, `MIN_ACTIVE_S`, `IBUS_PRE_S`, quy tắc "iBUS dừng" và `MAIN_ENVS` là [ĐỀ XUẤT CODE_S06, chưa vào
spec]. So ngưỡng sau khi làm tròn tới µs (T12C-16). Thẩm định: `03_CODE/docs/review/2026-11-17_Tham_dinh_S06_T12_*`.

Usage:
  python tools/s06_t12_check.py a --la ibus.csv --ch-ibus "Channel 0" --swa-expect 2000 --out <thư mục>
  python tools/s06_t12_check.py b --session <thư mục buổi> --run T2H --la ibus60s.csv --ch-ibus "Channel 0" --out ..
  python tools/s06_t12_check.py c --session <thư mục buổi> --run T12C --out <thư mục>
  python tools/s06_t12_check.py d --la stop1.csv [--la stop2.csv ...] --ch-ibus "Channel 0" --ch-en "Channel 1"
         --ch-cs "Channel 2" --out <thư mục>
Mã thoát: 0 đạt; 1 không đạt; 3 chưa đủ điều kiện hay thiếu bằng chứng (dòng `#ket_qua,ma=3,ly_do=..`);
2 lỗi đầu vào (không in `#ket_qua`).
"""
from __future__ import annotations

import argparse
import base64
import bisect
import csv
import datetime
import glob
import hashlib
import json
import math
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
FRAME_S = FRAME_LEN * 10.0 / BAUD          # 2,78 ms một gói liền
# ── tool parameters [ĐỀ XUẤT CODE_S06] ──
SYNC_GAP_S = 1e-3         # khoảng lặng trước một tiêu đề mới (giữa hai gói khoảng 4,2 ms)
RX_TIMEOUT_S = 20e-3      # ESP32 bỏ gói đang đọc khi 20 ms không có byte (ibus.c uart_read_bytes 20 ms)
LINK_GAP_S = 0.15         # Pi gửi frame 1 kHz; H7 ngừng iBUS sau 50 ms không frame (IBUS_LINK_TIMEOUT_MS)
MIN_ACTIVE_S = 0.2        # trước lần dừng phải có ≥ 0,2 s CS hoạt động (mép file không phải lần dừng)
IBUS_PRE_S = 0.1          # iBUS phải đang phát trong 100 ms trước mốc
MAIN_ENVS = ('esp32-s3-devkitc-1', 'ladrc')   # env chính (PID) và ladrc, AGV platformio.ini; không s06_load
MOSI_SWA_BYTE = 20

COLUMNS = ['part', 'rep', 'frames', 'bad_frames', 'p_max_ms', 'motor_off_count', 't_stop_ms', 'ok']


class InputError(ValueError):
    pass


def us_round(ms):
    return None if ms is None else round(float(ms), 3)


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
                tk = float(row[0])
                lv = [int(x) for x in row[1:]]
            except ValueError:
                raise InputError(f'{path}:{k}: không phải số: {row!r}')
            if not math.isfinite(tk):
                raise InputError(f'{path}:{k}: giờ không hữu hạn: {row[0]!r}')
            if any(x not in (0, 1) for x in lv):
                raise InputError(f'{path}:{k}: mức số phải là 0 hoặc 1: {row!r}')
            t.append(tk)
            v.append(lv)
    if len(t) < 2:
        raise InputError(f'{path}: quá ít dòng')
    t = np.asarray(t, dtype=np.float64)
    if np.any(np.diff(t) < 0):
        raise InputError(f'{path}: giờ không tăng dần')
    return names, t, np.asarray(v, dtype=np.uint8)


def channel(la, name):
    """Một kênh: (giờ các lần đổi mức, mức sau mỗi lần, giờ cuối file, giờ đầu file); dòng đầu là mức ban đầu."""
    names, t, v = la
    if name not in names:
        raise InputError(f'không có kênh {name!r} (có: {names})')
    x = v[:, names.index(name)]
    keep = np.concatenate(([True], x[1:] != x[:-1]))
    return t[keep], x[keep].astype(np.int8), float(t[-1]), float(t[0])


def high_fraction(ch):
    ts, lv, t_end, _ = ch
    d = np.diff(np.append(ts, t_end))
    return float(np.sum(d[lv == 1]) / np.sum(d)) if np.sum(d) > 0 else float(lv[-1])


def level_at(ch, t):
    ts, lv = ch[0], ch[1]
    i = bisect.bisect_right(ts, t) - 1
    return int(lv[i]) if i >= 0 else int(lv[0])


def edges(ch, to_level):
    """Giờ các cạnh đi tới mức `to_level` (không tính mức ban đầu)."""
    ts, lv = ch[0], ch[1]
    return [float(ts[i]) for i in range(1, len(ts)) if lv[i] == to_level]


def uart_decode(ch, baud=BAUD):
    """UART 8N1, LSB trước, không đảo: [(giờ cạnh start, byte, stop bit đúng)]. Byte có điểm lấy mẫu sau giờ
    cuối file thì bỏ (bị cắt ở mép)."""
    ts, lv, t_end, _ = ch
    T = 1.0 / baud
    out, nxt = [], -np.inf
    for t0 in edges(ch, 0):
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


def group_frames(bytes_):
    """Gom byte thành gói theo tiêu đề (T12C-2): đóng gói khi đủ 32 byte, khi lặng > RX_TIMEOUT_S, hoặc khi lặng
    > SYNC_GAP_S rồi gặp 0x20 0x40. Trả [(byte, …)] mỗi gói."""
    out, cur = [], []
    for i, x in enumerate(bytes_):
        if cur:
            gap = x[0] - cur[-1][0]
            hdr = x[1] == HEADER[0] and i + 1 < len(bytes_) and bytes_[i + 1][1] == HEADER[1]
            if len(cur) >= FRAME_LEN or gap > RX_TIMEOUT_S or (gap > SYNC_GAP_S and hdr):
                out.append(cur)
                cur = []
        cur.append(x)
    if cur:
        out.append(cur)
    return out


def frame_faults(fr, swa_expect=None):
    """Lỗi của một gói (danh sách rỗng = đúng)."""
    why = []
    if not all(ok for _, _, ok in fr):
        why.append('khung')
    b = [x[1] for x in fr]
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
    """Gói trên dây: [(giờ đầu gói, lỗi)], số gói mép bị bỏ vì có thể bị cắt, khoảng nghỉ byte lớn nhất trong gói
    (s), giờ đầu, cuối file."""
    ch = channel(la, ch_name)
    if high_fraction(ch) < 0.5:
        raise InputError(f'kênh {ch_name!r} ở mức 0 quá nửa thời gian: UART nghỉ ở mức 1 (dây, cực tính?)')
    t_end, t_beg = ch[2], ch[3]
    frs = group_frames(uart_decode(ch))
    res = [(f[0][0], frame_faults(f, swa_expect), f) for f in frs]
    dropped = 0
    if res and res[0][1] and res[0][0] - t_beg < FRAME_S:                       # T12C-1: có thể bị cắt ở đầu
        res, dropped = res[1:], dropped + 1
    if res and res[-1][1] and t_end - (res[-1][2][-1][0] + 10.0 / BAUD) < SYNC_GAP_S:
        res, dropped = res[:-1], dropped + 1
    gap = max((f[k + 1][0] - f[k][0] - 10.0 / BAUD for _, _, f in res for k in range(len(f) - 1)), default=0.0)
    return [(t, w) for t, w, _ in res], dropped, gap, t_beg, t_end


def p_stats(starts):
    if len(starts) < 2:
        return None, None
    p = np.diff(np.asarray(starts, dtype=np.float64)) * 1e3
    return us_round(p.min()), us_round(p.max())


# ── hil_bench_session folder ──
LINE_RE = re.compile(r'^(\d\d):(\d\d):(\d\d)\.(\d{3}) > (.*)$')
IBUS_RE = re.compile(r'IBUS: win=(\d+) on=(\d+) frames=(\d+) P=(\d+)\.(\d\d)\.\.(\d+)\.(\d\d) ms n=(\d+) '
                     r'late=(\d+) tgap=(\d+) us en=(\d+) total=(\d+)')


class Missing(Exception):
    """Một file bằng chứng của buổi không có (T12C-17): mã 3 thieu_bang_chung, không phải lỗi đầu vào."""


def session_run(sdir, name):
    p = os.path.join(sdir, 'session.json')
    if not os.path.exists(p):
        raise InputError(f'không có {p}')
    sess = json.load(open(p, encoding='utf-8'))
    runs = [r for r in sess.get('runs', []) if r.get('name') == name]
    if len(runs) != 1:
        raise InputError(f'session.json: lượt {name!r} có {len(runs)} bản ghi, cần 1')
    r = runs[0]
    if not all(isinstance(r.get(k), (int, float)) and math.isfinite(r[k]) for k in ('t0', 't1')):
        raise InputError(f'lượt {name!r} thiếu t0/t1')
    return r


def serial_lines(path, t_ref):
    """Log serial `HH:MM:SS.mmm > dòng` → [(giờ epoch, dòng)]. Qua nửa đêm (giờ lùi > 12 h) thì cộng ngày; ngày
    gốc của dòng đầu chọn trong 4 ngày tới ngày của `t_ref` sao cho dòng gần `t_ref` nhất cách nó ít nhất
    (T12C-6: buổi bắt đầu trước nửa đêm, lượt sau nửa đêm)."""
    rel, txt, prev, wrap = [], [], None, 0
    for s in open(path, encoding='utf-8', errors='replace'):
        m = LINE_RE.match(s.rstrip('\r\n'))
        if not m:
            continue
        sod = int(m[1]) * 3600 + int(m[2]) * 60 + int(m[3]) + int(m[4]) / 1000.0
        if prev is not None and sod < prev - 12 * 3600:
            wrap += 1
        prev = sod
        rel.append(sod + 86400.0 * wrap)
        txt.append(m[5])
    if not rel:
        return []
    day = datetime.datetime.fromtimestamp(t_ref).replace(hour=0, minute=0, second=0, microsecond=0)
    rel_a = np.asarray(rel)
    best = min((float(np.min(np.abs((day - datetime.timedelta(days=k)).timestamp() + rel_a - t_ref))),
                (day - datetime.timedelta(days=k)).timestamp()) for k in range(4))[1]
    return [(best + x, s) for x, s in zip(rel, txt)]


def one_file(sdir, pattern):
    fs = sorted(glob.glob(os.path.join(sdir, pattern)))
    if len(fs) > 1:
        raise InputError(f'{sdir}: có {len(fs)} file {pattern}, cần 1')
    if not fs:
        raise Missing(f'không có {pattern}')
    return fs[0]


def need(path):
    if not os.path.exists(path):
        raise Missing(f'không có {path}')      # không dùng relpath: lỗi khi buổi và thư mục chạy khác ổ đĩa
    return path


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
    """Phần chấm (T12C-4, 5): sau cửa sổ in cuối cùng trước t0 (phải rỗng), tới cửa sổ rỗng đầu tiên in sau t1."""
    res = dict(windows=0, frames=0, p_max_ms=None, p_min_ms=None, late=0, tgap_max_us=None, enables=0,
               gaps=[], pre_empty=None, post_empty=None, covered=False)
    pre = [i for i, w in enumerate(wins) if w['t'] <= t0]
    if not pre:
        return res
    i0 = pre[-1]
    res['pre_empty'] = wins[i0]['frames'] == 0
    post = [i for i in range(i0 + 1, len(wins)) if wins[i]['t'] >= t1 and wins[i]['frames'] == 0]
    res['post_empty'] = bool(post)
    if not post:
        return res
    span = wins[i0 + 1:post[0] + 1]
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
               tgap_max_us=max((w['tgap_us'] for w in span), default=None),
               covered=res['pre_empty'])
    return res


def swa_on_segments(t_send_ns, mosi):
    """Đoạn Pi gửi SWA bật (MOSI byte 20 bit 3): [(giờ frame bật đầu, giờ frame bật cuối, giờ frame tắt đầu
    tiên sau đó hay None)], ns, đồng hồ monotonic của Pi."""
    mosi = np.asarray(mosi)
    if mosi.ndim != 2 or mosi.shape[1] <= MOSI_SWA_BYTE:
        raise InputError(f'frame log: mosi có dạng {mosi.shape}, cần (n, ≥ {MOSI_SWA_BYTE + 1})')
    on = (mosi[:, MOSI_SWA_BYTE].astype(np.uint8) & CMD_SWA_ON) != 0
    t = np.asarray(t_send_ns, dtype=np.int64)
    if len(t) != len(on):
        raise InputError('frame log: t_send_ns và mosi khác số dòng')
    seg, k = [], 0
    while k < len(on):
        if on[k]:
            j = k
            while j + 1 < len(on) and on[j + 1]:
                j += 1
            seg.append((int(t[k]), int(t[j]), int(t[j + 1]) if j + 1 < len(on) else None))
            k = j + 1
        else:
            k += 1
    return seg


def udp_motor(csv_path):
    rows = list(csv.DictReader(open(csv_path, encoding='utf-8')))
    if rows and not {'log_seq', 'motor_on'} <= set(rows[0]):
        raise InputError(f'{csv_path}: thiếu cột log_seq, motor_on')
    rows.sort(key=lambda r: int(r['log_seq']))
    m = [int(r['motor_on']) for r in rows]
    return dict(rows=len(rows), off_inside=sum(1 for i in range(1, len(m)) if m[i - 1] == 1 and m[i] == 0
                                               and 1 in m[i + 1:]), any_on=1 in m)


def run_end_times(raw_path):
    """{last_data_seq: giờ Pi nhận sớm nhất (ns, monotonic)} từ các datagram `#run_end` của file thô logger."""
    out = {}
    for s in open(raw_path, encoding='utf-8'):
        s = s.strip()
        if not s:
            continue
        d = json.loads(s)
        txt = base64.b64decode(d['b64']).decode('utf-8', 'replace')
        for line in txt.splitlines():
            if line.startswith('#run_end,'):
                kv = dict(p.partition('=')[::2] for p in line.split(',')[1:])
                if kv.get('last_data_seq', '').isdigit():
                    L = int(kv['last_data_seq'])
                    out[L] = min(out.get(L, d['t_mono_ns']), d['t_mono_ns'])
    return out


def logger_cover(summary):
    """T12C-8: log UDP phủ cả lượt."""
    seg = summary.get('segments') or []
    why = []
    if summary.get('status') != 'closed':
        why.append(f"status {summary.get('status')}")
    if len(seg) != 1:
        why.append(f'{len(seg)} đoạn (cần 1)')
    if any(s.get('seq_holes', 0) for s in seg):
        why.append(f"seq_holes {sum(s.get('seq_holes', 0) for s in seg)}")
    if not all(s.get('consistent') for s in seg):
        why.append('không consistent')
    return why


# ── parts ──
def part_a(a):
    fr, dropped, gap, t_beg, t_end = wire_frames(read_la(a.la[0]), a.ch_ibus, a.swa_expect)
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
    summ = dict(frames=len(fr), bad_frames=len(bad), bad_kinds=kinds, edge_frames_dropped=dropped,
                byte_gap_max_ms=us_round(gap * 1e3), swa_expect=a.swa_expect, p_min_ms=p_min, p_max_ms=p_max,
                first_bad_s=[f[0] for f in bad[:5]],
                limit='SWA chỉ chấm tĩnh (T12C-3, Liam 17/11): SWA đổi theo MOSI kiểm ở hil_bench_session I8')
    return code, why, [row], summ


def part_b(a):
    r = session_run(a.session, a.run)
    profile = (r.get('s06') or {}).get('profile')
    try:
        wins = ibus_windows(serial_lines(one_file(a.session, 'h7_*.txt'), r['t0']))
        h7 = h7_part(wins, r['t0'], r['t1'])
    except Missing as exc:
        wins, h7 = None, dict(missing=str(exc), p_max_ms=None, enables=0, frames=0, covered=False, gaps=[])
    wire = None
    if a.la:
        fr, _, gap, t_beg, t_end = wire_frames(read_la(a.la[0]), a.ch_ibus)
        p_min, p_max = p_stats([f[0] for f in fr])
        wire = dict(frames=len(fr), capture_s=t_end - t_beg, p_min_ms=p_min, p_max_ms=p_max,
                    byte_gap_max_ms=us_round(gap * 1e3))
    h7_p = us_round(h7['p_max_ms'])
    fail = (h7_p is not None and h7_p > P_MAX_LIMIT_MS) or h7['enables'] > 1 or \
           (wire is not None and wire['p_max_ms'] is not None and wire['p_max_ms'] > P_MAX_LIMIT_MS)
    if profile != 'heavy':
        code, why = 3, ['khong_du_dieu_kien']
    elif fail:
        code, why = 1, []
    elif wire is not None and (wire['p_max_ms'] is None or wire['capture_s'] < MIN_WIRE_S):
        code, why = 3, ['khong_du_dieu_kien']
    elif not h7['covered'] or h7['gaps'] or h7_p is None or wire is None:
        code, why = 3, ['thieu_bang_chung']
    else:
        code, why = 0, []
    vals = [x for x in (h7_p, wire and wire['p_max_ms']) if x is not None]
    row = dict(part='b', rep=1, frames=h7['frames'], bad_frames='', p_max_ms=max(vals) if vals else None,
               motor_off_count='', t_stop_ms='', ok=int(code == 0))
    return code, why, [row], dict(h7=h7, wire=wire, run=a.run, profile=profile)


def part_c(a):
    r = session_run(a.session, a.run)
    t0, t1 = r['t0'], r['t1']
    envs = sorted({str(f.get('env')) for f in (r.get('esp32_fw') or [])})
    out = dict(run=a.run, envs=envs, missing=[])
    seg = early = None
    try:
        z = np.load(need(os.path.join(a.session, 'frames', f'{a.run}_frames.npz')))
        seg = swa_on_segments(z['t_send_ns'], z['mosi'])
    except Missing as exc:
        out['missing'].append(str(exc))
    if seg is not None:
        out['swa_on_segments'] = len(seg)
        if len(seg) == 1:
            a_ns, last_ns, off_ns = seg[0]
            out['swa_on_s'] = ((off_ns if off_ns is not None else last_ns) - a_ns) / 1e9
            out['swa_off_seen'] = off_ns is not None
    cover, n_cmd = [], None
    try:
        summ = json.load(open(need(os.path.join(a.session, 'pi', f'{a.run}.csv.summary.json')), encoding='utf-8'))
        cover = logger_cover(summ)
        ends = run_end_times(need(os.path.join(a.session, 'pi', f'{a.run}.csv.raw.jsonl')))
        groups = {g.get('last_data_seq') for s in summ.get('segments') or [] for g in s.get('run_end_groups') or []}
        if groups - set(ends):
            cover.append(f'nhóm #run_end không có trong file thô: {sorted(groups - set(ends))}')
        if seg is not None and len(seg) == 1:
            last_on = seg[0][1]
            early = sorted(L for L, t in ends.items() if t <= last_on)
            n_cmd = sum(1 for t in ends.values() if t > last_on)
        out['run_end'] = dict(groups=len(ends), before_last_on=early, after_last_on=n_cmd)
        udp = udp_motor(need(os.path.join(a.session, 'pi', f'{a.run}.csv')))
        out['udp'] = udp
    except Missing as exc:
        out['missing'].append(str(exc))
        udp = None
    out['logger_cover'] = cover
    try:
        esp = [s for t, s in serial_lines(one_file(a.session, 'esp32_*.txt'), t0) if t0 <= t <= t1]
        ser = dict(enabled=sum('Motor enabled' in s for s in esp), disabled=sum('Motor disabled' in s for s in esp),
                   ibus_gap=sum('no byte for 20 ms' in s for s in esp), failsafe=sum('FAILSAFE' in s for s in esp))
    except Missing as exc:
        out['missing'].append(str(exc))
        ser = None
    out['serial'] = ser
    off = max(len(early or []), max(ser['enabled'] - 1, 0) if ser else 0, udp['off_inside'] if udp else 0)
    out['motor_off_count'] = off
    cond_ok = (seg is not None and len(seg) == 1 and out.get('swa_on_s', 0) >= MIN_LONG_S
               and len(envs) == 1 and envs[0] in MAIN_ENVS)
    evidence = (not out['missing'] and not cover and early is not None and n_cmd and ser is not None
                and ser['enabled'] >= 1 and ser['disabled'] >= 1 and udp is not None and udp['any_on'])
    if seg is not None and not cond_ok:
        code, why = 3, ['khong_du_dieu_kien']
    elif off:
        code, why = 1, []
    elif seg is None or not evidence:
        code, why = 3, ['thieu_bang_chung']
    else:
        code, why = 0, []
    row = dict(part='c', rep=1, frames='', bad_frames='', p_max_ms='', motor_off_count=off, t_stop_ms='',
               ok=int(code == 0))
    return code, why, [row], out


def stops_in(la, ch_cs, ch_en, ch_ibus):
    cs, en, ib = channel(la, ch_cs), channel(la, ch_en), channel(la, ch_ibus)
    t_end = cs[2]
    cs_t = [float(x) for x in cs[0][1:]]
    rises = edges(cs, 1)
    en_up, en_dn = edges(en, 1), edges(en, 0)
    ib_bytes = [x[0] for x in uart_decode(ib)]
    out, start = [], cs_t[0] if cs_t else None
    for i, t in enumerate(cs_t):
        nxt = cs_t[i + 1] if i + 1 < len(cs_t) else None
        quiet_to = nxt if nxt is not None else t_end
        if quiet_to - t <= LINK_GAP_S:
            continue
        active = t - start >= MIN_ACTIVE_S
        start = nxt
        if not active:
            continue
        k = bisect.bisect_right(rises, t) - 1
        mark = rises[k] if k >= 0 else None
        rec = dict(t_mark_s=mark, cs_idle=level_at(cs, t + 1e-9) == 1, observed_ms=us_round((quiet_to - t) * 1e3),
                   t_stop_ms=None, en_up_again=None, ibus_after_en=None, why=[])
        if mark is None:
            rec['why'].append('khong_co_giao_dich_hoan_tat')
            out.append(rec)
            continue
        rec['en_before'] = level_at(en, mark)
        rec['ibus_before'] = any(mark - IBUS_PRE_S <= b <= mark for b in ib_bytes)
        if rec['en_before'] != 1:
            rec['why'].append('en_0_truoc_moc')
        if not rec['ibus_before']:
            rec['why'].append('ibus_khong_phat_truoc_moc')
        falls = [x for x in en_dn if mark < x < quiet_to]
        if falls:
            rec['t_stop_ms'] = us_round((falls[0] - mark) * 1e3)
            rec['en_up_again'] = any(falls[0] < x < quiet_to for x in en_up)
            rec['ibus_after_en'] = sum(1 for b in ib_bytes if falls[0] < b < quiet_to)
        rec['valid'] = not rec['why']
        rec['ok'] = bool(rec['valid'] and falls and rec['t_stop_ms'] <= T_STOP_LIMIT_MS and not rec['en_up_again']
                         and rec['ibus_after_en'] == 0)
        out.append(rec)
    return out


def part_d(a):
    hashes = {}
    for p in a.la:
        h = hashlib.sha256(open(p, 'rb').read()).hexdigest()
        if h in hashes:
            raise InputError(f'{p} trùng nội dung với {hashes[h]} (SHA-256): một lần dừng không đếm hai lần')
        hashes[h] = p
    reps = []
    for p in a.la:
        for s in stops_in(read_la(p), a.ch_cs, a.ch_en, a.ch_ibus):
            s['file'] = os.path.basename(p)
            reps.append(s)
    valid = [s for s in reps if s.get('valid')]
    rows = [dict(part='d', rep=k, frames='', bad_frames='', p_max_ms='', motor_off_count='',
                 t_stop_ms=s['t_stop_ms'], ok=int(s['ok'])) for k, s in enumerate(valid, 1)]
    if any(not s['ok'] for s in valid):
        code, why = 1, []
    elif len(valid) < REPS_D:
        code, why = 3, ['khong_du_dieu_kien']
    else:
        code, why = 0, []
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
    ap.add_argument('--run', help='tên lượt (--run/--s06 TÊN của hil_bench_session)')
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    need_args = dict(a=('la', 'ch_ibus'), b=('session', 'run'), c=('session', 'run'),
                     d=('la', 'ch_ibus', 'ch_en', 'ch_cs'))
    miss = [k for k in need_args[a.part] if not getattr(a, k)]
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
    except (OSError, KeyError, ValueError, IndexError, TypeError) as exc:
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
