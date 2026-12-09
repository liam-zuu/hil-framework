#!/usr/bin/env python3
"""
s06_t12_check.py — chấm T12 của spec S06 (iBUS giả lập của H7; Liam 31/10 "Duyệt T12", 02/11 lượt riêng).

Hướng làm Liam chọn 17/11 ở CODE_S06 (`03_CODE/docs/2026-11-15_Chuan_bi_S06_v1.md` mục 8.10 của repo luận văn):
một script, bốn lệnh con; file logic analyzer là CSV dữ liệu thô của Logic 2 (Options → Export Raw Data, CSV), script tự
giải mã UART; mốc "gói SPI cuối" của (d) lấy từ một kênh logic analyzer chỉ nghe chân CS của SPI1 (Pi → H7).

CSV thô của Logic 2 (dạng đã thấy ở `05_DATA/results/PWM_CAPTURE/2026-11-03_run04/digital.csv`): dòng đầu
`Time [s],<tên kênh>,...`, mỗi dòng một thời điểm có kênh đổi mức, dòng đầu có thể có giờ âm (mức ban đầu).
Tên kênh đưa bằng `--ch-ibus`, `--ch-en`, `--ch-cs` (tên cột đúng như trong file, ví dụ `Channel 0`).

  a  Khung (spec T12 (a)): giải mã UART 115200 8N1 trên kênh iBUS (dây PD1 H7 → GPIO18 ESP32), gom byte thành
     gói theo tiêu đề như bộ đọc của ESP32 (T12C-2): gói mở ở byte đầu; đóng khi đủ 32 byte, hoặc khi sau một
     khoảng lặng > `SYNC_GAP_S` gặp `0x20 0x40`, hoặc khi lặng > `RX_TIMEOUT_S` (ESP32 bỏ gói đang đọc). Gói đúng:
     đủ 32 byte không lỗi khung (stop bit), tiêu đề `0x20 0x40`, tổng kiểm đúng, SWC (kênh 5) = 1000, SWA (kênh 7)
     = `--swa-expect`, 12 kênh còn lại = 1500. Chỉ bỏ gói mép ngắn hơn 32 byte khi gói đầu bắt đầu chưa tới một gói
     từ đầu file hoặc gói cuối kết thúc chưa tới `SYNC_GAP_S` trước cuối file (T12C-1).
     **Giới hạn (T12C-3, Liam 17/11 "Giữ chấm tĩnh, ghi giới hạn"):** logic analyzer không thấy bit SWA Pi gửi
     (MOSI byte 20 bit 3), nên file phải ghi trong một đoạn SWA giữ nguyên và người chạy nhập `--swa-expect`;
     việc SWA đổi theo bit và bộ lọc 3 frame kiểm qua MISO status ở hil_bench_session (I8), không trên dây.
     Không nhập `--swa-expect` thì SWA chỉ được là 1000 hoặc 2000 và kết luận tối đa mã 3. Cần ≥ 1 000 gói.
  b  Nhịp (spec T12 (b)): `--run` phải là lượt `--s06` hồ sơ `heavy` của `session.json` (tải T2, T12C-21).
     `P_max` cả lượt từ dòng `IBUS:` 10 s của H7 (log serial của hil_bench_session, giờ PC): phần chấm bắt đầu
     sau cửa sổ in cuối cùng trước `t0`, cửa sổ này phải rỗng (`frames=0`: iBUS tắt trước lượt), và kết thúc ở
     cửa sổ rỗng đầu tiên in sau `t1` (T12C-4); `win` liên tiếp, `total` cộng dồn khớp. Cửa sổ in sau t1 có lần
     bật mới thì đuôi lượt thiếu bằng chứng (R2-2). Lỗi ở cửa sổ xác định được trước đó vẫn cho mã 1. H7 không tính P qua một lần tắt iBUS
     (`ibus_gen.c`: `p_valid` = 0 khi tắt), nên hơn một lần bật (`en`) trong phần
     chấm → khoảng hở không có trong `P_max` → mã 1 (T12C-5). `P_max` trên dây: mọi đầu gói liền nhau của CSV
     thô (`--la`), cần ≥ 60 s từ đầu gói đầu tới hết byte cuối gói cuối giữ lại. Thiếu LA vẫn báo số đo H7.
     Việc file logic analyzer thuộc đúng lượt đó công cụ không kiểm được: người đo ghi vào `meta.yaml`.
  c  Lượt dài (spec T12 (c)): #fw trong session.json của lượt phải có SHA 12 chữ số hex khớp --expect-esp32,
     dirty=0 và env trong MAIN_ENVS.
     SWA Pi gửi bật liền ≥ 30 phút (MOSI byte 20 bit 3, frame log; thời gian tới frame đầu tiên đã tắt). Lần tắt
     ngoài lệnh (T12C-7) lấy số đếm lớn nhất từ các nguồn của phiên: (1) nhóm `#run_end` mà Pi **nhận**
     không muộn hơn frame cuối còn SWA bật: `pi/<lượt>.csv.raw.jsonl` (`t_mono_ns`, agv_logger) và `t_send_ns`
     của frame log cùng là `time.monotonic_ns()` trên Pi; chỉ đếm footer của nhóm trong summary logger.
     Giới hạn T12C-7 (Liam 18/11): nếu motor tắt ngoài lệnh trong khoảng trễ mạng ngay trước lệnh dừng của Pi,
     footer có thể tới sau frame SWA bật cuối. Khi đó không phân biệt được với tắt theo lệnh: Pi và ESP32 không
     có đồng hồ chung, MISO không mang EN. (2) Log serial ESP32 trong `[t0; t1]`: số `Motor enabled`
     − 1; (3) log UDP (`pi/<lượt>.csv`): số lần `motor_on` 1 → 0 mà sau đó lại 1. Bằng chứng phủ cả lượt (T12C-8):
     summary logger `closed`, một đoạn, `seq_holes` = 0 (logger đã chừa chỗ footer, nên nhóm `#run_end` mất cả
     3 bản vẫn thành lỗ), `consistent`; thấy nhóm footer sau frame bật cuối và CSV có mức 0 trước lần bật đầu.
     Pi phải nhận được dòng UDP motor_on=0 đầu tiên trước hoặc đúng giờ gửi frame SWA bật đầu tiên.
     Với serial laptop, cần dòng trước t0 và thấy cả Motor enabled/disabled trong lượt. Với `esp_port: null`
     (binary chính, agv_logger), lấy lần bật và lần tắt cuối trên WiFi như wifi_esp_window của hil_bench_session.
     Thứ tự (T12C-9): lượt không đủ điều kiện → mã 3; có lần tắt ngoài lệnh → mã 1; thiếu bằng chứng
     → mã 3; còn lại mã 0.
  d  Mất liên kết (spec T12 (d)): kênh CS, EN (GPIO45 ESP32, chỉ nghe), iBUS trong cùng file. CS lặng
     > `LINK_GAP_S` sau ≥ `MIN_ACTIVE_S` hoạt động là một lần dừng Pi; mốc = cạnh **lên** cuối của CS (giao dịch
     hoàn tất cuối, T12C-11). CS phải nghỉ cao suốt khoảng lặng, EN ở 1 lúc mốc và có byte iBUS trong
     `IBUS_PRE_S` trước mốc (T12C-10). EN phải xuống trong khoảng lặng, `t_stop_ms` = cạnh xuống − mốc ≤ 80 ms,
     giữ 0 tới hết khoảng lặng (T12C-12). Từ mốc + 80 ms tới hết khoảng lặng phải hết byte iBUS, kể cả byte
     đang phát (T12C-19, cách i; cuối byte = cạnh start + 10 bit ở 115200 baud, so hạn theo cùng luật §4).
     Start thiếu mẫu stop bit ở cuối capture sau hạn làm thiếu bằng chứng. Cần đúng 5 lần dừng hợp lệ
     và 5 lượt con trong session.json. Mỗi lượt con cần #fw như (c) và pi_stop.kind=kill, pi_stop.ssh_exit=0.
     NPZ có thể thiếu sau kill. Nhiều file --la được, file trùng SHA-256 bị từ chối (T12C-14).

Căn cứ số: 8 ms, 80 ms, ≥ 1 000 gói, 60 s, 30 phút, 5 lần: spec S06 T12 v3.5. Với P_max và t_stop, §4:
khoảng [x − u, x + u] chứa ngưỡng (kể cả đầu mút) → mã 3 chua_ket_luan khi đủ bằng chứng. Trên dây,
u = 1000/f + |x|·ppm·1e-6 (ms). f là tốc độ lấy mẫu digital. --la-ppm là cận sai số timebase của máy đo.
Cuối byte suy ra có thêm u_UART = (10·1000/115200)·r/(1−r) ms, với r = --baud-ppm·1e-6 là cận sai số
tương đối của baud phát. Baud thấp nhất cho thời lượng byte dài nhất. Người đo nhập cận có căn cứ cho
thiết bị đã dùng. Các CSV của (d) dùng chung f và các cận sai số. H7 dùng u = 0,1 ms, một
bước TIM6 theo spec (b), lấy cận bảo thủ dù P in hai chữ số thập phân. Đây là ước lượng do độ phân giải.
Giữ thời gian đo đến ns để khử sai số float (R2-6). `SYNC_GAP_S`, `RX_TIMEOUT_S`, `LINK_GAP_S`, `MIN_ACTIVE_S`,
`IBUS_PRE_S`, quy tắc "iBUS dừng" và `MAIN_ENVS` là [ĐỀ XUẤT CODE_S06].

Usage:
  python tools/s06_t12_check.py a --la ibus.csv --la-ppm <ppm> --ch-ibus IBUS --swa-expect 2000 --out <thư mục>
  python tools/s06_t12_check.py b --session <phiên> --run T2H --la ibus60s.csv --la-sample-hz <Hz> --la-ppm <ppm> --ch-ibus IBUS --out ..
  python tools/s06_t12_check.py c --session <phiên> --run T12C --expect-esp32 <sha> --out <thư mục>
  python tools/s06_t12_check.py d --session <phiên> --expect-esp32 <sha> --la stop.csv --ch-ibus IBUS --ch-en EN
         --ch-cs CS --la-sample-hz <Hz> --la-ppm <ppm> --baud-ppm <ppm UART> --out <thư mục>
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
import agv_logger  # noqa: E402
from protocol import CMD_SWA_ON  # noqa: E402

# ── spec S06 T12 ──
P_MAX_LIMIT_MS = 8.0
T_STOP_LIMIT_MS = 80.0
H7_P_UNCERTAINTY_MS = 0.1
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
LINK_GAP_S = 0.15         # H7 ngừng mở gói khi age_ms > IBUS_LINK_TIMEOUT_MS (50); gói đang phát vẫn hoàn tất
MIN_ACTIVE_S = 0.2        # trước lần dừng phải có ≥ 0,2 s CS hoạt động (mép file không phải lần dừng)
IBUS_PRE_S = 0.1          # iBUS phải đang phát trong 100 ms trước mốc
MAIN_ENVS = ('esp32-s3-devkitc-1', 'ladrc')   # env chính (PID) và ladrc, AGV platformio.ini; không s06_load
IBUS_WIN_S = 10.0         # cửa sổ dòng IBUS: của H7 (stm32h7 ibus_gen.h IBUS_GEN_WINDOW_US)
PRINT_DELAY_S = 1.0       # cận trễ in H7 + VCP tới giờ PC, giả định như s06_h7_serial print_delay_max_ms [ĐỀ XUẤT CODE_S06]
MOSI_SWA_BYTE = 20

COLUMNS = ['part', 'rep', 'frames', 'bad_frames', 'p_max_ms', 'motor_off_count', 't_stop_ms', 'ok']


class InputError(ValueError):
    pass


def ns_round(ms):
    return round(float(ms), 6)


def upper_limit_code(value_ms, u_ms, limit_ms):
    """§4: cả hai đầu mút thuộc khoảng bất định."""
    delta = ns_round(value_ms - limit_ms)
    if abs(delta) <= u_ms:
        return 3
    return int(delta > 0)


def la_uncertainty_ms(x_ms, hz, ppm):
    return 1000 / hz + abs(x_ms) * ppm * 1e-6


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
    """UART 8N1 → (các byte đã lấy mẫu stop bit, cạnh start còn thiếu mẫu ở cuối capture)."""
    ts, lv, t_end, _ = ch
    T = 1.0 / baud
    out, nxt = [], -np.inf
    for t0 in edges(ch, 0):
        if t0 < nxt:
            continue
        if t0 + 0.5 * T <= t_end and level_at(ch, t0 + 0.5 * T) != 0:
            continue
        if t0 + 9.5 * T > t_end:
            return out, t0
        b = 0
        for k in range(8):
            b |= level_at(ch, t0 + (1.5 + k) * T) << k
        out.append((t0, b, level_at(ch, t0 + 9.5 * T) == 1))
        nxt = t0 + 9.5 * T
    return out, None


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
    (s), thời lượng từ đầu gói đầu tới hết byte cuối của gói cuối được chấm (s)."""
    ch = channel(la, ch_name)
    if high_fraction(ch) < 0.5:
        raise InputError(f'kênh {ch_name!r} ở mức 0 quá nửa thời gian: UART nghỉ ở mức 1 (dây, cực tính?)')
    t_end, t_beg = ch[2], ch[3]
    decoded, _ = uart_decode(ch)
    frs = group_frames(decoded)
    res = [(f[0][0], frame_faults(f, swa_expect), f) for f in frs]
    dropped = 0
    if res and len(res[0][2]) < FRAME_LEN and res[0][0] - t_beg < FRAME_S:                       # T12C-1: có thể bị cắt ở đầu
        res, dropped = res[1:], dropped + 1
    if res and len(res[-1][2]) < FRAME_LEN and t_end - (res[-1][2][-1][0] + 10.0 / BAUD) < SYNC_GAP_S:
        res, dropped = res[:-1], dropped + 1
    gap = max((f[k + 1][0] - f[k][0] - 10.0 / BAUD for _, _, f in res for k in range(len(f) - 1)), default=0.0)
    span = min(t_end, res[-1][2][-1][0] + 10.0 / BAUD) - res[0][0] if res else 0.0
    return [(t, w) for t, w, _ in res], dropped, gap, round(span, 9)


def p_stats(starts):
    if len(starts) < 2:
        return None, None
    p = np.diff(np.asarray(starts, dtype=np.float64)) * 1e3
    return ns_round(p.min()), ns_round(p.max())


# ── hil_bench_session folder ──
LINE_RE = re.compile(r'^(\d\d):(\d\d):(\d\d)\.(\d{3}) > (.*)$')
IBUS_RE = re.compile(r'IBUS: win=(\d+) on=(\d+) frames=(\d+) P=(\d+)\.(\d\d)\.\.(\d+)\.(\d\d) ms n=(\d+) '
                     r'late=(\d+) tgap=(\d+) us en=(\d+) total=(\d+)')


class Missing(Exception):
    """Một file bằng chứng của buổi không có (T12C-17): mã 3 thieu_bang_chung, không phải lỗi đầu vào."""


def read_session(sdir):
    p = os.path.join(sdir, 'session.json')
    if not os.path.exists(p):
        raise InputError(f'không có {p}')
    with open(p, encoding='utf-8') as f:
        return json.load(f)


def session_run(sdir, name):
    sess = read_session(sdir)
    runs = [r for r in sess.get('runs', []) if r.get('name') == name]
    if len(runs) != 1:
        raise InputError(f'session.json: lượt {name!r} có {len(runs)} bản ghi, cần 1')
    r = runs[0]
    if 's06' in r and not isinstance(r['s06'], dict):
        raise InputError('session.json: s06 phải là object')
    if not all(isinstance(r.get(k), (int, float)) and math.isfinite(r[k]) for k in ('t0', 't1')):
        raise InputError(f'lượt {name!r} thiếu t0/t1')
    return sess, r


def firmware_reason(run, expect):
    fws = run.get('esp32_fw') or []
    if not fws or any(not isinstance(f, dict) or not {'sha', 'dirty', 'env'} <= f.keys() for f in fws):
        return 'thieu_bang_chung'
    if len(fws) == 1:
        f = fws[0]
        sha = f['sha']
        # The board prints 12 digits. The ledger may hold a shorter prefix or the full commit.
        if (isinstance(sha, str) and re.fullmatch('[0-9a-fA-F]{12}', sha) and sha.lower().startswith(expect.lower()[:12])
                and type(f['dirty']) is int and f['dirty'] == 0 and f['env'] in MAIN_ENVS):
            return None
    return 'khong_du_dieu_kien'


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
    origins = [(day - datetime.timedelta(days=k)).timestamp() for k in range(4)]
    ranked = sorted((float(np.min(np.abs(origin + rel_a - t_ref))), origin) for origin in origins)
    if ranked[0][0] == ranked[1][0]:
        raise InputError(f'{path}: hai ngày gốc cùng khoảng cách tới t0')
    best = ranked[0][1]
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
    i0 = pre[-1] if pre else -1
    res['pre_empty'] = bool(pre) and wins[i0]['frames'] == 0
    post = [i for i in range(i0 + 1, len(wins)) if wins[i]['t'] >= t1 and wins[i]['frames'] == 0]
    res['post_empty'] = bool(post)
    span = wins[i0 + 1:post[0] + 1 if post else len(wins)]
    restart = next((i for i, w in enumerate(span) if w['t'] >= t1 and w['en'] > 0), None)
    res['post_restart'] = restart is not None
    # T12V4-2: lỗi chỉ quy cho lượt ở cửa sổ có thể chồng lượt theo giờ: cửa sổ in lúc t (giờ PC) phủ
    # [t − IBUS_WIN_S − PRINT_DELAY_S, t]; bắt đầu chắc sau t1 thì không thuộc lượt, dù mất dòng báo lần bật
    # của lượt kế. Trước t0 chưa rỗng thì bỏ mọi cửa sổ có thể chứa giờ trước t0 (không chỉ cửa sổ đầu).
    observed = [w for w in span[:restart] if w['t'] - IBUS_WIN_S - PRINT_DELAY_S <= t1]
    if not res['pre_empty']:
        observed = [w for w in observed if w['t'] - IBUS_WIN_S - PRINT_DELAY_S >= t0]
    res['observed_p_max_ms'] = max((w['p_max_ms'] for w in observed if w['n']), default=None)
    res['observed_enables'] = sum(w['en'] for w in observed)
    prev = wins[i0] if pre else None
    for w in span:
        if prev and (w['win'] != prev['win'] + 1 or w['total'] != prev['total'] + w['frames']):
            res['gaps'].append(dict(after_win=prev['win'], win=w['win']))
        prev = w
    withp = [w for w in span if w['n'] > 0]
    res.update(windows=len(span), frames=sum(w['frames'] for w in span), late=sum(w['late'] for w in span),
               enables=sum(w['en'] for w in span),
               p_max_ms=max((w['p_max_ms'] for w in withp), default=None),
               p_min_ms=min((w['p_min_ms'] for w in withp), default=None),
               tgap_max_us=max((w['tgap_us'] for w in span), default=None),
               covered=res['pre_empty'] and res['post_empty'] and not res['post_restart'])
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
    with open(csv_path, newline='', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        if not {'log_seq', 'motor_on'} <= set(reader.fieldnames or []):
            raise InputError(f'{csv_path}: thiếu cột log_seq, motor_on')
        ordered = sorted((int(r['log_seq']), int(r['motor_on'])) for r in reader)
    motor = [m for _, m in ordered]
    if any(m not in (0, 1) for m in motor):
        raise InputError(f'{csv_path}: motor_on phải là 0 hoặc 1')
    any_on = 1 in motor
    rises = sum(a == 0 and b == 1 for a, b in zip(motor, motor[1:]))
    return dict(rows=len(motor), any_on=any_on, off_inside=rises - int(any_on and motor[0] == 0),
                off_before_on=any_on and motor[0] == 0, off_after_on=any_on and motor[-1] == 0)


def udp_receive_times(raw_path, summary):
    """Replay the logger's source/schema checks and final segment placement, retaining Pi receive ns."""
    core = agv_logger.LoggerCore(strict=summary.get('mode') == 'strict', src_ip=summary.get('src_ip'))
    first_off_ns, footer_ns = None, {}
    with open(raw_path, encoding='utf-8') as f:
        for s in f:
            if not s.strip():
                continue
            d = json.loads(s)
            rx = d['t_mono_ns']
            kind, payload = core.feed_datagram(base64.b64decode(d['b64']), d.get('ip'), rx // 1000)
            if kind == 'data' and first_off_ns is None and payload[agv_logger.COL['motor_on']].strip() == '0':
                first_off_ns = rx
            if kind == 'dut_event' and payload.startswith('#run_end,'):
                # Logger groups by receive µs. Keep ns for the comparison to the Pi frame.
                observation = core.footer_obs[-1]
                footer_ns.setdefault(observation, rx)
            core.events.clear()
    groups = {(s['segment'], g['last_data_seq']) for s in summary.get('segments') or []
              for g in s.get('run_end_groups') or []}
    ends = {}
    assigned, _, _ = core.assign_footers(with_rx=True)
    for segment, observations in assigned.items():
        for observation in observations:
            key = (segment, observation[1])
            if key in groups:
                rx = footer_ns[observation]
                ends[key] = min(ends.get(key, rx), rx)
    return first_off_ns, groups, ends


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
    fr, dropped, gap, _ = wire_frames(read_la(a.la[0]), a.ch_ibus, a.swa_expect)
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
                byte_gap_max_ms=ns_round(gap * 1e3), swa_expect=a.swa_expect, p_min_ms=p_min, p_max_ms=p_max,
                first_bad_s=[f[0] for f in bad[:5]],
                limit='SWA chỉ chấm tĩnh (T12C-3, Liam 17/11): SWA đổi theo MOSI kiểm ở hil_bench_session I8')
    return code, why, [row], summ


def part_b(a):
    _, r = session_run(a.session, a.run)
    profile = r.get('s06', {}).get('profile')
    try:
        wins = ibus_windows(serial_lines(one_file(a.session, 'h7_*.txt'), r['t0']))
        h7 = h7_part(wins, r['t0'], r['t1'])
    except Missing as exc:
        h7 = dict(missing=str(exc), p_max_ms=None, enables=0, frames=0, covered=False, gaps=[])
    h7_p = h7['p_max_ms']
    h7['u_ms'] = H7_P_UNCERTAINTY_MS
    h7_code = None if h7_p is None else upper_limit_code(h7_p, h7['u_ms'], P_MAX_LIMIT_MS)
    observed_p = h7.get('observed_p_max_ms')
    h7_fault = (observed_p is not None and upper_limit_code(observed_p, h7['u_ms'], P_MAX_LIMIT_MS) == 1
                or h7.get('observed_enables', 0) > 1)
    wire = wire_code = None
    if a.la:
        fr, _, gap, span = wire_frames(read_la(a.la[0]), a.ch_ibus)
        p_min, p_max = p_stats([f[0] for f in fr])
        u_ms = la_uncertainty_ms(p_max, a.la_sample_hz, a.la_ppm) if p_max is not None else None
        wire = dict(frames=len(fr), capture_s=span, p_min_ms=p_min, p_max_ms=p_max,
                    byte_gap_max_ms=ns_round(gap * 1e3), sample_hz=a.la_sample_hz, ppm=a.la_ppm, u_ms=u_ms)
        if p_max is not None:
            wire_code = upper_limit_code(p_max, u_ms, P_MAX_LIMIT_MS)
    if profile != 'heavy':
        code, why = 3, ['khong_du_dieu_kien']
    elif wire_code == 1 or h7_fault:
        code, why = 1, []
    elif wire is not None and (wire_code is None or wire['capture_s'] < MIN_WIRE_S):
        code, why = 3, ['khong_du_dieu_kien']
    elif wire is None or not h7['covered'] or h7['gaps'] or h7_code is None:
        code, why = 3, ['thieu_bang_chung']
    elif 3 in (wire_code, h7_code):
        code, why = 3, ['chua_ket_luan']
    else:
        code, why = 0, []
    vals = [x for x in (h7_p, wire and wire['p_max_ms']) if x is not None]
    row = dict(part='b', rep=1, frames=h7['frames'], bad_frames='', p_max_ms=max(vals) if vals else None,
               motor_off_count='', t_stop_ms='', ok=int(code == 0))
    return code, why, [row], dict(h7=h7, wire=wire, run=a.run, profile=profile)


def part_c(a):
    sess, r = session_run(a.session, a.run)
    wifi_only = 'esp_port' in sess and sess['esp_port'] is None
    t0, t1 = r['t0'], r['t1']
    fws = r.get('esp32_fw') or []
    envs = sorted({str(f.get('env')) for f in fws if isinstance(f, dict)})
    out = dict(run=a.run, envs=envs, esp32_fw=fws, expect_esp32=a.expect_esp32,
               esp_source='wifi' if wifi_only else 'wifi+serial', missing=[])
    seg = early = None
    try:
        with np.load(need(os.path.join(a.session, 'frames', f'{a.run}_frames.npz'))) as z:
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
        first_off, groups, ends = udp_receive_times(need(os.path.join(a.session, 'pi', f'{a.run}.csv.raw.jsonl')), summ)
        if groups - set(ends):
            cover.append(f'nhóm #run_end không có trong file thô: {sorted(groups - set(ends))}')
        if seg is not None and len(seg) == 1:
            last_on = seg[0][1]
            out.update(first_udp_off_ns=first_off, first_swa_on_ns=seg[0][0])
            if first_off is None or first_off > seg[0][0]:
                cover.append('thiếu dòng UDP motor_on=0 nhận trước hoặc đúng frame SWA bật đầu')
            early = sorted(L for (_, L), t in ends.items() if t <= last_on)
            n_cmd = sum(1 for t in ends.values() if t > last_on)
        out['run_end'] = dict(groups=len(ends), before_last_on=early, after_last_on=n_cmd)
    except Missing as exc:
        out['missing'].append(str(exc))
    try:
        udp = udp_motor(need(os.path.join(a.session, 'pi', f'{a.run}.csv')))
        out['udp'] = udp
    except Missing as exc:
        out['missing'].append(str(exc))
        udp = None
    out['logger_cover'] = cover
    ser = None
    if not wifi_only:
        try:
            lines = serial_lines(one_file(a.session, 'esp32_*.txt'), t0)
            esp = [s for t, s in lines if t0 <= t <= t1]
            ser = dict(before_t0=any(t < t0 for t, _ in lines),
                       enabled=sum('Motor enabled' in s for s in esp), disabled=sum('Motor disabled' in s for s in esp),
                       ibus_gap=sum('no byte for 20 ms' in s for s in esp), failsafe=sum('FAILSAFE' in s for s in esp))
        except Missing as exc:
            out['missing'].append(str(exc))
    out['serial'] = ser
    off = max(len(early or []), max(ser['enabled'] - 1, 0) if ser else 0, udp['off_inside'] if udp else 0)
    out['motor_off_count'] = off
    fw_reason = firmware_reason(r, a.expect_esp32)
    motor_covered = udp is not None and udp['off_before_on'] and (
        udp['off_after_on'] if wifi_only else ser and ser['before_t0'] and ser['enabled'] and ser['disabled'])
    evidence = not out['missing'] and not cover and n_cmd and motor_covered
    if fw_reason:
        code, why = 3, [fw_reason]
    elif seg is not None and (len(seg) != 1 or out['swa_on_s'] < MIN_LONG_S):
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


def stops_in(la, ch_cs, ch_en, ch_ibus, hz, ppm, baud_ppm):
    cs, en, ib = channel(la, ch_cs), channel(la, ch_en), channel(la, ch_ibus)
    t_end = cs[2]
    cs_t = [float(x) for x in cs[0][1:]]
    rises = edges(cs, 1)
    en_up, en_dn = edges(en, 1), edges(en, 0)
    decoded, cut_start = uart_decode(ib)
    ib_bytes = [x[0] for x in decoded]
    byte_ms = 10_000 / BAUD
    uart_u_ms = byte_ms * baud_ppm / (1_000_000 - baud_ppm)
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
        rec = dict(t_mark_s=mark, cs_idle=level_at(cs, t) == 1, observed_ms=ns_round((quiet_to - t) * 1e3),
                   t_stop_ms=None, u_ms=None, en_up_again=None, ibus_after_deadline=None, why=[], valid=False, ok=False)
        if not rec['cs_idle']:
            rec['why'].append('cs_khong_nghi_cao')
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
        rec['valid'] = not rec['why']
        byte_ends_ms = [ns_round((b - mark) * 1e3 + byte_ms) for b in ib_bytes if mark < b < quiet_to]
        rec['last_byte_end_ms'] = max(byte_ends_ms, default=None)
        rec['last_byte_u_ms'] = (la_uncertainty_ms(rec['last_byte_end_ms'], hz, ppm) + uart_u_ms
                                 if byte_ends_ms else None)
        byte_codes = [upper_limit_code(end, la_uncertainty_ms(end, hz, ppm) + uart_u_ms, T_STOP_LIMIT_MS)
                      for end in byte_ends_ms]
        rec['ibus_after_deadline'] = byte_codes.count(1)
        falls = [x for x in en_dn if mark < x < quiet_to]
        if falls:
            rec['t_stop_ms'] = ns_round((falls[0] - mark) * 1e3)
            rec['u_ms'] = la_uncertainty_ms(rec['t_stop_ms'], hz, ppm)
            rec['en_up_again'] = any(falls[0] < x < quiet_to for x in en_up)
        if rec['valid']:
            en_code = upper_limit_code(rec['t_stop_ms'], rec['u_ms'], T_STOP_LIMIT_MS) if falls else 1
            if cut_start is not None and mark + T_STOP_LIMIT_MS / 1e3 <= cut_start <= quiet_to:
                rec['why'].append('ibus_start_bi_cat')
                rec['cut_start_s'] = cut_start
            if en_code == 1 or rec['en_up_again'] or rec['ibus_after_deadline']:
                rec['code'] = 1
            elif rec['why'] or en_code == 3 or 3 in byte_codes:
                rec['code'] = 3
            else:
                rec['code'] = 0
        rec['ok'] = rec.get('code') == 0
        out.append(rec)
    return out


def part_d(a):
    session_checks = []
    sess = read_session(a.session) if os.path.isfile(os.path.join(a.session, 'session.json')) else {}
    if not isinstance(sess, dict):                                  # T12V4-6
        raise InputError('session.json: phải là object')
    runs = sess.get('runs', [])
    if not isinstance(runs, list) or not all(isinstance(run, dict) for run in runs):
        raise InputError('session.json: runs phải là danh sách lượt con')
    if len(runs) > REPS_D:
        raise InputError(f'session.json: {len(runs)} lượt con, N = {REPS_D}')
    names = set()
    for run in runs:
        name = run.get('name')
        if not name or name in names:
            raise InputError('session.json: lượt con thiếu tên hoặc trùng tên')
        names.add(name)
        stop = run.get('pi_stop') or {}
        if not isinstance(stop, dict):
            raise InputError(f'{name}: pi_stop phải là object')
        why = firmware_reason(run, a.expect_esp32)
        if not why and (stop.get('kind') != 'kill' or type(stop.get('ssh_exit')) is not int or stop['ssh_exit'] != 0):
            why = 'thieu_bang_chung' if not {'kind', 'ssh_exit'} <= stop.keys() else 'khong_du_dieu_kien'
        session_checks.append(dict(name=name, esp32_fw=run.get('esp32_fw'), pi_stop=stop, reason=why))
    hashes = {}
    for p in a.la:
        h = hashlib.sha256(open(p, 'rb').read()).hexdigest()
        if h in hashes:
            raise InputError(f'{p} trùng nội dung với {hashes[h]} (SHA-256): một lần dừng không đếm hai lần')
        hashes[h] = p
    reps = []
    for p in a.la:
        for s in stops_in(read_la(p), a.ch_cs, a.ch_en, a.ch_ibus, a.la_sample_hz, a.la_ppm, a.baud_ppm):
            s['file'] = os.path.basename(p)
            reps.append(s)
    valid_all = [s for s in reps if s.get('valid')]
    # T12V4-5: N định trước = 5 lần đầu theo thứ tự file --la rồi theo giờ; lần dư chỉ báo, không chấm,
    # không làm mất lỗi của các lần định trước.
    valid, extra = valid_all[:REPS_D], valid_all[REPS_D:]
    rows = [dict(part='d', rep=k, frames='', bad_frames='', p_max_ms='', motor_off_count='',
                 t_stop_ms=s['t_stop_ms'], ok=int(s['ok'])) for k, s in enumerate(valid, 1)]
    if any(r['reason'] == 'khong_du_dieu_kien' for r in session_checks):
        code, why = 3, ['khong_du_dieu_kien']      # T12V4-4: đo sai cấu hình đã xác nhận, số đo giữ trong JSON
    elif any(s['code'] == 1 for s in valid):
        code, why = 1, []
    elif (len(runs) < REPS_D or any(r['reason'] == 'thieu_bang_chung' for r in session_checks)
          or any(s['why'] for s in valid)):
        code, why = 3, ['thieu_bang_chung']
    elif len(valid) < REPS_D or any(r['reason'] for r in session_checks):
        code, why = 3, ['khong_du_dieu_kien']
    elif any(s['code'] == 3 for s in valid):
        code, why = 3, ['chua_ket_luan']
    else:
        code, why = 0, []
    return code, why, rows, dict(stops=reps, valid=len(valid), extra_valid=len(extra), need=REPS_D,
                                 sample_hz=a.la_sample_hz,
                                 ppm=a.la_ppm, baud_ppm=a.baud_ppm, expect_esp32=a.expect_esp32,
                                 session_runs=session_checks)


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Chấm T12 (spec S06): iBUS của H7')
    ap.add_argument('part', choices=('a', 'b', 'c', 'd'))
    ap.add_argument('--la', action='append', default=[], help='CSV thô Logic 2 (d: lặp lại được)')
    ap.add_argument('--la-sample-hz', type=float, help='tốc độ lấy mẫu digital thực của Logic 2, Hz (b với LA, d)')
    ap.add_argument('--la-ppm', type=float, help='cận sai số timebase của LA, ppm (mọi --la)')
    ap.add_argument('--baud-ppm', type=float, help='cận sai số baud của UART phát so với 115200, ppm (d)')
    ap.add_argument('--expect-esp32', help='commit ESP32 trong sổ lượt (c, d)')
    ap.add_argument('--ch-ibus', help='tên cột kênh iBUS trong CSV')
    ap.add_argument('--ch-en', help='tên cột kênh EN (GPIO45)')
    ap.add_argument('--ch-cs', help='tên cột kênh CS SPI1')
    ap.add_argument('--swa-expect', type=int, choices=SWA_VALUES, default=None)
    ap.add_argument('--session', help='thư mục buổi hil_bench_session')
    ap.add_argument('--run', help='tên lượt (--run/--s06 TÊN của hil_bench_session)')
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    need_args = dict(a=('la', 'ch_ibus'), b=('session', 'run'), c=('session', 'run', 'expect_esp32'),
                     d=('la', 'ch_ibus', 'ch_en', 'ch_cs', 'session', 'expect_esp32'))
    miss = [k for k in need_args[a.part] if not getattr(a, k)]
    if a.part == 'b' and a.la and not a.ch_ibus:
        miss.append('ch_ibus')
    if a.la and a.part in ('b', 'd') and a.la_sample_hz is None:
        miss.append('la_sample_hz')
    if a.la and a.la_ppm is None:
        miss.append('la_ppm')
    if a.part == 'd' and a.baud_ppm is None:
        miss.append('baud_ppm')
    if a.la_ppm is not None and not (math.isfinite(a.la_ppm) and a.la_ppm >= 0):
        print('lỗi đầu vào: --la-ppm phải hữu hạn và không âm', file=sys.stderr)
        return 2
    if a.baud_ppm is not None and not 0 <= a.baud_ppm < 1_000_000:
        print('lỗi đầu vào: cần 0 <= --baud-ppm < 1000000', file=sys.stderr)
        return 2
    if a.expect_esp32 and not re.fullmatch('[0-9a-fA-F]{1,40}', a.expect_esp32):
        print('lỗi đầu vào: --expect-esp32 phải là SHA hoặc tiền tố SHA hex', file=sys.stderr)
        return 2
    if a.la_sample_hz is not None and not (math.isfinite(a.la_sample_hz) and a.la_sample_hz > 0):
        print('lỗi đầu vào: --la-sample-hz phải hữu hạn và dương', file=sys.stderr)
        return 2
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
