#!/usr/bin/env python3
"""
s06_z8_check.py — "đủ tải" của spec S06 v3.6 [Z8] theo cửa sổ: encoder 10 ms, PWM theo khoảng in `PWMdma` của
H7, relay 100 ms, IMU theo tiêu chí thông lượng T4 (2); cho khối tải nặng của T1, T2, T10 (`--test heavy`) và cho
"Kiểm đủ tải" của T3–T6 (`--test T3|T3b|T4|T5|T6`, tác vụ **nền** của phép đó theo ma trận dòng 79–85).
Một cửa sổ không đạt là lượt không đạt (spec Z8).

Written by Claude (CODE_S06, 29/11/2026; phiên CODE `local_54b58787` giao, C5 của hướng dẫn buổi bàn S06 nền).
Sửa sau Codex Sol vòng 1/2 (`tra_loi.md`, S6G-1…S6G-8, S6G-14) và vòng 2/2 (`tra_loi_vong2.md`, cùng thư mục
`03_CODE/docs/review/raw/2026-11-29_Sol_S06_go_chan_vong1/`): các gạch "[S6G-n]" dưới; "[v2]" là phần sửa sau vòng 2;
"[v3]" là sửa hẹp sau vòng 3 (`tra_loi_vong3.md`; Liam 29/11 ~23:1x ở CODE: "sửa hẹp, không Sol vòng 4").
Bổ sung cho `tools/s06_load_activity.py`, không thay nó.

Đầu vào: `frames.npz` (run_hil.py --frame-log, có manifest), `esp32_events.txt` (s06_logger.py: dòng E đọc count
4 bánh mỗi 1 ms, dòng P mỗi lần ghi compare, dòng S mỗi 1 s, dòng J mỗi report IMU ở cổng SPI, các mốc lượt và dòng
`#cfg`), log serial H7, affine `--clock-affine OFFSET RATE` của s06_clock_sync.py (t_pi_us = OFFSET + RATE·t_esp_us,
cùng quy ước T3b, T6).

Log serial H7 [v2, S6G-5]: hai dạng dòng, nhận cả hai: `HH:MM:SS.mmm > <dòng>` của `hil_bench_session.py`
(`SerialLog`, `h7_COM3.txt`: giờ đồng hồ tường **của laptop**, `time.time()`, 1 ms; qua nửa đêm thì cộng một ngày khi
giờ lùi quá 12 h) và `<t_pc_us>\\t<dòng>` của `h7_serial_capture.py` (`time.monotonic_ns` của máy ghi). Cả hai đều
**không** phải giờ Pi, nên giờ log H7 được hiệu chuẩn sang giờ Pi bằng hai mốc của chính H7 trong đoạn link của lượt:
  * `SPI link up at t=U ms`: H7 in khi vòng chính thấy frame đầu tiên (`main.c` hil `f5b67e4` 586–594) → giờ Pi của
    frame đầu tiên trong frames.npz;
  * `SPI link lost …` + `Link period: N frames, … up_ms=U`: H7 in khi quá `SPI_LINK_TIMEOUT_MS` = 50 ms không có frame
    (`main.c` 56, 663–686) → giờ Pi của frame cuối + 50 ms (thêm ≤ 2 ms do tick 1 ms, cộng vào bất định).
  Đoạn link của lượt: `--session session.json --session-run TÊN` chọn đoạn có dòng link up trong [t0; t1] của lượt
  (`hil_bench_session.py` ghi `runs[].t0`, `t1` cùng đồng hồ với `h7_COM3.txt`); TÊN phải khớp tên file theo cách
  `hil_bench_session` đặt (`<TÊN>_frames.npz`, thư mục `<TÊN>_esp`), không thì mã 2 (gõ nhầm lượt) [v3, S6G-5];
  trong khoảng đó có hơn một dòng link
  up hay có dòng khởi động H7 → H7 mất link hay khởi động lại giữa lượt, mã 1. Không có `--session`: đoạn duy nhất có
  N = số frame của frames.npz (±1); không có hay nhiều đoạn → mã 3. N lệch số frame quá 1 → mã 3.
  Giờ Pi ước lượng t̂ = A0 + (t_log − t_up)·r, r từ hai mốc, |r − 1| ≤ 1 000 ppm [ĐỀ XUẤT CODE: thạch anh hai máy và
  NTP slew ≪ 1 000 ppm; lệch hơn là đồng hồ máy ghi nhảy] + ε'/(khoảng giữa hai mốc) (trễ in riêng của hai mốc),
  không thì mã 3. Nội suy tuyến tính giữa hai mốc giữ sai số mốc trong [0; ε'] dù r ước lệch. Mỗi dòng (kể cả hai mốc) tới máy ghi sau khi
  H7 xếp nó vào hàng in một khoảng δ ∈ [0; ε], nên t̂ lệch giờ xếp hàng thật trong [−ε'; ε'], ε' = ε + 2 ms + độ phân
  giải log. **ε = `--deliver-us` mặc định 500 000 µs [v2, S6G-5]**: từ vòng chính H7 in qua vòng đệm 4 096 B đẩy bằng
  ngắt TXE của USART3 (`main.c` 87–113; chỉ lúc khởi động mới in chặn): byte cuối của vòng đầy ra khỏi UART sau
  4 096 × 10 / 115 200 = 355,6 ms; `SerialLog` đọc với `timeout` 0,1 s (`hil_bench_session.py` 123) nên ghi giờ sau
  ≤ 100 ms nữa; còn 44,4 ms cho trễ USB của ST-LINK VCP và lập lịch luồng [quy ước, chưa đo]. Vòng đầy thì H7 bỏ ký tự
  và đếm `print_drop` (dòng `S06log`), xem "Toàn vẹn log H7".

Điều kiện chung (mọi phép):
  * Lượt chọn qua `run_marks` (`--run`). Bộ đếm mất dữ liệu của chính lượt (`#run_end`: enc_ovf_run, ev_qdrop_run,
    log_qdrop_run; `#run_stats`: log_send_err_run) > 0 → mã 1 (Z19), đọc **trước** mọi nhánh mã 3 [v2, S6G-1, S6G-2].
    Thiếu `#run_start` hay `#run_end` (timestamp_us) → mã 3 `khong_du_dieu_kien` (§4.3). Thứ tự mã: thất bại (1) trước
    không đủ điều kiện (3) trước thiếu bằng chứng (3) [v2, S6G-1].
  * Đủ luồng [S6G-2]: frame Pi đủ theo manifest (`s06_frames_decode.manifest_check`); mọi qseq (P, S, J, mốc) của lượt
    có đúng một dòng (`s06_stream.qseq_stream`); khi encoder là tác vụ chấm, luồng E đủ theo số đọc của producer
    (`s06_stream.enc_stream`); không nhận được dòng E nào (hay chỉ một) mà producer báo `enc_reads_run` > 0 cũng là
    mất dữ liệu [v3, S6G-2]. Mất → mã 1 (Z19); thiếu mốc producer → mã 3.
  * Phạm vi [v2, S6G-7]: `heavy` = khối `heavy_block` của manifest, 0 ≤ a < b ≤ số frame, và cả khối phải nằm trong
    [#run_start; #run_end] [S6G-1]. Phép T3–T6: **[lo; #run_end]**, lo = max(#run_start, frame Pi đầu tiên).
    Chỉ lượt **mở logger trước** (`session.json` ghi `s06.logger_first` cho lượt) được bắt đầu chấm từ frame Pi đầu,
    khi frame đó ≤ `--start-max-s` (mặc định 10 s [ĐỀ XUẤT CODE, chờ THESIS khóa]: `hil_bench_session.py` chạy
    run_hil.py sau 4 s, `S06_PLANT_AFTER_S`, cộng thời gian khởi động plant) sau #run_start; lượt khác (plant chạy
    trước, logger sau 2 s) phải có frame Pi trước #run_start [v3, S6G-7]. Sai → mã 3 `khong_du_dieu_kien`. Frame Pi
    cuối cùng trước #run_end → phần cuối lượt không có tải: mã 1. Lưới cửa sổ luôn bắt đầu từ `#run_start`.
  * **Mỗi tác vụ chấm, mỗi bánh, phải có ít nhất một cửa sổ chấm được** [S6G-3]; không có → mã 3.
  * Lỗi đầu vào (mã 2) không in dòng `#ket_qua` (spec CB1) [v2, S6G-13].

Toàn vẹn log H7 [v2, S6G-6], trên các dòng của đoạn link của lượt: (a) `print_drop` của các dòng `S06log` không tăng;
(b) mỗi khối in trọn (giữa hai dòng `---`, `main.c` 238–415: mỗi khối 0,5 s in đúng một dòng `Relay:`, một dòng
`S06log:`, rồi `---`) có đúng một dòng `Relay:` và một dòng `S06log:`; (c) hai dòng `PWMdma` liền nhau cách nhau
≤ 5 khối (khối cách nhau ≥ 500 ms theo tick H7 và dòng PWM in ở khối đầu tiên ≥ 2 000 ms sau lần chụp PWM trước,
`main.c` 699–716, nên 4 khối; thêm một khối vì H7 đọc tick hai lần, 701 và 705, và tick có thể nhảy giữa hai lần
đọc [v3, S6G-6]). Sai một điều → mất dòng log, mã 1. Kiểm theo nội dung, không theo giờ, vì trễ in dao động tới ε.

Tác vụ:
  * Encoder bánh i, cửa sổ 10 ms: hai đầu là lần đọc E đầu tiên có t_before ≥ đầu (cuối) cửa sổ và cách nó
    ≤ 2 ms (`s06_stream.READ_GAP_MAX_US`, nhịp đọc 1 ms) [S6G-4]; mỗi lần đọc dài t_after − t_before ∈ [0; 1 ms]
    (`--read-max-us` [ĐỀ XUẤT CODE]: đọc 4 PCNT mất cỡ µs) và trung điểm đầu sau phải lớn hơn đầu trước [v2, S6G-4];
    chỉ dựng cửa sổ có biên cuối ≤ lần đọc cuối của lượt (firmware ngừng ghi E ở #run_end; luồng E đã chứng minh đủ
    bằng số của producer) [v3, S6G-4];
    MOSI phải phủ trọn khoảng giữa hai lần đọc. Δcount ≥ 0,9 · (1320/2π) · ∫|ω_eff,i| dt trên đúng khoảng đó;
    ω_eff = ω trong MOSI (sau lượng tử int16), 0 khi |ω| ≤ 0,3 rad/s (Z1); frame k có hiệu lực từ giờ gửi +
    `--delay-us` (chỉ encoder). Lần đổi ω_d của bánh có hiệu lực ở H7 trong [giờ gửi; giờ gửi + `--apply-max-us`]
    (mặc định 1 000 µs = d_max của H3); cửa sổ giao khoảng đó → loại (đếm, báo) [S6G-4].
  * PWM bánh i, khoảng in [S6G-5]: H7 chụp bộ đếm cạnh khi khối debug tới hạn **và** các dòng của khối trước đã được
    xếp vào hàng in (`_ds_step < 0`, `main.c` 699; e/s = số capture · 1000 / số ms từ lần chụp PWM trước, 705–716;
    thứ tự kênh RPWM FL FR RL RR, LPWM FL FR RL RR, 256–259). Vì vậy lần chụp j−1 xảy ra sau khi dòng `PWMdma` j−2
    vào hàng in, và lần chụp j trước khi dòng j vào hàng in: khoảng của dòng j nằm trong
    **[t̂(j−2) − ε'; t̂(j) + ε']** (giờ Pi, rồi sang giờ ESP32). Chỉ ghép trong một chuỗi dòng `PWMdma` của đoạn link,
    cách nhau ≤ 4 khối. Tốc độ cạnh của bánh = e/s RPWM + e/s LPWM của bánh. Bao chứa lần đổi duty của bánh (khoảng
    [t_before; t_after + 50 µs] của dòng P) → loại; duty không biết (chưa có dòng P) → thiếu bằng chứng; bánh không
    băm (duty 0 hay ±1, biết từ dòng P) → loại. Ngưỡng ≥ 0,9 · 2 · f_PWM = 36 000 cạnh/s.
  * Relay: Pi có ≥ 1 frame cờ NEW trong mỗi cửa sổ 100 ms. **Kiểm thô** cho hai đầu còn lại (Liam 29/11, phiên
    CODE_S06, nguyên văn "chọn b"; chạy với `--accept-relay-coarse`): `sent` của H7 (dòng `Relay:` mỗi khối 0,5 s)
    tăng giữa mọi cặp dòng liền nhau có **cả hai đầu** trong phạm vi (H7: trong [lo + ε'; hi − ε'] vì giờ ước lượng),
    `relay_ok` của ESP32 (dòng S mỗi 1 s, giờ ESP32) cũng vậy; dòng ngoài phạm vi chỉ dùng để chứng minh phủ hai đầu
    [v2, S6G-6]. Lỗ log H7: "Toàn vẹn log H7". Dòng S: đủ theo qseq, hai dòng liền nhau trong phạm vi cách nhau quá
    1,5 s (nhịp 1 s) → mã 1. Không có cờ → mã 3.
  * IMU (tiêu chí thông lượng T4 (2), dòng 120) [S6G-8]: f = 10⁶ / `imu_period_us` của dòng `#cfg` ngay sau
    `#run_start` của lượt (AGV `b172222` `src/s06/s06_load.c` 650–684) [v2]; `--imu-hz` chỉ để đối chiếu, khác → mã 2;
    không có `#cfg` → mã 3. Dòng J (cổng SPI) trong phạm vi; mỗi cửa sổ 1 s trọn trong phạm vi, cả ba loại (accel,
    gyro, game RV) có số report trong [f − 1; f + 1]; khoảng cách lớn nhất giữa hai report gyro liên tiếp (kể cả report
    ngay trước và ngay sau phạm vi) ≤ T_age = 2,5 chu kỳ report (`imu_fusion.h`).

Tác vụ chấm theo phép (ma trận dòng 79–85; tác vụ là đối tượng đo của phép thì không chấm ở đây) [S6G-7]:
  heavy: encoder, pwm, relay, imu · T3, T3b, T5: pwm, relay, imu · T4: encoder, pwm, relay · T6: encoder, relay, imu.

Giới hạn: đồng hồ máy ghi log H7 coi là tuyến tính trong lượt (hai mốc); một bước nhảy nhỏ của đồng hồ tường laptop
giữa lượt (dưới 1 000 ppm × thời lượng) không bị phát hiện.

Usage:
  python tools/s06_z8_check.py <frames.npz> --esp32-events esp32_events.txt --h7-serial h7_COM3.txt
         --session session.json --session-run TÊN --clock-affine OFFSET_US RATE --out <thư mục>
         --test heavy|T3|T3b|T4|T5|T6 --accept-relay-coarse [--run N] [--imu-hz 100] [--delay-us 0]
Mã thoát: 0 mọi cửa sổ đạt và đủ bằng chứng; 1 có cửa sổ không đạt hay mất dữ liệu; 3 thiếu bằng chứng hay không
đủ điều kiện; 2 lỗi đầu vào (không in `#ket_qua`). Dòng cuối `#ket_qua` (CB2) khi mã 0, 1, 3.
"""
from __future__ import annotations

import argparse
import csv
import datetime
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_frames_decode as dec  # noqa: E402
import s06_stream as stm  # noqa: E402
import s06_t5_score as t5s  # noqa: E402
import s06_t6_check as t6  # noqa: E402

K = 1320.0 / (2.0 * np.pi)        # count / rad (330 lines × 4 edges)
OMEGA_LSB = 40.0 / 32767.0        # hil_protocol.h
ENC_MIN = 0.3                     # Z1
FRAC = 0.9                        # spec Z8: quy ước
ENC_WIN_US = 10_000.0
READ_TOL_US = stm.READ_GAP_MAX_US  # 2 ms: an edge read must sit within two read periods after the window edge
READ_MAX_US = 1000.0              # [ĐỀ XUẤT CODE] one E read (t_after - t_before) at most 1 ms [v2, S6G-4]
APPLY_MAX_US = 1000.0             # d_max of H3 (rpi5/t3b_schedule.D_MAX_S)
RELAY_WIN_US = 100_000.0
PWM_HZ = 20_000.0
EDGE_MIN = FRAC * 2.0 * PWM_HZ    # 36 000 cạnh/s
DELIVER_US = 500_000.0            # [v2, S6G-5] 355.6 ms ring + 100 ms SerialLog timeout + 44.4 ms VCP [quy ước]
LINK_TIMEOUT_US = 50_000.0        # main.c 56 SPI_LINK_TIMEOUT_MS
LINK_LOST_JITTER_US = 2000.0      # tick 1 ms: lost seen 50..52 ms after the last frame
CLOCK_PPM_MAX = 1000.0            # [ĐỀ XUẤT CODE] log clock vs Pi clock between the two anchors
N_FRAMES_TOL = 1                  # H7 frames of the link period vs frames of the Pi log
PWM_BLOCKS_MAX = 5                # PWMdma lines 4 blocks apart (main.c 699-716) + 1 for the tick read twice [v3]
RELAY_GAP_ESP_US = 1.5e6          # consecutive S lines (1 s); more -> a line lost
START_MAX_US = 10e6               # [ĐỀ XUẤT CODE, chờ THESIS] first Pi frame after #run_start
IMU_WIN_US = 1_000_000.0
IMU_KINDS = {1: 'accel', 2: 'gyro', 8: 'game_rv'}
T_AGE_PERIODS = 2.5               # imu_fusion.h (s06_esp32_check.T_AGE_PERIODS)
OFS_TRAJ_FLAGS, TRAJ_NEW = 30, 1 << 1
PWMDMA = re.compile(r'PWMdma: e/s=(\d+(?:,\d+){7})')
RELAY = re.compile(r'Relay: sent=(\d+) dropped=(\d+)')
S06LOG = re.compile(r'S06log: pushed=(\d+) dropped=(\d+)\s+print_drop=(\d+)')
LINK_UP = re.compile(r'SPI link up at t=(\d+) ms')
LINK_LOST = 'SPI link lost'
LINK_PERIOD = re.compile(r'Link period: (\d+) frames, H7 (\d+) ms .*up_ms=(\d+)')
BOOT = 'H753 HIL boot'
WALL = re.compile(r'^(\d{2}):(\d{2}):(\d{2})\.(\d{3}) > (.*)$')
WHEELS = t6.WHEELS
TASKS = {'heavy': ('encoder', 'pwm', 'relay', 'imu'), 'T3': ('relay', 'imu'), 'T3b': ('pwm', 'relay', 'imu'),
         'T4': ('encoder', 'pwm', 'relay'), 'T5': ('pwm', 'relay', 'imu'), 'T6': ('encoder', 'relay', 'imu')}


def frame_omega_raw(mosi) -> np.ndarray:
    return np.frombuffer(np.asarray(mosi)[:, :8].tobytes(), dtype='>i2').reshape(-1, 4).astype(np.int64)


def omega_eff(raw: np.ndarray) -> np.ndarray:
    w = np.abs(raw) * OMEGA_LSB
    return np.where(w > ENC_MIN, w, 0.0)


def step_cum(t_edges: np.ndarray, vals: np.ndarray):
    """F(t) = ∫ from t_edges[0] to t of the step function vals[k] on [t_edges[k], t_edges[k+1])."""
    cum = np.concatenate([[0.0], np.cumsum(vals * np.diff(t_edges))])

    def F(t):
        t = np.asarray(t, dtype=float)
        i = np.clip(np.searchsorted(t_edges, t, side='right') - 1, 0, len(vals) - 1)
        return cum[i] + vals[i] * (t - t_edges[i])
    return F


def encoder_windows(reads, t_fr, t_chg, raw, grid0, lo, hi, apply_max_us=APPLY_MAX_US, read_max_us=READ_MAX_US):
    """reads: t5s.Reads (ESP32 µs); t_fr: frame start times on the ESP32 clock (+ delay; len n+1); t_chg: the same
    without the delay (when the frame was sent); raw: int16 ω per frame (n, 4). Rows per (window, wheel)."""
    eff = omega_eff(raw)
    # S06 03/12 (run05, run05b T6): the first window starts at or after the first read of the run, as the last one
    # ends at or before the last read (S6G-4); before the first read the firmware has not read the encoder yet
    lo = max(lo, float(reads.tb[0]))
    k0 = int(np.ceil((lo - grid0) / ENC_WIN_US))
    k1 = int(np.floor((hi - grid0) / ENC_WIN_US))
    ks = np.arange(k0, max(k1, k0))
    s = grid0 + ks * ENC_WIN_US
    n_r = len(reads.tb)
    ia = np.searchsorted(reads.tb, s, side='left')
    ib = np.searchsorted(reads.tb, s + ENC_WIN_US, side='left')
    ia_c, ib_c = np.minimum(ia, n_r - 1), np.minimum(ib, n_r - 1)
    a, b = reads.tm[ia_c], reads.tm[ib_c]
    dur = reads.ta - reads.tb
    dur_ok = (dur >= 0) & (dur <= read_max_us)                       # [v2, S6G-4]
    ok = (ia < n_r) & (ib < n_r) & (ib_c > ia_c) & (b > a) & dur_ok[ia_c] & dur_ok[ib_c]
    ok &= (reads.tb[ia_c] - s <= READ_TOL_US) & (reads.tb[ib_c] - (s + ENC_WIN_US) <= READ_TOL_US)
    covered = (a >= t_fr[0]) & (b <= t_fr[-1])
    cols = {}
    for w in range(4):
        F = step_cum(t_fr, eff[:, w])
        exp = K * (F(b) - F(a)) * 1e-6
        n = reads.c[ib_c, w] - reads.c[ia_c, w]
        c = np.sort(t_chg[np.flatnonzero(np.diff(raw[:, w]) != 0) + 1])   # ω_d of this wheel changes (sent)
        # the change takes effect at the H7 in [c, c + apply_max]: a window overlapping that span is left out
        crosses = np.searchsorted(c, b, side='left') > np.searchsorted(c, a - apply_max_us, side='right')
        cols[w] = (exp, n, crosses)
    rows = []
    for j, k in enumerate(ks):
        for w in range(4):
            exp, n, crosses = cols[w]
            r = dict(window=int(k), wheel=WHEELS[w], t_start_us=float(s[j]), counts='', expected='',
                     min_counts='', verdict='missing')
            if ok[j] and covered[j]:
                if crosses[j]:
                    r['verdict'] = 'excluded_change'
                else:
                    r.update(counts=int(n[j]), expected=round(float(exp[j]), 3),
                             min_counts=round(FRAC * float(exp[j]), 3),
                             verdict='pass' if abs(int(n[j])) >= FRAC * exp[j] else 'fail')
            rows.append(r)
    return rows


# ---------------------------------------------------------------- H7 serial log [v2, S6G-5, S6G-6]
def read_h7_lines(path):
    """[(t_us, line)] in file order and the time resolution (µs). `HH:MM:SS.mmm > line` (laptop wall clock, local
    time of day; one day added each time the clock goes back more than 12 h) or `<t_us>\\tline`."""
    out, res, day, last = [], None, 0, None
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            raw = raw.rstrip('\r\n')
            m = WALL.match(raw)
            if m:
                t = ((int(m.group(1)) * 60 + int(m.group(2))) * 60 + int(m.group(3))) * 1e6 + int(m.group(4)) * 1e3
                if last is not None and t + day * 86400e6 < last - 43200e6:
                    day += 1
                t += day * 86400e6
                fmt, line = 'wall', m.group(5)
            else:
                ts, sep, line = raw.partition('\t')
                if not sep or not ts.isdigit():
                    continue
                t, fmt = float(ts), 'us'
            if res is None:
                res = (1000.0 if fmt == 'wall' else 1.0, fmt)
            elif res[1] != fmt:
                raise ValueError(f'{path}: hai dạng giờ trong một log H7')
            last = t
            out.append((t, line.rstrip('\r')))
    if res is None:
        raise ValueError(f'{path}: không có dòng nào có giờ')
    return out, res[0], res[1]


def session_run(session_path, run_name, frames_path, events_path):
    """(session dict, the run record). [v3, S6G-5] the run name must match the file names hil_bench_session gives
    (`frames/<name>_frames.npz`, `pi/<name>_esp/esp32_events.txt`): a mistyped --session-run is an input error."""
    with open(session_path, encoding='utf-8') as f:
        sess = json.load(f)
    recs = [r for r in sess.get('runs', []) if r.get('name') == run_name and 't0' in r and 't1' in r]
    if len(recs) != 1:
        raise ValueError(f'session.json: {len(recs)} lượt tên {run_name!r} có t0, t1 (cần đúng 1)')
    fr = os.path.basename(frames_path)
    ev = os.path.basename(os.path.dirname(os.path.abspath(events_path)))
    if fr != f'{run_name}_frames.npz' or ev != f'{run_name}_esp':
        raise ValueError(f'--session-run {run_name}: file {fr}, thư mục {ev} không phải của lượt này '
                         f'(cần {run_name}_frames.npz, {run_name}_esp/)')
    return sess, recs[0]


def session_window(sess, rec, fmt):
    """[t0; t1] of the run in session.json on the clock of the wall-format log (µs since the local midnight of the
    session start date)."""
    if fmt != 'wall':
        raise ValueError('--session chỉ dùng với log H7 giờ laptop của hil_bench_session (dạng HH:MM:SS.mmm > …)')
    recs = [rec]
    day0 = datetime.datetime.fromisoformat(sess['started']).date()

    def cv(ep):
        d = datetime.datetime.fromtimestamp(float(ep))
        return ((d.date() - day0).days * 86400 + d.hour * 3600 + d.minute * 60 + d.second) * 1e6 + d.microsecond
    return cv(recs[0]['t0']), cv(recs[0]['t1'])


def h7_period(lines, n_frames, window=None):
    """The link period of the run: dict(i_up, i_lost, t_up, t_lost, up_ms, n_h7, h7_ms) plus 'fails' (observed in
    the window: a second link up, an H7 boot) and 'missing' (period not found or incomplete)."""
    fails, missing = [], []
    ups = [(i, t, int(m.group(1))) for i, (t, ln) in enumerate(lines) if (m := LINK_UP.search(ln))]
    if window is not None:
        w0, w1 = window
        boots = [i for i, (t, ln) in enumerate(lines) if w0 <= t <= w1 and BOOT in ln]
        cand = [u for u in ups if w0 <= u[1] <= w1]
        if boots:
            fails.append(f'log H7: dòng khởi động H7 trong lượt ({len(boots)} lần): H7 khởi động lại giữa lượt')
        if len(cand) > 1:
            fails.append(f'log H7: {len(cand)} dòng "SPI link up" trong lượt: link mất rồi lên lại giữa lượt')
    else:
        cand = ups
    periods = []
    for k, (i, t, u) in enumerate(cand):
        nxt = next((j for j, _, _ in ups if j > i), len(lines))
        lost = next((j for j in range(i + 1, nxt) if LINK_LOST in lines[j][1]), None)
        per = next(((j, m) for j in range(i + 1, nxt) if (m := LINK_PERIOD.search(lines[j][1]))
                    and int(m.group(3)) == u), None)
        periods.append(dict(i_up=i, t_up=t, up_ms=u, i_lost=lost, t_lost=None if lost is None else lines[lost][0],
                            n_h7=None if per is None else int(per[1].group(1)),
                            h7_ms=None if per is None else int(per[1].group(2))))
    if window is None:
        periods = [p for p in periods if p['n_h7'] is not None and abs(p['n_h7'] - n_frames) <= N_FRAMES_TOL]
    if fails:
        return None, fails, missing
    if len(periods) != 1:
        missing.append(f'log H7: {len(periods)} đoạn link khớp lượt (cần đúng 1; dùng --session --session-run)')
        return None, fails, missing
    p = periods[0]
    if p['i_lost'] is None or p['n_h7'] is None:
        missing.append('log H7: đoạn link của lượt không có dòng "SPI link lost" / "Link period" (log dừng sớm?)')
        return None, fails, missing
    if abs(p['n_h7'] - n_frames) > N_FRAMES_TOL:
        missing.append(f"log H7: đoạn link có {p['n_h7']} frame, frames.npz có {n_frames}: không phải lượt này")
        return None, fails, missing
    return p, fails, missing


def h7_clock(p, t_first_pi, t_last_pi):
    """Two anchors -> (map log time -> Pi µs, rate)."""
    a0, a1 = (p['t_up'], t_first_pi), (p['t_lost'], t_last_pi + LINK_TIMEOUT_US)
    r = (a1[1] - a0[1]) / (a1[0] - a0[0])
    return (lambda t: a0[1] + (np.asarray(t, dtype=float) - a0[0]) * r), r


def h7_integrity(lines, p):
    """[v2, S6G-6] observed losses in the H7 lines of the link period (print_drop up, a block without its Relay /
    S06log line, PWMdma lines more than PWM_BLOCKS_MAX blocks apart). Returns (fails, PWMdma lines with block index)."""
    seg = lines[p['i_up'] + 1:p['i_lost']]
    fails, pwm, pd = [], [], []
    blk, ends = 0, []
    for i, (t, ln) in enumerate(seg):
        if ln.strip() == '---':
            ends.append(i)
            blk += 1
            continue
        m = PWMDMA.search(ln)
        if m:
            pwm.append((t, [int(x) for x in m.group(1).split(',')], blk))
        m = S06LOG.search(ln)
        if m:
            pd.append(int(m.group(3)))
    if len(pd) >= 2 and max(pd) > pd[0]:
        fails.append(f'log H7: print_drop tăng {max(pd) - pd[0]} trong lượt (vòng đệm in đầy, mất ký tự; Z19)')
    bad = []
    for a, b in zip(ends, ends[1:]):
        body = [ln for _, ln in seg[a + 1:b]]
        nr, ns = sum(1 for x in body if RELAY.search(x)), sum(1 for x in body if S06LOG.search(x))
        if nr != 1 or ns != 1:
            bad.append((a, nr, ns))
    if bad:
        fails.append(f'log H7: {len(bad)} khối in không có đúng một dòng Relay: và một dòng S06log: (mất dòng log)')
    holes = sum(1 for x, y in zip(pwm, pwm[1:]) if y[2] - x[2] > PWM_BLOCKS_MAX)
    if holes:
        fails.append(f'log H7: {holes} lần hai dòng PWMdma cách nhau quá {PWM_BLOCKS_MAX} khối (mất dòng PWMdma)')
    if len(ends) < 2:
        fails.append('log H7: đoạn link không có khối in trọn nào')
    return fails, pwm


def duty_changes(P):
    """wheel -> (t_before, t_after, duty after) of the compare writes that change the duty (ESP32 µs)."""
    out = {}
    for w, evs in P.items():
        rows, last = [], None
        for e in evs:
            d = t6.duty_ref(w, e['cmp'])
            if last is None or abs(d - last) > 1e-9:
                rows.append((float(e['t_before']), float(e['t_after']), d))
                last = d
        out[w] = rows
    return out


def pwm_chains(pwm):
    """PWMdma lines (t, e/s, block) in chains of lines at most PWM_BLOCKS_MAX blocks apart."""
    chains, cur = [], []
    for x in pwm:
        if cur and x[2] - cur[-1][2] > PWM_BLOCKS_MAX:
            chains.append(cur)
            cur = []
        cur.append(x)
    if cur:
        chains.append(cur)
    return chains


def pwm_intervals(pwm, to_esp_from_log, lo, hi, changes, eps_us):
    rows = []
    for ci, chain in enumerate(pwm_chains(pwm)):
        for j in range(2, len(chain)):
            a = float(to_esp_from_log(chain[j - 2][0], -eps_us))
            b = float(to_esp_from_log(chain[j][0], eps_us))
            es = chain[j][1]
            for w in range(4):
                rate = es[w] + es[4 + w]
                r = dict(chain=ci, line=j, wheel=WHEELS[w], t_env_start_us=round(a), t_env_end_us=round(b),
                         edges_per_s=rate, verdict='')
                ch = changes.get(w, [])
                if a < lo or b > hi:
                    r['verdict'] = 'outside'
                elif any(tb < b and ta + 50.0 > a for tb, ta, _ in ch):
                    r['verdict'] = 'excluded_change'
                else:
                    before = [d for tb, ta, d in ch if ta + 50.0 <= a]
                    if not before:
                        r['verdict'] = 'unknown_duty'
                    elif not 0.0 < abs(before[-1]) < 1.0:
                        r['verdict'] = 'excluded_no_chop'
                    else:
                        r['verdict'] = 'pass' if rate >= EDGE_MIN else 'fail'
                rows.append(r)
    return rows


def pwm_time_scored(rows, lo, hi):
    """S6K5-10 (Sol vòng 5 S06, chỉ báo): per wheel, the part of the scored span [lo; hi] (ESP32 clock) covered by
    the PWM print intervals that were scored (pass or fail); the rest (outside, a duty change inside, no chopping,
    unknown duty) is not scored. Indicator only, no verdict."""
    out = {}
    for w in WHEELS:
        iv = sorted((max(r['t_env_start_us'], lo), min(r['t_env_end_us'], hi)) for r in rows
                    if r['wheel'] == w and r['verdict'] in ('pass', 'fail'))
        cov, end = 0.0, lo
        for a, b in iv:
            a = max(a, end)
            if b > a:
                cov, end = cov + (b - a), b
        out[w] = round(cov / (hi - lo), 4) if hi > lo else None
    return out


def counter_chain(points, lo, hi, max_gap_us=None, margin=0.0):
    """[v2, S6G-6] (t, value): growth checked on the pairs of consecutive points with BOTH ends in
    [lo + margin; hi - margin]; the points outside only show that both ends of the scope are covered."""
    pts = sorted(points)
    inside = [p for p in pts if lo + margin <= p[0] <= hi - margin]
    pairs = list(zip(inside, inside[1:]))
    flat = sum(1 for (_, va), (_, vb) in pairs if vb <= va)
    gaps = sum(1 for (ta, _), (tb, _) in pairs if max_gap_us is not None and tb - ta > max_gap_us)
    covered = any(t <= lo for t, _ in pts) and any(t >= hi for t, _ in pts)
    return dict(pairs=len(pairs), flat=flat, gaps=gaps, covered=covered)


def read_s_j(path):
    s_rows, j_rows = [], []
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            _, sep, line = raw.rstrip('\n').partition('\t')
            p = line.split(',')
            if not sep:
                continue
            try:
                if p[0] == 'S' and len(p) >= 12:
                    s_rows.append((int(p[2]), int(p[10])))
                elif p[0] == 'J' and len(p) == 7:
                    j_rows.append((int(p[2]), int(p[3])))
            except ValueError:
                continue
    return s_rows, j_rows


def run_cfg(path, marks):
    """[v2, S6G-8] key=value of the `#cfg` line right after the selected #run_start (same qseq chain), or None."""
    q0 = marks.get('run_start', {}).get('kv', {}).get('qseq')
    on = False
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            _, sep, line = raw.rstrip('\n').partition('\t')
            if not sep or not line.startswith('#'):
                continue
            p = line[1:].split(',')
            kv = {}
            for x in p[1:]:
                for y in x.split(';'):
                    k, s, v = y.partition('=')
                    if s:
                        kv[k] = v
            if p[0] == 'run_start':
                if on:
                    return None
                on = q0 is not None and kv.get('qseq') == q0
            elif p[0] == 'cfg' and on:
                return kv
    return None


def imu_check(j_rows, grid0, lo, hi, f_hz, logger_first=False):
    """T4 (2) on the scope: per 1 s window every kind in [f-1, f+1]; gyro gap <= T_age (with the neighbours).
    logger_first (S06 03/12 run07b T3b): the scope starts at the first Pi frame and the H7 sends no report before
    frames come, so there is no report before lo: the gap from lo to the first report is scored as a gap (hướng dẫn
    buổi S06 mục 4 bảng "Mốc đầu": "khoảng frame Pi đầu → report IMU đầu có công cụ chấm"), not missing evidence."""
    k0 = int(np.ceil((lo - grid0) / IMU_WIN_US))
    k1 = int(np.floor((hi - grid0) / IMU_WIN_US))
    wins = list(range(k0, max(k1, k0)))
    bad, rows = 0, []
    for k in wins:
        s = grid0 + k * IMU_WIN_US
        cnt = {n: sum(1 for t, kd in j_rows if kd == kind and s <= t < s + IMU_WIN_US) for kind, n in IMU_KINDS.items()}
        ok = all(f_hz - 1 <= c <= f_hz + 1 for c in cnt.values())
        bad += int(not ok)
        rows.append(dict(window=k, t_start_us=s, **cnt, verdict='pass' if ok else 'fail'))
    g = sorted(t for t, kd in j_rows if kd == 2)
    inside = [i for i, t in enumerate(g) if lo <= t <= hi]
    gap_max, edges_known = None, False
    if inside:
        i0, i1 = max(inside[0] - 1, 0), min(inside[-1] + 1, len(g) - 1)
        seg = g[i0:i1 + 1]
        if logger_first and seg[0] > lo:
            seg = [lo] + seg
        edges_known = seg[0] <= lo and seg[-1] >= hi
        gap_max = max((b - a for a, b in zip(seg, seg[1:])), default=None)
    t_age = T_AGE_PERIODS * 1e6 / f_hz
    return dict(windows=len(wins), windows_bad=bad, gyro_gap_max_us=gap_max, t_age_us=t_age,
                gyro_edges_known=edges_known, gap_ok=gap_max is not None and gap_max <= t_age), rows


def run_losses(marks):
    """[v2, S6G-1, S6G-2] loss counters > 0 of the SELECTED run's #run_end / #run_stats (whichever is present)."""
    out = []
    for name, keys in stm.LOSS_KEYS.items():
        kv = marks.get(name, {}).get('kv', {})
        for k in keys:
            try:
                if int(kv.get(k, '0')) > 0:
                    out.append(f'#{name} {k}={kv[k]} (mất dữ liệu đo, Z19)')
            except ValueError:
                out.append(f'#{name} {k}={kv[k]!r} không đọc được')
    return out


def analyse(z, events, h7_log, affine, test='heavy', run=None, delay_us=0.0, apply_max_us=APPLY_MAX_US,
            deliver_us=DELIVER_US, imu_hz=None, accept_relay_coarse=False, session=None, start_max_us=START_MAX_US,
            read_max_us=READ_MAX_US):
    tasks = TASKS[test]
    off, rate = affine
    pi_to_esp = lambda t: (np.asarray(t, dtype=float) - off) / rate    # noqa: E731
    manifest = dec.load_manifest(z)
    if manifest is None:
        raise ValueError('frames.npz không có manifest')
    marks = stm.run_marks(events, run)
    stm.require_run(marks)
    sess = session_run(session[0], session[1], session[2], events) if session else None
    logger_first = bool(sess and (sess[1].get('s06') or {}).get('logger_first'))
    fails, missing, cond = run_losses(marks), [], []
    out = dict(test=test, tasks=list(tasks), logger_first=logger_first)
    f_hz = None
    if 'imu' in tasks:
        cfg = run_cfg(events, marks)
        f_cfg = 1e6 / float(cfg['imu_period_us']) if cfg and cfg.get('imu_period_us') else None
        if imu_hz and f_cfg and abs(imu_hz - f_cfg) > 1e-6:
            raise ValueError(f'--imu-hz {imu_hz:g} khác cấu hình lượt (#cfg imu_period_us → {f_cfg:g} Hz)')
        f_hz = f_cfg
        out.update(imu_hz_cfg=f_cfg, imu_hz_cli=imu_hz)
        if f_cfg is None:
            missing.append('không có dòng #cfg (imu_period_us) của lượt: không biết tần số IMU để chấm T4 (2)')
    qs = stm.qseq_stream(events, marks)
    out['qseq_stream'] = qs
    if not qs['ok']:
        fails.append(f"luồng qseq ESP32: thiếu {qs['missing']}, trùng {qs['dups']}, ev_qdrop_run {qs['ev_qdrop_run']} (Z19)")
    elif not qs['known']:
        missing.append('luồng qseq ESP32 không chứng minh được (thiếu qseq của mốc hay ev_qdrop_run)')
    t_send_us = np.asarray(z['t_send_ns'], dtype=float) / 1000.0
    mosi, miso = np.asarray(z['mosi']), np.asarray(z['miso'])
    n = len(t_send_us)
    fails += dec.manifest_check(manifest, z['t_send_ns'], mosi, miso)
    try:
        t_start = float(marks['run_start']['kv']['timestamp_us'])
        t_end = float(marks['run_end']['kv']['timestamp_us'])
    except (KeyError, ValueError):
        cond.append('thiếu #run_start hoặc #run_end (timestamp_us): không biết lượt (§4.3)')
        return _finish(out, cond, fails, missing), [], [], []
    raw = frame_omega_raw(mosi)
    t_pi_edges = np.append(t_send_us, t_send_us[-1] + 1000.0)
    t_chg = pi_to_esp(t_pi_edges)
    t_fr = pi_to_esp(t_pi_edges + delay_us)
    if test == 'heavy':
        hb = manifest.get('heavy_block')
        if not hb:
            raise ValueError('manifest không có heavy_block: lượt không có khối tải nặng (dùng --test của phép)')
        s0 = int(manifest.get('step_first', 0))
        a, b = int(hb[0]) - s0, int(hb[1]) - s0
        if not 0 <= a < b <= n:
            raise ValueError(f'heavy_block {hb} ngoài log frame (0..{n})')
        lo, hi = float(t_chg[a]), float(t_chg[b])
        if lo < t_start or hi > t_end:
            cond.append(f'khối tải nặng [{lo:.0f}; {hi:.0f}] µs ESP32 không nằm trọn trong lượt '
                        f'[{t_start:.0f}; {t_end:.0f}]')
    else:
        # [v2, S6G-7] the scope is the run up to #run_end; the Pi must cover it from its first frame on
        lo, hi = max(t_start, float(t_chg[0])), t_end
        late = float(t_chg[0]) - t_start
        if late > (start_max_us if logger_first else 0.0):     # [v3, S6G-7] only a logger-first run may start late
            cond.append(f'frame Pi đầu tiên {late / 1e6:.1f} s sau #run_start (lượt '
                        + (f'mở logger trước, cận {start_max_us / 1e6:g} s, --start-max-s)' if logger_first else
                           'không ghi logger_first trong session.json: frame Pi phải có trước #run_start)'))
        if float(t_chg[-1]) < t_end:
            fails.append(f'frame Pi cuối cùng {(t_end - float(t_chg[-1])) / 1e6:.1f} s trước #run_end: phần cuối '
                         'lượt không có tải (Z8)')
    if hi <= lo:
        cond.append('phạm vi chấm rỗng')
    out.update(scope_esp_us=[lo, hi], grid0_esp_us=t_start, delay_us=delay_us, apply_max_us=apply_max_us,
               deliver_us=deliver_us)
    enc_rows, pwm_rows, imu_rows = [], [], []
    per_wheel = {}
    if 'encoder' in tasks:
        try:
            reads, _, _ = t5s.load_esp32_events(events, marks=marks)
        except ValueError as ex:                           # [v3, S6G-2] no (or one) E line of the run
            reads = None
            n_prod = stm._mark_int(marks, 'run_stats', 'enc_reads_run')
            if n_prod:
                fails.append(f'không nhận được đủ dòng E ({ex}) dù producer đọc {n_prod} lần (Z19)')
            else:
                missing.append(f'không có dòng E của lượt ({ex})')
        if reads is not None:
            es = stm.enc_stream(reads.eseq, reads.tb, lo, hi, marks)
            out['enc_stream'] = es
            if not es['ok']:
                fails += stm.stream_notes(es) or ['luồng đọc encoder mất dữ liệu (Z19)']
            elif not es['known']:
                missing.append('luồng E không chứng minh đủ (thiếu #run_stats enc_reads_run hay #run_end)')
            # [v3, S6G-4] the last window must end at or before the last read of the run
            enc_rows = encoder_windows(reads, t_fr, t_chg, raw, t_start, lo, min(hi, float(reads.tb[-1])),
                                       apply_max_us, read_max_us)
    h7 = None
    if 'pwm' in tasks or 'relay' in tasks:
        lines, res_us, fmt = read_h7_lines(h7_log)
        window = session_window(sess[0], sess[1], fmt) if sess else None
        p, f7, m7 = h7_period(lines, n, window)
        fails += f7
        missing += m7
        if p is not None:
            to_pi, r = h7_clock(p, float(t_send_us[0]), float(t_send_us[-1]))
            eps = deliver_us + LINK_LOST_JITTER_US + res_us
            ppm = (r - 1.0) * 1e6
            f_int, pwm = h7_integrity(lines, p)
            fails += f_int
            h7 = dict(lines=lines, to_pi=to_pi, eps=eps, pwm=pwm)
            out['h7_clock'] = dict(format=fmt, resolution_us=res_us, up_ms=p['up_ms'], n_frames_h7=p['n_h7'],
                                   n_frames_pi=n, rate_ppm=ppm, eps_prime_us=eps)
            # the two anchors carry their own delivery delay (0..eps'), so the rate seen between them may differ
            # from the clock's by up to eps' / span on top of CLOCK_PPM_MAX
            ppm_lim = CLOCK_PPM_MAX + eps / (p['t_lost'] - p['t_up']) * 1e6
            out['h7_clock'] = dict(out.get('h7_clock') or {}, rate_ppm_limit=ppm_lim)
            if abs(ppm) > ppm_lim:
                missing.append(f'đồng hồ log H7 lệch giờ Pi {ppm:.0f} ppm giữa hai mốc (> {ppm_lim:.0f} ppm): '
                               'đồng hồ máy ghi nhảy, không đặt được khoảng in')
                h7 = None
        else:
            out['h7_clock'] = None

    def log_to_esp(t, shift=0.0):
        return pi_to_esp(h7['to_pi'](t) + shift)

    if 'pwm' in tasks and h7 is not None:
        P, _, _ = t6.read_events(events, marks={}, run=marks.get('_run'))
        pwm_rows = pwm_intervals(h7['pwm'], log_to_esp, lo, hi, duty_changes(P), h7['eps'])
        out['pwm_time_scored_frac'] = pwm_time_scored(pwm_rows, lo, hi)      # S6K5-10: indicator only
    if 'relay' in tasks:
        new = (mosi[:, OFS_TRAJ_FLAGS] & TRAJ_NEW) != 0
        tn = t_chg[:-1][new]
        k0, k1 = int(np.ceil((lo - t_start) / RELAY_WIN_US)), int(np.floor((hi - t_start) / RELAY_WIN_US))
        nr = max(k1 - k0, 0)
        starts = t_start + np.arange(k0, k0 + nr) * RELAY_WIN_US
        cnt = np.searchsorted(tn, starts + RELAY_WIN_US, side='left') - np.searchsorted(tn, starts, side='left')
        empty = int(np.sum(cnt == 0))
        s_rows, _ = read_s_j(events)
        espc = counter_chain(s_rows, lo, hi, RELAY_GAP_ESP_US)
        out['relay'] = dict(windows_100ms=nr, windows_no_new=empty, esp32=espc,
                            relay_100ms='tho_duoc_chap_nhan' if accept_relay_coarse else 'khong_du_du_lieu')
        if empty:
            fails.append(f'relay: {empty}/{nr} cửa sổ 100 ms không có frame NEW phía Pi')
        chains = [('ESP32 relay_ok', espc)]
        if h7 is not None:
            pts = [(float(log_to_esp(t)), int(m.group(1))) for t, ln in h7['lines'] if (m := RELAY.search(ln))]
            h7c = counter_chain(pts, lo, hi, None, h7['eps'] / rate)
            out['relay']['h7'] = h7c
            chains.append(('H7 Relay:', h7c))
        else:
            missing.append('relay: không đặt được dòng Relay: của H7 lên giờ lượt')
        for name, c in chains:
            if c['flat'] or c['gaps']:
                fails.append(f"relay: {name} không tăng ở {c['flat']} cặp, hở {c['gaps']} lần quá nhịp")
            if not c['covered'] or c['pairs'] == 0:
                missing.append(f'relay: dòng {name} không phủ hai đầu phạm vi')
        if nr == 0:
            missing.append('relay: không có cửa sổ 100 ms nào trong phạm vi')
        if not accept_relay_coarse:
            missing.append('relay: chưa chạy với --accept-relay-coarse (Liam 29/11 "chọn b"); 100 ms không kiểm được ở '
                           'hai bộ đếm')
    if 'imu' in tasks and f_hz:
        _, j_rows = read_s_j(events)
        imu_sum, imu_rows = imu_check(j_rows, t_start, lo, hi, f_hz, logger_first=logger_first)
        out['imu'] = imu_sum
        if imu_sum['windows_bad']:
            fails.append(f"IMU: {imu_sum['windows_bad']}/{imu_sum['windows']} cửa sổ 1 s ngoài [f − 1; f + 1]")
        if imu_sum['gyro_gap_max_us'] is not None and not imu_sum['gap_ok']:
            fails.append(f"IMU: hở gyro {imu_sum['gyro_gap_max_us']:.0f} µs > T_age {imu_sum['t_age_us']:.0f} µs")
        if imu_sum['windows'] == 0 or imu_sum['gyro_gap_max_us'] is None or not imu_sum['gyro_edges_known']:
            missing.append('IMU: không có cửa sổ 1 s, hay không có report gyro phủ hai đầu phạm vi')

    def tally(rows):
        t = {}
        for r in rows:
            t[r['verdict']] = t.get(r['verdict'], 0) + 1
        return t

    for task, rows in (('encoder', enc_rows), ('pwm', pwm_rows)):
        if task not in tasks:
            continue
        out[task] = tally(rows)
        if out[task].get('fail'):
            fails.append(f'{task}: {out[task]["fail"]} ô không đạt')
        if out[task].get('missing'):
            missing.append(f'{task}: {out[task]["missing"]} ô (cửa sổ × bánh) thiếu lần đọc hay thiếu MOSI')
        if out[task].get('unknown_duty'):
            missing.append(f'{task}: {out[task]["unknown_duty"]} khoảng in không biết duty (chưa có dòng P)')
        for w in WHEELS:
            scored = sum(1 for r in rows if r['wheel'] == w and r['verdict'] in ('pass', 'fail'))
            per_wheel.setdefault(task, {})[w] = scored
            if scored == 0:
                missing.append(f'{task}: bánh {w} không có cửa sổ nào chấm được (S6G-3)')
    out['scored_per_wheel'] = per_wheel
    return _finish(out, cond, fails, missing), enc_rows, pwm_rows, imu_rows


def _finish(out, cond, fails, missing):
    """[v2, S6G-1] a failure observed (mã 1) wins over a run condition (mã 3) and over missing evidence."""
    code = 1 if fails else (3 if cond or missing else 0)
    why = 'khong_du_dieu_kien' if cond else 'thieu_bang_chung'
    out.update(cond=cond, fails=fails, missing=missing, exit_code=code, why=why)
    return out


def write_csv(path, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description='S06 Z8: đủ tải theo cửa sổ (encoder 10 ms, PWM, relay 100 ms, IMU T4 (2))')
    ap.add_argument('frames')
    ap.add_argument('--esp32-events', required=True)
    ap.add_argument('--h7-serial', required=True)
    ap.add_argument('--session', default=None, help='session.json của hil_bench_session (đồng hồ của h7_COM3.txt)')
    ap.add_argument('--session-run', default=None, help='tên lượt trong session.json')
    ap.add_argument('--clock-affine', nargs=2, type=float, default=None, metavar=('OFFSET_US', 'RATE'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--test', choices=sorted(TASKS), required=True)
    ap.add_argument('--run', type=int, default=None)
    ap.add_argument('--imu-hz', type=float, default=None, help='chỉ để đối chiếu với #cfg imu_period_us của lượt')
    ap.add_argument('--delay-us', type=float, default=0.0, help='trễ frame Pi → ω ở H7 cho tích phân encoder')
    ap.add_argument('--apply-max-us', type=float, default=APPLY_MAX_US)
    ap.add_argument('--deliver-us', type=float, default=DELIVER_US)
    ap.add_argument('--read-max-us', type=float, default=READ_MAX_US)
    ap.add_argument('--start-max-s', type=float, default=START_MAX_US / 1e6)
    ap.add_argument('--accept-relay-coarse', action='store_true')
    ap.add_argument('--clock-json', default=None, help=stm.CLOCK_JSON_HELP)
    a = ap.parse_args(argv)
    err = stm.apply_clock_json(a, a.frames, a.esp32_events)
    if err:
        print(f'lỗi đầu vào: {err}', file=sys.stderr)
        return 2
    if (a.session is None) != (a.session_run is None):
        print('--session và --session-run đi cùng nhau', file=sys.stderr)
        return 2
    if a.clock_affine is None:
        print('thiếu --clock-affine (s06_clock_sync.py): không đặt được cửa sổ ESP32 lên frame Pi', file=sys.stderr)
        return stm.report_result(3, ['thieu_bang_chung'])
    try:
        z = np.load(a.frames, allow_pickle=False)
        summ, enc, pwm_rows, imu_rows = analyse(
            z, a.esp32_events, a.h7_serial, a.clock_affine, a.test, a.run, a.delay_us, a.apply_max_us, a.deliver_us,
            a.imu_hz, a.accept_relay_coarse, (a.session, a.session_run, a.frames) if a.session else None,
            a.start_max_s * 1e6, a.read_max_us)
    except stm.RunProblem as ex:
        return stm.report_run_problem(ex)
    except (OSError, KeyError, ValueError) as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return 2                                        # [v2, S6G-13] CB1: no #ket_qua line
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'z8_summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summ, f, ensure_ascii=False, indent=1, default=str)
    write_csv(os.path.join(a.out, 'z8_encoder.csv'), enc)
    write_csv(os.path.join(a.out, 'z8_pwm.csv'), pwm_rows)
    write_csv(os.path.join(a.out, 'z8_imu.csv'), imu_rows)
    for r in summ['cond'] + summ['fails'] + summ['missing']:
        print('  ' + r)
    return stm.report_result(summ['exit_code'], [summ['why']])


if __name__ == '__main__':
    raise SystemExit(main())
