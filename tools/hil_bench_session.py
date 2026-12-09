#!/usr/bin/env python3
"""
hil_bench_session.py — một buổi vòng kín HIL bằng một lệnh, chạy trên PC (Liam 08/11: "làm 1 2 trước nhé",
việc 2: gom lượt bàn thành một lệnh). Làm đúng trình tự đã chạy tay ở CLOSED_LOOP/2026-11-08_run12, run13
(hướng dẫn `00_OVERVIEW/Setup_Guides/2026-10-30_Huong_dan_Vong_kin_HIL.md` của repo luận văn):

  1. ghi log serial H7 (ST-Link VCP) và ESP32 (USB) suốt buổi, mỗi dòng có giờ PC (`HH:MM:SS.mmm > dòng`),
     mở cổng với DTR/RTS tắt (không reset board);
  2. `--boot`: Pi chạy `run_hil.py --imu-static` 20 s, sau 4 s reset ESP32 bằng RTS, kiểm dòng khởi động
     (`BNO085 init OK`, `Controller:`, `Boot done`), không đạt thì dừng (mã 2);
  3. mỗi `--run TÊN=ĐỐI_SỐ`: trên Pi chạy `tools/agv_logger.py` (log WiFi ESP32, trừ khi `--no-logger`) cùng
     `run_hil.py ĐỐI_SỐ --finite-run --frame-log`, hết lượt dừng logger bằng SIGINT; scp frame log + CSV về;
  4. chấm từng lượt (cũng là `--analyze-only` cho thư mục đã có):
     - L50 (STATUS_CODE L50): `s06_frames_decode.decode()` không có mục nào trong `problems()`, và trong lúc
       lượt chạy dòng `SPIfix: stuck=` của H7 không tăng; kèm `Frame: skipped` không tăng, `Loop: over1ms`;
     - bám setpoint: vận tốc plant trong MOSI là hệ thế giới, xoay về hệ thân xe theo θ rồi so với setpoint
       (bỏ 1 s đầu), duty lớn nhất, số frame |duty| ≥ 0,99, bước duty lớn nhất giữa hai frame;
     - rpm (CSV ESP32): lệch so với trung vị 11 mẫu khi motor bật và setpoint khác 0 (bỏ 1 s đầu);
     - ESP32: `Motor disabled` giữa lượt, `POWERON`, `IMU_INIT_FAIL`, `IMU FAIL STATE`;
     - I8 (Liam 09/11; Codex vòng 1 I8-6..10), chỉ với lượt có `swa_mode` trong manifest frame log:
       status H7 (MISO byte 16 bit 0) bằng bit SWA Pi gửi (MOSI byte 20 bit 3) ở mọi frame mà lệnh đã giữ
       hơn 20 frame, không lần đổi nào H7 không theo (`s06_frames_decode.swa_summary`); ESP32 `Motor enabled`
       đúng 1 lần và có `Motor disabled` sau đó khi Pi có gửi SWA bật, 0 lần khi không. `--boot` chạy omega
       mode nên `--swa auto` = tắt: thấy `Motor enabled` (tính từ lúc khởi chạy Pi, I8-10) thì dừng mã 2.
       Lượt `swa_mode = phase` có đuôi END chưa xong (`swa_tail_complete` không phải true) là không sạch
       (Codex vòng 2 I8-R2-3).
     Chỉ L50 và các lỗi ESP32 làm lượt "không sạch"; số bám setpoint, rpm chỉ báo, không có ngưỡng
     đạt/không (kiểm chức năng, gain chưa tune). Không viết `meta.yaml` (người chạy viết, kèm commit 3 board).

Đầu ra trong `--out`: `h7_COM3.txt`, `esp32_COM5.txt` (tên theo cổng), `pi/`, `frames/`, `session.json`
(lệnh, commit Pi, giờ PC đầu/cuối mỗi lượt, mã thoát, lệnh dừng Pi), `bench_summary.json` (số chấm). Dòng cuối in
`#ket_qua,ma=<0|1|2>`: 0 mọi lượt sạch, 1 có lượt không sạch, 2 lỗi chuẩn bị (cổng, SSH, khởi động ESP32,
thư mục đã có kết quả, tiến trình sót trên Pi).

Chống mất dữ liệu (A, Liam 09/11 "Làm cả A và B"; bài học CLOSED_LOOP/2026-11-09_run05: bốn phiên vào một thư
mục, log serial ba phiên đầu bị ghi đè): mỗi phiên một thư mục. `--out` đã có `session.json`, `bench_summary.json`,
`h7_*.txt`, `esp32_*.txt` hay file trong `frames/`, `pi/` thì dừng mã 2 trước khi mở cổng hay SSH; mọi file của
phiên mở ở chế độ chỉ tạo mới; hai `--run` cùng tên bị từ chối. `flash/` (`tools/h7_flash.py`) được để sẵn.
`--analyze-only --write-summary` ghi `bench_summary_analyze.json`.

Nhận dạng firmware ESP32 (Liam 09/11, CODE): AGV in `#fw sha=.. dirty=.. env=..` lúc khởi động và gửi
`#fw,sha=..` qua UDP ở đầu mỗi lượt (AGV `scripts/build_id.py`, mọi env). Công cụ ghi `boot.esp32_fw`,
`runs[].esp32_fw` vào `session.json` và in ở dòng tổng kết; `--expect-esp32 SHA`: khác SHA, dirty=1 hay không
thấy dòng thì `--boot` dừng mã 2, lượt không sạch (`meta.yaml` ghi commit ESP32 theo dòng này).

Nhận dạng firmware H7 (cùng lời Liam, 2e): H7 in `#fw sha=.. dirty=.. env=Debug` lúc khởi động và mỗi 10 s
(`stm32h7/scripts/fw_id.py`, bước pre-build CubeIDE). `--expect-h7 SHA`: trước lượt đầu chờ tối đa 11 s một dòng
`#fw` của H7; khác SHA, dirty=1 hay không có thì dừng mã 2; lượt nào thấy `#fw` H7 khác thì không sạch. Ghi
`h7_fw` (trước lượt đầu), `runs[].h7_fw`, `h7_fw_all` vào `session.json`.

Logger chế độ đo (A5, Liam 09/11, CODE, STATUS_CODE L61 b): mỗi lượt chạy `agv_logger.py --strict --src-ip IP
--ready-file <pi-dir>/TÊN.ready`; IP = `--esp32-ip`, không có thì dòng `Got IP:` ESP32 in ở serial trong phiên,
không có nữa thì `first` (khóa theo gói đầu). `run_hil.py` chỉ chạy khi file ready đã có (chờ tối đa 5 s, không
có thì không chạy lượt, Pi thoát 2). Lượt không sạch khi logger không sẵn sàng, mã thoát khác 0, `summary.json`
thiếu hay `status` khác `closed`, `mode` không phải `strict`, hoặc logger loại dòng vì lý do khác `source`;
`seq_holes`, số đoạn chỉ báo. `--logger-loose` giữ logger cũ (firmware trước 85 cột).

Dừng Pi giữa lượt (B, cùng lời Liam; bài học run05 b3_kill: `pkill -f` khớp cả shell bọc ngoài, TERM thành STOP
êm): `--pi-kill TÊN=GIÂY` (SIGKILL `run_hil.py` và mọi tiến trình con: Pi chết, không STOP, không frame log),
`--pi-stop TÊN=GIÂY` (SIGTERM: STOP êm). Công cụ đọc PID `run_hil.py` từ `<pi-dir>/TÊN.pid` (do lệnh lượt ghi), kiểm
`/proc/PID/cmdline` có `run_hil.py`, không dò theo chuỗi lệnh. Trước phiên và sau mỗi lượt kiểm trên Pi không còn
`run_hil.py`, `agv_logger.py` (`pgrep -a python3`); còn thì dừng mã 2 và in PID.

Lượt S06 (Liam 15/11, CODE_S06: "Mở rộng hil_bench_session", "Code cả hai"): `--s06 TÊN=PROFILE,GIÂY[,logger-first][,no-auto-end]`
cho một `--run` chạy `tools/s06_logger.py --esp32 IP --profile PROFILE --duration GIÂY --out <pi-dir>/TÊN_esp` thay
`agv_logger.py` (IP = `--esp32-ip`, không có thì dòng `Got IP:` ESP32 in ở serial; không có nữa thì dừng mã 2). Mặc
định plant trước, logger sau 2 s (mẫu `s06_run.sh` buổi thử 15/11); `logger-first`: logger trước, plant sau 4 s (T5,
mẫu `s06_run_lf.sh`). `--steps` của lượt phải ≥ (GIÂY + 10) × 1000, để plant chạy dài hơn lượt ESP32 (bài học buổi
thử: IMU ngừng, frame không phủ lượt). Sau lượt: scp `TÊN_esp/` về `pi/`, bộ giải ghép report với `esp32_events.txt`
(`match_esp32`), `tools/s06_esp32_check.py` ghi `check/TÊN/`; mã khác 0, `s06_logger` mã thoát khác 0 thì lượt
không sạch. Không dùng cùng `--gain-query`. S06 T3 (thiết kế T3 mục 4.1; hồ sơ t3: Liam 17/11 CODE_S06 "Hồ sơ t3
riêng (Recommended)"): lượt hồ sơ `t3` cần `--omega-schedule` (lịch `rpi5/t3_schedule.py`) và chạy `run_hil.py --marker
t3`; lượt khác `--marker 10hz` (chân đánh dấu cho đồng hồ ESP32 ↔ Pi); thiếu `--marker` thì công cụ tự thêm, khác thì
từ chối. Tag `imu-loss` (S6T8-15, S06 T8): thông lượng IMU liên tục của `s06_esp32_check` chỉ báo, không chấm
(lượt T8 mất IMU có cửa sổ 1 s không report là đúng).

Không cổng ESP32 (Liam 02/12 ở CODE local_77ce588f: "Duyệt", rồi "làm luôn, vậy cũng tốt"; CODE_S06): mọi lượt HIL
ESP32 DUT lấy nguồn 5V vỏ, không cắm USB (DUT nguồn USB laptop: 1,0–2,7 % dòng IMU trượt bit SPI4, nguồn vỏ 0 / 15 873;
05_DATA/results/H7_IMU_RESET/2026-12-02_run04_chi_so, run05_cap_nap). `--esp-port none`: không mở cổng ESP32; `--boot`
reset DUT bằng Pi GPIO27 (W32, `hil_daemon.reset_panel`, cực máng hở, 0,2 s) trong lúc Pi phát IMU tĩnh, đạt khi Pi in
`gpio27_reset done` và mã 0 (không đọc dòng khởi động, không kiểm motor lúc boot); mỗi lượt chấm ESP32 từ log WiFi
(`wifi_esp_window`: `motor_on` lên/xuống thay dòng Motor enabled/disabled, `imu_init` khác 0, hai boot id trong một lượt);
cần `--esp32-ip`, `--expect-esp32`, không `--no-logger`. Mọi lượt có log WiFi (cả khi có cổng): dòng IMU không thể
(|az| > 15 m/s², |gz| > 6 rad/s) làm lượt không sạch (run05 c9c: 147 dòng mà trước đây vẫn báo SẠCH; 64 phiên
CLOSED_LOOP sạch tới 01/12: |gz| lớn nhất 2,8 rad/s, |az| 9,81).

Không cổng H7 (Liam 08/12 ở CODE_S06: "gọi devin sửa đi"; S6T9-R3-1, S6HD-R3-4): --h7-port none cho lượt CB5 gộp
T2 có panel (H7 nguồn buck, đã rút ST-Link): không mở cổng H7, không có h7_*.txt; --expect-h7 không kiểm được
trong phiên nên không chờ #fw; session.json ghi h7_port null và h7_check "H7 kiểm trước lượt: …", không ghi h7_fw
(không giả đạt); lượt không chấm dòng H7. Mặc định (COM3) như cũ.

Usage:
  python tools/hil_bench_session.py --out <thư mục lượt> --pi-dir '~/run14' --esp-port none --boot \
      --esp32-ip 192.168.1.181 --expect-esp32 f8bd538 --run k1='--test A-K1'
  python tools/hil_bench_session.py --out <thư mục lượt> --pi-dir '~/run14' --boot \
      --run b2_AL1='--test A-L1' --run b3_AC1='--test A-C1' \
      --run b4_PCNT='--traj circle --speed 0.3 --radius 0.5 --duration 60'
  python tools/hil_bench_session.py --out <thư mục lượt mới> --pi-dir '~/run21' \
      --run b5_kill='--test A-L1' --pi-kill b5_kill=11
  python tools/hil_bench_session.py --analyze-only --out <thư mục lượt có frames/>

Giới hạn: Pi chạy không sudo (như run12); không nạp board; ESP32 phải đã nạp đúng env; PuTTY không được mở
cùng cổng. Cửa sổ thời gian của lượt (cho log H7, ESP32) chỉ có khi chạy trực tiếp; `--analyze-only` chấm
log serial cả file nếu không có `session.json`.
"""
import argparse
import csv
import datetime
import glob
import hashlib
import json
import os
import re
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'rpi5'))
import s06_frames_decode as dec                      # noqa: E402
from protocol import decode_state, decode_torques, decode_traj_ref  # noqa: E402

BAD_ARG = re.compile(r'[;&|$`<>\\\n]')
BOOT_NEED = ('BNO085 init OK', 'Controller:', 'Boot done')
ESP_BAD = ('POWERON', 'IMU_INIT_FAIL', 'IMU FAIL STATE')
# No ESP32 port (Liam 02/12 at CODE local_77ce588f: "Duyệt", then "làm luôn, vậy cũng tốt"): every HIL run has the
# DUT on the box 5 V, no USB (H7_IMU_RESET/2026-12-02_run04_chi_so, run05_cap_nap: DUT on laptop USB 1,0-2,7 % IMU rows
# hit by an SPI4 1-bit slip, on the box 5 V 0 / 15 873). --esp-port none: no COM port, the DUT is reset by the Pi
# GPIO27 wire (W32, open drain, hil_daemon.reset_panel), its id and state come from the WiFi log of each run
NO_PORT = 'none'
H7_BEFORE = 'H7 kiểm trước lượt'
DUT_RESET_GPIO = 27                  # W32: Pi GPIO27 -> DUT EN (CODE_S06 run04 c2b, c2c, c8: 10/10 resets)
DUT_RESET_LOW_S = 0.2                # as run04 c2b, c2c, c8
DUT_RESET_OK = 'gpio27_reset done'
# An impossible IMU value in the WiFi log (CODE 02/12 indicator of the SPI4 1-bit slip): |az| > 15 m/s^2 or
# |gz| > 6 rad/s; clean HIL runs 0 (CLOSED_LOOP/2026-12-01_run01, run02: 0 / 6201), slip runs 1-3 % of the rows
IMU_AZ_MAX = 15.0
IMU_GZ_MAX = 6.0


# ── serial capture ──

class SerialLog(threading.Thread):
    """Lines of one COM port with PC time; DTR/RTS False at open (no reset)."""

    def __init__(self, port, path):
        super().__init__(daemon=True)
        import serial
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0.1
        self.s.dtr = False
        self.s.rts = False
        self.s.open()
        try:
            self.f = open(path, 'xb')                # A (Liam 09/11): never overwrite a log of an earlier session
        except FileExistsError:
            self.s.close()
            raise
        self.lines = []                              # (time.time(), text)
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()

    def run(self):
        pending = b''
        while not self.stop_ev.is_set():
            pending += self.s.read(4096)
            while b'\n' in pending:
                line, pending = pending.split(b'\n', 1)
                t = time.time()
                txt = line.rstrip(b'\r')
                ts = datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3].encode()
                self.f.write(ts + b' > ' + txt + b'\n')
                self.f.flush()
                with self.lock:
                    self.lines.append((t, txt.decode('utf-8', 'replace')))
        self.s.close()
        self.f.close()

    def pulse_rts(self):
        self.s.rts = True
        time.sleep(0.15)
        self.s.rts = False

    def since(self, t0, t1=None):
        with self.lock:
            return [x for x in self.lines if x[0] >= t0 and (t1 is None or x[0] <= t1)]

    def stop(self):
        self.stop_ev.set()
        self.join(2.0)


# ── analysis (pure functions, tests/test_hil_bench_session.py) ──

def tracking(t_send_ns, mosi, miso, skip_frames=1000):
    """Body-frame plant velocity vs the setpoint carried in MOSI, duty from MISO."""
    S = np.array([decode_state(bytes(m)) for m in mosi])
    R = np.array([decode_traj_ref(bytes(m))[:3] for m in mosi])
    D = np.array([decode_torques(bytes(m)) for m in miso])
    act = np.flatnonzero(np.abs(R).sum(1) > 1e-6)
    if len(act) == 0 or act[-1] - act[0] <= skip_frames + 1:
        return dict(moving_frames=0)
    sl = slice(int(act[0]) + skip_frames, int(act[-1]))
    th, vx, vy, wz = S[sl, 6], S[sl, 7], S[sl, 8], S[sl, 9]
    vb = np.cos(th) * vx + np.sin(th) * vy
    vl = -np.sin(th) * vx + np.cos(th) * vy
    d = D[sl]
    dd = np.abs(np.diff(d, axis=0))
    rms = lambda a: float(np.sqrt(np.mean(a ** 2)))  # noqa: E731
    return dict(moving_frames=int(sl.stop - sl.start),
                ref=[float(R[sl, k].mean()) for k in range(3)],
                body=[float(vb.mean()), float(vl.mean()), float(wz.mean())],
                rms_err=[rms(vb - R[sl, 0]), rms(vl - R[sl, 1]), rms(wz - R[sl, 2])],
                wheel_mean=[float(x) for x in S[sl, :4].mean(0)],
                duty_max=float(np.abs(d).max()), duty_sat=int((np.abs(d) >= 0.99).sum()),
                duty_step_max=float(dd.max()) if len(dd) else 0.0)


def rpm_spikes(rows, skip_rows=100, win=5):
    """ESP32 CSV rows (dicts): per wheel max |rpm - median of 2*win+1 rows| while motor on and setpoint set."""
    if not rows:
        return None
    mo = np.array([r.get('motor_on') in ('1', 'true', 'True') for r in rows])
    sp = np.array([abs(float(r['sp_vx'])) + abs(float(r['sp_vy'])) + abs(float(r['sp_wz'])) for r in rows])
    idx = np.flatnonzero(mo & (sp > 1e-6))
    if len(idx) == 0:
        return dict(rows=len(rows), moving_rows=0)
    idx = idx[(idx > idx[0] + skip_rows) & (idx < idx[-1] - 10)]
    out = dict(rows=len(rows), moving_rows=int(len(idx)), wheels={})
    for w in ('fl', 'fr', 'rl', 'rr'):
        rpm = np.array([float(r[f'{w}_rpm']) for r in rows])
        dev = np.array([rpm[i] - np.median(rpm[max(i - win, 0):i + win + 1]) for i in idx])
        out['wheels'][w] = dict(mean=float(rpm[idx].mean()) if len(idx) else None,
                                dev_max=float(np.abs(dev).max()) if len(dev) else 0.0,
                                over10=int((np.abs(dev) > 10).sum()))
    return out


_RE = dict(skipped=re.compile(r'Frame:.* skipped=(\d+)'), stuck=re.compile(r'SPIfix: stuck=(\d+)'),
           loop=re.compile(r'Loop: max=([\d.]+) us .*over1ms=(\d+)'),
           offon=re.compile(r'Frame: .* ibusoff=(\d+)'))


def h7_window(lines):
    """H7 lines of one run: rise of the cumulative 'skipped' and 'stuck' counters, Loop: max and over1ms.
    Fault injection batch 2 (CODE_FAULT2, Codex FH1-5, FH2-3): when a 'Frame:' line has ibusoff (times MOSI bit 4
    turned the iBUS port off, cumulative since boot; H7 of feat/fault-inj-2-h7, printed in every block, about
    0.5 s apart), offon_rise = last - first of the run's samples, None with fewer than two (one sample shows no
    rise; not 0). Only port-off edges between the first and the last sample count: the run's H7 window starts
    before RUN and ends after it, and the schedule's windows lie inside RUN. Codex FH3-2: the samples must cover
    the window, on the PC time of each line: offon_rise is None too when two samples in a row are more than
    OFFON_GAP_S apart, or the first sample comes more than OFFON_GAP_S after the window's first H7 line, or the
    last one more than OFFON_GAP_S before its last line (lost H7 lines; a log that lost the whole head of the
    window, every kind of line, is not seen here). Without such a line the key is not there."""
    sk = [int(m[1]) for _, s in lines for m in [_RE['skipped'].search(s)] if m]
    st = [int(m[1]) for _, s in lines for m in [_RE['stuck'].search(s)] if m]
    lp = [(float(m[1]), int(m[2])) for _, s in lines for m in [_RE['loop'].search(s)] if m]
    oo = [(t, int(m[1])) for t, s in lines for m in [_RE['offon'].search(s)] if m]
    out = dict(lines=len(sk), skipped_rise=(sk[-1] - sk[0]) if sk else None,
               stuck_rise=(st[-1] - st[0]) if st else None,
               loop_max_us=max(x[0] for x in lp) if lp else None,
               loop_over1ms=sum(x[1] for x in lp) if lp else None)
    if oo:
        ts = [t for t, _ in oo]
        covered = (len(oo) >= 2 and ts[0] - lines[0][0] <= OFFON_GAP_S and lines[-1][0] - ts[-1] <= OFFON_GAP_S
                   and all(b - a <= OFFON_GAP_S for a, b in zip(ts, ts[1:])))
        out['offon_rise'] = (oo[-1][1] - oo[0][1]) if covered else None
    return out


OFFON_GAP_S = 2.0           # FH3-2: largest gap between two Frame: samples (printed about 0.5 s apart)


FW_RE = re.compile(r'#fw[ ,]sha=([0-9a-f]+|unknown)[ ,]dirty=([01])[ ,]env=([A-Za-z0-9_\-]+)')


def fw_lines(lines):
    """ESP32 firmware id (Liam 09/11, CODE: AGV scripts/build_id.py, every env): the boot line
    `#fw sha=.. dirty=.. env=..` (serial) and the UDP line `#fw,sha=..,dirty=..,env=..` (agv_logger
    events file, 3 copies at each run start). Distinct ids in order: [{sha, dirty, env}]."""
    out = []
    for s in lines:
        m = FW_RE.search(s)
        if m:
            d = dict(sha=m[1], dirty=int(m[2]), env=m[3])
            if d not in out:
                out.append(d)
    return out


def wait_ibus_empty(h7, since, *, before):
    """Wait up to 30 s (three H7 windows). Before SPI the latest window must be idle."""
    from s06_t12_check import ibus_windows

    if not before:
        since = (int(since * 1000) + 1) / 1000  # SerialLog writes whole ms. Keep the printed time after t1.
    deadline = time.monotonic() + 30
    while True:
        counts = [w['frames'] for w in ibus_windows(h7.since(since))]
        if counts and (counts[-1] == 0 if before else 0 in counts):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.1)


RUN_START_FW_RE = re.compile(r'#run_start,.*?fw=([0-9a-f]+|unknown),dirty=([01]),env=([A-Za-z0-9_\-]+)')


def run_start_fw(lines):
    """S06 run: the ESP32 id from its `#run_start,…,fw=..,dirty=..,env=..` line (s06_load.c start_run). The `#fw` line of
    s06_load goes out once at boot, before the logger of the run opens (UDP or UART), so an S06 run log never holds it
    (lượt thử 02/12 run00_thu4, thu8: 'không thấy dòng #fw của ESP32' with a correct #run_start). Same shape as fw_lines."""
    out = []
    for s in lines:
        m = RUN_START_FW_RE.search(s)
        if m:
            d = dict(sha=m[1], dirty=int(m[2]), env=m[3])
            if d not in out:
                out.append(d)
    return out


def fw_problem(fws, expect):
    """Why the ESP32 firmware seen does not match --expect-esp32 (a SHA prefix), else None. Not seen, more
    than one id, another SHA, or dirty=1 are all refused: meta.yaml takes the commit from this line."""
    if not expect:
        return None
    if not fws:
        return 'không thấy dòng #fw của ESP32 (firmware chưa có nhận dạng, hay log thiếu)'
    if len(fws) > 1:
        return f'ESP32 có {len(fws)} nhận dạng firmware khác nhau: {fws}'
    f, e = fws[0], expect.lower()
    if f['sha'] == 'unknown' or not (f['sha'].startswith(e) or e.startswith(f['sha'])):   # either is a prefix
        return f"ESP32 chạy {f['sha']} (env {f['env']}), --expect-esp32 {expect}"
    if f['dirty']:
        return f"ESP32 build từ cây bẩn (dirty=1, {f['sha']} env {f['env']})"
    return None


LIFTED_TEST_RE = re.compile(r'--test\s+A-K\d')
LIFTED_ENV_TAG = 'wheels_lifted'
CAMPAIGN_ENVS = ('esp32-s3-devkitc-1', 'ladrc')     # AGV env chinh (PID) va ladrc: binary chien dich (QD 6)


def lifted_env_problem(args, fws, campaign_env=False):
    """L55 (Liam 09/11, CODE: the lifted-wheel flag is chosen by env): a lifted test (--test A-K*) must run on
    an ESP32 env with wheels_lifted in its name (AGV env wheels_lifted / ladrc_wheels_lifted), and a ground
    run must not; None when it fits or the ESP32 id is not known (fw_problem judges a missing id).
    campaign_env (--campaign-env, C5; Liam 10/11 CODE local_85caf8b8 "Them co C5", after "Env chien dich"
    for C5 the same day): a lifted test must run on a campaign env (CAMPAIGN_ENVS) instead; the
    wheels_lifted flag only turns off the gyro-bias estimator, which is off anyway while sigma = 0."""
    if not fws:
        return None
    lifted_run = bool(LIFTED_TEST_RE.search(args or ''))
    envs = sorted({f['env'] for f in fws})
    lifted_env = [LIFTED_ENV_TAG in e for e in envs]
    if lifted_run and campaign_env:
        if not all(e in CAMPAIGN_ENVS for e in envs):
            return f'bài kê bánh C5 (--campaign-env) nhưng ESP32 chạy env {envs}, cần env chiến dịch {list(CAMPAIGN_ENVS)}'
        return None
    if lifted_run and not all(lifted_env):
        return f'bài kê bánh (A-K) nhưng ESP32 chạy env {envs}, cần env *{LIFTED_ENV_TAG} (C5: --campaign-env)'
    if not lifted_run and any(lifted_env):
        return f'bài trên sàn nhưng ESP32 chạy env kê bánh {envs}'
    return None


H7_FW_WAIT_S = 11.0                 # --expect-h7: the H7 prints #fw every 10 s (main.c debug block)
IP_RE = re.compile(r'Got IP: (\d{1,3}(?:\.\d{1,3}){3})')
LOGGER_EXIT_RE = re.compile(r'^logger_exit=(\d+)', re.M)
LOGGER_SAFE_REJECTS = ('source',)     # datagrams from another sender: refused by the source lock, data unharmed


GAIN_SEND = os.path.join(HERE, 'gain_send.py')
GAIN_QUERY_TIMEOUT_S = 20.0


def gain_query(ip, path, run=subprocess.run):
    """S05 4.7 (iv), R3V-9 (R134 package, Liam 14/11 CODE_R134 local_eb9f3b5c "duyet goi sua code
    fix/r134-answers"): gain_send.py --query to the ESP32 (UDP 5014; answered with the motors on or off,
    AGV 16702ff main.c 623-627), its whole output to `path` (new file); returns the fields of the
    '#gain_running' line (boot, mac, ...; gain_line_check.read_query: one answer line, output ending with
    '#ket_qua,ma=0'), or None (no answer, refused, no IP)."""
    import gain_line_check as glc
    t_start = time.time()
    if not ip:
        txt = '# no ESP32 IP (--esp32-ip or a "Got IP:" line): boot not asked\n#ket_qua,ma=1\n'
    else:
        try:
            p = run([sys.executable, GAIN_SEND, '--ip', ip, '--query'], capture_output=True, text=True,
                    timeout=GAIN_QUERY_TIMEOUT_S)
            txt = (p.stdout or '') + (p.stderr or '')
        except (OSError, subprocess.TimeoutExpired) as e:
            txt = f'# gain_send.py --query failed: {e}\n#ket_qua,ma=1\n'
    with open(path, 'x', encoding='utf-8') as f:
        f.write(glc.query_pc_line(t_start, time.time()) + txt)      # R134C2-1: PC times of the question
    return glc.read_query(path)


def gain_source_args(source):
    """X5S-3 (S05 4.5, 4.6, 4.7; gain_send C3-8): the gain_send source flags of one gain setting. source is
    ('s04', <S04 run dir>) for a candidate from S04 (gain_send checks the S04 hand-over) or ('tay', <description>)
    for a manual or frozen set (gain_send logs the declared source). Anything else is refused."""
    if (isinstance(source, tuple) and len(source) == 4 and source[0] == 's04'      # X5V2-2: with Liam's reason
            and all(isinstance(x, str) and x.strip() for x in source[1:])):     # X5V4-2: and its lan_thu
        return ['--s04-run', source[1], '--liam-da-quyet', source[2], '--liam-da-quyet-lan', source[3]]
    if isinstance(source, tuple) and len(source) == 2 and isinstance(source[1], str) and source[1].strip():
        if source[0] == 's04':
            return ['--s04-run', source[1]]
        if source[0] == 'tay':
            return ['--nguon-gain-tay', source[1]]
    raise ValueError(f'gain source {source!r}: s04:<S04 run> or tay:<description> (X5S-3)')


def parse_gain_source(spec):
    """'s04:<dir>' or 'tay:<description>' -> the source tuple of gain_source_args."""
    kind, sep, val = (spec or '').partition(':')
    if not sep or kind not in ('s04', 'tay') or not val.strip():
        raise ValueError(f'nguồn gain {spec!r}: cần s04:<thư mục S04> hay tay:<mô tả> (X5S-3)')
    if kind == 's04' and not os.path.isdir(val):
        raise ValueError(f'nguồn gain {spec!r}: không có thư mục S04 {val}')
    return kind, val


def gain_set(ip, gain_file, path, run=subprocess.run, *, source):
    """B8-1 B81-14 (S05 v3.20 4.7 (iv); Liam 14/11 CODE_R134 local_076fc0aa, hop chon "Cong cu tu dat va luu
    (Recommended)"): gain_send.py --file <gain_file> to the ESP32 just before the run's question 'before' (the
    ESP32 applies a set only with the motors off), its whole output to `path` (new file, never overwritten);
    returns the fields of its '# ack' line (gain_line_check.read_ack: ok=1, output ending with '#ket_qua,ma=0'),
    or None (not applied, refused, no answer, no IP)."""
    import gain_line_check as glc
    if not ip:
        txt = '# no ESP32 IP (--esp32-ip or a "Got IP:" line): gain not set\n#ket_qua,ma=1\n'
    else:
        try:
            p = run([sys.executable, GAIN_SEND, '--ip', ip, '--file', gain_file] + gain_source_args(source),
                    capture_output=True, text=True, timeout=GAIN_QUERY_TIMEOUT_S)
            txt = (p.stdout or '') + (p.stderr or '')
        except (OSError, subprocess.TimeoutExpired) as e:
            txt = f'# gain_send.py --file failed: {e}\n#ket_qua,ma=1\n'
    with open(path, 'x', encoding='utf-8') as f:
        f.write(txt)
    return glc.read_ack(path)


def plan_gain_sources(a, plan, run_gains):
    """X5S-3: {run name: source} for every run that sets a gain (--gain-per-run, else --gain-file). The source is
    --gain-nguon-per-run TÊN=s04:<dir>|tay:<mô tả> of the run, else --gain-s04-run / --gain-nguon-tay of the session
    (at most one of the two). A run that sets a gain without a source, a source for a run without a gain, or a
    name that is not a --run stops before any step (ValueError)."""
    names = [r[0] for r in plan]
    sess = []
    if getattr(a, 'gain_s04_run', None):
        sess.append(parse_gain_source('s04:' + a.gain_s04_run))
    if getattr(a, 'gain_nguon_tay', None):
        sess.append(parse_gain_source('tay:' + a.gain_nguon_tay))
    if len(sess) > 1:
        raise ValueError('--gain-s04-run và --gain-nguon-tay: chọn một nguồn cho cả phiên (X5S-3)')
    per = {}
    for spec in getattr(a, 'gain_nguon_per_run', None) or []:
        name, sep, src = spec.partition('=')
        if not sep or name not in names:
            raise ValueError(f'--gain-nguon-per-run {spec!r}: cần TÊN=s04:<dir>|tay:<mô tả>, TÊN là một --run')
        if name in per:
            raise ValueError(f'lượt {name!r} có hai --gain-nguon-per-run')
        per[name] = parse_gain_source(src)
    out = {}
    for n in names:
        has_gain = n in run_gains or bool(getattr(a, 'gain_file', None))
        if n in per and not has_gain:
            raise ValueError(f'--gain-nguon-per-run cho lượt {n!r} không đặt gain')
        if has_gain:
            src = per.get(n) or (sess[0] if sess else None)
            if src is None:
                raise ValueError(f'lượt {n!r} đặt gain mà không có nguồn: thêm --gain-s04-run, --gain-nguon-tay '
                                 'hay --gain-nguon-per-run (gain_send cần một cờ nguồn, X5S-3)')
            # X5V2-2: a candidate B file ("s04_run" in the file) goes only through the S04 hand-over of that run
            why = candidate_problem(run_gains.get(n) or a.gain_file, src)
            if why:
                raise ValueError(f'lượt {n!r}: {why}')
            out[n] = src
    # X5V2-2, X5V3-3: Liam's reason for the open cho_liam items of the S04 hand-over of ONE run; it never
    # reaches another run, even one with the same S04 folder. X5V4-2: TÊN=LẦN:LÝ_DO, LẦN the lan_thu Liam saw
    # (gain_send refuses a hand-over of another lan_thu), so a command reused for the next attempt is refused
    seen = set()
    for spec in getattr(a, 'gain_liam_da_quyet_per_run', None) or []:
        name, sep, rest = spec.partition('=')
        lan, sep2, reason = rest.partition(':')
        if not sep or not sep2 or name not in out or not reason.strip() or not lan.strip().isdigit() \
                or int(lan) < 1:
            raise ValueError(f'--gain-liam-da-quyet-per-run {spec!r}: cần TÊN=LẦN:LÝ_DO, TÊN là một lượt đặt gain, '
                             'LẦN là lan_thu Liam đã xem (X5V3-3, X5V4-2)')
        if name in seen:
            raise ValueError(f'lượt {name!r} có hai --gain-liam-da-quyet-per-run')
        if out[name][0] != 's04':
            raise ValueError(f'--gain-liam-da-quyet-per-run cho lượt {name!r} có nguồn tay: lý do chỉ đi với s04: (X5V3-3)')
        seen.add(name)
        out[name] = out[name] + (reason, str(int(lan)))
    return out


def candidate_problem(gain_file, source):
    """X5V2-2 (S05 4.5): None, or why the source of a run is refused for its gain file. A file with "s04_run"
    is a candidate B set: only ('s04', that folder) may send it; a manual source, inherited from the session or
    declared for the run, never does (gain_send refuses it too). An unreadable file: None here, gain_send
    reports it at the run."""
    import gain_send as gs
    try:
        mark = gs.gain_file_s04_run(gain_file)
    except (gs.UsageError, OSError, ValueError):
        return None
    return gs.candidate_source_problem(mark, source[1] if source[0] == 's04' else None, source[0] == 'tay')


def ack_of_run(out_dir, name):
    """The saved '#gain_ack' of a run's gain setting (pi/<name>_gain_ack.txt), read again (None = missing)."""
    import gain_line_check as glc
    return glc.read_ack(os.path.join(out_dir, 'pi', f'{name}_gain_ack.txt'))


def timed_query(ip, path):
    """gain_query with the PC times around it: (answer fields or None, record for session.json)."""
    t_a = time.time()
    q = gain_query(ip, path)
    return q, dict(t_start=t_a, t_end=time.time(), boot=q and q['boot'], mac=q and q.get('mac'),
                   file=os.path.basename(path))


def boot_problem(before, after, out_dir=None, name=None):
    """None, or why the two answers (gain_query fields, None = missing) do not show one boot of one board
    over the run (R134C-1): same boot and MAC, and the boot of the run's '#us,ev=start' in its UDP log
    pi/<name>.csv (gain_line_check.run_boot_of; out_dir None: that last check is skipped)."""
    import gain_line_check as glc
    run_boot, why = (None, None) if out_dir is None else \
        glc.run_boot_of(os.path.join(out_dir, 'pi', f'{name}.csv'))
    bad = glc.query_problem(before, after, run_boot, check_run_boot=out_dir is not None)
    if bad and why and run_boot is None and before is not None and after is not None:
        bad += f' ({why})'
    return bad


def queries_of_run(out_dir, name):
    """The two saved answers of a run (pi/<name>_gain_query_before.txt, _after.txt), read again."""
    import gain_line_check as glc
    return tuple(glc.read_query(os.path.join(out_dir, 'pi', f'{name}_gain_query_{w}.txt')) for w in ('before', 'after'))


def esp32_ip(lines):
    """A5: the last `Got IP: a.b.c.d` the ESP32 printed on its serial port (AGV wifi.c), else None."""
    ips = [m[1] for s in lines for m in [IP_RE.search(s)] if m]
    return ips[-1] if ips else None


def logger_src(arg_ip, esp_lines):
    """A5: (src_ip, source) for agv_logger --strict --src-ip: --esp32-ip, else the ESP32 serial `Got IP:` of
    this session, else 'first' (agv_logger locks on the sender of the first packet)."""
    if arg_ip:
        return arg_ip, 'arg'
    ip = esp32_ip(esp_lines)
    return (ip, 'serial') if ip else ('first', 'first_packet')


def logger_problems(summary, pi_txt, strict):
    """A5 (Liam 09/11, CODE, STATUS_CODE L61 b): why the WiFi log of a run is not usable, [] if it is.
    Not usable: the logger never got ready (strict), its exit code is not 0, no summary or status not
    'closed', mode not 'strict' when asked, lines refused for any reason but the source lock (a refused
    data line is a line missing from the CSV). seq holes and segments are reported, not judged here."""
    why = []
    if 'logger_not_ready' in pi_txt:
        why.append('logger không sẵn sàng (không có file ready trong 5 s): lượt không chạy')
    m = LOGGER_EXIT_RE.search(pi_txt)
    if m and m[1] != '0':
        why.append(f'logger mã thoát {m[1]}')
    if summary is None:
        return why + ['không có summary.json của logger']
    if summary.get('status') != 'closed':
        why.append(f"logger status {summary.get('status')}")
    if strict and summary.get('mode') != 'strict':
        why.append(f"logger mode {summary.get('mode')} (cần strict)")
    bad = {k: n for k, n in (summary.get('rejects') or {}).items() if k not in LOGGER_SAFE_REJECTS and n}
    if bad:
        why.append(f'logger loại dòng: {bad}')
    return why


def logger_info(summary):
    """A5: short logger record for bench_summary.json and the summary line."""
    if summary is None:
        return None
    seg = summary.get('segments') or []
    return dict(mode=summary.get('mode'), src_ip=summary.get('src_ip'), src_lock=summary.get('src_lock'),
                status=summary.get('status'), data_lines=summary.get('data_lines'),
                rejects=summary.get('rejects'), segments=len(seg),
                seq_holes=sum(s.get('seq_holes', 0) for s in seg))


class NoSerial:
    """--esp-port none / --h7-port none: no serial port is opened; no lines."""
    port = None

    def start(self):
        pass

    def stop(self):
        pass

    def since(self, t0, t1=None):
        return []


def wifi_esp_window(rows, event_lines):
    """--esp-port none: esp_window() from the WiFi log of the run instead of the serial lines. motor_on rises and
    falls of the CSV stand for `Motor enabled` / `Motor disabled` (as esp_window: every fall but the last is
    inside the run); POWERON = more than one ESP32 boot id (`boot=` of the #us / #gain lines); IMU_INIT_FAIL = rows
    with imu_init not 0 (empty or missing too, S6K5-07). Checked on CODE_S06 run05 c9c: same counts as the serial lines (1 on, off after it)."""
    m = [int(float(r['motor_on'])) for r in rows if r.get('motor_on') not in (None, '')]
    rises = [i for i in range(1, len(m)) if m[i - 1] == 0 and m[i] == 1]
    falls = [i for i in range(1, len(m)) if m[i - 1] == 1 and m[i] == 0]
    boots = {x[5:] for s in event_lines for x in s.replace(' ', ',').split(',') if x.startswith('boot=')}
    # S6K5-07 (v3.7 K16 (d)): a positive init record is needed; an empty or missing imu_init is not an OK (the
    # campaign binary writes imu_init = imu_init_status() in every row, main.c 294), so it counts as a failure too
    init_bad = sum(1 for r in rows if r.get('imu_init') != '0')
    return dict(motor_disabled_inside=max(len(falls) - 1, 0), motor_enabled=len(rises),
                off_after_on=bool(rises and falls and falls[-1] > rises[-1]),
                bad={'POWERON': max(len(boots) - 1, 0), 'IMU_INIT_FAIL': init_bad, 'IMU FAIL STATE': 0},
                source='wifi_log')


def imu_bad_rows(rows):
    """Rows of the WiFi log with an impossible IMU value (IMU_AZ_MAX, IMU_GZ_MAX)."""
    n = 0
    for r in rows:
        try:
            n += abs(float(r['az'])) > IMU_AZ_MAX or abs(float(r['gz'])) > IMU_GZ_MAX
        except (KeyError, TypeError, ValueError):
            continue
    return n


def boot_motor_on(lines):
    """I8-10: `Motor enabled` lines of the ESP32 in the --boot step (texts)."""
    return sum(1 for s in lines if 'Motor enabled' in s)


def esp_window(lines):
    """ESP32 lines of one run: motor disabled before the last line (inside the run) and boot/IMU failures.
    I8: motor_enabled = number of `Motor enabled` lines; off_after_on = a `Motor disabled` line comes after
    the last `Motor enabled` line."""
    txt = [s for _, s in lines]
    dis = [i for i, s in enumerate(txt) if 'Motor disabled' in s]
    en = [i for i, s in enumerate(txt) if 'Motor enabled' in s]
    return dict(motor_disabled_inside=len(dis[:-1]) if dis else 0,
                motor_enabled=len(en),
                off_after_on=bool(en and dis and dis[-1] > en[-1]),
                bad={k: sum(1 for s in txt if k in s) for k in ESP_BAD})


def judge(dec_problems, h7, esp, swa=None, i8=False, man=None):
    """Run clean: L50 (no decode problem, SPIfix stuck did not rise) and no ESP32 failure. Reasons listed.
    I8 (Liam 09/11; Codex round 1 I8-6, -7, -9): only for a run whose frame-log manifest has swa_mode
    (i8=True): the H7 status follows the SWA bit (s06_frames_decode.swa_summary: no held mismatch, no
    unfollowed change), and the ESP32 turns the motors on once and off after it when the Pi sent SWA on,
    never when it did not. Logs from before I8 keep the older rules.
    I8-R2-3 (Codex round 2): an I8 run in swa_mode 'phase' whose END tail did not finish (manifest
    swa_tail_complete not true, also when the key is missing) is not clean: the off command may not have
    been followed to the end.
    Fault injection batch 2 (CODE_FAULT2, Codex FH1-3, FH1-5; CODE 17/11): a run whose manifest faults have
    n ibus_loss rows may hold up to n 'Motor disabled' lines inside the run, and (I8) one more 'Motor enabled'
    for each; it is clean only if the H7 lines show offon_rise = n (the H7 turned its iBUS port off). A run
    without such rows whose H7 shows offon_rise > 0 is not clean. Runs without ibus_loss rows and without an
    offon field keep the rules above unchanged. Limit (Codex FH2-5, deferred): --analyze-only passes no H7 lines,
    so it marks every ibus_loss run not clean ('H7 offon tăng None'); fault_c7_table reads the session's own
    bench_summary.json."""
    why = list(dec_problems)
    man = man or {}
    n_ibus = sum(1 for r in ((man.get('faults') or {}).get('rows') or []) if r.get('fault') == 'ibus_loss')
    stops = min(esp['motor_disabled_inside'], n_ibus) if esp else 0          # stops the schedule allows
    if n_ibus:
        rise = (h7 or {}).get('offon_rise')
        if rise != n_ibus:
            why.append(f"H7 offon tăng {rise} (lịch có {n_ibus} dòng mất iBUS; không có log H7 hay H7 chưa có "
                       f"phần mất iBUS thì là None)")
    elif h7 and h7.get('offon_rise'):
        why.append(f"H7 offon tăng {h7['offon_rise']} khi lịch không có mất iBUS")
    if i8 and man.get('swa_mode') in ('phase', 'arm') and man.get('swa_tail_complete') is not True:
        why.append(f"đuôi END chưa xong (swa_tail_sent {man.get('swa_tail_sent')}, "
                   f"swa_tail_complete {man.get('swa_tail_complete')})")
    if h7 and h7.get('stuck_rise'):
        why.append(f"SPIfix stuck tăng {h7['stuck_rise']}")
    if h7 and h7.get('skipped_rise'):
        why.append(f"H7 Frame skipped tăng {h7['skipped_rise']}")
    if esp:
        if esp['motor_disabled_inside'] > n_ibus:
            why.append(f"ESP32 Motor disabled giữa lượt {esp['motor_disabled_inside']} lần"
                       + (f" (lịch mất iBUS cho tối đa {n_ibus})" if n_ibus else ''))
        why += [f'ESP32 {k} {n} lần' for k, n in esp['bad'].items() if n]
    if i8 and swa:
        if swa.get('held_mismatch'):
            why.append(f"H7 status SWA khác lệnh Pi ở {swa['held_mismatch']} frame (lệnh đã giữ "
                       f"> {swa.get('settle_frames')} frame; đầu tiên {swa.get('mismatch_first', [])[:3]})")
        if swa.get('unfollowed'):
            why.append(f"H7 không làm theo bit SWA ({swa['unfollowed']} lần đổi không thấy trong status)")
        if esp:
            want = (1 + stops) if swa.get('cmd_on_frames') else 0           # + one back-on per allowed stop
            if esp['motor_enabled'] != want:
                why.append(f"ESP32 Motor enabled {esp['motor_enabled']} lần (cần {want})")
            elif want and not esp['off_after_on']:
                why.append('ESP32 không có Motor disabled sau Motor enabled trong lượt')
    return (not why), why


def analyze_run(out, name, h7_lines=None, esp_lines=None, s06=False, check_sub='check', wifi_esp=False,
                logger_first=False, imu_loss=False):
    """s06: an S06 run (--s06): the decoder also matches the H7 reports with the ESP32 events of
    pi/<name>_esp (match_esp32), and tools/s06_esp32_check.py judges that log; any code but 0 = not clean.
    wifi_esp (--esp-port none): the ESP32 checks come from the WiFi log of the run (wifi_esp_window).
    Every run with a WiFi CSV: a row with an impossible IMU value makes it not clean (imu_bad_rows).
    logger_first (S6K-08): the run opened the logger before the plant (`--s06 TÊN=…,logger-first`): the decoder and
    s06_esp32_check score it from the first Pi frame / IMU report (≤ 10 s after #run_start), as Z8.
    imu_loss (S6T8-15): S06 T8 --s06 TÊN=…,imu-loss: s06_esp32_check --imu-loss (thông lượng IMU chỉ báo)."""
    lf = {'logger_first': True} if logger_first else {}
    z = np.load(os.path.join(out, 'frames', f'{name}_frames.npz'))
    ev = os.path.join(out, 'pi', f'{name}_esp', 'esp32_events.txt')
    pre = []
    try:
        res = dec.decode(z['t_send_ns'], z['mosi'], z['miso'], ev if s06 and os.path.exists(ev) else None, **lf)
    except dec.stm.RunProblem as ex:              # T3T-8: e.g. two #run_start in the events: judged, not raised
        pre = [f'không xác định được một lượt ở log ESP32 ({ex}): không ghép report']
        res = dec.decode(z['t_send_ns'], z['mosi'], z['miso'], None)
    probs = pre + dec.problems(res)
    if s06:
        probs += dec.conditions(res)              # T3T-6: missing evidence (±1 s pad, TICK) is not clean either
        if not os.path.exists(ev):
            probs.append(f'lượt S06 không có pi/{name}_esp/esp32_events.txt')
        c = s06_check(out, name, check_sub, **lf, **({'imu_loss': True} if imu_loss else {})) if check_sub else 0
        if c != 0:
            probs.append(f's06_esp32_check mã {c} ({check_sub}/{name}/)')
    trk = tracking(z['t_send_ns'], z['mosi'], z['miso'])
    p = os.path.join(out, 'pi', f'{name}.csv')
    rows = list(csv.DictReader(open(p, encoding='utf-8'))) if os.path.exists(p) else None
    rpm = rpm_spikes(rows) if rows is not None else None
    h7 = h7_window(h7_lines) if h7_lines is not None else None
    esp = esp_window(esp_lines) if esp_lines is not None else None
    if wifi_esp and not s06:
        evp = p + '.events.txt'
        evl = open(evp, encoding='utf-8', errors='replace').read().splitlines() if os.path.exists(evp) else []
        if rows:
            esp = wifi_esp_window(rows, evl)
        else:
            probs.append(f'--esp-port none: không có log WiFi pi/{name}.csv để kiểm ESP32')
    man = json.loads(str(z['manifest'])) if 'manifest' in z.files else {}
    ok, why = judge(probs, h7, esp, res.get('swa'), i8='swa_mode' in man, man=man)
    nbad = imu_bad_rows(rows) if rows else None
    if nbad:
        ok = False
        why.append(f'{nbad} dòng IMU không thể (|az| > {IMU_AZ_MAX:g} hay |gz| > {IMU_GZ_MAX:g}) trong log WiFi: '
                   'nghi trượt bit SPI4 (DUT phải lấy nguồn 5V vỏ, không USB)')
    f = res['frames']
    return dict(name=name, clean=ok, why=why,
                frames=dict(n=f['frames'], miso_crc_bad=f['miso_crc_bad'], empty_in_run=f['empty_in_run'],
                            unanswered=f['unanswered'], start_leftover=f.get('start_leftover')),
                tracking=trk, rpm=rpm, h7=h7, esp32=esp, swa=res.get('swa'), imu_bad_rows=nbad)


def summary_line(r):
    t = r['tracking']
    s = f"{r['name']}: {'SẠCH' if r['clean'] else 'KHÔNG SẠCH'}"
    if t.get('moving_frames'):
        s += (f" | vx {t['body'][0]:.4f}/{t['ref'][0]:.3f} wz {t['body'][2]:.4f}/{t['ref'][2]:.3f}"
              f" (RMS {t['rms_err'][0]:.4f}, {t['rms_err'][2]:.4f}) duty max {t['duty_max']:.2f}"
              f" sat {t['duty_sat']} bước {t['duty_step_max']:.3f}")
    if r['rpm'] and r['rpm'].get('wheels'):
        s += f" | rpm lệch max {max(w['dev_max'] for w in r['rpm']['wheels'].values()):.1f}"
    if r['h7'] and r['h7']['loop_max_us'] is not None:
        s += f" | H7 Loop max {r['h7']['loop_max_us']:.1f} µs"
    for f in r.get('esp32_fw') or []:
        s += f" | ESP32 #fw {f['sha']} {f['env']}" + (' DIRTY' if f['dirty'] else '')
    for f in r.get('h7_fw') or []:
        s += f" | H7 #fw {f['sha']} {f['env']}" + (' DIRTY' if f['dirty'] else '')
    lg = r.get('logger')
    if lg:
        s += f" | logger {lg['mode']} src {lg['src_ip']} seq hở {lg['seq_holes']}"
    sw = r.get('swa')
    if sw and sw.get('cmd_on_frames'):
        s += (f" | SWA bật {sw['cmd_on_frames']} frame, đổi {len(sw['cmd_changes'])} lần,"
              f" H7 theo sau max {sw['follow_lag_max']} frame")
    if r['why']:
        s += ' | ' + '; '.join(r['why'])
    return s


# ── bench session ──

def ssh(host, cmd, timeout=None):
    r = subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', host, cmd],
                       capture_output=True, timeout=timeout)
    return r.returncode, r.stdout.decode('utf-8', 'replace') + r.stderr.decode('utf-8', 'replace')


def scp(host, remote, local_dir, recursive=False):
    return subprocess.run(['scp', '-o', 'BatchMode=yes', '-q'] + (['-r'] if recursive else [])
                          + [f'{host}:{remote}', local_dir]).returncode


# ── S06 runs with tools/s06_logger.py (Liam 15/11, CODE_S06 'Mo rong hil_bench_session', 'Code ca hai') ──
# Template: the trial scripts of S06/2026-11-15_run01_thu/flash (s06_run.sh: plant first, logger 2 s after;
# s06_run_lf.sh: logger first, plant 4 s after). Lesson of that run (NOTES.md mục 3): the plant must outlast the
# ESP32 run, or the IMU stops and the frames do not cover the run (S38).
S06_PROFILES = ('zero', 'heavy', 't6', 't3')     # t3: Liam 17/11 CODE_S06 "Hồ sơ t3 riêng (Recommended)"
S06_TAGS = ('logger-first', 'no-auto-end', 'imu-loss')     # --s06 NAME=PROFILE,SECONDS[,tag ...]
S06_LOGGER_AFTER_S = 2          # plant first: the logger starts this long after run_hil.py
S06_PLANT_AFTER_S = 4           # logger first: run_hil.py starts this long after the logger
S06_PLANT_MARGIN_S = 10         # [ĐỀ XUẤT CODE_S06]: --steps >= (logger --duration + this) x 1000
# T3T-5 (Codex 15/11; Liam 'Sua ca 10 + vong 2'): an S06 run's ssh limit is at least the plant time (--steps / 1 kHz)
# plus this (start, the logger's START wait and linger, frame-log save) [ĐỀ XUẤT CODE_S06, not measured]
S06_TIMEOUT_EXTRA_S = 120


def marker_of(args: str):
    """S06 T3: --marker of a run_hil.py argument string (shlex, `--marker X` or `--marker=X`, the last wins);
    None without one."""
    import shlex
    toks, val = shlex.split(args), None
    for i, t in enumerate(toks):
        if t == '--marker':
            val = toks[i + 1] if i + 1 < len(toks) else ''
        elif t.startswith('--marker='):
            val = t[len('--marker='):]
    return val


def has_opt(args: str, opt: str) -> bool:
    import shlex
    return any(t == opt or t.startswith(opt + '=') for t in shlex.split(args))


def steps_of(args: str):
    """T3T-9: --steps of a run_hil.py argument string as argparse reads it: shlex tokens, `--steps N` or
    `--steps=N`, the LAST one wins. None without one; ValueError on a value that is not a whole number."""
    import shlex
    toks, val = shlex.split(args), None
    for i, t in enumerate(toks):
        if t == '--steps':
            if i + 1 >= len(toks):
                raise ValueError('--steps không có giá trị')
            val = toks[i + 1]
        elif t.startswith('--steps='):
            val = t[len('--steps='):]
    if val is None:
        return None
    try:                                     # T3T-9 (vòng 2): as argparse type=int: int() takes '+70000', '70_000'
        return int(val)
    except ValueError:
        raise ValueError(f'--steps {val!r} không phải số nguyên') from None


def plan_s06(specs, plan, gain_query=False):
    """--s06 TÊN=PROFILE,GIÂY[,logger-first][,no-auto-end][,imu-loss] -> {name: dict(profile, duration,
    logger_first, steps, no_auto_end, imu_loss)}. no-auto-end (S06 T9, T2 run with the panel; Q6, CODE 04/12:
    hil_bench_session starts it): s06_logger --no-auto-end, the ESP32 does not end the run by itself, the Pi
    sends STOP at t_rx(#run_start) + the seconds (spec S06 line 135); key no_auto_end only with the tag.
    imu-loss (S6T8-15, S06 T8): s06_esp32_check --imu-loss, the 1 s window without reports of the IMU loss is
    reported, not scored; key imu_loss only with the tag, as no_auto_end. Raises
    ValueError on a run not in --run, a run given twice, a bad profile or duration, run_hil.py args without --steps
    or with fewer than (GIÂY + S06_PLANT_MARGIN_S) x 1000 steps (as run_hil.py's argparse reads them, T3T-9), or
    --gain-query (it reads the agv_logger UDP log)."""
    args_of = {n: a for n, a, _ in plan}
    out = {}
    for spec in specs:
        name, _, rest = spec.partition('=')
        parts = rest.split(',')
        tags = parts[2:]
        if name not in args_of or name in out or len(parts) < 2 or parts[0] not in S06_PROFILES \
                or not parts[1].isdigit() or int(parts[1]) <= 0 or len(set(tags)) != len(tags) \
                or not set(tags) <= set(S06_TAGS):
            raise ValueError(f'--s06 không hợp lệ: {spec!r} (cần TÊN_LƯỢT=zero|heavy|t6|t3,GIÂY[,logger-first][,no-auto-end]'
                             '[,imu-loss], mỗi lượt một lần, lượt có ở --run)')
        dur = int(parts[1])
        steps = steps_of(args_of[name])
        need = (dur + S06_PLANT_MARGIN_S) * 1000
        if steps is None or steps < need:
            raise ValueError(f'--s06 {name}: run_hil.py cần --steps ≥ {need} (lượt ESP32 {dur} s + '
                             f'{S06_PLANT_MARGIN_S} s), có {steps if steps is not None else "không có --steps"}')
        if gain_query:
            raise ValueError('--gain-query không dùng với lượt --s06 (cần log UDP của agv_logger)')
        # S06 T3 (thiết kế T3 mục 4.1): chân đánh dấu ở mọi lượt S06; t3 nâng ở frame có bậc, lượt khác 10 Hz.
        # Thiếu --marker thì thêm (không có thì Pi phát xung mỗi frame: 1000 ngắt/s ở GPIO38 của s06_load)
        want = 't3' if parts[0] == 't3' else '10hz'
        got = marker_of(args_of[name])
        if got not in (None, want):
            raise ValueError(f'--s06 {name}: hồ sơ {parts[0]} cần run_hil.py --marker {want}, có --marker {got}')
        if parts[0] == 't3' and not has_opt(args_of[name], '--omega-schedule'):
            raise ValueError(f'--s06 {name}: hồ sơ t3 cần run_hil.py --omega-schedule <T3_schedule.csv>')
        if parts[0] == 't3' and 'logger-first' not in tags:
            # T3C-14 (Codex vòng 1): lịch T3 có bậc từ giây 1; plant trước thì bậc đầu chạy khi ESP32 chưa START
            raise ValueError(f'--s06 {name}: hồ sơ t3 cần logger-first (ESP32 bật ngắt PF3 trước bậc đầu)')
        out[name] = dict(profile=parts[0], duration=dur, logger_first='logger-first' in tags, steps=steps,
                         marker=want, add_marker=got is None,
                         **({'no_auto_end': True} if 'no-auto-end' in tags else {}),   # only when given: session.json of other runs unchanged
                         **({'imu_loss': True} if 'imu-loss' in tags else {}))         # S6T8-15: same
    return out


def s06_timeout(run_timeout: float, s06: dict) -> float:
    """T3T-5: ssh limit of an S06 run: --run-timeout, raised to the plant time + S06_TIMEOUT_EXTRA_S."""
    return max(run_timeout, s06['steps'] / 1000.0 + S06_TIMEOUT_EXTRA_S)


def s06_run_cmd(pi_dir, name, args, s06, esp_ip, serial=None):
    """Pi command of one S06 run: run_hil.py (PID file <name>.pid as run_cmd, B) and tools/s06_logger.py (PID file
    <name>_logger.pid, T3T-5) into <pi_dir>/<name>_esp, in the order of `s06`; prints logger_exit=, exits with the
    run_hil.py code. T3T-1: no --finite-run (an S06 run ends by --steps; --finite-run excludes --steps,
    --load-schedule and the omega modes). T3T-4: exit 2 before starting anything when an output of this run name
    is already in pi_dir (an earlier session with the same --pi-dir). serial (--s06-serial, CODE 02/12 "A + C"): the
    logger reads the ESP32 log on that Pi serial port (AGV fix/s06-log-uart) instead of UDP 5005/5007."""
    outs = ' '.join(f'{pi_dir}/{name}{s}' for s in ('_esp', '_logger.txt', '_frames.npz'))
    ser = f' --serial {serial}' if serial else ''
    nae = ' --no-auto-end' if s06.get('no_auto_end') else ''
    if s06.get('add_marker'):
        args = f'{args} --marker {s06["marker"]}'
    guard = (f'mkdir -p {pi_dir} || exit 2; for f in {outs}; do [ -e "$f" ] && {{ echo "s06_pi_exists=$f"; exit 2; }}; '
             f'done; rm -f {pi_dir}/{name}.pid {pi_dir}/{name}_logger.pid; ')
    hil = (f'cd ~/hil-framework/rpi5 || exit 2; python3 run_hil.py {args} '
           f'--frame-log {pi_dir}/{name}_frames.npz & H=$!; echo $H > {pi_dir}/{name}.pid')
    log = (f'cd ~/hil-framework || exit 2; python3 tools/s06_logger.py --esp32 {esp_ip} --profile {s06["profile"]} '
           f'--duration {s06["duration"]}{nae}{ser} --out {pi_dir}/{name}_esp > {pi_dir}/{name}_logger.txt 2>&1 & L=$!; '
           f'echo $L > {pi_dir}/{name}_logger.pid')
    if s06['logger_first']:
        return (f'{guard}{log}; sleep {S06_PLANT_AFTER_S}; {hil}; wait $H; RC=$?; '
                f'wait $L; echo logger_exit=$?; exit $RC')
    return (f'{guard}{hil}; sleep {S06_LOGGER_AFTER_S}; {log}; wait $L; echo logger_exit=$?; '
            f'wait $H; RC=$?; exit $RC')


def s06_cleanup_cmd(pi_dir, name):
    """T3T-5: after an S06 run that did not end cleanly (ssh time-out, lost connection, non-zero code): for the
    run_hil.py and s06_logger.py of this run, by their PID files, when still alive and the PID is that script (as
    pi_stop_cmd checks /proc/PID/cmdline). T3T-R2-1: first list its process tree (`pgrep -P`, recursive, as
    pi_stop_cmd kind 'kill': run_hil.py runs the plant in multiprocessing 'spawn' children, whose cmdline does not
    name run_hil.py, and a child left by a dead parent can no longer be found from the PID file), then SIGTERM the
    script only (run_hil.py turns it into STOP), wait up to 5 s for the whole tree, then SIGKILL every process of
    that tree still alive; prints what it did."""
    # d() prints each child before going down into it: a function variable in bash is global, so printing $c after
    # the recursive call would print the grandchild's PID a second time in place of the child's.
    tree = 'd() { for c in $(pgrep -P "$1"); do echo "$c"; d "$c"; done; }; '
    alive = 'a() { A=""; for c in $T; do kill -0 $c 2>/dev/null && A="$A $c"; done; }; '
    one = ('P=$(cat {f} 2>/dev/null); if [ -n "$P" ] && kill -0 "$P" 2>/dev/null && '
           "tr '\\0' ' ' < /proc/$P/cmdline | grep -q '{s}'; then T=\"$P $(d $P)\"; "
           'echo "stop {s} pid=$P tree=$(echo $T)"; kill -TERM $P; '
           'for i in 1 2 3 4 5 6 7 8 9 10; do a; [ -z "$A" ] && break; sleep 0.5; done; a; '
           '[ -n "$A" ] && {{ echo "kill {s} pids=$(echo $A)"; kill -KILL $A; }}; fi; ')
    return (tree + alive + one.format(f=f'{pi_dir}/{name}.pid', s='run_hil.py')
            + one.format(f=f'{pi_dir}/{name}_logger.pid', s='s06_logger.py') + 'true')


def s06_check(out, name, sub='check', logger_first=False, imu_loss=False):
    """tools/s06_esp32_check.py on pi/<name>_esp, output in <sub>/<name> (not inside the raw folder, NOTES.md
    mục 5; --analyze-only: check_analyze/, the session's check/ is kept). Returns its exit code (2 when the
    folder is missing). imu_loss (S6T8-15): --imu-loss của s06_esp32_check (lượt T8 mất IMU)."""
    d = os.path.join(out, 'pi', f'{name}_esp')
    if not os.path.isdir(d):
        return 2
    import contextlib
    import s06_esp32_check as sec
    o = os.path.join(out, sub, name)
    os.makedirs(o, exist_ok=True)
    with open(os.path.join(o, 'stdout.txt'), 'w' if sub != 'check' else 'x', encoding='utf-8') as f, contextlib.redirect_stdout(f):
        return sec.main([d, '--out', o] + (['--logger-first'] if logger_first else [])
                        + (['--imu-loss'] if imu_loss else []))


def run_cmd(pi_dir, name, args, logger, src_ip=None):
    # A5 (Liam 09/11, CODE, STATUS_CODE L61 b): src_ip given = measurement mode: agv_logger --strict
    # --src-ip <src_ip> --ready-file <pi_dir>/<name>.ready, and run_hil.py starts only once the ready file
    # exists (the logger has every output open); none within 5 s (or the logger died) = no run, exit 2.
    # src_ip None = the old loose logger, unchanged.
    # B (Liam 09/11, "Làm cả A và B"): run_hil.py runs as a background job of its own (a single command after
    # `;`, so $! is its PID, not a subshell's), the PID goes to <pi_dir>/<name>.pid for --pi-kill/--pi-stop,
    # and `wait` gives its exit code (137 when killed). No stop by `pkill -f <pattern>`: that matched the
    # wrapper shell too (CLOSED_LOOP/2026-11-09_run05, b3_kill).
    hil = (f'rm -f {pi_dir}/{name}.pid; cd ~/hil-framework/rpi5 || exit 2; python3 run_hil.py {args} --finite-run '
           f'--frame-log {pi_dir}/{name}_frames.npz & H=$!; echo $H > {pi_dir}/{name}.pid; wait $H; RC=$?')
    if not logger:
        return f'mkdir -p {pi_dir} || exit 2; {hil}; exit $RC'
    # `&` on the logger alone (a `;` before it): with `a && b && logger &` the whole list went to a background
    # subshell, $! was that shell, and a non-interactive shell ignores SIGINT in background jobs, so the
    # logger never stopped and ssh waited for ever (2026-11-09_run01). agv_logger closes on SIGINT/SIGTERM.
    ready = f'{pi_dir}/{name}.ready'
    strict = f'--strict --src-ip {src_ip} --ready-file {ready} ' if src_ip else ''
    wait_ready = (f'for i in $(seq 1 50); do [ -e {ready} ] && break; kill -0 $L 2>/dev/null || break; sleep 0.1; '
                  f'done; [ -e {ready} ] || {{ echo logger_not_ready; kill -TERM $L 2>/dev/null; wait $L; '
                  f'echo logger_exit=$?; exit 2; }}; ') if src_ip else ''
    return (f'mkdir -p {pi_dir} && cd ~/hil-framework || exit 2; python3 tools/agv_logger.py --out {pi_dir}/{name}.csv '
            f'{strict}> {pi_dir}/{name}_logger.txt 2>&1 & L=$!; {wait_ready}{hil}; sleep 1; kill -INT $L; '
            f'for i in 1 2 3 4 5 6 7 8 9 10; do kill -0 $L 2>/dev/null || break; sleep 0.5; done; '
            f'kill -TERM $L 2>/dev/null; wait $L; echo logger_exit=$?; exit $RC')


def pi_stop_cmd(pi_dir, name, kind):
    """B: stop the run_hil.py of run `name` by the PID in <pi_dir>/<name>.pid (written by run_cmd).
    kind 'kill' = SIGKILL to it and every descendant (the Pi dies: no STOP, no END tail, no frame log);
    'stop' = SIGTERM to it only (run_hil.py turns it into STOP: zero setpoint, then the end of the run).
    Refuses (exit 3) without a PID file or a live process, (exit 4) when that PID is not run_hil.py.
    d() prints each child before going down into it (Liam 16/11, CODE_S06 'Sua, kem test'): a function variable in
    bash is global, so printing $c after the recursive call printed a grandchild's PID in place of its parent's,
    and a child with children of its own got no signal."""
    sig = {'kill': 'KILL', 'stop': 'TERM'}[kind]
    tgt = '$(d $P) $P' if kind == 'kill' else '$P'
    return (f'P=$(cat {pi_dir}/{name}.pid 2>/dev/null); [ -n "$P" ] && kill -0 "$P" 2>/dev/null || exit 3; '
            f"tr '\\0' ' ' < /proc/$P/cmdline | grep -q 'run_hil.py' || exit 4; "
            f'd() {{ for c in $(pgrep -P "$1"); do echo "$c"; d "$c"; done; }}; T="{tgt}"; '
            f'echo "pid=$P targets=$(echo $T)"; date +%s.%N; kill -{sig} $T')


LEFT_CMD = 'pgrep -u "$(id -u)" -a python3'          # process name python3: the ssh bash itself never matches
# T3T-R2-1: and multiprocessing children (run_hil.py sets 'spawn': `python3 -c from multiprocessing.spawn import
# spawn_main; ...`, plus multiprocessing.resource_tracker): a plant child left by a dead run_hil.py still holds the SPI
LEFT_PAT = ('run_hil.py', 'agv_logger.py', 's06_logger.py', 'from multiprocessing.')


def leftovers(pgrep_text):
    """B: `pgrep -a python3` lines of run_hil.py / agv_logger.py / s06_logger.py processes, and of multiprocessing
    child processes (T3T-R2-1), still on the Pi."""
    return [ln.strip() for ln in pgrep_text.splitlines() if any(p in ln for p in LEFT_PAT)]


def existing_results(out):
    """A (Liam 09/11): files of an earlier bench session in `out` (a bench run never writes into them).
    flash/ (tools/h7_flash.py, run before the bench) and anything else the operator put there are allowed."""
    found = [os.path.join(out, f) for f in ('session.json', 'bench_summary.json') if os.path.exists(os.path.join(out, f))]
    found += glob.glob(os.path.join(out, 'h7_*.txt')) + glob.glob(os.path.join(out, 'esp32_*.txt'))
    for sub in ('frames', 'pi', 'check'):
        d = os.path.join(out, sub)
        if os.path.isdir(d):
            found += [os.path.join(d, f) for f in os.listdir(d)]
    return sorted(found)


def plan_runs(runs, kills=(), stops=()):
    """Run specs -> [(name, args, stop)], stop = None or (kind, seconds). Raises ValueError on a bad name,
    a bad argument, a repeated name (its Pi files and frame log would be overwritten, A), or a --pi-kill /
    --pi-stop for a run that is not there, given twice, or not after a positive time."""
    out, names = [], set()
    for spec in runs:
        name, _, args = spec.partition('=')
        if not re.fullmatch(r'[A-Za-z0-9_\-]+', name) or BAD_ARG.search(args):
            raise ValueError(f'--run không hợp lệ: {spec!r}')
        if name in names:
            raise ValueError(f'--run trùng tên {name!r} (file Pi, frame log sẽ bị ghi đè)')
        names.add(name)
        out.append([name, args, None])
    by = {r[0]: r for r in out}
    for kind, specs in (('kill', kills), ('stop', stops)):
        for spec in specs:
            name, _, s = spec.partition('=')
            try:
                sec = float(s)
            except ValueError:
                sec = -1.0
            if name not in by or not sec > 0:
                raise ValueError(f'--pi-{kind} không hợp lệ: {spec!r} (cần TÊN_LƯỢT=GIÂY, giây > 0)')
            if by[name][2] is not None:
                raise ValueError(f'lượt {name!r} có hai lệnh dừng')
            by[name][2] = (kind, sec)
    return [tuple(r) for r in out]


def plan_run_gains(specs, plan, gain_query=True):
    """--gain-per-run TÊN=FILE (CODE_GAIN0 17/11; Liam 17/11 at the CODE session "GAIN0 sua sau (A) (Recommended)"):
    {run name: absolute path of its gain file} of the session's runs. Raises ValueError on a spec without '=' or
    file, a name that is not a --run of the session, two --gain-per-run for one run, a file that is not there, or
    any --gain-per-run without --gain-query (Codex RG-5: checked here too, not only in main()). A run without
    --gain-per-run uses --gain-file (if any), as before."""
    names = {r[0] for r in plan}
    out = {}
    for spec in specs or ():
        name, sep, f = spec.partition('=')
        if not sep or not name or not f:
            raise ValueError(f'--gain-per-run không hợp lệ: {spec!r} (cần TÊN=FILE)')
        if name not in names:
            raise ValueError(f'--gain-per-run {spec!r}: không có lượt {name!r} trong các --run')
        if name in out:
            raise ValueError(f'lượt {name!r} có hai --gain-per-run')
        if not os.path.isfile(f):
            raise ValueError(f'--gain-per-run {spec!r}: không có file {f}')
        out[name] = os.path.realpath(f)           # RG2-1: resolved as the OS opens it (links, ..), not by text
    if out and not gain_query:
        raise ValueError('--gain-per-run đi cùng --gain-query (boot của #gain_ack so với hai lần hỏi, B81-14)')
    return out


def gain_snapshot(src, dst):
    """--gain-per-run (Codex RG-1): read the run's gain file once, write those bytes to dst (a new file in the run's
    pi/ folder, name '<run>_gain_src.json': L81 keeps its bytes) and return what goes with the run's ack: the source
    path, the snapshot name and the sha256 of the snapshot bytes. gain_send.py is then given the snapshot, so the
    sha256 is of the bytes that were sent. OSError when the file cannot be read or the snapshot written."""
    with open(src, 'rb') as fh:
        data = fh.read()
    with open(dst, 'xb') as fh:
        fh.write(data)
    return dict(gain_file=src, gain_snapshot=os.path.basename(dst), gain_sha256=hashlib.sha256(data).hexdigest())


def pi_leftovers(host):
    """B: run_hil.py / agv_logger.py still running on the Pi (None if SSH failed)."""
    rc, txt = ssh(host, LEFT_CMD, 30)
    return leftovers(txt) if rc in (0, 1) else None    # pgrep: 1 = no process matched


def _stop_later(a, name, kind, sec, rec):
    """B: after `sec` s, stop the run's run_hil.py by its PID file; what happened goes into rec."""
    def fire():
        rec.update(t_pc=time.time())
        try:
            rc, txt = ssh(a.host, pi_stop_cmd(a.pi_dir, name, kind), 30)
        except subprocess.TimeoutExpired:
            rc, txt = -1, 'ssh quá 30 s'
        rec.update(ssh_exit=rc, out=txt.strip())
        print(f"{name}: --pi-{kind} sau {sec:g} s: mã {rc} ({txt.strip().splitlines()[0] if txt.strip() else ''})",
              flush=True)
    t = threading.Timer(sec, fire)
    t.daemon = True
    return t


def bench(a):
    # A (Liam 09/11, "Làm cả A và B"): one bench session per output folder (CLOSED_LOOP/2026-11-09_run05 lost
    # the serial logs of three sessions run into one folder)
    old = existing_results(a.out)
    if old:
        print(f'DỪNG: {a.out} đã có kết quả của một phiên trước ({len(old)} file, ví dụ '
              f'{", ".join(os.path.relpath(p, a.out) for p in old[:3])}); dùng thư mục runNN mới')
        return 2, []
    try:
        plan = plan_runs(a.run, a.pi_kill, a.pi_stop)
        s06 = plan_s06(getattr(a, 's06', None) or [], plan, getattr(a, 'gain_query', False))
        run_gains = plan_run_gains(getattr(a, 'gain_per_run', None), plan, getattr(a, 'gain_query', False))
        run_sources = plan_gain_sources(a, plan, run_gains)          # X5S-3: a source for every run that sets a gain
    except ValueError as ex:
        print(ex)
        return 2, []
    no_port = str(a.esp_port).lower() == NO_PORT
    no_h7 = str(a.h7_port).lower() == NO_PORT
    wait_empty = getattr(a, 'wait_ibus_empty', False)
    if wait_empty and no_h7:
        print('DỪNG: --wait-ibus-empty cần cổng H7')
        return 2, []
    if no_port and not (a.esp32_ip and a.expect_esp32 and not a.no_logger):
        # without the port the ESP32 is seen only through its WiFi log: the logger source, the firmware id and
        # the state checks (imu_init, motor_on) all need it
        print('DỪNG: --esp-port none cần --esp32-ip, --expect-esp32 và log WiFi (không --no-logger)')
        return 2, []
    os.makedirs(os.path.join(a.out, 'pi'), exist_ok=True)
    os.makedirs(os.path.join(a.out, 'frames'), exist_ok=True)
    sess = dict(started=datetime.datetime.now().isoformat(timespec='seconds'), host=a.host, pi_dir=a.pi_dir,
                runs=[], argv=sys.argv, esp_port=None if no_port else a.esp_port)
    if no_h7:
        sess.update(h7_port=None, h7_check=f'{H7_BEFORE}: không mở cổng H7 (--h7-port none), phiên này không đọc #fw H7'
                    + (f'; --expect-h7 {a.expect_h7} không kiểm ở đây' if a.expect_h7 else ''))
    rc, txt = ssh(a.host, 'cd ~/hil-framework && git status -sb | head -1 && git log -1 --format=%H', 30)
    if rc != 0:
        print(f'SSH tới Pi lỗi: {txt.strip()}')
        return 2, []
    sess['pi_git'] = txt.strip().splitlines()
    left = pi_leftovers(a.host)
    if left:                                         # B: an older run_hil / logger would share the SPI, UDP port
        print('DỪNG: trên Pi còn tiến trình của lần trước, dừng tay rồi chạy lại:\n  ' + '\n  '.join(left))
        return 2, []
    try:
        h7 = NoSerial() if no_h7 else SerialLog(a.h7_port, os.path.join(a.out, f'h7_{a.h7_port}.txt'))
        esp = NoSerial() if no_port else SerialLog(a.esp_port, os.path.join(a.out, f'esp32_{a.esp_port}.txt'))
    except Exception as ex:                          # serial.SerialException, OSError
        print(f'không mở được cổng serial: {ex}')
        return 2, []
    h7.start()
    esp.start()
    results, code = [], 0
    try:
        if a.boot and no_port:
            # the Pi streams a static IMU and, 4 s in, pulls GPIO27 (W32) to reset the DUT; no boot lines are read:
            # #fw, imu_init and motor_on are judged from the WiFi log of every run (wifi_esp_window)
            boot_cmd = (f'mkdir -p {a.pi_dir} && cd ~/hil-framework/rpi5 && {{ python3 run_hil.py --fixed-omega 0,0,0,0 '
                        f'--imu-static 0,0,0,9.81,0 --steps 20000 --no-traj & P=$!; sleep 4; python3 -c '
                        f'\'import hil_daemon as d; print("gpio27_reset", d.reset_panel(gpio={DUT_RESET_GPIO}, '
                        f'low_s={DUT_RESET_LOW_S}))\'; wait $P; }}')
            w0 = os.path.join(a.out, 'pi', 'w0_imustatic_pi.txt')
            t_pi = time.time()
            p = subprocess.Popen(['ssh', '-o', 'BatchMode=yes', a.host, boot_cmd], stdout=open(w0, 'xb'),
                                 stderr=subprocess.STDOUT)
            boot_rc = p.wait(timeout=120)
            txt = open(w0, encoding='utf-8', errors='replace').read() if os.path.exists(w0) else ''
            reset = next((s.strip() for s in txt.splitlines() if s.startswith('gpio27_reset')), None)
            sess['boot'] = dict(mode='gpio27', t_pi=t_pi, pi_exit=boot_rc, reset=reset,
                                note='không cổng ESP32: dòng khởi động không đọc; #fw, imu_init, motor_on kiểm ở '
                                     'log WiFi từng lượt')
            print(f'khởi động ESP32 (GPIO{DUT_RESET_GPIO}, không cổng): {reset or "không có dòng reset"}, '
                  f'Pi mã {boot_rc}')
            if reset != DUT_RESET_OK or boot_rc != 0:
                return 2, []
        elif a.boot:
            boot_cmd = (f'mkdir -p {a.pi_dir} && cd ~/hil-framework/rpi5 && python3 run_hil.py --fixed-omega 0,0,0,0 '
                        f'--imu-static 0,0,0,9.81,0 --steps 20000 --no-traj')
            t_pi = time.time()           # I8-10 (Codex round 2): motor check from here, not from the reset
            p = subprocess.Popen(['ssh', '-o', 'BatchMode=yes', a.host, boot_cmd],
                                 stdout=open(os.path.join(a.out, 'pi', 'w0_imustatic_pi.txt'), 'xb'),
                                 stderr=subprocess.STDOUT)
            time.sleep(4.0)
            t_reset = time.time()
            esp.pulse_rts()
            boot_rc = p.wait(timeout=120)
            boot = [s for _, s in esp.since(t_reset)]
            miss = [k for k in BOOT_NEED if not any(k in s for s in boot)]
            # I8-10: the 4 s before the reset count too (the old ESP32 run sees the Pi start first)
            motor_on = boot_motor_on([s for _, s in esp.since(t_pi)])
            fws = fw_lines(boot)
            sess['boot'] = dict(t_pi=t_pi, t_reset=t_reset, pi_exit=boot_rc, missing=miss, motor_enabled=motor_on,
                                controller=next((s.strip() for s in boot if 'Controller:' in s), None),
                                esp32_fw=fws)
            print(f"khởi động ESP32: {sess['boot']['controller']}, thiếu {miss or 'không'}, Pi mã {boot_rc}, "
                  f"Motor enabled {motor_on} lần, #fw {fws or 'không có'}")
            if miss or boot_rc != 0:
                return 2, []
            bad = fw_problem(fws, a.expect_esp32)
            if bad:
                print(f'DỪNG: {bad}')
                return 2, []
            if motor_on:
                # I8-10: the boot step runs an omega mode, so --swa auto sends SWA off; motors on means the H7
                # has no I8 (or the Pi sent SWA on): stop before any run
                print('DỪNG: ESP32 bật motor lúc --boot (H7 chưa có I8, hoặc Pi gửi SWA bật)')
                return 2, []
        if a.expect_h7 and not no_h7:
            # #fw H7 (Liam 09/11, CODE): the H7 prints its id at boot and every 10 s; wait for one line
            # before the first run, then the same rules as --expect-esp32
            t_w = time.time()
            while not fw_lines([s for _, s in h7.since(0)]) and time.time() - t_w < H7_FW_WAIT_S:
                time.sleep(0.5)
            sess['h7_fw'] = fw_lines([s for _, s in h7.since(0)])
            print(f"H7 #fw {sess['h7_fw'] or 'không có'}")
            bad = fw_problem(sess['h7_fw'], a.expect_h7)
            if bad:
                print('DỪNG: ' + bad.replace('ESP32', 'H7'))
                return 2, []
        elif no_h7:
            print(sess['h7_check'])
        for name, args, stop in plan:
            stop_rec = dict(kind=stop[0], after_s=stop[1]) if stop else None
            timer = _stop_later(a, name, stop[0], stop[1], stop_rec) if stop else None
            # A5: strict logger locked on the ESP32 address (unless --logger-loose / --no-logger)
            src, src_from = (None, None) if (a.no_logger or a.logger_loose or name in s06) else \
                logger_src(a.esp32_ip, [s for _, s in esp.since(0)])
            s_ip = None
            if name in s06:                          # the ESP32 address s06_logger sends START to
                s_ip = a.esp32_ip or esp32_ip([s for _, s in esp.since(0)])
                if not s_ip:
                    print(f'{name}: DỪNG: lượt --s06 cần IP ESP32 (--esp32-ip hoặc dòng "Got IP:" ở serial ESP32)')
                    sess['runs'].append(dict(name=name, args=args, s06=s06[name], esp32_ip=None))
                    code = 2
                    break
            boots, qrec, ack, gsrc = None, None, None, {}
            if getattr(a, 'gain_query', False):                         # S05 4.7 (iv): ask boot just before the run
                q_ip = a.esp32_ip or esp32_ip([s for _, s in esp.since(0)])
                gfile = run_gains.get(name) or getattr(a, 'gain_file', None)   # --gain-per-run, else --gain-file
                send = gfile
                if name in run_gains:                                   # RG-1: the snapshot is sent and hashed
                    snap = os.path.join(a.out, 'pi', f'{name}_gain_src.json')
                    try:
                        gsrc = gain_snapshot(gfile, snap)
                    except OSError as ex:                               # RG-2: a controlled stop, recorded
                        print(f'{name}: DỪNG: không đọc hay chép được file gain {gfile} ({ex}); '
                              'không chạy lượt này và các lượt sau')
                        sess['runs'].append(dict(name=name, args=args, gain_ack=dict(
                            file=f'{name}_gain_ack.txt', applied=False, gain_file=gfile,
                            problem=f'doc file gain: {ex}')))
                        code = 2
                        break
                    send = snap
                if gfile:                                               # B81-14: set the gain first, keep its ack
                    ack = gain_set(q_ip, send, os.path.join(a.out, 'pi', f'{name}_gain_ack.txt'),
                                   source=run_sources[name])
                    if ack is None:
                        print(f'{name}: DỪNG: không đặt được gain {gfile} (pi/{name}_gain_ack.txt); '
                              'không chạy lượt này và các lượt sau')
                        sess['runs'].append(dict(name=name, args=args, gain_ack=dict(file=f'{name}_gain_ack.txt',
                                                                                     applied=False, **gsrc)))
                        code = 2
                        break
                q, rb = timed_query(q_ip, os.path.join(a.out, 'pi', f'{name}_gain_query_before.txt'))
                boots, qrec = [q, None], dict(before=rb)
                if ack is not None:                  # R134C4-5: a restart between the set and the question
                    import gain_line_check as glc
                    abad = glc.ack_problem(ack, q, {'id': (q or {}).get('id')})      # R134C5-4: id too
                    if abad:
                        print(f'{name}: DỪNG: {abad}; không chạy lượt này và các lượt sau')
                        sess['runs'].append(dict(name=name, args=args, boot=qrec, gain_ack=dict(
                            file=f'{name}_gain_ack.txt', applied=True, boot=ack.get('boot'), problem=abad, **gsrc)))
                        code = 2
                        break
            if wait_empty and not wait_ibus_empty(h7, time.time(), before=True):
                print(f'{name}: thiếu cửa sổ IBUS rỗng trước SPI')
                code = 2
                break
            t0 = time.time()                         # R134C-9: the run (and its --pi-stop / --pi-kill clock)
            if timer:                                # starts after the question before it
                timer.start()
            lim = s06_timeout(a.run_timeout, s06[name]) if name in s06 else a.run_timeout      # T3T-5
            try:
                cmd = s06_run_cmd(a.pi_dir, name, args, s06[name], s_ip, getattr(a, 's06_serial', None)) \
                    if name in s06 else \
                    run_cmd(a.pi_dir, name, args, not a.no_logger, src)
                rc, txt = ssh(a.host, cmd, timeout=lim)
            except subprocess.TimeoutExpired:
                how = f'--run-timeout, lượt S06: --steps/1000 + {S06_TIMEOUT_EXTRA_S}' if name in s06 \
                    else '--run-timeout'                                             # T3T-R2-2
                rc, txt = -1, f'ssh quá {lim:.0f} s ({how}); kiểm tiến trình trên Pi'
                print(f'{name}: {txt}')
            if name in s06 and rc != 0:                # T3T-5: do not leave this run's processes on the Pi
                try:
                    crc, ctxt = ssh(a.host, s06_cleanup_cmd(a.pi_dir, name), timeout=30)
                except subprocess.TimeoutExpired:
                    crc, ctxt = -1, 'ssh quá 30 s'
                txt += f'\n# s06_cleanup (ssh mã {crc}):\n{ctxt}'
                print(f'{name}: dọn tiến trình S06 trên Pi (ssh mã {crc}): {ctxt.strip() or "không còn tiến trình"}')
            t1 = time.time()
            if timer:                                # R134C2-5: the run ended first: no stop sent, also not
                timer.cancel()                       # during the question after
            if boots is not None:                    # ... and just after it, before any file is copied (R134C-9),
                boots[1], qrec['after'] = timed_query(q_ip, os.path.join(a.out, 'pi', f'{name}_gain_query_after.txt'))
            if timer:                                # not after waiting for a stop already on its way (R134C3-5)
                timer.join(35.0)
                if 't_pc' not in stop_rec:
                    stop_rec['note'] = 'lượt xong trước khi tới giờ dừng: không gửi'
            with open(os.path.join(a.out, 'pi', f'{name}_pi.txt'), 'x', encoding='utf-8') as f:
                f.write(txt)
            scp(a.host, f'{a.pi_dir}/{name}_frames.npz', os.path.join(a.out, 'frames'))
            if name in s06:
                scp(a.host, f'{a.pi_dir}/{name}_esp', os.path.join(a.out, 'pi'), recursive=True)
                scp(a.host, f'{a.pi_dir}/{name}_logger.txt', os.path.join(a.out, 'pi'))
            elif not a.no_logger:
                scp(a.host, f'{a.pi_dir}/{name}.csv*', os.path.join(a.out, 'pi'))
                scp(a.host, f'{a.pi_dir}/{name}_logger.txt', os.path.join(a.out, 'pi'))
            run_rec = dict(name=name, args=args, t0=t0, t1=t1, ssh_exit=rc)
            if boots is not None:
                run_rec['boot'] = qrec
            if ack is not None:
                run_rec['gain_ack'] = dict(file=f'{name}_gain_ack.txt', applied=True, boot=ack.get('boot'),
                                           mac=ack.get('mac'), id=ack.get('id'), **gsrc)
            if name in s06:
                run_rec['s06'] = dict(s06[name], esp32_ip=s_ip)
            elif not a.no_logger:
                run_rec['logger_cmd'] = dict(strict=src is not None, src_ip=src, src_from=src_from)    # A5
            evs = [os.path.join(a.out, 'pi', f'{name}_esp', f) for f in ('esp32_data.txt', 'esp32_events.txt')] \
                if name in s06 else [os.path.join(a.out, 'pi', f'{name}.csv.events.txt')]
            ev_lines = [ln for ev in evs if os.path.exists(ev)
                        for ln in open(ev, encoding='utf-8', errors='replace').read().splitlines()]
            run_fw = fw_lines(ev_lines)
            if name in s06 and not run_fw:
                run_fw = run_start_fw(ev_lines)          # S06: the id of the #run_start line
            run_rec['esp32_fw'] = run_fw                 # from the UDP log of this run (none with --no-logger)
            if stop_rec:
                run_rec['pi_stop'] = stop_rec
            sess['runs'].append(run_rec)
            if wait_empty and not wait_ibus_empty(h7, t1, before=False):
                print(f'{name}: thiếu cửa sổ IBUS rỗng sau t1')
                code = 2
            time.sleep(1.0)                          # last H7 lines of the run
            left = pi_leftovers(a.host)
            if left is None or left:                 # B: nothing of this run may stay on the Pi
                run_rec['pi_leftovers'] = left
                print(f'{name}: DỪNG CÁC LƯỢT SAU: ' + ('không kiểm được tiến trình trên Pi (SSH)' if left is None else
                      'trên Pi còn tiến trình, dừng tay:\n  ' + '\n  '.join(left)))
                code = 2
            if not os.path.exists(os.path.join(a.out, 'frames', f'{name}_frames.npz')):
                print(f'{name}: không có frame log (ssh mã {rc})'
                      + (' — đúng dự kiến với --pi-kill' if stop and stop[0] == 'kill' else '')
                      + (' — logger không sẵn sàng, run_hil.py không chạy (A5)' if 'logger_not_ready' in txt else ''))
                code = max(code, 1)
                if code == 2:
                    break
                continue
            r = analyze_run(a.out, name, None if no_h7 else h7.since(t0, t1 + 1.0),
                            None if no_port else esp.since(t0, t1 + 1.0),
                            s06=name in s06, wifi_esp=no_port,
                            **({'logger_first': True} if s06.get(name, {}).get('logger_first') else {}),
                            **({'imu_loss': True} if s06.get(name, {}).get('imu_loss') else {}))
            r['ssh_exit'] = rc
            r['esp32_fw'] = run_fw
            r['h7_fw'] = fw_lines([s for _, s in h7.since(t0, t1 + 1.0)])
            run_rec['h7_fw'] = r['h7_fw']
            # a short run may hold no H7 #fw line (one every 10 s): only another id makes it not clean
            hbad = fw_problem(r['h7_fw'], a.expect_h7) if (a.expect_h7 and r['h7_fw']) else None
            if hbad:
                r['clean'] = False
                r['why'].append(hbad.replace('ESP32', 'H7'))
            if rc != 0:
                r['clean'] = False
                r['why'].append(f'Pi mã thoát {rc}')
            if boots is not None:
                r['boot'] = run_rec['boot']
                bbad = boot_problem(boots[0], boots[1], a.out, name)
                if not bbad and ack is not None:                   # B81-14: the set's ack of the same boot
                    import gain_line_check as glc
                    bbad = glc.ack_problem(ack, boots[0], {'id': (boots[0] or {}).get('id')})
                if bbad:
                    r['clean'] = False
                    r['why'].append(bbad)
            bad = fw_problem(run_fw, a.expect_esp32) if (name in s06 or not a.no_logger) else None
            if bad:
                r['clean'] = False
                r['why'].append(bad)
            ebad = lifted_env_problem(args, run_fw or sess.get('boot', {}).get('esp32_fw') or [], a.campaign_env)
            r['campaign_env'] = bool(a.campaign_env)
            if ebad:
                r['clean'] = False
                r['why'].append(ebad)
            if name in s06:                          # S06: s06_logger exit code (its log judged in analyze_run)
                m = LOGGER_EXIT_RE.search(txt)
                if not m or m[1] != '0':
                    r['clean'] = False
                    r['why'].append(f"s06_logger mã thoát {m[1] if m else 'không có'}")
            elif not a.no_logger:                    # A5: the WiFi log of the run must be usable
                sp = os.path.join(a.out, 'pi', f'{name}.csv.summary.json')
                lsum = json.load(open(sp, encoding='utf-8')) if os.path.exists(sp) else None
                r['logger'] = logger_info(lsum)
                lbad = logger_problems(lsum, txt, src is not None)
                if lbad:
                    r['clean'] = False
                    r['why'] += lbad
            if stop_rec:
                r['pi_stop'] = stop_rec
            results.append(r)
            print(summary_line(r), flush=True)
            code = max(code, 0 if r['clean'] else 1)
            if code == 2:
                break
    finally:
        time.sleep(1.0)
        h7.stop()
        esp.stop()
        sess['h7_fw_all'] = fw_lines([s for _, s in h7.since(0)])      # every H7 id seen in the session
        sess['ended'] = datetime.datetime.now().isoformat(timespec='seconds')
        with open(os.path.join(a.out, 'session.json'), 'x', encoding='utf-8') as f:     # A
            json.dump(sess, f, ensure_ascii=False, indent=1)
    return code, results


def analyze_only(a):
    names = sorted(os.path.basename(p)[:-len('_frames.npz')] for p in glob.glob(os.path.join(a.out, 'frames', '*_frames.npz')))
    sp = os.path.join(a.out, 'session.json')
    sess = json.load(open(sp, encoding='utf-8')) if os.path.exists(sp) else None
    if not names:
        print('không có frames/*_frames.npz')
        return 2, []
    results, code = [], 0
    runs = {x.get('name'): x for x in (sess or {}).get('runs', [])}
    # T3T-10: s06_esp32_check of an --s06 run writes its outputs: with --write-summary into a NEW check_analyze*/
    # folder (an earlier one is kept), else into a temporary folder outside --out (nothing written there)
    chk_sub = None
    if any('s06' in runs.get(n, {}) for n in names):
        if getattr(a, 'write_summary', False):
            chk_sub = 'check_analyze'
            k = 2
            while os.path.exists(os.path.join(a.out, chk_sub)):
                chk_sub, k = f'check_analyze_{k}', k + 1
        else:
            import tempfile
            chk_sub = tempfile.mkdtemp(prefix='s06_check_')
    for n in names:
        # no PC time windows: serial logs not judged per run; an --s06 run: events matched again, s06_esp32_check
        # into chk_sub (the session's check/ kept), and the s06_logger exit code read again (T3T-7)
        wifi = sess is not None and 'esp_port' in sess and sess['esp_port'] is None      # --esp-port none session
        lf = {'logger_first': True} if (runs.get(n, {}).get('s06') or {}).get('logger_first') else {}
        il = {'imu_loss': True} if (runs.get(n, {}).get('s06') or {}).get('imu_loss') else {}
        r = analyze_run(a.out, n, s06=True, check_sub=chk_sub, **lf, **il) if 's06' in runs.get(n, {}) \
            else analyze_run(a.out, n, **({'wifi_esp': True} if wifi else {}))
        if 'boot' in runs.get(n, {}):                # R134C-10: a session made with --gain-query, checked again
            qb, qa = queries_of_run(a.out, n)        # from the saved answers (older sessions: no such record)
            r['boot'] = runs[n]['boot']
            bbad = boot_problem(qb, qa, a.out, n)
            if not bbad and 'gain_ack' in runs[n]:   # B81-14: a session made with --gain-file, ack read again
                import gain_line_check as glc
                bbad = glc.ack_problem(ack_of_run(a.out, n), qb, {'id': (qb or {}).get('id')})
            if bbad:
                r['clean'] = False
                r['why'].append(bbad)
        if 's06' in runs.get(n, {}):                 # T3T-7: as the run itself judged it (s06_logger exit code)
            tp = os.path.join(a.out, 'pi', f'{n}_pi.txt')
            txt = open(tp, encoding='utf-8', errors='replace').read() if os.path.exists(tp) else ''
            m = LOGGER_EXIT_RE.search(txt)
            if not m or m[1] != '0':
                r['clean'] = False
                r['why'].append(f"s06_logger mã thoát {m[1] if m else 'không có'} (pi/{n}_pi.txt)")
        lc = runs.get(n, {}).get('logger_cmd')
        if lc is not None:                           # A5: only sessions made with it, old folders keep their verdict
            sp = os.path.join(a.out, 'pi', f'{n}.csv.summary.json')
            tp = os.path.join(a.out, 'pi', f'{n}_pi.txt')
            lsum = json.load(open(sp, encoding='utf-8')) if os.path.exists(sp) else None
            txt = open(tp, encoding='utf-8', errors='replace').read() if os.path.exists(tp) else ''
            r['logger'] = logger_info(lsum)
            lbad = logger_problems(lsum, txt, lc.get('strict'))
            if lbad:
                r['clean'] = False
                r['why'] += lbad
        results.append(r)
        print(summary_line(r))
        code = max(code, 0 if r['clean'] else 1)
    if sess is None:
        print('(không có session.json: log serial H7, ESP32 không chấm theo lượt)')
    return code, results


def main(argv=None):
    try:
        sys.stdout.reconfigure(encoding='utf-8')     # Vietnamese text when stdout is a pipe (CLOSED_LOOP 2026-11-09_run03)
    except (AttributeError, ValueError):
        pass
    ap = argparse.ArgumentParser(description='Một buổi vòng kín HIL bằng một lệnh (chạy trên PC)')
    ap.add_argument('--out', required=True, help='thư mục lượt, ví dụ 05_DATA/results/CLOSED_LOOP/<ngày>_runNN')
    ap.add_argument('--host', default='liam-zuu@192.168.1.76')
    ap.add_argument('--pi-dir', default='~/bench', help="thư mục trên Pi (để trong nháy đơn: '~/run14')")
    ap.add_argument('--h7-port', default='COM3',
                    help=f'cổng H7; "{NO_PORT}": không mở cổng H7 (CB5: H7 nguồn buck, đã rút ST-Link); '
                         '--expect-h7 khi đó không kiểm trong phiên, session.json ghi h7_check "H7 kiểm trước lượt"')
    ap.add_argument('--esp-port', default='COM5',
                    help=f'cổng ESP32 DUT; "{NO_PORT}": không mở cổng (DUT nguồn 5V vỏ, không USB; reset bằng Pi '
                         f'GPIO{DUT_RESET_GPIO}, kiểm #fw/imu_init/motor_on qua log WiFi), cần --esp32-ip, --expect-esp32')
    ap.add_argument('--boot', action='store_true', help='--imu-static + reset ESP32 bằng RTS trước các lượt')
    ap.add_argument('--wait-ibus-empty', action='store_true',
                    help='chờ cửa sổ IBUS frames=0 trước SPI và sau t1 của từng lượt (tối đa 30 s mỗi mép)')
    ap.add_argument('--run', action='append', default=[], metavar='TÊN=ĐỐI_SỐ', help='đối số run_hil.py của một lượt')
    ap.add_argument('--no-logger', action='store_true', help='không chạy agv_logger trên Pi')
    ap.add_argument('--s06', action='append', default=[], metavar='TÊN=PROFILE,GIÂY[,logger-first][,no-auto-end][,imu-loss]',
                    help='lượt S06: chạy tools/s06_logger.py (--profile, --duration) thay agv_logger; mặc định plant '
                         f'trước, logger sau {S06_LOGGER_AFTER_S} s; logger-first: logger trước, plant sau '
                         f'{S06_PLANT_AFTER_S} s (T5); no-auto-end: ESP32 không tự kết thúc, Pi gửi STOP lúc #run_start + GIÂY (T9); '
                         'imu-loss: thông lượng IMU liên tục chỉ báo, không chấm (T8, S6T8-15); '
                         f'--steps của lượt ≥ (GIÂY + {S06_PLANT_MARGIN_S}) × 1000')
    ap.add_argument('--s06-serial', metavar='CỔNG_PI', default=None,
                    help='lượt S06: s06_logger đọc log ESP32 qua cổng serial này trên Pi (cáp CH343, firmware AGV '
                         'fix/s06-log-uart) thay UDP 5005/5007 (CODE 02/12 "A + C")')
    ap.add_argument('--expect-h7', metavar='SHA',
                    help='commit H7 phải chạy (tiền tố SHA): chờ dòng #fw của H7 (tối đa 11 s) trước lượt đầu; '
                         'khác SHA, dirty=1 hay không có thì dừng mã 2; lượt có #fw H7 khác thì không sạch')
    ap.add_argument('--esp32-ip', metavar='IP',
                    help='A5: IP nguồn khóa cho agv_logger --strict (mặc định: dòng "Got IP:" ESP32 in trong phiên, '
                         'không có thì khóa theo gói đầu tiên)')
    ap.add_argument('--logger-loose', action='store_true',
                    help='A5: logger chế độ cũ (không --strict, không khóa nguồn, không file ready), cho firmware cũ')
    ap.add_argument('--run-timeout', type=float, default=600.0, help='giới hạn mỗi lượt ssh, giây')
    ap.add_argument('--pi-kill', action='append', default=[], metavar='TÊN=GIÂY',
                    help='sau GIÂY từ lúc bắt đầu lượt TÊN: SIGKILL run_hil.py và mọi tiến trình con (rút Pi)')
    ap.add_argument('--campaign-env', action='store_true',
                    help='C5 (Liam 10/11 "Thêm cờ C5"): bài kê bánh A-K chạy trên env chiến dịch (esp32-s3-devkitc-1, '
                         'ladrc) thay cho env *wheels_lifted (L55); ghi campaign_env vào bản tóm tắt lượt')
    ap.add_argument('--expect-esp32', metavar='SHA',
                    help='commit ESP32 phải chạy (tiền tố SHA): dòng #fw lúc --boot hoặc trong log UDP của lượt '
                         'khác SHA, dirty=1, hay không có thì --boot dừng mã 2, lượt không sạch')
    ap.add_argument('--pi-stop', action='append', default=[], metavar='TÊN=GIÂY',
                    help='sau GIÂY từ lúc bắt đầu lượt TÊN: SIGTERM run_hil.py (STOP êm: setpoint 0 rồi hết lượt)')
    ap.add_argument('--gain-query', action='store_true',
                    help='S05 4.7 (iv) (R134): gain_send.py --query ngay trước lượt (rồi mới đếm giờ --pi-stop, '
                         '--pi-kill) và ngay khi lượt xong (trước scp), ghi pi/<TÊN>_gain_query_before.txt, _after.txt; '
                         'thiếu, khác boot hay MAC, hay boot khác dòng #us,ev=start của lượt thì lượt không sạch')
    ap.add_argument('--gain-file', metavar='FILE',
                    help='B81-14 (S05 4.7 (iv)): với --gain-query, trước câu hỏi "trước lượt" của mỗi lượt đặt bộ gain '
                         'FILE bằng gain_send.py --file (motor phải tắt), lưu nguyên đầu ra thành pi/<TÊN>_gain_ack.txt; '
                         'đặt không được thì dừng (mã 2), không chạy lượt; boot của #gain_ack khác hai lần hỏi thì '
                         'lượt không sạch')
    ap.add_argument('--gain-per-run', action='append', default=[], metavar='TÊN=FILE',
                    help='CODE_GAIN0 17/11 (kiểm cuối S05 4.6, sáu bộ gain trộn ngẫu nhiên): với --gain-query, lượt TÊN '
                         'đặt bộ gain FILE (thay --gain-file cho riêng lượt đó; cách đặt, ack, dừng như --gain-file); '
                         'file được chép thành pi/<TÊN>_gain_src.json và bản chép đó được gửi; đường dẫn, tên bản '
                         'chép, sha256 ghi vào gain_ack của lượt; tên không phải --run, hai lần một lượt hay file '
                         'không có thì dừng trước mọi bước')
    ap.add_argument('--gain-s04-run', metavar='DIR',
                    help='X5S-3: mọi bộ gain của phiên là dòng gửi của lượt S04 DIR (gain_send.py --s04-run DIR, kiểm '
                         'bàn giao S04 §6); không đi cùng --gain-nguon-tay')
    ap.add_argument('--gain-nguon-tay', metavar='MÔ_TẢ',
                    help='X5S-3: mọi bộ gain của phiên là gain tay hay gain đóng băng (gain_send.py --nguon-gain-tay '
                         'MÔ_TẢ, ghi nguồn đã khai); không đi cùng --gain-s04-run')
    ap.add_argument('--gain-liam-da-quyet-per-run', action='append', default=[], metavar='TÊN=LẦN:LÝ_DO',
                    help='X5V2-2, X5V3-3, X5V4-2: lý do Liam cho các mục cho_liam được phép mở của bàn giao S04 của '
                         'riêng lượt TÊN, ở lần thử LẦN (gain_send.py --liam-da-quyet, --liam-da-quyet-lan; bàn giao '
                         'ở lần khác thì từ chối), lượt đó phải có nguồn s04:; không sang lượt khác; ba μ '
                         '(three_mu) vẫn chặn cứng. File gain có "s04_run" là ứng viên B: chỉ gửi qua s04: của đúng '
                         'thư mục đó, nguồn tay bị từ chối')
    ap.add_argument('--gain-nguon-per-run', action='append', default=[], metavar='TÊN=s04:DIR|tay:MÔ_TẢ',
                    help='X5S-3: nguồn bộ gain của riêng lượt TÊN (thay nguồn của phiên); lượt đặt gain không có nguồn '
                         'thì dừng trước mọi bước')
    ap.add_argument('--analyze-only', action='store_true',
                    help='chỉ chấm thư mục đã có frames/ (không ghi gì vào thư mục, trừ khi --write-summary; '
                         'lượt --s06: s06_esp32_check ghi vào thư mục tạm, với --write-summary vào check_analyze*/ mới)')
    ap.add_argument('--write-summary', action='store_true',
                    help='với --analyze-only: ghi bench_summary_analyze.json (không đụng bench_summary.json của phiên)')
    a = ap.parse_args(argv)
    if not a.analyze_only and not a.run and not a.boot:
        ap.error('cần --run, --boot hoặc --analyze-only')
    if a.analyze_only and (a.pi_kill or a.pi_stop):
        ap.error('--pi-kill, --pi-stop chỉ dùng khi chạy lượt')
    if a.gain_query and not os.path.isfile(GAIN_SEND):
        ap.error(f'--gain-query cần {GAIN_SEND} (nhánh feat/wifi-gain, L90; chưa gộp vào nhánh này)')
    if a.gain_query and a.analyze_only:
        ap.error('--gain-query chỉ dùng khi chạy lượt')
    if a.gain_query and a.no_logger:
        ap.error('--gain-query cần log UDP của lượt (dòng #us,ev=start mang boot của lượt, R134C-1): bỏ --no-logger')
    if a.gain_file and not a.gain_query:
        ap.error('--gain-file đi cùng --gain-query (boot của #gain_ack so với hai lần hỏi, B81-14)')
    if a.gain_file and not os.path.isfile(a.gain_file):
        ap.error(f'--gain-file {a.gain_file}: không có file')
    if a.gain_per_run and not a.gain_query:
        ap.error('--gain-per-run đi cùng --gain-query (boot của #gain_ack so với hai lần hỏi, B81-14)')
    code, results = analyze_only(a) if a.analyze_only else bench(a)
    if results and a.analyze_only and a.write_summary:
        with open(os.path.join(a.out, 'bench_summary_analyze.json'), 'w', encoding='utf-8') as f:
            json.dump(results, f, ensure_ascii=False, indent=1)
    elif results and not a.analyze_only:
        with open(os.path.join(a.out, 'bench_summary.json'), 'x', encoding='utf-8') as f:    # A
            json.dump(results, f, ensure_ascii=False, indent=1)
    print(f'#ket_qua,ma={code}')
    return code


if __name__ == '__main__':
    sys.exit(main())
