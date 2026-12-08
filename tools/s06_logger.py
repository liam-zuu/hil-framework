#!/usr/bin/env python3
"""
s06_logger.py — bộ nhận log ESP32 env `s06_load` và điều khiển một lượt S06 (chạy trên RPi5).

Spec S06 v3.4 mục 8 (thiết kế: 03_CODE/docs/2026-10-29_Thiet_ke_env_s06_load.md; Liam 29/10:
Q-S1 = 1 ms, Q-S2 = lệnh UDP). Nhận hai luồng UDP:
  - DATA 100 Hz của logger.c (cổng 5005, CSV + dòng '#run_end' của đường motor_off);
  - sự kiện của s06_load.c (cổng 5007: J, I, R, P, E, S và dòng '#...').
Gửi lệnh tới ESP32 (cổng 5011): `START <zero|heavy|t6|t3> <s> <0|1> n=<mã>.<k>`, `STOP <lý do>` (t3: S06 T3, PWM 0 như
zero, bật ngắt PF3/encoder/GPIO37 của s06_load; Liam 17/11 CODE_S06 "Hồ sơ t3 riêng (Recommended)"). `n=<mã>.<k>` = mã
capture (8 hex ngẫu nhiên, `start_nonce` của capture.yaml) và lần gửi thứ k của START (T3C-8, Liam 17/11 "Sửa 5 + vòng
3", "Sửa 3 + vòng 4"): firmware bỏ qua, `#ack` chép lại. Giờ ở `commands:` của
capture.yaml lấy trước sendto.

Ghi log thô nguyên văn: mỗi dòng nhận được ghi thành `<t_rx_us>\t<dòng>`, t_rx_us là
time.monotonic_ns() // 1000 trên RPi5 lúc nhận gói (dùng cho luật T9: t_rx(#run_end) − t_rx(#run_start)).
Không lọc, không sửa dòng; kiểm lượt bằng s06_esp32_check.py.
Nhiệt độ CPU RPi5 (T5, Liam 30/10): mỗi 1 s đọc `--temp-path` (mặc định thermal_zone0, m°C), ghi
`<t_us>\t<m°C>` vào `pi_temp.txt` cùng đồng hồ với t_rx_us; không đọc được thì capture.yaml ghi lý do.

Đường log UART (`--serial CỔNG`, CODE 02/12 "A + C"; buổi thử 02/12 run00_thu4 mất gói UDP WiFi): firmware AGV
`fix/s06-log-uart` gửi cả hai luồng qua UART0 → cáp CH343 → Pi, 2 Mbaud (`--baud`), mỗi dòng có tiền tố `@V,` (sự
kiện, thay UDP 5007) hay `@D,` (DATA, thay UDP 5005); bộ nhận bỏ tiền tố, ghi đúng hai file như đường UDP (công cụ
chấm không đổi); t_rx_us = giờ đọc được dòng trên cổng. Dòng không có tiền tố (printf còn sót, rác lúc khởi động)
ghi riêng `esp32_serial_other.txt`, không vào hai file kia. Lệnh START/STOP vẫn UDP 5011. Mở cổng với DTR, RTS tắt
(không reset ESP32, như nap_qua_pi_tren_pi.open_port). Từ 03/12 (lượt T2c, T5a, T5b mất byte, overrun ttyACM0 tăng):
một luồng riêng chỉ đọc cổng vào hàng đợi (`start_reader`), luồng chính tách dòng và ghi; capture.yaml ghi
`serial_reader` và `serial_icount` (bộ đếm frame/overrun của cổng đầu và cuối lượt, `overrun_run` > 0 = có byte mất).

Usage:
    python tools/s06_logger.py --esp32 192.168.1.50 --profile heavy --duration 60 --out <thư mục lượt>
    python tools/s06_logger.py --esp32 ... --profile zero --duration 610 --no-auto-end   # T9: Pi gửi STOP
    python tools/s06_logger.py --esp32 ... --serial /dev/serial/by-id/usb-1a86_... --profile heavy --duration 212 --out <...>
"""

import argparse
import datetime
import os
import queue
import secrets
import selectors
import socket
import subprocess
import sys
import threading
import time

DATA_PORT = 5005          # logger.c LOGGER_UDP_PORT
EVT_PORT = 5007           # s06_load.c S06_EVT_PORT
CMD_PORT = 5011           # s06_load.c S06_CMD_PORT
RCVBUF = 4 * 1024 * 1024  # bộ đệm nhận lớn: mất gói phía Pi cũng làm lượt không đủ điều kiện đo
START_TRIES = 5           # gửi lại START mỗi 1 s tới khi thấy #ack hoặc #run_start
STOP_TRIES = 5            # gửi lại STOP mỗi 0,2 s tới khi thấy #run_end
END_GRACE_S = 5.0         # lượt tự kết thúc: chờ #run_end tới thời lượng + chừng này, quá thì gửi STOP
TEMP_PATH = "/sys/class/thermal/thermal_zone0/temp"
TEMP_PERIOD_US = 1_000_000
SERIAL_BAUD = 2_000_000   # s06_load.c S06_UART_BAUD
RUN_START_WAIT_S = 10.0   # chờ #run_start sau #ack (logger-first: plant sau 4 s + khởi động run_hil)
SERIAL_TAGS = (("@V,", "events"), ("@D,", "data"))


def split_serial_line(line):
    """Dòng đọc trên cổng serial → (tên luồng, nội dung) theo tiền tố `@V,` / `@D,` (tiền tố có thể đứng sau rác
    của một printf không xuống dòng); không có tiền tố → (None, dòng)."""
    best = None
    for tag, name in SERIAL_TAGS:
        i = line.find(tag)
        if i >= 0 and (best is None or i < best[0]):
            best = (i, name, len(tag))
    if best is None:
        return None, line
    return best[1], line[best[0] + best[2]:]


def open_serial(port, baud):
    """Cổng CH343 của ESP32, không chặn, KHÔNG reset ESP32. Linux bật DTR, RTS lúc mở; pyserial hạ DTR rồi mới hạ RTS,
    nên có lúc DTR=0, RTS=1 = EN thấp (mạch auto-reset của board): lượt thử 02/12 run00_thu6 ESP32 khởi động lại mỗi
    lần mở cổng (rst:0x1). Ở đây để pyserial giữ cả hai bật (không đổi gì), rồi hạ CÙNG LÚC bằng một ioctl TIOCMBIC:
    (1,1) → (0,0) không đi qua (0,1)."""
    import serial  # pyserial: chỉ cần ở chế độ --serial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, baud, 0
    s.dtr = True
    s.rts = True
    s.open()
    clear_dtr_rts_together(s.fileno())
    s.reset_input_buffer()
    return s


def clear_dtr_rts_together(fd):
    """Hạ DTR và RTS trong một lệnh ioctl (Linux)."""
    import fcntl
    import struct
    import termios
    fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS))


def read_icount(fd):
    """Bộ đếm lỗi cổng (Linux TIOCGICOUNT: frame, overrun do chip USB-UART báo, buf_overrun do tty), hay None.
    Lượt 03/12 T2c, T5a, T5b: mất byte trên đường UART, bộ đếm overrun của ttyACM0 tăng (3 → 67 → 113)."""
    try:
        import fcntl
        import struct
        v = struct.unpack("20i", fcntl.ioctl(fd, 0x545D, bytes(80)))
        return {"frame": v[6], "overrun": v[7], "buf_overrun": v[10]}
    except (ImportError, OSError, ValueError):
        return None


def now_us():
    return time.monotonic_ns() // 1000


def git_rev(path):
    """Commit và trạng thái sạch của repo chứa script (ghi vào capture.yaml)."""
    try:
        sha = subprocess.run(["git", "-C", path, "rev-parse", "HEAD"], capture_output=True,
                             text=True, timeout=5).stdout.strip()
        dirty = subprocess.run(["git", "-C", path, "status", "--porcelain", "--", "."],
                               capture_output=True, text=True, timeout=5).stdout.strip() != ""
        return sha or "unknown", dirty
    except (OSError, subprocess.SubprocessError):
        return "unknown", True


def text_field(line, key):
    """Giá trị `key=...` trong dòng '#...,k=v,...' (None nếu không có)."""
    for part in line.split(","):
        if part.startswith(key + "="):
            return part[len(key) + 1:]
    return None


class Capture:
    """Hai socket nhận, hai file thô, và trạng thái lượt đọc từ các dòng '#'."""

    def __init__(self, out_dir, data_port, evt_port, bind="0.0.0.0", temp_path=TEMP_PATH, serial_port=None,
                 baud=SERIAL_BAUD, serial_obj=None):
        os.makedirs(out_dir, exist_ok=True)
        self.temp_path = temp_path
        self.temp_file = open(os.path.join(out_dir, "pi_temp.txt"), "w", encoding="utf-8", newline="\n")
        self.temp_next = 0
        self.temp_n = 0
        self.temp_error = None    # lần đọc lỗi đầu tiên (ghi vào capture.yaml)
        self.out_dir = out_dir
        self.sel = selectors.DefaultSelector()
        self.files = {}
        self.lines = {}
        self.ser = None
        self.ser_buf = b""
        self.other = None
        self.other_n = 0
        for name, port in (("data", data_port), ("events", evt_port)):
            if serial_port is None and serial_obj is None:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, RCVBUF)
                s.bind((bind, port))
                s.setblocking(False)
                self.sel.register(s, selectors.EVENT_READ, name)
            self.files[name] = open(os.path.join(out_dir, f"esp32_{name}.txt"), "w",
                                    encoding="utf-8", newline="\n")
            self.lines[name] = 0
        self.socks = [k.fileobj for k in self.sel.get_map().values()]
        if serial_port is not None or serial_obj is not None:
            # serial_obj: test truyền đối tượng có read()/in_waiting/fileno() thay cổng thật
            self.ser = serial_obj if serial_obj is not None else open_serial(serial_port, baud)
            self.sel.register(self.ser.fileno(), selectors.EVENT_READ, "serial")
            self.other = open(os.path.join(out_dir, "esp32_serial_other.txt"), "w", encoding="utf-8", newline="\n")
        self.serial_port = serial_port
        # Luồng đọc riêng (start_reader): chỉ rút byte khỏi cổng vào hàng đợi, luồng chính tách dòng, ghi file
        self.reader = None
        self.reader_stop = threading.Event()
        self.reader_q = queue.SimpleQueue()
        self.reader_sched = ""
        self.icount_start = None
        self.icount_end = None
        self.peer = None
        self.acks = []            # (t_rx_us, dòng)
        self.run_start = None     # (t_rx_us, dòng) bản đầu tiên
        self.run_end = None       # (t_rx_us, dòng) bản đầu tiên của luồng sự kiện
        self.fw = None

    def sample_temp(self):
        t = now_us()
        if t < self.temp_next:
            return
        self.temp_next = t + TEMP_PERIOD_US
        try:
            with open(self.temp_path, encoding="ascii") as f:
                mc = int(f.read().strip())
        except (OSError, ValueError) as exc:
            if self.temp_error is None:
                self.temp_error = f"{type(exc).__name__}: {exc}"
            return
        self.temp_file.write(f"{t}\t{mc}\n")
        self.temp_n += 1

    def start_reader(self):
        """Đọc cổng serial bằng một luồng riêng. Lượt 03/12 (T2c, T5a, T5b): đọc cổng chung vòng với tách dòng và ghi
        file thì lúc ghi khựng vài chục ms bộ đệm tty (~4 KB, ~29 ms ở ~140 kB/s) đầy, tty ngừng nhận, chip CH343 tràn,
        mất byte (overrun ttyACM0 tăng). Luồng này chỉ gọi read() rồi đưa (giờ, khối) vào hàng đợi."""
        if self.ser is None or self.reader is not None:
            return
        self.icount_start = read_icount(self.ser.fileno())
        try:
            self.sel.unregister(self.ser.fileno())
        except (KeyError, ValueError):
            pass
        if hasattr(self.ser, "timeout"):
            self.ser.timeout = 0.02   # read(1) chờ tối đa 20 ms khi cổng rỗng, không quay vòng bận
        sys.setswitchinterval(0.001)  # luồng đọc lấy lại GIL nhanh khi luồng chính đang tách dòng
        self.reader = threading.Thread(target=self._reader_loop, name="s06_serial_reader", daemon=True)
        self.reader.start()

    def _reader_loop(self):
        try:   # ưu tiên thời gian thực cho riêng luồng này nếu được phép (không được thì giữ mặc định)
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(20))
            self.reader_sched = "SCHED_FIFO 20"
        except (AttributeError, OSError) as exc:
            self.reader_sched = f"mac_dinh ({type(exc).__name__})"
        while not self.reader_stop.is_set():
            chunk = self.ser.read(max(1, self.ser.in_waiting))
            if chunk:
                self.reader_q.put((now_us(), chunk))
            elif not hasattr(self.ser, "timeout"):
                time.sleep(0.001)

    def _drain_reader(self, timeout_s):
        """Lấy các khối luồng đọc đã đưa vào, chờ tối đa timeout_s cho khối đầu."""
        try:
            item = self.reader_q.get(timeout=timeout_s) if timeout_s > 0 else self.reader_q.get_nowait()
        except queue.Empty:
            return
        while True:
            self._feed_serial(*item)
            try:
                item = self.reader_q.get_nowait()
            except queue.Empty:
                return

    def poll(self, timeout_s):
        self.sample_temp()
        if self.reader is not None:
            self._drain_reader(timeout_s)
            return
        for key, _ in self.sel.select(timeout_s):
            name = key.data
            if name == "serial":
                self._poll_serial()
                continue
            while True:
                try:
                    pkt, addr = key.fileobj.recvfrom(65535)
                except BlockingIOError:
                    break
                t = now_us()
                if self.peer is None:
                    self.peer = addr[0]
                f = self.files[name]
                for line in pkt.decode("utf-8", errors="replace").splitlines():
                    if not line:
                        continue
                    f.write(f"{t}\t{line}\n")
                    self.lines[name] += 1
                    if name == "events" and line.startswith("#"):
                        self._on_text(t, line)

    def _poll_serial(self):
        """Đọc hết byte đang có trên cổng, tách dòng đủ, đưa mỗi dòng vào đúng file theo tiền tố."""
        while True:
            chunk = self.ser.read(max(1, self.ser.in_waiting))
            if not chunk:
                break
            self._feed_serial(now_us(), chunk)

    def _feed_serial(self, t, chunk):
        """Một khối byte đọc lúc t: nối vào phần dở, tách dòng đủ, ghi."""
        if self.peer is None:
            self.peer = self.serial_port or "serial"
        self.ser_buf += chunk
        *done, self.ser_buf = self.ser_buf.split(b"\n")
        for raw in done:
            self._on_serial_line(t, raw.decode("utf-8", errors="replace").rstrip("\r"))

    def _on_serial_line(self, t, line):
        if not line:
            return
        name, body = split_serial_line(line)
        if name is None:
            self.other.write(f"{t}\t{line}\n")
            self.other_n += 1
            return
        if not body:
            return
        self.files[name].write(f"{t}\t{body}\n")
        self.lines[name] += 1
        if name == "events" and body.startswith("#"):
            self._on_text(t, body)

    def _on_text(self, t, line):
        if line.startswith("#ack,"):
            self.acks.append((t, line))
            print(f"[ESP32] {line}")
        elif line.startswith("#run_start,") and self.run_start is None:
            self.run_start = (t, line)
            print(f"[ESP32] {line}")
        elif line.startswith("#run_end,") and self.run_end is None:
            self.run_end = (t, line)
            print(f"[ESP32] {line}")
        elif line.startswith("#fw,"):
            self.fw = line
            print(f"[ESP32] {line}")

    def close(self):
        if self.reader is not None:
            self.reader_stop.set()
            self.reader.join(timeout=1.0)
            self._drain_reader(0)
            self.icount_end = read_icount(self.ser.fileno())
        self.temp_file.close()
        for f in self.files.values():
            f.close()
        for s in self.socks:
            s.close()
        if self.other is not None:
            self.other.close()
        if self.ser is not None:
            self.ser.close()


def send_cmd(sock, addr, text):
    """Gửi lệnh; trả giờ lấy TRƯỚC sendto (T3C-8, Codex vòng 2: cận dưới của giờ ESP32 nhận lệnh, dùng cho neo
    đồng hồ của s06_clock_sync)."""
    t = now_us()
    sock.sendto(text.encode("ascii"), addr)
    print(f"[PI] -> {addr[0]}:{addr[1]} {text}")
    return t


def run(args):
    cap = Capture(args.out, args.data_port, args.evt_port, args.bind, args.temp_path,
                  serial_port=getattr(args, "serial", None), baud=getattr(args, "baud", SERIAL_BAUD))
    cap.start_reader()   # chế độ --serial: luồng đọc riêng (không có cổng serial thì không làm gì)
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.esp32, args.cmd_port)
    auto_end = 0 if args.no_auto_end else 1
    start_text = f"START {args.profile} {args.duration} {auto_end}"
    # T3C-8 (Codex vòng 3): mã capture ngẫu nhiên, để #ack của lần chạy logger khác (đến muộn) không trùng chuỗi
    nonce = secrets.token_hex(4)
    sent = []                 # (t_us, lệnh)
    stop_reason = None
    result = "ok"
    t0_wall = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
    t0 = now_us()
    try:
        # Nghe trước một lúc để thấy luồng đã chảy (và #fw nếu ESP32 vừa khởi động)
        t_end = time.monotonic() + args.listen_before
        while time.monotonic() < t_end:
            cap.poll(0.05)

        # START, gửi lại tới khi ESP32 trả lời
        for k in range(1, START_TRIES + 1):
            n_ack = len(cap.acks)
            # T3C-8: mã capture + lần gửi ở cuối; s06_load đọc ba trường đầu bằng sscanf (bỏ qua phần thừa) và #ack
            # chép lại cmd=, nên s06_clock_sync ghép #ack với đúng lần gửi của đúng capture
            text = f"{start_text} n={nonce}.{k}"
            sent.append((send_cmd(cmd, dest, text), text))
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end and cap.run_start is None and len(cap.acks) == n_ack:
                cap.poll(0.05)
            if cap.run_start is not None or len(cap.acks) > n_ack:
                break
        # s06_load bắt đầu lượt ở tick control đầu tiên có motor bật, tức sau khi plant chạy và H7 phát iBUS; lượt
        # logger-first plant chạy sau logger 4 s (hil_bench_session S06_PLANT_AFTER_S) nên chờ 1 s là thiếu (lượt thử
        # 02/12 run00_thu7: #ack ok=1, logger bỏ cuộc trước #run_start; thu4 qua được chỉ nhờ may)
        t_end = time.monotonic() + getattr(args, "run_start_wait", RUN_START_WAIT_S)
        while cap.run_start is None and time.monotonic() < t_end:
            cap.poll(0.05)
        if cap.run_start is None:
            result = "no_run_start"
            print("[LỖI] Không thấy #run_start (xem các dòng #ack ở trên).", file=sys.stderr)
        else:
            # Chờ hết lượt: tự kết thúc, hoặc Pi gửi STOP lúc t_rx(#run_start) + thời lượng (T9)
            t_rs = cap.run_start[0]
            limit = args.duration * 1e6 + (END_GRACE_S * 1e6 if auto_end else 0)
            last_report = time.monotonic()
            while cap.run_end is None and now_us() - t_rs < limit:
                cap.poll(0.01)
                if time.monotonic() - last_report >= 10:
                    last_report = time.monotonic()
                    print(f"[PI] {(now_us() - t_rs) / 1e6:.0f} s, "
                          f"data {cap.lines['data']} dòng, events {cap.lines['events']} dòng")
            if cap.run_end is None:
                stop_reason = "pi_stop" if not auto_end else "pi_timeout"
    except KeyboardInterrupt:
        stop_reason = "operator"
        result = "operator"
    try:
        if cap.run_start is not None and cap.run_end is None and stop_reason:
            for _ in range(STOP_TRIES):
                sent.append((send_cmd(cmd, dest, f"STOP {stop_reason}"), f"STOP {stop_reason}"))
                t_end = time.monotonic() + 0.2
                while cap.run_end is None and time.monotonic() < t_end:
                    cap.poll(0.01)
                if cap.run_end is not None:
                    break
            if cap.run_end is None and result == "ok":
                result = "no_run_end"
        # Nhận nốt phần đuôi (report IMU tới callback sau #run_end, dòng S)
        t_end = time.monotonic() + args.linger
        while time.monotonic() < t_end:
            cap.poll(0.05)
    finally:
        cap.close()
        cmd.close()
    write_capture_yaml(args, cap, sent, t0_wall, t0, result, stop_reason, nonce)
    print(f"[PI] Kết quả: {result}; data {cap.lines['data']} dòng, events {cap.lines['events']} dòng "
          f"-> {args.out}")
    return 0 if result == "ok" else 1


def icount_delta(a, b, key):
    """Số lỗi cổng tăng trong lượt (null khi không đọc được bộ đếm)."""
    if not a or not b:
        return "null"
    return b[key] - a[key]


def yq(v):
    """Chuỗi YAML trong nháy kép."""
    return '"' + str(v).replace("\\", "\\\\").replace('"', '\\"') + '"'


def write_capture_yaml(args, cap, sent, t0_wall, t0, result, stop_reason, nonce=""):
    sha, dirty = git_rev(os.path.dirname(os.path.abspath(__file__)))
    env = text_field(cap.fw, "env") if cap.fw else None
    if cap.run_start is not None:
        env = env or text_field(cap.run_start[1], "env")
    out = [
        "# Ghi bởi tools/s06_logger.py: thông tin bộ nhận biết được. meta.yaml của lượt chép từ đây",
        "# và thêm phần người đo ghi (commit H7/RPi5, sha256 bản .bin đã nạp, thời gian bàn đã chạy).",
        f"script: tools/s06_logger.py",
        f"script_commit: {sha}",
        f"script_dirty: {str(dirty).lower()}",
        f"started_wall: {yq(t0_wall)}",
        f"t0_rx_us: {t0}",
        f"clock_rx: time.monotonic_ns() // 1000 trên máy chạy bộ nhận",
        f"esp32_ip: {yq(args.esp32)}",
        f"esp32_seen_from: {yq(cap.peer or '')}",
        f"ports: {{data: {args.data_port}, events: {args.evt_port}, cmd: {args.cmd_port}}}",
        f"log_path: {yq(('uart ' + str(args.serial) + ' ' + str(getattr(args, 'baud', SERIAL_BAUD))) if getattr(args, 'serial', None) else 'udp')}",
        f"serial_other_lines: {cap.other_n}",
        f"serial_reader: {yq(('thread ' + cap.reader_sched) if cap.reader is not None else '')}",
        f"serial_icount: {{start: {yq(cap.icount_start or '')}, end: {yq(cap.icount_end or '')}, "
        f"overrun_run: {icount_delta(cap.icount_start, cap.icount_end, 'overrun')}, "
        f"frame_run: {icount_delta(cap.icount_start, cap.icount_end, 'frame')}}}",
        f"profile: {args.profile}",
        f"duration_s: {args.duration}",
        f"auto_end: {0 if args.no_auto_end else 1}",
        f"start_nonce: {yq(nonce)}",
        f"result: {result}",
        f"pi_stop_reason: {yq(stop_reason or '')}",
        f"fw_line: {yq(cap.fw or '')}",
        f"run_start: {{t_rx_us: {cap.run_start[0] if cap.run_start else 'null'}, "
        f"line: {yq(cap.run_start[1] if cap.run_start else '')}}}",
        f"run_end: {{t_rx_us: {cap.run_end[0] if cap.run_end else 'null'}, "
        f"line: {yq(cap.run_end[1] if cap.run_end else '')}}}",
        f"lines: {{data: {cap.lines['data']}, events: {cap.lines['events']}}}",
        f"pi_temp: {{file: pi_temp.txt, path: {yq(cap.temp_path)}, samples: {cap.temp_n}, "
        f"error: {yq(cap.temp_error or '')}}}",
        "commands:",
    ]
    out += [f"  - {{t_us: {t}, cmd: {yq(c)}}}" for t, c in sent]
    out.append("acks:")
    out += [f"  - {{t_rx_us: {t}, line: {yq(l)}}}" for t, l in cap.acks]
    if env == "s06_load":
        # THESIS ghi spec S06 mục 2.2 (Liam duyệt 29/10, "Ghi cả 2"): khác build xe, ghi mỗi lượt
        out.append('build_diff_vs_car: ["WiFi power save off (esp_wifi_set_ps(WIFI_PS_NONE), s06_load.c)"]')
    with open(os.path.join(args.out, "capture.yaml"), "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(out) + "\n")


def main(argv=None):
    p = argparse.ArgumentParser(description="Nhận log ESP32 s06_load và chạy một lượt S06")
    p.add_argument("--esp32", required=True, help="IP của ESP32 (nhận lệnh UDP)")
    p.add_argument("--profile", required=True, choices=["zero", "heavy", "t6", "t3"])
    p.add_argument("--duration", required=True, type=int, help="thời lượng lượt [s]")
    p.add_argument("--no-auto-end", action="store_true",
                   help="ESP32 không tự kết thúc; Pi gửi STOP lúc t_rx(#run_start) + thời lượng (T9)")
    p.add_argument("--out", default=None, help="thư mục ghi (mặc định s06_capture_<giờ>)")
    p.add_argument("--listen-before", type=float, default=2.0, help="nghe trước khi gửi START [s]")
    p.add_argument("--linger", type=float, default=2.0, help="nghe tiếp sau #run_end [s]")
    p.add_argument("--data-port", type=int, default=DATA_PORT)
    p.add_argument("--evt-port", type=int, default=EVT_PORT)
    p.add_argument("--cmd-port", type=int, default=CMD_PORT)
    p.add_argument("--bind", default="0.0.0.0", help="địa chỉ nghe (test dùng 127.0.0.1)")
    p.add_argument("--temp-path", default=TEMP_PATH, help="file nhiệt độ CPU RPi5 (m°C), đọc mỗi 1 s")
    p.add_argument("--serial", default=None,
                   help="đọc log qua UART (cổng CH343 của ESP32, firmware fix/s06-log-uart) thay UDP 5005/5007")
    p.add_argument("--baud", type=int, default=SERIAL_BAUD, help="tốc độ cổng --serial")
    p.add_argument("--run-start-wait", type=float, default=RUN_START_WAIT_S,
                   help="chờ #run_start tối đa [s] sau #ack (lượt bắt đầu khi plant đã chạy, motor bật)")
    args = p.parse_args(argv)
    if args.duration <= 0:
        p.error("--duration phải > 0")
    if args.out is None:
        args.out = "s06_capture_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
