"""s06_logger.py --serial và hil_bench_session --s06-serial (CODE 02/12 "A + C": log S06 qua UART CH343 → Pi;
buổi thử 02/12 run00_thu4 mất gói UDP WiFi). Hỏng ở c7e4b7f (chưa có chế độ serial)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import s06_logger as L          # noqa: E402
import hil_bench_session as H   # noqa: E402


class FakeSerial:
    """read()/in_waiting/fileno()/close() như pyserial; fileno() là đầu đọc của một pipe (selector cần fd thật)."""

    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.r, self.w = os.pipe()
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, n):
        return self.chunks.pop(0) if self.chunks else b""

    def fileno(self):
        return self.r

    def close(self):
        self.closed = True
        os.close(self.r)
        os.close(self.w)


def test_split_serial_line_tags_and_garbage():
    assert L.split_serial_line("@V,E,1,2,3") == ("events", "E,1,2,3")
    assert L.split_serial_line("@D,123,4,5") == ("data", "123,4,5")
    # printf không xuống dòng đứng trước tiền tố: vẫn tách đúng
    assert L.split_serial_line("I (123) x@V,#ack,ok=1") == ("events", "#ack,ok=1")
    assert L.split_serial_line("ESP-ROM:esp32s3") == (None, "ESP-ROM:esp32s3")


def test_capture_serial_writes_the_two_udp_files(tmp_path):
    # một dòng bị cắt giữa hai lần đọc; một dòng rác; CRLF
    chunks = [b"\x00garbage\r\n@V,#run_start,run=1,imu_init=0,qse",
              b"q=5\n@D,1000,1,2\n@V,E,7,10,11,0,0,0,0,1\r\n@V,#ack,t_us=1,ok=1,cmd=START heavy 212 1\n"]
    fake = FakeSerial(chunks)
    cap = L.Capture(str(tmp_path), 0, 0, serial_obj=fake, temp_path=str(tmp_path / "no_temp"))
    cap._poll_serial()
    cap.close()
    ev = (tmp_path / "esp32_events.txt").read_text(encoding="utf-8").splitlines()
    da = (tmp_path / "esp32_data.txt").read_text(encoding="utf-8").splitlines()
    ot = (tmp_path / "esp32_serial_other.txt").read_text(encoding="utf-8").splitlines()
    assert [ln.split("\t", 1)[1] for ln in ev] == ["#run_start,run=1,imu_init=0,qseq=5", "E,7,10,11,0,0,0,0,1",
                                                   "#ack,t_us=1,ok=1,cmd=START heavy 212 1"]
    assert [ln.split("\t", 1)[1] for ln in da] == ["1000,1,2"]
    assert len(ot) == 1 and ot[0].endswith("\x00garbage")
    assert cap.lines == {"data": 1, "events": 3} and cap.other_n == 1
    assert cap.run_start is not None and cap.run_start[1].startswith("#run_start,run=1")
    assert len(cap.acks) == 1 and fake.closed


def test_open_serial_never_drops_dtr_before_rts(monkeypatch):
    """Lượt thử 02/12 run00_thu6: pyserial hạ DTR rồi RTS → (DTR 0, RTS 1) = EN thấp, ESP32 khởi động lại mỗi lần
    mở cổng. open_serial phải để pyserial giữ cả hai bật rồi hạ cùng lúc bằng một ioctl."""
    import types
    log = []

    class FakePort:
        def __init__(self):
            self._dtr = self._rts = None
            self.is_open = False

        @property
        def dtr(self):
            return self._dtr

        @dtr.setter
        def dtr(self, v):
            log.append(("dtr", v, self.is_open))
            self._dtr = v

        @property
        def rts(self):
            return self._rts

        @rts.setter
        def rts(self, v):
            log.append(("rts", v, self.is_open))
            self._rts = v

        def open(self):
            self.is_open = True
            log.append(("open",))

        def fileno(self):
            return 7

        def reset_input_buffer(self):
            log.append(("flush",))

    fake_serial = types.SimpleNamespace(Serial=FakePort)
    fake_termios = types.SimpleNamespace(TIOCMBIC=0x5417, TIOCM_DTR=0x002, TIOCM_RTS=0x004)
    fake_fcntl = types.SimpleNamespace(ioctl=lambda fd, req, arg: log.append(("ioctl", fd, req, arg)))
    monkeypatch.setitem(sys.modules, "serial", fake_serial)
    monkeypatch.setitem(sys.modules, "termios", fake_termios)
    monkeypatch.setitem(sys.modules, "fcntl", fake_fcntl)
    L.open_serial("/dev/x", 2_000_000)
    # không lần nào hạ DTR hay RTS riêng lẻ
    assert ("dtr", False, True) not in log and ("rts", False, True) not in log
    assert ("dtr", False, False) not in log and ("rts", False, False) not in log
    io = [e for e in log if e[0] == "ioctl"]
    assert len(io) == 1 and io[0][2] == 0x5417
    import struct
    assert struct.unpack("I", io[0][3])[0] == 0x006
    assert log.index(("open",)) < log.index(io[0])


def test_run_waits_for_run_start_past_the_plant_delay(monkeypatch, tmp_path):
    """Lượt thử 02/12 run00_thu7: #ack tới ngay, #run_start chỉ tới khi plant chạy (logger-first: sau 4 s); bộ ghi
    cũ chờ 1 s rồi bỏ cuộc (no_run_start). Đồng hồ giả: #ack ở lần poll đầu sau START, #run_start ở t = 4,5 s."""
    import types
    clk = {"t": 0.0}
    monkeypatch.setattr(L.time, "monotonic", lambda: clk["t"])
    monkeypatch.setattr(L, "now_us", lambda: int(clk["t"] * 1e6))
    monkeypatch.setattr(L, "write_capture_yaml", lambda *a, **k: None)

    class FakeSock:
        def __init__(self, *a):
            self.sent = []

        def sendto(self, data, addr):
            self.sent.append(data)
            clk["started"] = True

        def close(self):
            pass

    class FakeCap:
        def __init__(self, *a, **k):
            self.acks, self.run_start, self.run_end = [], None, None
            self.lines = {"data": 0, "events": 0}

        def start_reader(self):   # run() gọi từ 03/12 (luồng đọc serial riêng); bản giả không có cổng
            pass

        def poll(self, timeout_s):
            clk["t"] += timeout_s
            if clk.get("started") and not self.acks:
                self.acks.append((0, "#ack,ok=1"))
            if self.run_start is None and clk["t"] >= 4.5:
                self.run_start = (int(clk["t"] * 1e6), "#run_start,run=1")
            if self.run_start is not None and self.run_end is None and clk["t"] >= 7.0:
                self.run_end = (int(clk["t"] * 1e6), "#run_end,run=1")

        def close(self):
            pass

    monkeypatch.setattr(L, "Capture", FakeCap)
    monkeypatch.setattr(L.socket, "socket", FakeSock)
    args = types.SimpleNamespace(out=str(tmp_path), data_port=0, evt_port=0, bind="127.0.0.1", temp_path="x",
                                 esp32="10.0.0.2", cmd_port=5011, no_auto_end=False, profile="heavy", duration=2,
                                 listen_before=2.0, linger=0.1)
    assert L.run(args) == 0


def test_run_start_fw_gives_the_s06_esp32_id():
    """Lượt thử 02/12 run00_thu8: log lượt S06 không có dòng #fw (chỉ phát lúc khởi động) → lượt 'không sạch' dù
    #run_start mang đúng fw. run_start_fw đọc nhận dạng từ #run_start; fw_problem với --expect-esp32 thì đạt."""
    lines = ["38277287\t#ack,t_us=1,ok=1",
             "38280000\t#run_start,run=1,first_data_seq=3684,timestamp_us=38279000,profile=heavy,duration_s=212,"
             "auto_end=1,fw=16abec0913b4,dirty=0,env=s06_load,cfg_hash=0a1b2c3d,imu_init=0,imu_init_ms=459,qseq=40"]
    fws = H.run_start_fw(lines)
    assert fws == [dict(sha="16abec0913b4", dirty=0, env="s06_load")]
    assert H.fw_problem(fws, "16abec0") is None
    assert H.fw_lines(lines) == []


def test_s06_run_cmd_passes_serial_to_logger():
    s06 = dict(profile="heavy", duration=212, logger_first=True)
    cmd = H.s06_run_cmd("~/d", "T3b", "--steps 222000", s06, "192.168.1.181", "/dev/serial/by-id/usb-1a86_X")
    assert "tools/s06_logger.py --esp32 192.168.1.181 --profile heavy --duration 212 --serial " \
           "/dev/serial/by-id/usb-1a86_X --out ~/d/T3b_esp" in cmd
    # không có cổng: lệnh như cũ (UDP)
    assert "--serial" not in H.s06_run_cmd("~/d", "T3b", "--steps 222000", s06, "192.168.1.181")
