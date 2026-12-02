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


def test_s06_run_cmd_passes_serial_to_logger():
    s06 = dict(profile="heavy", duration=212, logger_first=True)
    cmd = H.s06_run_cmd("~/d", "T3b", "--steps 222000", s06, "192.168.1.181", "/dev/serial/by-id/usb-1a86_X")
    assert "tools/s06_logger.py --esp32 192.168.1.181 --profile heavy --duration 212 --serial " \
           "/dev/serial/by-id/usb-1a86_X --out ~/d/T3b_esp" in cmd
    # không có cổng: lệnh như cũ (UDP)
    assert "--serial" not in H.s06_run_cmd("~/d", "T3b", "--steps 222000", s06, "192.168.1.181")
