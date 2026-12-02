"""s06_logger --serial: luồng đọc riêng (CODE_S06 03/12, Liam "sửa đường log UART đi").

Lượt 03/12 T2c, T5a, T5b: mất byte trên đường UART CH343 → Pi (bộ đếm overrun ttyACM0 tăng 3 → 67 → 113; dòng
events T5a 2490729 là hai bản E dính nhau). Giả thuyết: bộ nhận đọc cổng chung vòng với tách dòng, ghi file, nên khi
ghi khựng thì bộ đệm phía kernel đầy và byte rơi. Test dựng một cổng giả có bộ đệm giới hạn, dữ liệu chảy đều, và
luồng chính khựng 300 ms ở một lần ghi: bản cũ (e1a8aa7, không có start_reader) tràn và mất dòng; bản mới không.
"""
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import s06_logger as L  # noqa: E402

RATE_BPS = 100_000      # byte/s (lượt thật ~140 kB/s)
CAP_BYTES = 16_384      # bộ đệm giả (rộng hơn n_tty 4 KB để test bền với nhịp sleep thô của Windows)
STALL_S = 0.3           # một lần ghi file khựng (ghi thẻ nhớ)
N_LINES = 3000


class FakeKernelPort:
    """Như pyserial (read/in_waiting/fileno/close), dữ liệu do một luồng đẩy đều vào bộ đệm có giới hạn; đầy thì
    byte mới bị bỏ và đếm overrun (như chip USB-UART khi host không đọc kịp)."""

    def __init__(self, data):
        self.data = data
        self.pos = 0
        self.buf = bytearray()
        self.lock = threading.Lock()
        self.overrun = 0
        self.dropped = 0
        self.r, self.w = os.pipe()
        self.done = threading.Event()
        self.t = threading.Thread(target=self._produce, daemon=True)

    def start(self):
        self.t.start()

    def _produce(self):
        t_prev = time.perf_counter()
        carry = 0.0
        while self.pos < len(self.data):
            time.sleep(0.001)
            now = time.perf_counter()
            carry += (now - t_prev) * RATE_BPS
            t_prev = now
            k = int(carry)
            carry -= k
            piece = self.data[self.pos:self.pos + k]
            self.pos += len(piece)
            with self.lock:
                room = CAP_BYTES - len(self.buf)
                if len(piece) > room:
                    self.overrun += 1
                    self.dropped += len(piece) - room
                    piece = piece[:room]
                self.buf += piece
        self.done.set()

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.buf)

    def read(self, n):
        with self.lock:
            out = bytes(self.buf[:n])
            del self.buf[:n]
            return out

    def fileno(self):
        return self.r

    def close(self):
        os.close(self.r)
        os.close(self.w)


class StallFile:
    """File ghi bọc: lần ghi thứ `at` khựng STALL_S (time.sleep nhả GIL như I/O thật)."""

    def __init__(self, f, at):
        self.f, self.at, self.n = f, at, 0

    def write(self, s):
        self.n += 1
        if self.n == self.at:
            time.sleep(STALL_S)
        return self.f.write(s)

    def close(self):
        self.f.close()


def _stream():
    return b"".join(b"@V,E,%d,1000,1001,10,11,12,13,1\n" % i for i in range(N_LINES))


def test_writer_stall_does_not_drop_serial_bytes(tmp_path):
    port = FakeKernelPort(_stream())
    cap = L.Capture(str(tmp_path), 0, 0, serial_obj=port, temp_path=str(tmp_path / "no_temp"))
    cap.files["events"] = StallFile(cap.files["events"], at=200)
    start = getattr(cap, "start_reader", None)
    if start is not None:
        start()
    old_path = getattr(cap, "reader", None) is None   # bản cũ: đọc cổng chung vòng với tách dòng, ghi file
    port.start()
    t_end = time.monotonic() + 10
    while not port.done.is_set() and time.monotonic() < t_end:
        if old_path:
            cap._poll_serial()
            time.sleep(0.001)
        else:
            cap.poll(0.01)
    time.sleep(0.1)
    if old_path:
        cap._poll_serial()
    cap.close()
    assert port.done.is_set()
    lines = (tmp_path / "esp32_events.txt").read_text(encoding="utf-8").splitlines()
    seqs = [int(ln.split("\t", 1)[1].split(",")[1]) for ln in lines]
    assert port.overrun == 0 and port.dropped == 0, f"cổng tràn {port.overrun} lần, mất {port.dropped} byte"
    assert seqs == list(range(N_LINES))


def test_icount_delta_and_yaml_fields(tmp_path):
    a = {"frame": 2, "overrun": 67, "buf_overrun": 0}
    b = {"frame": 2, "overrun": 113, "buf_overrun": 0}
    assert L.icount_delta(a, b, "overrun") == 46
    assert L.icount_delta(None, b, "overrun") == "null"
    # Windows/không có TIOCGICOUNT: trả None, không ném lỗi
    r, w = os.pipe()
    try:
        assert L.read_icount(r) is None
    finally:
        os.close(r)
        os.close(w)
