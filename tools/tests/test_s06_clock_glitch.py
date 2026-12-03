"""s06_clock_sync: xung nhiễu trên dây đánh dấu (CODE_S06 03/12, Liam "Mục 1, 2, 4, 5, 6 làm ngay").

S06 02→03/12 run03 (T2b): hai cạnh lên M kề nhau, gseq 102548 và 102549, cách 47 µs, cả hai mức 1 (run06: 335 µs)
trong lúc Pi còn giữ chân cao → ESP32 "không cặp 1", clock mã 1, kéo theo T2, T1, Z8 mã 2. Bản cũ (e1a8aa7) giữ
cạnh nhiễu; bản mới bỏ cạnh cách cạnh trước < 1 ms."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import s06_clock_sync as cs  # noqa: E402


def _ev(times):
    return {"T3": [dict(src="M", gseq=i + 1, t_us=t, lvl=1, run=1, gpio=38) for i, t in enumerate(times)]}


def test_glitch_edge_inside_a_marker_is_dropped():
    marks = [1_000_000.0, 1_100_000.0, 1_100_047.0, 1_200_000.0, 1_300_000.0, 1_300_335.0, 1_400_000.0]
    e = cs.esp_marks(_ev(marks))
    assert list(e) == [1_000_000.0, 1_100_000.0, 1_200_000.0, 1_300_000.0, 1_400_000.0]


def test_drop_count_and_real_marks_kept():
    t, n = cs.drop_glitches(np.array([0.0, 999.0, 50_000.0, 50_999.9, 100_000.0]))
    assert n == 2 and list(t) == [0.0, 50_000.0, 100_000.0]
    # marker spacing never below 50 ms: nothing dropped on a clean series
    t, n = cs.drop_glitches(np.arange(0.0, 1e6, 50_000.0))
    assert n == 0 and len(t) == 20
