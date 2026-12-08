"""tools/s06_esp32_check.py imu_counts: T4 (2) window rule of spec S06 v3.5 (line 120): every 1 s window holds
[f - 1; f + 1] reports of each kind (was [0.95; 1.05] * f). Written by Claude (CODE_S06 29/11); CODE asked for the
narrow fix before Sol round 2/2 of feat/s06-go-chan.
Run: python -m pytest tools/tests/test_s06_esp32_check_t4_win.py"""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
import s06_esp32_check as ec  # noqa: E402


def ev_at(rate_hz, seconds=5, period_us=10_000):
    J = []
    for kind, ph in ((1, 0), (2, 3000), (8, 6000)):
        n = int(seconds * rate_hz)
        for i in range(n):
            J.append(dict(qseq=0, t_us=int(ph + 500 + i * 1e6 / rate_hz), kind=kind, queued=1, seq=i % 256, epoch=0))
    return dict(J=J, I=[], text=[])


def bad_windows(rate_hz):
    imu = ec.imu_counts(ev_at(rate_hz), 0, 5_000_000, 10_000)     # report period 10 ms: f = 100 Hz
    return {r['report_type']: r['windows_bad'] for r in imu['kinds']}


def test_t4_window_is_plus_minus_one_report():
    assert set(bad_windows(100).values()) == {0}
    assert set(bad_windows(101).values()) == {0}
    # 98 reports/s at 100 Hz: inside the old 5 % band, outside [f - 1; f + 1]
    assert all(v == 5 for v in bad_windows(98).values())
    assert all(v == 5 for v in bad_windows(103).values())
