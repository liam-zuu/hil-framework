"""t8_schedule.py: the locked S06 T8 type I schedules and check_t8 (CODE_S06 04/12). New module: every test fails
on hil 1be8624 (no t8_schedule there); the refusal tests below each break one T8 rule of the module docstring."""
from fractions import Fraction

import pytest

import fault_schedule as fs
import t8_imu_profile as prof
import t8_schedule as t8


@pytest.mark.parametrize('kind', t8.KINDS)
def test_locked_schedule_passes_and_round_trips(kind, tmp_path):
    rows, run_ms = t8.make_rows(kind)
    t8.check_t8(rows, kind, run_ms)
    out = tmp_path / f'{kind}.csv'
    assert t8.main(['--kind', kind, '--out', str(out)]) == 0
    sched = fs.load(str(out), run_ms, 'profile', None)           # what run_hil.py --faults would load
    assert [(r.id, r.fault, r.target, r.start_ms, r.end_ms, r.params) for r in sched.rows] == \
           [(r.id, r.fault, r.target, r.start_ms, r.end_ms, r.params) for r in rows]
    assert t8.main(['--kind', kind, '--check', str(out), '--run-ms', str(run_ms)]) == 0


def test_counts():
    rows, _ = t8.make_rows('enc')
    assert sorted(r.target for r in rows) == sorted(list(fs.WHEELS) * 5)
    for kind in ('imu_loss', 'imu_delay', 'gyro_scale'):
        assert len(t8.make_rows(kind)[0]) == 5


def _shift(rows, i, start, end):
    r = rows[i]
    rows = list(rows)
    rows[i] = fs.Row(r.id, r.fault, r.target, start, end, r.params)
    return rows


def test_refuses_short_window():
    rows, run_ms = t8.make_rows('imu_loss')
    r = rows[0]
    with pytest.raises(t8.T8Error, match='report periods'):
        t8.check_t8(_shift(rows, 0, r.start_ms, r.start_ms + 499), 'imu_loss', run_ms)


def test_refuses_imu_loss_without_two_seconds_before():
    rows, run_ms = t8.make_rows('imu_loss')
    a, b = rows[0], rows[1]
    with pytest.raises(t8.T8Error, match='apart'):
        t8.check_t8(_shift(rows, 1, a.end_ms + 2500, a.end_ms + 3500), 'imu_loss', run_ms)


def test_refuses_encoder_windows_too_close():
    rows, run_ms = t8.make_rows('enc')
    a = rows[0]
    with pytest.raises(t8.T8Error, match='apart'):
        t8.check_t8(_shift(rows, 1, a.end_ms + 400, a.end_ms + 1400), 'enc', run_ms)


def test_refuses_four_windows_on_a_wheel():
    rows, run_ms = t8.make_rows('enc')
    with pytest.raises(t8.T8Error, match='wheel FL'):
        t8.check_t8([r for r in rows if r.id != 'ENC-FL-5'], 'enc', run_ms)


def test_refuses_widened_window_over_a_turn():
    rows, _ = t8.make_rows('imu_delay')
    seg_ms = int(prof.SEG_S * 1000)
    run_ms = seg_ms + 10_000
    moved = _shift(rows, 4, seg_ms - 1500, seg_ms + 500)          # widened [57.5 s, 61.5 s) crosses 60 s
    with pytest.raises(t8.T8Error, match='turn'):
        t8.check_t8(moved, 'imu_delay', run_ms)


def test_refuses_too_little_free_time():
    rows, run_ms = t8.make_rows('gyro_scale')
    # windows 2 s, widened 4 s, packed edge to edge from 1 s: free time 1 s + the tail only
    packed = [fs.Row(r.id, r.fault, r.target, 1000 + 1000 + 4000 * i, 1000 + 3000 + 4000 * i, r.params)
              for i, r in enumerate(rows)]
    end = packed[-1].end_ms + 1000
    with pytest.raises(t8.T8Error, match='V4-3'):
        t8.check_t8(packed, 'gyro_scale', end + 500)


def test_refuses_delay_below_detection_bound():
    rows, run_ms = t8.make_rows('imu_delay')
    small = [fs.Row(r.id, r.fault, r.target, r.start_ms, r.end_ms, (('d_ms', 5),)) for r in rows]
    with pytest.raises(t8.T8Error, match='2B/r'):
        t8.check_t8(small, 'imu_delay', run_ms)


def test_refuses_gyro_window_where_gz_crosses_zero():
    rows, _ = t8.make_rows('gyro_scale')
    zero_ms = int(prof.SEG_S / 2 * 1000)                          # gz = 0 at 30 s on the rising segment
    moved = _shift(rows, 4, zero_ms - 1000, zero_ms + 1000)
    with pytest.raises(t8.T8Error, match='gz steps'):
        t8.check_t8(moved, 'gyro_scale', zero_ms + 5000)


def test_refuses_other_fault_in_kind():
    rows, run_ms = t8.make_rows('imu_delay')
    mixed = rows[:4] + [fs.Row('X', 'gyro_scale', 'gz', rows[4].start_ms, rows[4].end_ms, (('s', Fraction(3, 10)),))]
    with pytest.raises(t8.T8Error, match='not imu_delay'):
        t8.check_t8(mixed, 'imu_delay', run_ms)
