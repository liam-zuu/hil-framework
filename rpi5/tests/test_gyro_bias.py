"""gyro_bias (CODE 09/12, Liam "lam san huong 2"): a constant bias on the int16 gz of the frame, Pi side.
(1) the new fault: format, checks, counts, frame operation, order with gyro_scale and delay, clamp;
(2) only an addition: the frames of every schedule without gyro_bias are byte for byte those of the patcher of
a993f22 (its fault_schedule.py read from git), on random schedules of the old faults;
(3) the independent reference of tools/fault_check.py and the fwsim refusal."""
import importlib.util
import os
import struct
import subprocess
import sys
from fractions import Fraction

import numpy as np
import pytest

import fault_schedule as fs
from test_fault_schedule import HEAD, frames, run_patcher, sched

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GZ = 22                                           # protocol.OFS_IMU_GZ


def gz(frame) -> int:
    return struct.unpack_from('>h', frame, GZ)[0]


# ── (1) the new fault ─────────────────────────────────────────────────────────
def test_parse_and_counts_of_the_floor_levels():
    rows = fs.parse(HEAD + 'B1,gyro_bias,gz,0,1000,b_dps=0.34\nB2,gyro_bias,gz,1000,1200,b_dps=-0.24\n')
    fs.check(rows, 1200, 'plant')
    assert rows[0].p('b_dps') == Fraction(34, 100) and rows[1].p('b_dps') == Fraction(-24, 100)
    # one count = 2000 / 32767 deg/s = 0.0610 deg/s: the F02, F05, F08 levels of CODE 09/12
    assert [fs.bias_counts(Fraction(x)) for x in ('0.34', '0.24', '0.36', '-0.34', '-0.24', '-0.36')] == \
        [6, 4, 6, -6, -4, -6]
    assert fs.bias_counts(Fraction('0.0306')) == 1 and fs.bias_counts(Fraction('-0.0306')) == -1


@pytest.mark.parametrize('body, msg', [
    ('B,gyro_bias,gz,0,10,b_dps=0\n', 'not 0'),
    ('B,gyro_bias,gz,0,10,b_dps=100.5\n', 'not 0'),
    ('B,gyro_bias,gz,0,10,b_dps=0.01\n', 'half a step'),
    ('B,gyro_bias,imu,0,10,b_dps=0.3\n', 'target'),
    ('B,gyro_bias,gz,0,10,\n', 'missing'),
    ('B,gyro_bias,gz,0,10,b_dps=0.3;s=1\n', 'unknown parameter'),
    ('B,gyro_bias,gz,0,10,b_dps=0.3\nC,gyro_bias,gz,5,20,b_dps=-0.3\n', 'same field'),
])
def test_bad_rows_refused(body, msg):
    with pytest.raises(fs.ScheduleError, match=msg):
        sched(HEAD + body, run_ms=100)


def test_needs_an_imu_in_the_frames():
    with pytest.raises(fs.ScheduleError, match='needs an IMU'):
        sched(HEAD + 'B,gyro_bias,gz,0,10,b_dps=0.3\n', run_ms=100, imu=None)


def test_frame_operation_only_gz_only_in_the_window():
    true = frames(300, seed=5)
    s = sched(HEAD + 'B1,gyro_bias,gz,100,200,b_dps=-0.36\n', run_ms=300)
    p, sent = run_patcher(s, true, t0=0)
    for k, (t, o) in enumerate(zip(true, sent)):
        if 100 <= k < 200:
            assert gz(o) == gz(t) - 6, k
            assert o[:GZ] == t[:GZ] and o[GZ + 2:] == t[GZ + 2:], k          # nothing else changes
        else:
            assert o == t, k
    sm = p.summary(last_step=299)
    assert sm['events'] == [[100, 'B1', 1, 'on'], [200, 'B1', 0, 'off']] and sm['complete']
    assert sm['rows'][0]['params'] == {'b_dps': -0.36}


def test_after_t0_relative_and_cut_at_stop():
    true = frames(400, seed=6)
    s = sched(HEAD + 'B1,gyro_bias,gz,0,300,b_dps=0.24\n', run_ms=400)
    p, sent = run_patcher(s, true, t0=50, stop=250)
    for k in range(400):
        want = gz(true[k]) + 4 if 50 <= k < 250 else gz(true[k])
        assert gz(sent[k]) == want, k
    assert p.summary()['cut'] is True


def test_order_delay_scale_bias_and_clamp():
    true = frames(200, seed=7)
    s = sched(HEAD + 'D1,imu_delay,imu,40,120,d_ms=30\nS1,gyro_scale,gz,40,120,s=0.5\n'
                     'B1,gyro_bias,gz,40,120,b_dps=0.34\n', run_ms=200)
    _, sent = run_patcher(s, true, t0=0)
    for k in range(40, 120):
        assert gz(sent[k]) == fs.scale_raw(gz(true[k - 30]), Fraction(1, 2)) + 6, k
    assert fs.bias_raw(32765, 6) == 32767 and fs.bias_raw(-32765, -6) == -32767


# ── (2) only an addition: schedules without gyro_bias give the frames of a993f22 ──
def _old_module(tmp_path):
    src = subprocess.run(['git', 'show', 'a993f22:rpi5/fault_schedule.py'], cwd=ROOT, capture_output=True,
                         text=True, check=True).stdout
    path = tmp_path / 'fault_schedule_a993f22.py'
    path.write_text(src, encoding='utf-8')
    spec = importlib.util.spec_from_file_location('fault_schedule_a993f22', path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod                  # dataclasses look the module up while the class is built
    spec.loader.exec_module(mod)
    return mod


def _random_old_schedule(rng, run_ms):
    rows, used = [], set()
    for i in range(int(rng.integers(1, 7))):
        f = ['enc_loss', 'imu_loss', 'imu_delay', 'gyro_scale', 'ibus_loss'][int(rng.integers(0, 5))]
        a = int(rng.integers(0, run_ms - 20))
        b = int(rng.integers(a + 1, run_ms + 1))
        if f == 'enc_loss':
            w = '+'.join(sorted(set(rng.choice(['FL', 'FR', 'RL', 'RR'], int(rng.integers(1, 4))))))
            rows.append(f'R{i},enc_loss,{w},{a},{b},')
        elif f == 'imu_loss':
            rows.append(f'R{i},imu_loss,imu,{a},{b},')
        elif f == 'imu_delay':
            d = int(rng.integers(1, 60))
            rows.append(f'R{i},imu_delay,imu,{max(a, d)},{max(b, d + 1)},d_ms={d}')
        elif f == 'gyro_scale':
            rows.append(f'R{i},gyro_scale,gz,{a},{b},s={rng.choice(["0.3", "-0.5", "0.05", "1"])}')
        else:
            rows.append(f'R{i},ibus_loss,ibus,{a},{b},')
    return HEAD + '\n'.join(rows) + '\n'


def test_old_faults_byte_for_byte_as_a993f22(tmp_path):
    old = _old_module(tmp_path)
    true = frames(600, seed=11)
    rng = np.random.default_rng(2026120901)
    checked = 0
    for _ in range(300):
        text = _random_old_schedule(rng, 600).replace(fs.MAGIC, old.MAGIC)
        try:
            rows_new, rows_old = fs.parse(text), old.parse(text)
            old.check(rows_old, 600, 'plant')
        except old.ScheduleError:
            with pytest.raises(fs.ScheduleError):
                fs.check(fs.parse(text), 600, 'plant')
            continue
        fs.check(rows_new, 600, 'plant')
        t0 = int(rng.integers(0, 40))
        stop = None if rng.random() < 0.5 else int(rng.integers(t0 + 1, 600))
        pn, po = fs.FramePatcher(fs.Schedule(tuple(rows_new))), old.FramePatcher(old.Schedule(tuple(rows_old)))
        for k, f in enumerate(true):
            if k == t0:
                pn.start(k); po.start(k)
            if stop is not None and k == stop:
                pn.stop(k); po.stop(k)
            assert pn.patch(k, f) == po.patch(k, f), (text, k)
        assert pn.summary(last_step=599) == po.summary(last_step=599)
        checked += 1
    assert checked >= 150


# ── (3) the independent reference and fwsim ──────────────────────────────────
def test_fault_check_reference_agrees():
    sys.path.insert(0, os.path.join(ROOT, 'tools'))
    import fault_check as fc
    for b in ('0.34', '-0.24', '0.36', '0.0306', '-0.0306', '1.5', '-99.9', '100'):
        for raw in list(range(-400, 401, 13)) + [32767, -32767, 32760, -32760]:
            assert fc.ref_bias(raw, Fraction(b)) == fs.bias_raw(raw, fs.bias_counts(Fraction(b))), (b, raw)
    true = frames(500, seed=9)
    rows = fs.parse(HEAD + 'D1,imu_delay,imu,100,300,d_ms=40\nS1,gyro_scale,gz,150,350,s=-0.5\n'
                           'B1,gyro_bias,gz,200,450,b_dps=-0.34\nL1,imu_loss,imu,250,400,\n')
    fs.check(rows, 500, 'plant')
    for t0, stop in ((0, None), (23, None), (23, 380)):
        p = fs.FramePatcher(fs.Schedule(tuple(rows)))
        for k, f in enumerate(true):
            if k == t0:
                p.start(k)
            if stop is not None and k == stop:
                p.stop(k)
            assert p.patch(k, f) == fc.expected_sent(rows, k, t0, stop, true), (t0, stop, k)


def test_fwsim_refuses_gyro_bias():
    sys.path.insert(0, os.path.join(ROOT, 'fwsim'))
    import fault_run
    rows = fs.parse(HEAD + 'B1,gyro_bias,gz,0,10,b_dps=0.3\n')
    with pytest.raises(fs.ScheduleError, match='not modelled'):
        fault_run.refuse_bench_only(rows)
