"""C14 floor-car send path, using local CSVs and a sender with no network code."""

import builtins
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from tools import gui_khi_yen as gui
from tools import l140_yaw_gate as gate


EVENTS = '#fw,env=ladrc\n#gain,ctrl=ADRC\n#us,ev=start,on=0,swb=2000\n'
HEADER = 'timestamp_us,log_seq,fl_count,fr_count,rl_count,rr_count,motor_on,sp_vx,sp_vy,sp_wz,yaw_rad\n'
C8_BASE = Path('D:/CLAUDE_THESIS/05_DATA/results/C8')
C8_CSVS = (
    sorted(p for p in C8_BASE.glob('*/pi/*.csv') if not p.name.endswith('.segments.csv'))
    if C8_BASE.is_dir() else []
)
COMPARE_KEYS = (
    'status', 'reason', 'slope_deg_s', 'window_start_us', 'window_end_us',
    'lines_used', 'duplicates_ignored', 'threshold_deg_s',
)


def append(log, start, stop, *, slope=0.01, motor=1, sp=0, yaw_offset=0,
           seq_offset=0, t_offset_us=0, fl=11):
    """Append a flushed batch of 100 Hz samples, with continuous encoder counts."""
    with log.open('a', encoding='utf-8') as stream:
        for i in range(start, stop):
            yaw = math.radians(yaw_offset + slope * i / 100)
            stream.write(
                f'{t_offset_us + 10000*i},{seq_offset + i},{fl},-5,8,90,{motor},{sp},0,0,{yaw}\n'
            )


@pytest.fixture
def log(tmp_path):
    path = tmp_path / 'run.csv'
    path.write_text(HEADER, encoding='utf-8')
    Path(str(path) + '.events.txt').write_text(EVENTS, encoding='utf-8')
    return path


def records(log):
    path = Path(str(log) + '.l140.jsonl')
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


class Clock:
    def __init__(self):
        self.now = 0.0
        self.on_sleep = lambda: None

    def sleep(self, delay):
        self.now += delay
        assert self.now < 60, 'send path kept waiting after the test input was complete'
        self.on_sleep()

    def monotonic(self):
        return self.now

    def time(self):
        return 1_700_000_000 + self.now


@pytest.fixture
def clock(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(gui, 'time', clock)
    monkeypatch.setattr(gui, 'os', SimpleNamespace(
        path=gui.os.path, execvp=lambda *args: pytest.fail(f'unexpected sender exec {args}')
    ))
    return clock


def test_original_constants():
    assert (gui.CHO_S, gui.LE_S, gui.HOLE_S, gui.NHIP_ON) == (6.15, 2.0, 0.2, 100.0)


def test_pass_execs_sender_with_exact_args_and_flushed_log(log):
    append(log, 0, 200)
    sender = log.with_name('fake_sender.py')
    sender.write_text(
        "import json, sys\nfrom pathlib import Path\n"
        "rows = Path(__file__).with_name('run.csv.l140.jsonl').read_text().splitlines()\n"
        "assert json.loads(rows[-1])['status'] == 'pass'\n"
        "print(json.dumps(sys.argv[1:]))\n",
        encoding='utf-8',
    )
    stop_feed = threading.Event()

    def live_logger():
        idx = 200
        with log.open('a', encoding='utf-8') as stream:
            while not stop_feed.wait(0.05):
                for _ in range(5):
                    yaw = math.radians(0.01 * idx / 100)
                    stream.write(f'{10000*idx},{idx},11,-5,8,90,1,0,0,0,{yaw}\n')
                    idx += 1
                stream.flush()

    writer = threading.Thread(target=live_logger, daemon=True)
    writer.start()
    try:
        result = subprocess.run(
            [sys.executable, '-B', gui.__file__, '--csv', str(log), '--sender', str(sender),
             '--python', sys.executable, '--ip', '127.0.0.9', '--o1', 'O1-F02'],
            capture_output=True, text=True, timeout=45,
        )
    finally:
        stop_feed.set()
        writer.join(timeout=5)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [json.dumps(['--ip', '127.0.0.9', '--o1', 'O1-F02'])]
    assert '#gui_khi_yen L140 pass' in result.stderr
    start, final = records(log)
    assert start['sha256'] == {
        Path(module.__file__).name: hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()
        for module in (gui, gate)
    }
    assert (start['threshold_deg_s'], start['min_still_s'], start['trim_s']) == (0.015, 7.0, 0.5)
    assert start['pi_epoch_s'] <= final['pi_epoch_s']
    assert final['slope_deg_s'] == pytest.approx(0.01)
    assert final['total_hold_s'] == 0


def test_hold_waits_for_next_window_beyond_timeout_then_sends(log, clock, monkeypatch, capsys):
    append(log, 0, 100, slope=0.04)
    end = 100
    flat_yaw = None
    sent = []

    def feed():
        nonlocal end, flat_yaw
        # Grow the same live CSV at 100 Hz (5 samples per 50 ms Pi tick).
        # Keep drifting through two holds, then flatten yaw for the pass window.
        stop = end + 5
        _, *holds = records(log)
        assert all(hold['status'] == 'hold' for hold in holds)
        assert not sent
        if len(holds) < 2:
            append(log, end, stop, slope=0.04)
        else:
            if flat_yaw is None:
                flat_yaw = 0.04 * (end - 1) / 100
            append(log, end, stop, slope=0, yaw_offset=flat_yaw)
        end = stop

    def sender(executable, argv):
        sent.append((executable, argv, records(log), clock.now))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '8.4'])
    assert done.value.code == 0
    [(executable, argv, audit, sent_at)] = sent
    assert argv == [executable, 'stub.py', '--ip', '192.168.1.69', '--o1', 'O1-F08']
    start, *holds, final = audit
    assert len(holds) == 2
    for hold in holds:
        assert hold['status'] == 'hold'
        assert hold['slope_deg_s'] == pytest.approx(0.04)
        assert hold['threshold_deg_s'] == 0.015
        assert hold['window_end_us'] - hold['window_start_us'] == 7_000_000
    assert holds[0]['waiting_s'] == 0 < holds[1]['waiting_s']
    assert holds[0]['window_end_us'] <= holds[1]['window_start_us']
    assert holds[1]['window_end_us'] <= final['window_start_us']
    assert final['status'] == 'pass' and abs(final['slope_deg_s']) <= 0.015
    assert final['total_hold_s'] == pytest.approx(sent_at - (holds[0]['pi_epoch_s'] - start['pi_epoch_s']))
    # Verify ~100 Hz fixture timing: two 7 s retry windows take ~14 s on the Pi clock.
    assert 7.0 <= holds[1]['waiting_s'] < 7.6
    assert 14.0 <= final['total_hold_s'] < 15.2
    car_hold_s = (final['window_end_us'] - holds[0]['window_end_us']) / 1e6
    assert car_hold_s / final['total_hold_s'] == pytest.approx(1.0, abs=0.05)
    assert sent_at > 8.4
    out, err = capsys.readouterr()
    assert out == '' and err.count('#gui_khi_yen L140 hold') == 2


def test_gate_read_error_never_sends(log, clock, capsys):
    append(log, 0, 801)
    with log.open('a', encoding='utf-8') as stream:
        stream.write('8010000,801,11,-5,8,90,1,0,0,0,broken\n')
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08']) == 2
    start, final = records(log)
    assert final['status'] == 'error' and 'broken' in final['reason']
    assert final['total_hold_s'] == 0 and capsys.readouterr().out == ''


def test_corrupt_csv_while_held_exits_without_a_new_window(log, clock):
    append(log, 0, 100, slope=-0.04)
    end = 100

    def corrupt():
        nonlocal end
        if clock.now >= 9:
            assert records(log)[-1]['status'] == 'hold'
            with log.open('a', encoding='utf-8') as stream:
                stream.write('broken,complete,line\n')
            clock.on_sleep = lambda: None
            return
        append(log, end, end + 5, slope=-0.04)
        end += 5

    clock.on_sleep = corrupt
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '8.4']) == 2
    _, hold, final = records(log)
    assert hold['slope_deg_s'] == pytest.approx(-0.04)
    assert final['status'] == 'error' and 'fields' in final['reason']
    assert final['total_hold_s'] > 0


def test_incomplete_yaw_window_waits_for_logger(log, clock):
    end = 0

    def feed():
        nonlocal end
        # Encoder changes at 1.5 s so still_ok passes at 8.15 s (6.65 s still)
        # while L140 waits for 7.5 s (completes at 9.0 s) within --het-gio 12.
        for _ in range(5):
            fl = 10 if end < 150 else 11
            append(log, end, end + 1, slope=0.01, fl=fl)
            end += 1

    clock.on_sleep = feed
    assert gui.main(['--csv', str(log), '--kho', '--het-gio', '12']) == 0
    _, final = records(log)
    assert final['status'] == 'pass' and final['window_end_us'] >= 9_000_000
    assert final['total_hold_s'] == 0


def test_original_timeout_resumes_if_motor_stops_during_hold(log, clock):
    append(log, 0, 100, slope=0.04)
    end = 100
    motor = 1

    def feed_and_stop_motor():
        nonlocal end, motor
        if clock.now >= 12:
            motor = 0
        append(log, end, end + 5, slope=0.04, motor=motor)
        end += 5

    clock.on_sleep = feed_and_stop_motor
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    start, hold, final = records(log)
    assert hold['status'] == 'hold'
    assert final['status'] == 'timeout' and 'motor_on' in final['reason']
    assert final['total_hold_s'] == pytest.approx(12 - (hold['pi_epoch_s'] - start['pi_epoch_s']), abs=0.06)
    assert 9 < clock.now - final['total_hold_s'] < 9.1


def test_dry_run_reports_gate_and_preserves_each_invocation(log, clock, capsys):
    append(log, 0, 100, slope=0.025)
    end = 100

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.025)
        end += 5

    clock.on_sleep = feed
    args = ['--csv', str(log), '--o1', 'O1-F08', '--kho',
            '--threshold', '0.03', '--min-still-s', '6.5', '--trim-s', '0.2']
    assert gui.main(args) == 0
    start, final = records(log)
    assert start['dry_run']
    assert (start['threshold_deg_s'], start['min_still_s'], start['trim_s']) == (0.03, 6.5, 0.2)
    assert final['status'] == 'pass' and final['slope_deg_s'] == pytest.approx(0.025)
    assert final['window_end_us'] - final['window_start_us'] == 6_500_000
    clock.now = 0.0
    assert gui.main(args) == 0
    assert len(list(log.parent.glob('run.csv*.jsonl'))) == 2
    assert records(log) == [start, final]
    out, err = capsys.readouterr()
    assert out == '' and 'L140 pass' in err and 'KHO' in err


@pytest.mark.parametrize('missing', ['events', 'clock', 'motor', 'counts', 'setpoint', 'density', 'gap', 'age'])
def test_original_conditions_still_block_send(log, clock, missing):
    append(log, 0, 801)
    lines = log.read_text(encoding='utf-8').splitlines(keepends=True)
    if missing == 'events':
        Path(str(log) + '.events.txt').write_text(EVENTS.replace('swb=2000', 'swb=1500'), encoding='utf-8')
    elif missing == 'clock':
        end = 801

        def feed():
            nonlocal end
            append(log, end, end + 5)
            end += 5

        clock.on_sleep = feed
    elif missing == 'motor':
        append(log, 801, 802, motor=0)
    elif missing == 'counts':
        lines[-1] = lines[-1].replace(',11,-5,', ',12,-5,')
    elif missing == 'setpoint':
        append(log, 801, 802, sp=1)
    elif missing == 'density':
        lines = [lines[0], *lines[1::2]]
    elif missing == 'gap':
        del lines[351:381]
    elif missing == 'age':
        lines = lines[:501]
    if missing in ('counts', 'density', 'gap', 'age'):
        log.write_text(''.join(lines), encoding='utf-8')
    budget = '8.0' if missing == 'clock' else '8.5'
    assert gui.main(['--csv', str(log), '--het-gio', budget, '--o1', 'O1-F08']) == 3
    _, final = records(log)
    assert final['status'] == 'timeout' and final['total_hold_s'] == 0
    if missing == 'clock':
        assert 'CHO_S + LE_S' in final['reason']


def test_motor_switching_off_after_gate_pass_blocks_send(log, clock, monkeypatch):
    append(log, 0, 100)
    end = 100
    motor = 1

    def feed():
        nonlocal end
        append(log, end, end + 5, motor=motor)
        end += 5

    orig_check = gate._check_samples

    def motor_off_after_pass(samples, duplicates, threshold, min_still_s, trim_s):
        nonlocal end, motor
        result = orig_check(samples, duplicates, threshold, min_still_s, trim_s)
        if result['status'] == 'pass' and motor == 1:
            motor = 0
            append(log, end, end + 1, motor=0)
            end += 1
        return result

    clock.on_sleep = feed
    monkeypatch.setattr(gate, '_check_samples', motor_off_after_pass)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    assert records(log)[-1]['status'] == 'timeout'
    assert 'motor_on' in records(log)[-1]['reason']


def test_new_yaw_row_after_gate_pass_changes_decision_and_blocks_send(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.01499)
    end = 100
    injected = False
    sent = []

    def feed():
        nonlocal end
        stop = end + 5  # 100 Hz
        if not injected:
            append(log, end, stop, slope=0.01499)
        else:
            flat_yaw = 0.01499 * end / 100 + 1.0
            append(log, end, stop, slope=0.0, yaw_offset=flat_yaw)
        end = stop

    orig_check = gate._check_samples

    def inject_after_pass(samples, duplicates, threshold, min_still_s, trim_s):
        nonlocal end, injected
        result = orig_check(samples, duplicates, threshold, min_still_s, trim_s)
        if not injected and result['status'] == 'pass':
            injected = True
            # Append one valid row 10 ms later with +1.0 deg jump -> slope ~0.01621 > 0.015 (hold).
            yaw = math.radians(0.01499 * end / 100 + 1.0)
            with log.open('a', encoding='utf-8') as stream:
                stream.write(f'{10000*end},{end},11,-5,8,90,1,0,0,0,{yaw}\n')
            end += 1
        return result

    def sender(executable, argv):
        sent.append((executable, argv, records(log), clock.now))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gate, '_check_samples', inject_after_pass)
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    assert done.value.code == 0
    [(executable, argv, audit, sent_at)] = sent
    assert any(r['status'] == 'hold' and r['slope_deg_s'] > 0.015 for r in audit)
    assert audit[-1]['status'] == 'pass'
    assert audit[-1]['total_hold_s'] >= 7.0


def test_stalled_csv_from_start_never_sends(log, clock):
    append(log, 0, 801, slope=0.01)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    _, final = records(log)
    assert final['status'] == 'timeout'
    assert 'ngung tang' in final['reason']


def test_incomplete_motor_off_tail_waits_and_blocks_send(log, clock):
    append(log, 0, 100, slope=0.01)
    end = 100
    partial_written = False
    completed = False

    def feed():
        nonlocal end, partial_written, completed
        if not partial_written and clock.now >= 8.05:
            partial_written = True
            with log.open('a', encoding='utf-8') as stream:
                stream.write(f'{10000*end},{end},11,-5,8,90,0,0,0,0')
            return
        if partial_written and not completed:
            if clock.now >= 8.30:
                completed = True
                with log.open('a', encoding='utf-8') as stream:
                    stream.write(',0.0\n')
                end += 1
            return
        append(log, end, end + 5, slope=0.01, motor=0 if completed else 1)
        end += 5

    clock.on_sleep = feed
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    assert records(log)[-1]['status'] == 'timeout'
    assert 'motor_on' in records(log)[-1]['reason']


def test_duplicate_after_clock_reset_does_not_mask_motor_off(log, clock):
    append(log, 0, 2001, slope=0.01, motor=1)
    dup_20s = log.read_text(encoding='utf-8').splitlines()[-1] + '\n'
    end = 0

    def feed():
        nonlocal end
        # Segment B runs 0..9 s (< 13.85 s) with motor_on=0 from 8.00 s onward,
        # followed by exact duplicate of the old 20 s row.
        for _ in range(5):
            motor = 1 if end < 800 else 0
            append(log, end, end + 1, slope=0.01, motor=motor, seq_offset=2001)
            end += 1
        with log.open('a', encoding='utf-8') as stream:
            stream.write(dup_20s)

    clock.on_sleep = feed
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    _, final = records(log)
    assert final['status'] == 'timeout'
    assert 'motor_on' in final['reason']


def test_duplicate_after_clock_reset_does_not_repeat_hold_window(log, clock, monkeypatch):
    append(log, 0, 2001, slope=0.01, motor=1)
    dup_20s = log.read_text(encoding='utf-8').splitlines()[-1] + '\n'
    append(log, 0, 100, slope=0.04, motor=1, seq_offset=2001)
    end = 100
    flat_yaw = None
    sent = []

    def feed():
        nonlocal end, flat_yaw
        _, *holds = records(log)
        stop = end + 5  # 100 Hz
        if not holds:
            append(log, end, stop, slope=0.04, seq_offset=2001)
        else:
            if flat_yaw is None:
                flat_yaw = 0.04 * (end - 1) / 100
            append(log, end, stop, slope=0.0, yaw_offset=flat_yaw, seq_offset=2001)
        end = stop
        with log.open('a', encoding='utf-8') as stream:
            stream.write(dup_20s)

    def sender(executable, argv):
        sent.append((executable, argv, records(log), clock.now))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    assert done.value.code == 0
    [(executable, argv, audit, sent_at)] = sent
    _, *holds, final = audit
    assert len(holds) == 1
    assert holds[0]['window_end_us'] <= final['window_start_us']
    assert final['status'] == 'pass'


@pytest.mark.parametrize('extra_args', [
    ['--threshold', '0.03'],
    ['--min-still-s', '6.5'],
    ['--threshold', '0.03', '--min-still-s', '6.5', '--trim-s', '0.2'],
])
def test_real_send_rejects_relaxed_l140_limits(log, clock, capsys, extra_args):
    append(log, 0, 701, slope=0.025)
    end = 701

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.025)
        end += 5

    clock.on_sleep = feed
    with pytest.raises(SystemExit) as exc:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', *extra_args])
    assert exc.value.code == 2
    assert not list(log.parent.glob('*.jsonl'))
    out, err = capsys.readouterr()
    assert out == '' and err


def test_not_ready_before_first_hold_times_out(log, clock):
    end = 0

    def feed():
        nonlocal end
        # Encoder step at 1.5 s: still_ok passes at 8.15 s (6.65 s still),
        # while L140 stays not_ready (< 7.5 s) past --het-gio 8.5.
        for _ in range(5):
            fl = 10 if end < 150 else 11
            append(log, end, end + 1, slope=0.01, fl=fl)
            end += 1

    clock.on_sleep = feed
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '8.5']) == 3
    _, final = records(log)
    assert final['status'] == 'timeout'
    assert final['total_hold_s'] == 0
    assert 'not_ready' in final['reason']
    assert clock.now < 8.7


def test_ctrl_c_during_hold_records_cancelled_and_total_hold_s(log, clock):
    append(log, 0, 100, slope=0.04)
    end = 100

    def feed_then_interrupt():
        nonlocal end
        append(log, end, end + 5, slope=0.04)
        end += 5
        if clock.now >= 12.0:
            raise KeyboardInterrupt()

    clock.on_sleep = feed_then_interrupt
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 130
    start, hold, final = records(log)
    assert hold['status'] == 'hold'
    assert final['status'] == 'cancelled'
    expected_hold = 12.0 - (hold['pi_epoch_s'] - start['pi_epoch_s'])
    assert final['total_hold_s'] == pytest.approx(expected_hold, abs=0.06)
    assert final['total_hold_s'] > 3.5


def test_row_after_size_seek_during_confirm_blocks_send(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.01499)
    end = 100
    motor = 1
    gate_passed = False
    injected = False

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.01499, motor=motor)
        end += 5

    orig_check = gate._check_samples

    def track_pass(*args, **kwargs):
        nonlocal gate_passed
        res = orig_check(*args, **kwargs)
        if res['status'] == 'pass':
            gate_passed = True
        return res

    real_open = builtins.open

    class SeekHookFile:
        def __init__(self, inner):
            self._inner = inner

        def __enter__(self):
            self._inner.__enter__()
            return self

        def __exit__(self, *exc):
            return self._inner.__exit__(*exc)

        def seek(self, offset, whence=0):
            nonlocal end, motor, injected
            pos = self._inner.seek(offset, whence)
            if gate_passed and not injected and whence == io.SEEK_END:
                injected = True
                motor = 0
                yaw = math.radians(0.01499 * end / 100 + 1.0)
                with real_open(log, 'a', encoding='utf-8') as out:
                    out.write(f'{10000*end},{end},11,-5,8,90,0,0,0,0,{yaw}\n')
                end += 1
            return pos

        def __getattr__(self, name):
            return getattr(self._inner, name)

    def hooked_open(file, mode='r', *args, **kwargs):
        f = real_open(file, mode, *args, **kwargs)
        if str(file) == str(log) and mode == 'rb' and gate_passed and not injected:
            return SeekHookFile(f)
        return f

    clock.on_sleep = feed
    monkeypatch.setattr(gate, '_check_samples', track_pass)
    monkeypatch.setattr(builtins, 'open', hooked_open)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    assert injected
    audit = records(log)
    assert audit[-1]['status'] == 'timeout'
    assert 'motor_on' in audit[-1]['reason']


def test_audit_final_pass_matches_rechecked_window_and_slope(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.01)
    end = 100
    injected = False
    sent = []

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.01)
        end += 5

    orig_check = gate._check_samples

    def append_row_after_first_pass(*args, **kwargs):
        nonlocal end, injected
        res = orig_check(*args, **kwargs)
        if res['status'] == 'pass' and not injected:
            injected = True
            # Append one valid row with +0.5 deg bump -> slope ~0.010610 (still <= 0.015, pass).
            yaw = math.radians(0.01 * end / 100 + 0.5)
            with log.open('a', encoding='utf-8') as out:
                out.write(f'{10000*end},{end},11,-5,8,90,1,0,0,0,{yaw}\n')
            end += 1
        return res

    def sender(executable, argv):
        sent.append((records(log), gate.check(log)))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gate, '_check_samples', append_row_after_first_pass)
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    assert done.value.code == 0
    [(audit, independent)] = sent
    assert injected
    assert audit[-1]['status'] == 'pass'
    assert audit[-1]['window_end_us'] == independent['window_end_us']
    assert audit[-1]['slope_deg_s'] == pytest.approx(independent['slope_deg_s'], abs=1e-9)


def test_incomplete_tail_during_hold_does_not_timeout_or_cut_hold(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.04)
    end = 100
    flat_yaw = None
    partial_start = None
    partial_done = False
    sent = []

    def feed():
        nonlocal end, flat_yaw, partial_start, partial_done
        _, *holds = records(log)
        if holds and not partial_done:
            if partial_start is None:
                partial_start = clock.now
                flat_yaw = 0.04 * (end - 1) / 100
                with log.open('a', encoding='utf-8') as out:
                    out.write(f'{10000*end},{end},11,-5,8,90,1,0,0,0')
                return
            if clock.now - partial_start < 0.4:
                return
            partial_done = True
            with log.open('a', encoding='utf-8') as out:
                out.write(f',{math.radians(flat_yaw)}\n')
            end += 1
            return
        stop = end + 5  # 100 Hz
        if not holds:
            append(log, end, stop, slope=0.04)
        else:
            append(log, end, stop, slope=0.0, yaw_offset=flat_yaw)
        end = stop

    def sender(executable, argv):
        sent.append((records(log), clock.now))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '8.4'])
    assert done.value.code == 0
    [(audit, sent_at)] = sent
    assert partial_done
    start, hold, final = audit
    assert hold['status'] == 'hold'
    assert final['status'] == 'pass'
    expected_hold = sent_at - (hold['pi_epoch_s'] - start['pi_epoch_s'])
    assert final['total_hold_s'] == pytest.approx(expected_hold, abs=0.06)


@pytest.mark.parametrize('with_command', [True, False])
def test_replay_reports_original_window_offline(log, clock, capsys, with_command):
    append(log, 0, 851)
    if with_command:
        append(log, 851, 861, sp=1)
    assert gui.main(['--replay', str(log), '0']) == 0
    assert 'dieu kien dat luc' in capsys.readouterr().out
    assert not list(log.parent.glob('*.jsonl'))


def test_replay_matches_original_with_backward_clock_after_motor_off(log, capsys):
    # Segment 1: 0.00..3.83 s with motor_on=0; then clock resets to 0.00..10.50 s with motor_on=1.
    append(log, 0, 384, slope=0.01, motor=0)
    append(log, 0, 1051, slope=0.01, motor=1, seq_offset=384)
    t_first, bad = gui.replay(str(log), 0.0)
    assert bad == 0
    assert t_first == pytest.approx(9.99, abs=0.01)


def _assert_decisions_equal(actual, expected):
    for key in COMPARE_KEYS:
        assert actual[key] == expected[key], f'mismatch on {key}: {actual} != {expected}'


def test_tail_eval_matches_full_history_on_72k_and_edge_cases():
    a = SimpleNamespace(threshold=0.015, min_still_s=7.0, trim_s=0.5)
    base = [
        gate.Sample(10_000 * i, (11, -5, 8, 90), True, math.radians(0.01 * i / 100))
        for i in range(72_000)
    ]

    cases = [('72k_still', base, 3)]

    s_gap_in = list(base[-2000:])
    s_gap_in[-300:] = [s._replace(timestamp_us=s.timestamp_us + 210_000) for s in s_gap_in[-300:]]
    cases.append(('gap_inside_window', s_gap_in, 0))

    s_gap_pre = list(base[-2000:])
    s_gap_pre[-750:] = [s._replace(timestamp_us=s.timestamp_us + 210_000) for s in s_gap_pre[-750:]]
    cases.append(('gap_just_inside_trim', s_gap_pre, 0))

    s_gap_before = list(base[-2000:])
    s_gap_before[-752:] = [s._replace(timestamp_us=s.timestamp_us + 210_000) for s in s_gap_before[-752:]]
    cases.append(('gap_just_before_trim', s_gap_before, 0))

    s_enc_short = list(base[-2000:])
    s_enc_short[-751] = s_enc_short[-751]._replace(counts=(12, -5, 8, 90))
    cases.append(('encoder_change_short_by_1', s_enc_short, 0))

    s_enc_exact = list(base[-2000:])
    s_enc_exact[-753] = s_enc_exact[-753]._replace(counts=(12, -5, 8, 90))
    cases.append(('encoder_change_exact_trim', s_enc_exact, 0))

    cases.append(('exact_751', base[:751], 0))
    cases.append(('short_750', base[:750], 0))

    prefix = base[:2000]
    after_reset_short = [
        gate.Sample(10_000 * i, (11, -5, 8, 90), True, math.radians(0.01 * i / 100))
        for i in range(751)
    ]
    after_reset_exact = [
        gate.Sample(10_000 * i, (11, -5, 8, 90), True, math.radians(0.01 * i / 100))
        for i in range(752)
    ]
    cases.append(('clock_reset_short_by_1', prefix + after_reset_short, 0))
    cases.append(('clock_reset_exact', prefix + after_reset_exact, 0))

    for _, samples, dup in cases:
        expected = gate._check_samples(samples, dup, a.threshold, a.min_still_s, a.trim_s)
        actual = gui.check_snapshot(samples, dup, a)
        _assert_decisions_equal(actual, expected)


@pytest.mark.skipif(len(C8_CSVS) < 5, reason='fewer than 5 real C8 CSV logs available')
def test_tail_eval_matches_full_history_on_real_c8_logs():
    a = SimpleNamespace(threshold=0.015, min_still_s=7.0, trim_s=0.5)
    selected = C8_CSVS[:6]
    assert len(selected) >= 5
    for csv_path in selected:
        samples, dup = gate.read_log(csv_path, require_header=True)
        n = len(samples)
        cuts = sorted({
            min(n, 750), min(n, 751), min(n, 1000),
            n // 4, n // 2, (3 * n) // 4, n,
        })
        for cut in cuts:
            if cut == 0:
                continue
            sub = samples[:cut]
            expected = gate._check_samples(sub, dup, a.threshold, a.min_still_s, a.trim_s)
            actual = gui.check_snapshot(sub, dup, a)
            _assert_decisions_equal(actual, expected)


def test_eval_time_does_not_grow_with_history_length():
    a = SimpleNamespace(threshold=0.015, min_still_s=7.0, trim_s=0.5)
    s72 = [
        gate.Sample(10_000 * i, (11, -5, 8, 90), True, math.radians(0.01 * i / 100))
        for i in range(72_000)
    ]
    s7 = s72[:7_000]
    gui.check_snapshot(s7, 0, a)
    gui.check_snapshot(s72, 0, a)

    t7 = []
    for _ in range(60):
        t0 = time.perf_counter()
        res7 = gui.check_snapshot(s7, 0, a)
        t7.append(time.perf_counter() - t0)
        assert res7['status'] == 'pass'

    t72 = []
    for _ in range(60):
        t0 = time.perf_counter()
        res72 = gui.check_snapshot(s72, 0, a)
        t72.append(time.perf_counter() - t0)
        assert res72['status'] == 'pass'

    med7 = statistics.median(t7)
    med72 = statistics.median(t72)
    assert med72 <= 2.0 * med7, f'72k ({med72*1e3:.3f} ms) > 2x 7k ({med7*1e3:.3f} ms)'


def test_live_10ms_writer_after_72k_history_passes_dry_run_real_clock(log):
    pre = 72_000
    with log.open('a', encoding='utf-8') as stream:
        stream.writelines(
            f'{10000*i},{i},11,-5,8,90,1,0,0,0,{math.radians(0.01 * i / 100)}\n'
            for i in range(pre)
        )
    stop_feed = threading.Event()

    def live_logger():
        idx = pre
        next_t = time.monotonic() + 0.01
        with log.open('a', encoding='utf-8') as stream:
            while not stop_feed.is_set():
                wait = next_t - time.monotonic()
                if wait > 0 and stop_feed.wait(wait):
                    break
                yaw = math.radians(0.01 * idx / 100)
                stream.write(f'{10000*idx},{idx},11,-5,8,90,1,0,0,0,{yaw}\n')
                stream.flush()
                idx += 1
                next_t += 0.01

    writer = threading.Thread(target=live_logger, daemon=True)
    writer.start()
    t0 = time.monotonic()
    try:
        code = gui.main(['--csv', str(log), '--kho', '--het-gio', '20'])
    finally:
        stop_feed.set()
        writer.join(timeout=5)
    elapsed = time.monotonic() - t0
    assert code == 0
    assert elapsed <= 20.0
    audit = records(log)
    assert audit[-1]['status'] == 'pass'
    assert audit[-1]['window_end_us'] >= 10_000 * pre


@pytest.mark.parametrize('slow_at', ['yaw', 'write_pass', 'close_audit'])
def test_liveness_when_csv_grows_10ms_and_handoff_step_takes_11ms(log, clock, monkeypatch, slow_at):
    append(log, 0, 100, slope=0.01)
    end = 100
    next_row_t = 0.01
    sent = []

    def advance_csv_to(target_t):
        nonlocal end, next_row_t
        count = 0
        while next_row_t <= target_t + 1e-9:
            count += 1
            next_row_t += 0.01
        if count:
            append(log, end, end + count, slope=0.01)
            end += count

    clock.on_sleep = lambda: advance_csv_to(clock.now)

    if slow_at == 'yaw':
        orig_check = gate._check_samples

        def slow_check(*args, **kwargs):
            res = orig_check(*args, **kwargs)
            clock.now += 0.011
            advance_csv_to(clock.now)
            return res

        monkeypatch.setattr(gate, '_check_samples', slow_check)
    elif slow_at == 'write_pass':
        orig_write = gui.write_record

        def slow_write(stream, **fields):
            orig_write(stream, **fields)
            if fields.get('status') == 'pass':
                clock.now += 0.011
                advance_csv_to(clock.now)

        monkeypatch.setattr(gui, 'write_record', slow_write)
    elif slow_at == 'close_audit':
        real_open = builtins.open

        class SlowCloseAudit:
            def __init__(self, inner):
                self._inner = inner

            def __enter__(self):
                self._inner.__enter__()
                return self

            def __exit__(self, *exc):
                res = self._inner.__exit__(*exc)
                clock.now += 0.011
                advance_csv_to(clock.now)
                return res

            def __getattr__(self, name):
                return getattr(self._inner, name)

        def hooked_open(file, mode='r', *args, **kwargs):
            f = real_open(file, mode, *args, **kwargs)
            if str(file).endswith('.jsonl') and ('x' in mode or 'a' in mode):
                return SlowCloseAudit(f)
            return f

        monkeypatch.setattr(builtins, 'open', hooked_open)

    def sender(executable, argv):
        sent.append((executable, argv, records(log)))
        raise SystemExit(0)

    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    assert done.value.code == 0
    [(executable, argv, audit)] = sent
    assert audit[-1]['status'] == 'pass'
    assert 'total_hold_s' in audit[-1]


@pytest.mark.parametrize('branch', ['pass', 'error', 'timeout', 'cancelled', 'close_growth'])
def test_every_exit_branch_ends_with_matching_terminal_record(log, clock, monkeypatch, branch):
    sent = []

    def sender(executable, argv):
        sent.append(argv)
        raise SystemExit(0)

    monkeypatch.setattr(gui.os, 'execvp', sender)

    if branch == 'pass':
        append(log, 0, 100, slope=0.01)
        end = 100

        def feed():
            nonlocal end
            append(log, end, end + 5, slope=0.01)
            end += 5

        clock.on_sleep = feed
        with pytest.raises(SystemExit) as done:
            gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py'])
        assert done.value.code == 0
        assert len(sent) == 1
        final = records(log)[-1]
        assert final['status'] == 'pass'
        assert 'reason' in final and 'total_hold_s' in final
    elif branch == 'error':
        append(log, 0, 100)
        with log.open('a', encoding='utf-8') as stream:
            stream.write('bad,line\n')
        assert gui.main(['--csv', str(log), '--o1', 'O1-F08']) == 2
        assert not sent
        final = records(log)[-1]
        assert final['status'] == 'error'
        assert 'reason' in final and 'total_hold_s' in final
    elif branch == 'timeout':
        append(log, 0, 801)
        assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
        assert not sent
        final = records(log)[-1]
        assert final['status'] == 'timeout'
        assert 'reason' in final and 'total_hold_s' in final
    elif branch == 'cancelled':
        append(log, 0, 100, slope=0.04)
        end = 100

        def feed_interrupt():
            nonlocal end
            append(log, end, end + 5, slope=0.04)
            end += 5
            if clock.now >= 10.0:
                raise KeyboardInterrupt()

        clock.on_sleep = feed_interrupt
        assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 130
        assert not sent
        final = records(log)[-1]
        assert final['status'] == 'cancelled'
        assert 'reason' in final and 'total_hold_s' in final
    elif branch == 'close_growth':
        append(log, 0, 100, slope=0.01)
        end = 100

        def feed():
            nonlocal end
            append(log, end, end + 5, slope=0.01)
            end += 5

        real_open = builtins.open

        class GrowOnClose:
            def __init__(self, inner):
                self._inner = inner

            def __enter__(self):
                self._inner.__enter__()
                return self

            def __exit__(self, *exc):
                nonlocal end
                res = self._inner.__exit__(*exc)
                append(log, end, end + 1, slope=0.01)
                end += 1
                return res

            def __getattr__(self, name):
                return getattr(self._inner, name)

        def hooked_open(file, mode='r', *args, **kwargs):
            f = real_open(file, mode, *args, **kwargs)
            if str(file).endswith('.jsonl') and ('x' in mode or 'a' in mode):
                return GrowOnClose(f)
            return f

        clock.on_sleep = feed
        monkeypatch.setattr(builtins, 'open', hooked_open)
        try:
            code = gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
        except SystemExit as done:
            code = done.code
        audit = records(log)
        final = audit[-1]
        assert 'reason' in final and 'total_hold_s' in final
        if code == 0:
            assert len(sent) == 1 and final['status'] == 'pass'
        else:
            assert not sent and final['status'] != 'pass'


@pytest.mark.parametrize('interrupt_at', [
    'confirm_read', 'write_pass_before', 'write_pass_after', 'close_audit',
])
def test_ctrl_c_during_handoff_always_records_cancelled_and_returns_130(
    log, clock, monkeypatch, interrupt_at
):
    append(log, 0, 100, slope=0.04)
    end = 100
    flat_yaw = None
    gate_passed = False

    def feed():
        nonlocal end, flat_yaw
        _, *holds = records(log)
        stop = end + 5
        if not holds:
            append(log, end, stop, slope=0.04)
        else:
            if flat_yaw is None:
                flat_yaw = 0.04 * (end - 1) / 100
            append(log, end, stop, slope=0.0, yaw_offset=flat_yaw)
        end = stop

    orig_check = gate._check_samples

    def track_pass(*args, **kwargs):
        nonlocal gate_passed
        res = orig_check(*args, **kwargs)
        if res['status'] == 'pass':
            gate_passed = True
        return res

    monkeypatch.setattr(gate, '_check_samples', track_pass)

    if interrupt_at == 'confirm_read':
        real_open = builtins.open
        raised = False

        def hooked_open(file, mode='r', *args, **kwargs):
            nonlocal raised
            if str(file) == str(log) and mode == 'rb' and gate_passed and not raised:
                raised = True
                raise KeyboardInterrupt()
            return real_open(file, mode, *args, **kwargs)

        monkeypatch.setattr(builtins, 'open', hooked_open)
    elif interrupt_at in ('write_pass_before', 'write_pass_after'):
        orig_write = gui.write_record
        raised = False

        def interrupt_write(stream, **fields):
            nonlocal raised
            if fields.get('status') == 'pass' and not raised:
                raised = True
                if interrupt_at == 'write_pass_before':
                    raise KeyboardInterrupt()
                orig_write(stream, **fields)
                raise KeyboardInterrupt()
            orig_write(stream, **fields)

        monkeypatch.setattr(gui, 'write_record', interrupt_write)
    elif interrupt_at == 'close_audit':
        orig_open_audit = gui.open_audit
        raised = False

        class InterruptOnClose:
            def __init__(self, inner):
                self._inner = inner

            def __enter__(self):
                self._inner.__enter__()
                return self

            def __exit__(self, *exc):
                nonlocal raised
                res = self._inner.__exit__(*exc)
                if gate_passed and not raised:
                    raised = True
                    raise KeyboardInterrupt()
                return res

            def __getattr__(self, name):
                return getattr(self._inner, name)

        monkeypatch.setattr(gui, 'open_audit', lambda p: InterruptOnClose(orig_open_audit(p)))

    clock.on_sleep = feed
    try:
        code = gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9'])
    except KeyboardInterrupt:
        pytest.fail(f'unhandled KeyboardInterrupt escaped main at {interrupt_at}')
    assert code == 130
    audit = records(log)
    start, hold = audit[0], audit[1]
    assert hold['status'] == 'hold'
    assert audit[-1]['status'] == 'cancelled'
    expected_hold = clock.now - (hold['pi_epoch_s'] - start['pi_epoch_s'])
    assert audit[-1]['total_hold_s'] == pytest.approx(expected_hold, abs=0.06)
    assert audit[-1]['total_hold_s'] >= 7.0
    if interrupt_at in ('write_pass_after', 'close_audit'):
        pass_indices = [i for i, r in enumerate(audit) if r['status'] == 'pass']
        assert pass_indices
        assert audit[pass_indices[-1] + 1]['status'] == 'revoked'


def test_hold_time_continuous_with_incomplete_tail_at_handoff(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.04)
    end = 100
    flat_yaw = None
    partial_start = None
    partial_done = False
    sent = []

    def feed():
        nonlocal end, flat_yaw, partial_done
        if partial_start is not None and not partial_done:
            if clock.now - partial_start < 0.40:
                return
            partial_done = True
            with log.open('a', encoding='utf-8') as out:
                out.write(f',{math.radians(flat_yaw)}\n')
            end += 1
            return
        _, *holds = records(log)
        stop = end + 5
        if not holds:
            append(log, end, stop, slope=0.04)
        else:
            if flat_yaw is None:
                flat_yaw = 0.04 * (end - 1) / 100
            append(log, end, stop, slope=0.0, yaw_offset=flat_yaw)
        end = stop

    orig_check = gate._check_samples

    def inject_partial_on_pass(*args, **kwargs):
        nonlocal partial_start
        res = orig_check(*args, **kwargs)
        if res['status'] == 'pass' and partial_start is None:
            partial_start = clock.now
            with log.open('a', encoding='utf-8') as out:
                out.write(f'{10000*end},{end},11,-5,8,90,1,0,0,0')
        return res

    def sender(executable, argv):
        sent.append((records(log), clock.now))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gate, '_check_samples', inject_partial_on_pass)
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '8.4'])
    assert done.value.code == 0
    [(audit, sent_at)] = sent
    assert partial_done
    start, hold, final = audit[0], audit[1], audit[-1]
    assert hold['status'] == 'hold' and final['status'] == 'pass'
    expected_hold = sent_at - (hold['pi_epoch_s'] - start['pi_epoch_s'])
    assert final['total_hold_s'] == pytest.approx(expected_hold, abs=0.05)


def test_hold_time_not_dropped_with_incomplete_tail_at_audit_close(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.04)
    end = 100
    flat_yaw = None
    partial_start = None
    partial_done = False
    sent = []

    def feed():
        nonlocal end, flat_yaw, partial_done
        if partial_start is not None and not partial_done:
            if clock.now - partial_start < 0.40:
                return
            partial_done = True
            with log.open('a', encoding='utf-8') as out:
                out.write(f',{math.radians(flat_yaw)}\n')
            end += 1
            return
        _, *holds = records(log)
        stop = end + 5
        if not holds:
            append(log, end, stop, slope=0.04)
        else:
            if flat_yaw is None:
                flat_yaw = 0.04 * (end - 1) / 100
            append(log, end, stop, slope=0.0, yaw_offset=flat_yaw)
        end = stop

    orig_open_audit = gui.open_audit

    class PartialOnClose:
        def __init__(self, inner):
            self._inner = inner

        def __enter__(self):
            self._inner.__enter__()
            return self

        def __exit__(self, *exc):
            nonlocal partial_start
            res = self._inner.__exit__(*exc)
            if partial_start is None and flat_yaw is not None:
                partial_start = clock.now
                with log.open('a', encoding='utf-8') as out:
                    out.write(f'{10000*end},{end},11,-5,8,90,1,0,0,0')
                clock.now += 0.40
            return res

        def __getattr__(self, name):
            return getattr(self._inner, name)

    def sender(executable, argv):
        sent.append((records(log), clock.now))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gui, 'open_audit', lambda p: PartialOnClose(orig_open_audit(p)))
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '8.4'])
    assert done.value.code == 0
    [(audit, sent_at)] = sent
    start, hold, final = audit[0], audit[1], audit[-1]
    assert hold['status'] == 'hold' and final['status'] == 'pass'
    expected_hold = final['pi_epoch_s'] - hold['pi_epoch_s']
    assert final['total_hold_s'] == pytest.approx(expected_hold, abs=0.05)


# --- Written by Claude (CODE_CODEX, 29/11): C14V4-1, C14V3-3, C14V3-4 (Sol vong 4) ---


def _eof_hook(log, gate_passed_ref, on_eof):
    """open() hook: after the gate passed, the first readline() that hits EOF in the next
    'rb' open of the CSV calls on_eof(), i.e. bytes land before the final size probe."""
    real_open = builtins.open
    state = {'fired': False}

    class EofHookFile:
        def __init__(self, inner):
            self._inner = inner

        def __enter__(self):
            self._inner.__enter__()
            return self

        def __exit__(self, *exc):
            return self._inner.__exit__(*exc)

        def readline(self, *args):
            line = self._inner.readline(*args)
            if not line and not state['fired']:
                state['fired'] = True
                on_eof()
            return line

        def __getattr__(self, name):
            return getattr(self._inner, name)

    def hooked_open(file, mode='r', *args, **kwargs):
        f = real_open(file, mode, *args, **kwargs)
        if str(file) == str(log) and mode == 'rb' and gate_passed_ref[0] and not state['fired']:
            return EofHookFile(f)
        return f

    return hooked_open, state


@pytest.mark.parametrize('row', ['motor_off', 'yaw_row', 'partial'])
def test_row_after_eof_before_final_size_probe_is_parsed_before_pass(log, clock, monkeypatch, row):
    """C14V4-1: a row appended after readline() returned EOF and before the final size probe."""
    append(log, 0, 100, slope=0.01)
    end = 100
    motor = 1
    pending_tail = None
    gate_passed = [False]
    sent = []

    def feed():
        nonlocal end, pending_tail
        if pending_tail is not None:
            with log.open('a', encoding='utf-8') as out:
                out.write(pending_tail)
            pending_tail = None
            end += 1
        append(log, end, end + 5, slope=0.01, motor=motor)
        end += 5

    def inject():
        nonlocal end, motor, pending_tail
        yaw = math.radians(0.01 * end / 100 + (0.5 if row == 'yaw_row' else 0.0))
        line = f'{10000*end},{end},11,-5,8,90,{0 if row == "motor_off" else 1},0,0,0,{yaw}\n'
        with builtins.open(log, 'a', encoding='utf-8') as out:
            if row == 'partial':
                cut = line.index(',', line.index(',') + 1)
                out.write(line[:cut])
                pending_tail = line[cut:]
                return
            out.write(line)
        end += 1
        if row == 'motor_off':
            motor = 0

    orig_check = gate._check_samples

    def track_pass(*args, **kwargs):
        res = orig_check(*args, **kwargs)
        if res['status'] == 'pass':
            gate_passed[0] = True
        return res

    def sender(executable, argv):
        sent.append((records(log), gate.check(log), log.read_bytes().endswith(b'\n')))
        raise SystemExit(0)

    hooked_open, hook = _eof_hook(log, gate_passed, inject)
    clock.on_sleep = feed
    monkeypatch.setattr(gate, '_check_samples', track_pass)
    monkeypatch.setattr(builtins, 'open', hooked_open)
    monkeypatch.setattr(gui.os, 'execvp', sender)
    try:
        code = gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    except SystemExit as done:
        code = done.code
    assert hook['fired']
    if row == 'motor_off':
        assert code == 3 and not sent
        final = records(log)[-1]
        assert final['status'] == 'timeout' and 'motor_on' in final['reason']
        return
    assert code == 0
    [(audit, independent, ends_with_newline)] = sent
    assert ends_with_newline
    assert audit[-1]['status'] == 'pass'
    assert audit[-1]['window_end_us'] == independent['window_end_us']
    assert audit[-1]['slope_deg_s'] == pytest.approx(independent['slope_deg_s'], abs=1e-9)


def test_write_record_is_one_write_call():
    """C14V3-4: body and newline in one write, so Ctrl-C cannot split a record."""
    calls = []

    class Spy:
        def write(self, text):
            calls.append(text)

        def flush(self):
            pass

    gui.write_record(Spy(), status='pass', reason='x')
    assert len(calls) == 1
    assert calls[0].endswith('\n') and json.loads(calls[0])['status'] == 'pass'


def _pass_quickly(log, clock):
    append(log, 0, 100, slope=0.01)
    end = 100

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.01)
        end += 5

    clock.on_sleep = feed


def test_cut_pass_record_is_ended_and_revoked_on_ctrl_c(log, clock, monkeypatch):
    """C14V3-4: a pass record cut mid-line by Ctrl-C does not glue onto the cancelled record."""
    _pass_quickly(log, clock)
    orig_write = gui.write_record

    def cut_pass(stream, **fields):
        if fields.get('status') == 'pass':
            body = json.dumps({'pi_epoch_s': 0.0, **fields}, allow_nan=False)
            stream.write(body[:len(body) // 2])
            stream.flush()
            raise KeyboardInterrupt()
        orig_write(stream, **fields)

    monkeypatch.setattr(gui, 'write_record', cut_pass)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 130
    lines = Path(str(log) + '.l140.jsonl').read_text(encoding='utf-8').splitlines()
    tail = [json.loads(line) for line in lines[-2:]]
    assert [r['status'] for r in tail] == ['revoked', 'cancelled']
    assert 'total_hold_s' in tail[-1]


def test_ctrl_c_at_exec_records_cancelled_and_returns_130(log, clock, monkeypatch):
    """C14V3-4: KeyboardInterrupt at the execvp call does not escape main or leave pass last."""
    _pass_quickly(log, clock)

    def interrupted_exec(executable, argv):
        raise KeyboardInterrupt()

    monkeypatch.setattr(gui.os, 'execvp', interrupted_exec)
    try:
        code = gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    except KeyboardInterrupt:
        pytest.fail('KeyboardInterrupt at execvp escaped main')
    assert code == 130
    audit = records(log)
    assert [r['status'] for r in audit[-3:]] == ['pass', 'revoked', 'cancelled']


def test_exec_failure_revokes_pass_and_ends_on_error(log, clock, monkeypatch):
    """C14V3-3: missing interpreter (execvp OSError) -> exit 2, audit ends revoked, error."""
    _pass_quickly(log, clock)

    def missing_interpreter(executable, argv):
        raise FileNotFoundError(2, 'No such file or directory', executable)

    monkeypatch.setattr(gui.os, 'execvp', missing_interpreter)
    try:
        code = gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    except OSError:
        pytest.fail('execvp OSError escaped main')
    assert code == 2
    audit = records(log)
    assert [r['status'] for r in audit[-3:]] == ['pass', 'revoked', 'error']
    assert 'total_hold_s' in audit[-1]


def test_audit_close_error_after_pass_revokes_and_ends_on_error(log, clock, monkeypatch):
    """C14V3-3: close() of the audit fails after pass was flushed -> no send, audit ends on error."""
    _pass_quickly(log, clock)
    orig_open_audit = gui.open_audit
    sent = []

    class FailOnClose:
        def __init__(self, inner):
            self._inner = inner

        def __enter__(self):
            self._inner.__enter__()
            return self

        def __exit__(self, *exc):
            self._inner.__exit__(*exc)
            if exc[0] is None:
                raise OSError(5, 'Input/output error on close')
            return False

        def __getattr__(self, name):
            return getattr(self._inner, name)

    def sender(executable, argv):
        sent.append(argv)
        raise SystemExit(0)

    monkeypatch.setattr(gui, 'open_audit', lambda p: FailOnClose(orig_open_audit(p)))
    monkeypatch.setattr(gui.os, 'execvp', sender)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9']) == 2
    assert not sent
    audit = records(log)
    assert [r['status'] for r in audit[-3:]] == ['pass', 'revoked', 'error']


def _pass_and_capture(log, clock, monkeypatch, args):
    """Run main to the sender exec on a log that passes the gate at once; return the exec argv."""
    append(log, 0, 800, slope=0)
    end = 800

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0)
        end += 5

    sent = []

    def sender(executable, argv):
        sent.append(argv)
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--sender', 'stub.py', *args])
    assert done.value.code == 0
    return sent[0], records(log)[0]


@pytest.mark.parametrize('task', ['O1-K1', 'O1-K2'])
def test_final_set_task_passes_allow_final_set_to_sender(log, clock, monkeypatch, task):
    argv, start = _pass_and_capture(log, clock, monkeypatch, ['--o1', task, '--allow-final-set'])
    assert argv[1:] == ['stub.py', '--ip', '192.168.1.69', '--o1', task, '--allow-final-set']
    assert start['allow_final_set'] is True


def test_figure8_send_keeps_exact_sender_args(log, clock, monkeypatch):
    argv, start = _pass_and_capture(log, clock, monkeypatch, ['--o1', 'O1-F05'])
    assert argv[1:] == ['stub.py', '--ip', '192.168.1.69', '--o1', 'O1-F05']
    assert start['allow_final_set'] is False


@pytest.mark.parametrize('task', ['O1-K1', 'O1-K2'])
def test_final_set_task_without_flag_stops_before_the_gate(log, clock, capsys, task):
    append(log, 0, 800, slope=0)
    with pytest.raises(SystemExit) as exc:
        gui.main(['--csv', str(log), '--o1', task])
    assert exc.value.code == 2
    assert not list(log.parent.glob('*.jsonl'))
    assert '--allow-final-set' in capsys.readouterr().err
