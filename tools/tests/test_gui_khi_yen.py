"""C14 floor-car send path, using local CSVs and a sender with no network code."""

import builtins
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
import sys
import threading
from types import SimpleNamespace

import pytest

from tools import gui_khi_yen as gui
from tools import l140_yaw_gate as gate


EVENTS = '#fw,env=ladrc\n#gain,ctrl=ADRC\n#us,ev=start,on=0,swb=2000\n'
HEADER = 'timestamp_us,log_seq,fl_count,fr_count,rl_count,rr_count,motor_on,sp_vx,sp_vy,sp_wz,yaw_rad\n'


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


def test_motor_off_during_audit_write_blocks_send(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.01)
    end = 100
    motor = 1

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.01, motor=motor)
        end += 5

    orig_write = gui.write_record

    def motor_off_on_pass(stream, **fields):
        nonlocal end, motor
        orig_write(stream, **fields)
        if fields.get('status') == 'pass' and motor == 1:
            motor = 0
            append(log, end, end + 1, slope=0.01, motor=0)
            end += 1

    clock.on_sleep = feed
    monkeypatch.setattr(gui, 'write_record', motor_off_on_pass)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    audit = records(log)
    assert any(r['status'] == 'revoked' for r in audit)
    assert audit[-1]['status'] == 'timeout'
    assert 'motor_on' in audit[-1]['reason']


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
    pass_written = False
    injected = False

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.01499, motor=motor)
        end += 5

    orig_write = gui.write_record

    def track_pass(stream, **fields):
        nonlocal pass_written
        orig_write(stream, **fields)
        if fields.get('status') == 'pass':
            pass_written = True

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
            if pass_written and not injected and whence == io.SEEK_END:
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
        if str(file) == str(log) and mode == 'rb' and pass_written and not injected:
            return SeekHookFile(f)
        return f

    clock.on_sleep = feed
    monkeypatch.setattr(gui, 'write_record', track_pass)
    monkeypatch.setattr(builtins, 'open', hooked_open)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    assert injected
    audit = records(log)
    assert any(r['status'] == 'revoked' for r in audit)
    assert audit[-1]['status'] == 'timeout'
    assert 'motor_on' in audit[-1]['reason']


def test_row_during_final_recheck_blocks_send(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.01)
    end = 100
    motor = 1
    in_final_confirm = False
    injected_during_recheck = False

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.01, motor=motor)
        end += 5

    orig_write = gui.write_record

    def append_valid_on_pass(stream, **fields):
        nonlocal end, in_final_confirm
        orig_write(stream, **fields)
        if fields.get('status') == 'pass' and not in_final_confirm:
            in_final_confirm = True
            append(log, end, end + 1, slope=0.01, motor=1)
            end += 1

    orig_check = gate._check_samples

    def inject_motor_off_in_recheck(samples, duplicates, threshold, min_still_s, trim_s):
        nonlocal end, motor, injected_during_recheck
        res = orig_check(samples, duplicates, threshold, min_still_s, trim_s)
        if in_final_confirm and not injected_during_recheck and res['status'] == 'pass':
            injected_during_recheck = True
            motor = 0
            append(log, end, end + 1, slope=0.01, motor=0)
            end += 1
        return res

    clock.on_sleep = feed
    monkeypatch.setattr(gui, 'write_record', append_valid_on_pass)
    monkeypatch.setattr(gate, '_check_samples', inject_motor_off_in_recheck)
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    assert injected_during_recheck
    audit = records(log)
    assert any(r['status'] == 'revoked' for r in audit)
    assert audit[-1]['status'] == 'timeout'
    assert 'motor_on' in audit[-1]['reason']


def test_row_during_audit_close_blocks_send(log, clock, monkeypatch):
    append(log, 0, 100, slope=0.01)
    end = 100
    motor = 1
    injected = False

    def feed():
        nonlocal end
        append(log, end, end + 5, slope=0.01, motor=motor)
        end += 5

    orig_open_audit = gui.open_audit

    class CloseHookAudit:
        def __init__(self, inner):
            self._inner = inner

        def __enter__(self):
            self._inner.__enter__()
            return self

        def __exit__(self, *exc):
            nonlocal end, motor, injected
            res = self._inner.__exit__(*exc)
            if not injected:
                injected = True
                motor = 0
                append(log, end, end + 1, slope=0.01, motor=0)
                end += 1
            return res

        def __getattr__(self, name):
            return getattr(self._inner, name)

    clock.on_sleep = feed
    monkeypatch.setattr(gui, 'open_audit', lambda p: CloseHookAudit(orig_open_audit(p)))
    assert gui.main(['--csv', str(log), '--o1', 'O1-F08', '--het-gio', '9']) == 3
    assert injected
    audit = records(log)
    assert any(r['status'] == 'revoked' for r in audit)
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

    orig_write = gui.write_record

    def append_row_on_first_pass(stream, **fields):
        nonlocal end, injected
        orig_write(stream, **fields)
        if fields.get('status') == 'pass' and not injected:
            injected = True
            # Append one valid row with +0.5 deg bump -> slope ~0.010610 (still <= 0.015, pass).
            yaw = math.radians(0.01 * end / 100 + 0.5)
            with log.open('a', encoding='utf-8') as out:
                out.write(f'{10000*end},{end},11,-5,8,90,1,0,0,0,{yaw}\n')
            end += 1

    def sender(executable, argv):
        sent.append((records(log), gate.check(log)))
        raise SystemExit(0)

    clock.on_sleep = feed
    monkeypatch.setattr(gui, 'write_record', append_row_on_first_pass)
    monkeypatch.setattr(gui.os, 'execvp', sender)
    with pytest.raises(SystemExit) as done:
        gui.main(['--csv', str(log), '--o1', 'O1-F08', '--sender', 'stub.py', '--het-gio', '9'])
    assert done.value.code == 0
    [(audit, independent)] = sent
    assert injected
    assert audit[-1]['status'] == 'pass'
    assert audit[-1]['window_end_us'] == independent['window_end_us']
    assert audit[-1]['slope_deg_s'] == pytest.approx(independent['slope_deg_s'], abs=1e-9)
    assert any(r['status'] == 'revoked' for r in audit)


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
