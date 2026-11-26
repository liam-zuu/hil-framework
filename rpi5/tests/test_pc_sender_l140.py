"""L140 option checks, sender ordering and read-only replay of C8 logs."""

import io
import json
from pathlib import Path
import runpy
import subprocess
import sys
from types import SimpleNamespace
from urllib.parse import unquote

import pytest

import pc_sender as ps

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools import l140_yaw_gate, o1_cmd_path
from tools.tests.test_l140_yaw_gate import C8_ROOT, REAL_RUNS, pre_run_csv, still_rows, write_log


IP = '127.0.0.1'
TASK = 'O1-F02'
O1 = ('--o1', TASK)
SPECIAL_TEXT = 'giữ, yaw=0.02\nthử lại 100%'
SENDER_LOG = Path('D:/CLAUDE_THESIS/05_DATA/results/C8/2026-11-25_run07/pi/'
                  'C8-L-F08-2_lai1/C8-L-F08-2_lai1_sender.txt')


def forbidden(*args, **kwargs):
    pytest.fail('called a sender step that should have been skipped')


def run_cli(monkeypatch, *args):
    monkeypatch.setattr(sys, 'argv', ['pc_sender.py', '--ip', IP, *args])
    runpy.run_path(ps.__file__, run_name='__main__')


@pytest.fixture
def no_packets_or_gain(monkeypatch):
    monkeypatch.setattr(ps.socket, 'socket', forbidden)
    monkeypatch.setattr(subprocess, 'run', forbidden)


class GateClock:
    def __init__(self):
        self.now = 0.0
        self.sleeps = []
        self.after_sleep = lambda: None

    def monotonic(self):
        return self.now

    def sleep(self, delay):
        self.sleeps.append(delay)
        self.now += delay
        assert self.now <= 10, 'L140 polling exceeded the test time budget'
        self.after_sleep()


@pytest.fixture
def gate_clock(monkeypatch):
    clock = GateClock()
    fake_time = SimpleNamespace(**{**vars(ps.time), 'monotonic': clock.monotonic, 'sleep': clock.sleep})
    monkeypatch.setattr(ps, 'time', fake_time)
    monkeypatch.setattr(l140_yaw_gate, 'time', fake_time)
    monkeypatch.setattr(ps, '_l140_gate', lambda: l140_yaw_gate)
    return clock


def extend_log(path, *, offset=751, motor_on=1):
    write_log(path, still_rows(1, start_us=10_000_000 + 10_000 * offset, seq=offset, motor_on=motor_on),
              append=True)


@pytest.mark.parametrize(('args', 'message'), [
    (O1, 'requires exactly one'),
    ((*O1, '--l140-csv', 'log.csv', '--khong-l140', 'reason'), 'requires exactly one'),
    ((*O1, '--khong-l140', ''), 'requires a nonempty reason'),
    ((*O1, '--khong-l140', ' \t\n'), 'requires a nonempty reason'),
    (('--l140-csv', 'log.csv'), '--l140-csv goes with --o1'),
    (('--khong-l140', 'reason'), '--khong-l140 goes with --o1'),
    (('--l140-json', 'record.json'), '--l140-json goes with --o1'),
    (('--l140-nguong', '0'), '--l140-nguong goes with --o1'),
    (('--l140-het-gio', '0'), '--l140-het-gio goes with --o1'),
    (('--l140-poll', '0.5'), '--l140-poll goes with --o1'),
    # CODE_CODEX 26/11 (Claude check of the Codex round): the numbers are refused before any gain step
    ((*O1, '--l140-csv', 'log.csv', '--l140-nguong', '-0.01'), '--l140-nguong -0.01: must be finite'),
    ((*O1, '--l140-csv', 'log.csv', '--l140-nguong', 'nan'), '--l140-nguong nan: must be finite'),
    ((*O1, '--l140-csv', 'log.csv', '--l140-het-gio', 'inf'), '--l140-het-gio inf: must be finite'),
    ((*O1, '--l140-csv', 'log.csv', '--l140-poll', '0'), '--l140-poll 0.0: must be finite and > 0'),
])
def test_invalid_cli(args, message, monkeypatch, capsys, no_packets_or_gain):
    with pytest.raises(SystemExit) as exc:
        run_cli(monkeypatch, *args)
    captured = capsys.readouterr()
    assert exc.value.code == 2
    assert 'error: ' in captured.err and message in captured.err
    assert captured.out == ''


@pytest.mark.parametrize('explicit', [False, True])
def test_existing_json_refuses_before_gain_setup(explicit, tmp_path, monkeypatch, capsys, no_packets_or_gain):
    csv_path = tmp_path / 'log.csv'
    json_path = tmp_path / ('explicit.json' if explicit else 'log.csv.l140.json')
    json_path.write_bytes(b'previous result')
    json_args = ('--l140-json', str(json_path)) if explicit else ()
    gain_dir = tmp_path / 'gain'
    with pytest.raises(SystemExit) as exc:
        run_cli(monkeypatch, *O1, '--l140-csv', str(csv_path), *json_args, '--gain-query-dir', str(gain_dir))
    assert exc.value.code == 2
    assert 'file already exists' in capsys.readouterr().err
    assert not gain_dir.exists()
    assert json_path.read_bytes() == b'previous result'


def test_json_cannot_be_the_input_csv(tmp_path, monkeypatch, capsys, no_packets_or_gain):
    csv_path = str(tmp_path / 'log.csv')
    with pytest.raises(SystemExit) as exc:
        run_cli(monkeypatch, *O1, '--l140-csv', csv_path, '--l140-json', csv_path)
    assert exc.value.code == 2
    assert '--l140-json must differ from --l140-csv' in capsys.readouterr().err


@pytest.mark.parametrize('name', (*ps.QUERY_NAMES, ps.SWA_QUERY_NAME, ps.ACK_NAME))
def test_json_gain_collision_is_rejected_before_gain(tmp_path, name, monkeypatch, capsys, no_packets_or_gain):
    gain_dir = tmp_path / 'gain'
    json_path = str(gain_dir / '..' / 'gain' / name)
    with pytest.raises(SystemExit) as exc:
        run_cli(monkeypatch, *O1, '--l140-csv', str(tmp_path / 'log.csv'), '--l140-json', json_path,
                '--gain-query-dir', str(gain_dir))
    assert exc.value.code == 2
    captured = capsys.readouterr()
    assert '--l140-json' in captured.err and name in captured.err
    assert captured.out == '' and not gain_dir.exists()


@pytest.mark.parametrize('flags', [('--k', 'x'), ('--kh=x',), ('--k=x', '--khong-l140=x')])
def test_bypass_abbreviation_is_rejected(flags, monkeypatch, capsys, no_packets_or_gain):
    with pytest.raises(SystemExit) as exc:
        run_cli(monkeypatch, *O1, *flags)
    assert exc.value.code == 2
    captured = capsys.readouterr()
    assert '--khong-l140' in captured.err and 'in full' in captured.err
    assert captured.out == ''


def test_full_bypass_with_equals_and_old_abbreviation_parse(monkeypatch, capsys, no_packets_or_gain):
    with pytest.raises(SystemExit) as exc:
        run_cli(monkeypatch, '--o1', 'O1-K1', '--khong-l140=x', '--w', '0')
    assert exc.value.code == 2
    assert 'only with --allow-final-set' in capsys.readouterr().err


@pytest.mark.parametrize('bypass', [False, True])
@pytest.mark.parametrize('pause_swa', [False, True])
def test_final_task_is_rejected_after_gain_before_l140(bypass, pause_swa, tmp_path):
    steps, lines = [], []
    l140_options = {'khong_l140': 'bench'} if bypass else {'l140_csv': tmp_path / 'log.csv'}
    with pytest.raises(ps.ScheduleError, match='only with --allow-final-set'):
        ps.o1_main(IP, 'O1-K1', str(tmp_path), 'gain.json', False, pause_swa=pause_swa, **l140_options,
                   set_gain=lambda *args: steps.append('set') or 0,
                   query=lambda ip, path: steps.append(Path(path).name) or 0,
                   ack_check=lambda d: steps.append('ack'), before_check=lambda d: steps.append('before_check'),
                   inp=lambda prompt: steps.append('Enter') or '', swa_check=lambda d: steps.append('swa_check'),
                   wait_gate=forbidden, run_test=forbidden, out=lines.append)
    # pause_swa: refused before anything, as before L140 (the operator never turns SWA on for a refused task;
    # test_pc_sender_wait_swa.test_pause_checks_the_schedule_before_anything). Otherwise after the gain steps.
    expected = [] if pause_swa else ['set', 'gain_query_before.txt', 'ack']
    assert steps == expected
    assert not any(line.startswith('#l140,') for line in lines)
    assert not (tmp_path / 'log.csv.l140.json').exists()


def test_closed_csv_cannot_confirm_pass(tmp_path, gate_clock):
    path = tmp_path / 'log.csv'
    write_log(path, still_rows())
    assert l140_yaw_gate.check(path)['status'] == 'pass'
    sends, lines = [], []

    code = ps.o1_main(IP, TASK, None, None, False, l140_csv=path, l140_poll=0.25, l140_het_gio=0.6,
                      run_test=lambda *args, **kwargs: sends.append('packet'), out=lines.append)

    assert (code, sends) == (2, [])
    assert gate_clock.sleeps == pytest.approx([0.25, 0.25, 0.1])
    saved = json.loads((tmp_path / 'log.csv.l140.json').read_text(encoding='utf-8'))
    assert saved['status'] == 'hold' and saved['timed_out'] and saved['waiting_s'] == pytest.approx(0.6)
    assert saved['first_pass']['status'] == saved['confirmation']['status'] == 'pass'
    assert saved['first_pass']['window_end_us'] == saved['confirmation']['window_end_us']
    fields = o1_cmd_path._kv(lines[-1])
    assert fields['xac_nhan'] == '0' and fields['window_end_us'] == str(saved['confirmation']['window_end_us'])
    assert 'log khong lon them' in unquote(fields['reason'])


def test_motor_off_in_new_complete_row_prevents_sending(tmp_path, gate_clock):
    path = tmp_path / 'log.csv'
    write_log(path, still_rows())
    extend_log(path, motor_on=0)
    gate_clock.after_sleep = lambda: extend_log(path, offset=752, motor_on=0)
    sends, lines = [], []

    code = ps.o1_main(IP, TASK, None, None, False, l140_csv=path, l140_poll=0.25, l140_het_gio=0.25,
                      run_test=lambda *args, **kwargs: sends.append('packet'), out=lines.append)

    assert (code, sends) == (2, [])
    assert l140_yaw_gate.check(path)['status'] == 'pass'
    saved = json.loads((tmp_path / 'log.csv.l140.json').read_text(encoding='utf-8'))
    assert saved['status'] == 'hold' and saved['timed_out']
    assert saved['confirmation']['window_end_us'] > saved['first_pass']['window_end_us']
    assert saved['confirmation']['motor_on'] == 0           # an integer since L140R2-5
    assert 'motor_on=0' in unquote(o1_cmd_path._kv(lines[-1])['reason'])


def test_late_copy_of_an_older_row_cannot_hide_motor_off(tmp_path, gate_clock):
    """L140R2-2 (review round 2): a new motor-off sample, then a late copy of the older motor-on sample as the last
    physical row; motor_on is the one of the newest sample (largest timestamp_us, copies ignored), so no send."""
    path = tmp_path / 'log.csv'
    write_log(path, still_rows())

    def tail():
        extend_log(path, offset=751 + len(gate_clock.sleeps), motor_on=0)
        extend_log(path, offset=750, motor_on=1)            # the very text of row 750 (motor on), arriving late
    gate_clock.after_sleep = tail
    sends, lines = [], []

    code = ps.o1_main(IP, TASK, None, None, False, l140_csv=path, l140_poll=0.25, l140_het_gio=0.6,
                      run_test=lambda *args, **kwargs: sends.append('packet'), out=lines.append)

    assert path.read_text(encoding='utf-8').splitlines()[-1].endswith(',1')   # the last physical row: motor on
    assert (code, sends) == (2, [])
    saved = json.loads((tmp_path / 'log.csv.l140.json').read_text(encoding='utf-8'))
    assert saved['status'] == 'hold' and saved['confirmation']['motor_on'] == 0
    assert 'motor_on=0' in unquote(o1_cmd_path._kv(lines[-1])['reason'])


def test_motor_on_is_read_as_an_integer(tmp_path, gate_clock):
    """L140R2-5 (review round 2): agv_logger keeps the text of an integer field ('01' is 1); the gate confirms."""
    path = tmp_path / 'log.csv'
    write_log(path, still_rows())
    gate_clock.after_sleep = lambda: write_log(
        path, still_rows(1, start_us=10_000_000 + 10_000 * (751 + len(gate_clock.sleeps)),
                         seq=751 + len(gate_clock.sleeps), motor_on='01'), append=True)
    sends, lines = [], []

    code = ps.o1_main(IP, TASK, None, None, False, l140_csv=path, l140_poll=0.25, l140_het_gio=2,
                      run_test=lambda *args, **kwargs: sends.append('packet'), out=lines.append)

    assert path.read_text(encoding='utf-8').splitlines()[-1].endswith(',01')
    assert (code, sends) == (0, ['packet'])
    saved = json.loads((tmp_path / 'log.csv.l140.json').read_text(encoding='utf-8'))
    assert saved['status'] == 'pass' and saved['confirmation']['motor_on'] == 1


def test_missing_motor_column_is_an_error(tmp_path, gate_clock):
    path = tmp_path / 'log.csv'
    write_log(path, still_rows())
    path.write_text('\n'.join(line.rsplit(',', 1)[0] for line in path.read_text().splitlines()) + '\n',
                    encoding='utf-8')
    assert l140_yaw_gate.check(path)['status'] == 'pass'
    sends, lines = [], []

    code = ps.o1_main(IP, TASK, None, None, False, l140_csv=path, l140_het_gio=1,
                      run_test=lambda *args, **kwargs: sends.append('packet'), out=lines.append)

    assert (code, sends) == (2, [])
    assert lines[-1].startswith('#l140,status=error,')
    assert 'missing CSV column: motor_on' in unquote(o1_cmd_path._kv(lines[-1])['reason'])


@pytest.mark.parametrize('bypass', [False, True])
@pytest.mark.parametrize('broken_pipe', [False, True])
def test_sender_flushes_l140_before_first_packet(bypass, broken_pipe, tmp_path, gate_clock, monkeypatch):
    class BufferedStdout(io.StringIO):
        flushed = ''

        def flush(self):
            if broken_pipe:
                raise BrokenPipeError('reader closed')
            self.flushed = self.getvalue()

    stdout = BufferedStdout()
    flushed_at_send = []
    opts = {'khong_l140': 'bench'}
    if not bypass:
        path = tmp_path / 'log.csv'
        write_log(path, still_rows())
        gate_clock.after_sleep = lambda: extend_log(path)
        opts = {'l140_csv': path, 'l140_het_gio': 2}

    def run_test(ip, task, **options):
        sock = SimpleNamespace(sendto=lambda data, addr: flushed_at_send.append(stdout.flushed))
        return ps.test_loop(ip, task, sock=sock, clock=lambda: 0.0, sleep=lambda delay: None, **options)

    with monkeypatch.context() as context:
        context.setattr(sys, 'stdout', stdout)
        if broken_pipe:
            with pytest.raises(BrokenPipeError, match='reader closed'):
                ps.o1_main(IP, TASK, None, None, False, run_test=run_test, **opts)
            assert not flushed_at_send
            return
        code = ps.o1_main(IP, TASK, None, None, False, run_test=run_test, **opts)

    assert code == 0 and flushed_at_send
    assert flushed_at_send[0].startswith('#l140,') and flushed_at_send[0].endswith('\n')
    assert '#test_start' not in flushed_at_send[0]


def decision(status):
    measured = status in ('pass', 'hold')
    return {
        'status': status, 'reason': SPECIAL_TEXT,
        'slope_deg_s': {'pass': 0.01, 'hold': 0.02}.get(status),
        'threshold_deg_s': l140_yaw_gate.DEFAULT_THRESHOLD,
        'window_start_us': 500_000 if measured else None,
        'window_end_us': 7_500_000 if measured else None,
        'lines_used': 701 if measured else 0,
        'duplicates_ignored': 0,
    }


def test_live_csv_confirms_pass_and_writes_l140_before_first_packet(tmp_path, gate_clock):
    csv_path = tmp_path / 'pi,log=1%.csv'
    json_path = tmp_path / 'pi,log=1%.csv.l140.json'
    rows = still_rows(753, slope=0.01)
    rows[-1]['motor_on'] = 0
    write_log(csv_path, rows[:751])
    events = []
    now = 0.0

    def sleep(delay):
        nonlocal now
        now += delay

    def wait_gate(path, **options):
        assert path == csv_path
        assert options == {'threshold': l140_yaw_gate.DEFAULT_THRESHOLD, 'timeout_s': 2.0}
        events.append('gate')
        return l140_yaw_gate.wait(path, **options)

    def append_rows():
        write_log(csv_path, rows[751:752], append=True)
        tail = ','.join(map(str, rows[-1].values()))
        with csv_path.open('ab') as stream:
            stream.write(tail.encode('utf-8'))

    gate_clock.after_sleep = append_rows

    def run_test(ip, task, *, allow_final_set):
        events.append('run')
        saved = json.loads(json_path.read_text(encoding='utf-8'))
        first, confirmed = saved['first_pass'], saved['confirmation']
        assert first['status'] == confirmed['status'] == saved['status'] == 'pass'
        assert first['window_end_us'] == 17_500_000
        assert confirmed['window_end_us'] == saved['window_end_us'] == 17_510_000
        assert confirmed['motor_on'] == 1                   # an integer since L140R2-5
        assert saved['waiting_s'] == 0.5 and not saved['timed_out']
        sock = SimpleNamespace(sendto=lambda data, addr: events.append('packet'))
        return ps.test_loop(ip, task, sock=sock, clock=lambda: now, sleep=sleep, out=events.append,
                            allow_final_set=allow_final_set)

    assert ps.o1_main(IP, TASK, None, None, False, l140_csv=csv_path, l140_het_gio=2.0,
                      wait_gate=wait_gate, run_test=run_test, out=events.append) == 0
    assert gate_clock.sleeps == [0.5]
    assert events.count('run') == 1
    assert events[0] == 'gate' and events[2] == 'run' and events[3].startswith('#test_start,')
    assert events.index('packet') == 4
    assert [line for line in events if line.startswith('#l140,')] == [events[1]]
    assert events[1].startswith('#l140,status=pass,')
    fields = o1_cmd_path._kv(events[1])
    assert fields['window_end_us'] == '17510000' and fields['xac_nhan'] == '1'
    assert float(fields['slope_deg_s']) == pytest.approx(0.01)
    assert unquote(fields['csv']) == str(csv_path) and unquote(fields['json']) == str(json_path)


@pytest.mark.parametrize('timeout', [0.65, 1.0])
def test_confirmation_retries_with_budget_from_first_wait(timeout, tmp_path, gate_clock):
    path = tmp_path / 'log.csv'
    sends = []

    def publish():
        if gate_clock.now == 0.25:
            write_log(path, still_rows())
        elif gate_clock.now == 0.5:
            extend_log(path, motor_on=0)
        elif gate_clock.now == 0.75:
            extend_log(path, offset=752)

    gate_clock.after_sleep = publish
    code = ps.o1_main(IP, TASK, None, None, False, l140_csv=path, l140_poll=0.25, l140_het_gio=timeout,
                      run_test=lambda *args, **kwargs: sends.append('packet'), out=lambda line: None)
    saved = json.loads((tmp_path / 'log.csv.l140.json').read_text(encoding='utf-8'))
    assert saved['first_pass']['waiting_s'] == 0.25
    assert saved['holds'][0]['reason'] == 'motor_on=0'
    if timeout == 0.65:
        assert (code, sends) == (2, [])
        assert saved['waiting_s'] == pytest.approx(timeout) and saved['timed_out']
        assert saved['status'] == 'hold' and saved['reason'] == 'motor_on=0'
    else:
        assert (code, sends) == (0, ['packet'])
        assert saved['waiting_s'] == 0.75 and not saved['timed_out']


@pytest.mark.parametrize('status', ['hold', 'not_ready', 'error', 'interrupted'])
def test_non_pass_writes_json_without_sending_or_querying_after(status, tmp_path):
    csv_path = tmp_path / 'log.csv'
    json_path = tmp_path / 'result.json'
    timed_out = status in ('hold', 'not_ready')
    holds = [{**decision('hold'), 'waiting_s': 1.0}] if status == 'hold' else []
    record = {**decision(status), 'waiting_s': 5.0, 'holds': holds, 'timed_out': timed_out}
    queries, lines = [], []

    def wait_gate(path, **options):
        if status == 'interrupted':
            raise KeyboardInterrupt
        return record

    def query(ip, path):
        queries.append(Path(path).name)
        return 0

    assert ps.o1_main(IP, TASK, str(tmp_path), None, False, l140_csv=csv_path, l140_json=json_path,
                      wait_gate=wait_gate, query=query, run_test=forbidden, out=lines.append) == 2
    assert queries == ['gain_query_before.txt']
    assert len(lines) == 2 and lines[0] == '#gain_query,when=before,exit=0'
    assert lines[1].startswith(f'#l140,status={status},')
    fields = o1_cmd_path._kv(lines[1])
    saved = json.loads(json_path.read_text(encoding='utf-8'))
    if status == 'interrupted':
        assert saved['status'] == 'interrupted' and 'Ctrl-C' in saved['reason']
        assert saved['waiting_s'] >= 0 and saved['holds'] is None
        assert fields['n_hold'] == ''
    else:
        assert saved == record and unquote(fields['reason']) == SPECIAL_TEXT
        assert fields['n_hold'] == str(len(holds))
    assert fields['timed_out'] == str(int(timed_out))
    assert float(fields['waiting_s']) == saved['waiting_s']


def test_cli_forwards_wait_options(tmp_path, monkeypatch, capsys, no_packets_or_gain):
    csv_path = tmp_path / 'log.csv'
    json_path = tmp_path / 'result.json'
    record = {**decision('not_ready'), 'threshold_deg_s': 0.025,
              'waiting_s': 3.0, 'timed_out': True, 'holds': []}

    def wait_gate(path, **options):
        assert path == str(csv_path)
        assert options == {'threshold': 0.025, 'poll_s': 0.1, 'timeout_s': 3.0}
        return record

    monkeypatch.setattr(ps._l140_gate(), 'wait', wait_gate)
    with pytest.raises(SystemExit) as exc:
        run_cli(monkeypatch, *O1, '--l140-csv', str(csv_path), '--l140-json', str(json_path),
                '--l140-nguong', '0.025', '--l140-poll', '0.1', '--l140-het-gio', '3')
    assert exc.value.code == 2
    assert capsys.readouterr().out.startswith('#l140,status=not_ready,')
    assert json.loads(json_path.read_text(encoding='utf-8')) == record


def test_json_created_during_wait_is_not_overwritten(tmp_path, gate_clock):
    json_path = tmp_path / 'log.csv.l140.json'
    csv_path = tmp_path / 'log.csv'
    write_log(csv_path, still_rows())
    gate_clock.after_sleep = lambda: extend_log(csv_path)
    lines = []

    def wait_gate(path, **options):
        json_path.write_bytes(b'other sender')
        return l140_yaw_gate.wait(path, **options)

    assert ps.o1_main(IP, TASK, None, None, False, l140_csv=csv_path, l140_het_gio=2,
                      wait_gate=wait_gate, run_test=forbidden, out=lines.append) == 2
    assert json_path.read_bytes() == b'other sender'
    assert len(lines) == 1 and lines[0].startswith('#l140,status=error,')
    assert 'could not write L140 JSON' in unquote(o1_cmd_path._kv(lines[0])['reason'])


def test_gate_follows_gain_and_swa(tmp_path, gate_clock):
    steps, lines = [], []
    csv_path = tmp_path / 'log.csv'
    write_log(csv_path, still_rows())
    gate_clock.after_sleep = lambda: extend_log(csv_path)

    def query(ip, path):
        steps.append(Path(path).name)
        return 0

    def wait_gate(path, **options):
        steps.append('gate')
        assert lines[-1] == '#gain_query,when=swa,exit=0'
        return l140_yaw_gate.wait(path, **options)

    def run_test(ip, task, **options):
        steps.append('schedule')
        assert lines[-1].startswith('#l140,status=pass,')

    assert ps.o1_main(
        IP, TASK, str(tmp_path), 'gain.json', False, pause_swa=True, l140_csv=csv_path, l140_het_gio=2,
        set_gain=lambda *args: steps.append('set') or 0, query=query,
        ack_check=lambda d: steps.append('ack'), before_check=lambda d: steps.append('before_check'),
        inp=lambda prompt: steps.append('Enter') or '', swa_check=lambda d: steps.append('swa_check'),
        wait_gate=wait_gate, run_test=run_test, out=lines.append,
    ) == 0
    assert steps == ['set', 'gain_query_before.txt', 'ack', 'before_check', 'Enter', ps.SWA_QUERY_NAME,
                     'swa_check', 'gate', 'schedule', 'gain_query_after.txt']


def test_bypass_reason_round_trips_through_kv():
    lines = []
    assert ps.o1_main(IP, TASK, None, None, False, khong_l140=SPECIAL_TEXT, wait_gate=forbidden,
                      run_test=lambda *args, **options: lines.append('#test_start'), out=lines.append) == 0
    assert len(lines) == 2 and lines[1] == '#test_start'
    assert lines[0].startswith('#l140,tat=1,ly_do=') and lines[0].splitlines() == [lines[0]]
    fields = o1_cmd_path._kv(lines[0])
    assert fields.keys() == {'tat', 'ly_do', 'window_end_us', 'xac_nhan'} and fields['tat'] == '1'
    assert fields['window_end_us'] == '' and fields['xac_nhan'] == '0'
    assert unquote(fields['ly_do']) == SPECIAL_TEXT


def test_l140_prefix_preserves_real_sender_readings(tmp_path):
    if not SENDER_LOG.is_file():
        pytest.skip(f'sender log unavailable: {SENDER_LOG}')
    copy = tmp_path / SENDER_LOG.name
    line = ps._l140_line(status='pass', slope_deg_s=0.01, threshold_deg_s=0.015, waiting_s=0.1,
                         n_hold=0, timed_out=0, csv='log.csv', json='log.csv.l140.json')
    copy.write_bytes((line + '\n').encode('ascii') + SENDER_LOG.read_bytes())
    task = 'O1-F08'
    bao = o1_cmd_path.read_sender_bao(SENDER_LOG, task)
    complete = o1_cmd_path.read_sender_complete(SENDER_LOG, task)
    times = o1_cmd_path.read_sender(SENDER_LOG, task)
    assert bao is not None and complete == (True, '') and times is not None
    assert o1_cmd_path.read_sender_bao(copy, task) == bao
    assert o1_cmd_path.read_sender_complete(copy, task) == complete
    assert o1_cmd_path.read_sender(copy, task) == times


@pytest.mark.parametrize(('relative_path', 'status'), REAL_RUNS)
def test_wait_replays_real_pre_run_csv(relative_path, status, tmp_path):
    source = C8_ROOT / relative_path
    if not source.is_file():
        pytest.skip(f'C8 session 2 log unavailable: {source}')
    csv_path = tmp_path / 'pre-run.csv'
    pre_run_csv(source, csv_path)
    decision = l140_yaw_gate.wait(csv_path, timeout_s=0)
    assert decision['status'] == status
    assert decision['timed_out'] is (status == 'hold')
