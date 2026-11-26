"""L140 option checks, sender ordering and read-only replay of C8 logs."""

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
from tools.tests.test_l140_yaw_gate import C8_ROOT, REAL_RUNS, pre_run_csv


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


def test_pass_writes_l140_before_the_first_packet(tmp_path):
    csv_path = tmp_path / 'pi,log=1%.csv'
    json_path = tmp_path / 'pi,log=1%.csv.l140.json'
    record = {**decision('pass'), 'waiting_s': 1.5, 'timed_out': False,
              'holds': [{**decision('hold'), 'waiting_s': 0.5}]}
    events = []
    now = 0.0

    def sleep(delay):
        nonlocal now
        now += delay

    def wait_gate(path, **options):
        assert path == csv_path
        assert options == {'threshold': l140_yaw_gate.DEFAULT_THRESHOLD, 'timeout_s': None}
        events.append('gate')
        return record

    def run_test(ip, task, *, allow_final_set):
        events.append('run')
        assert json.loads(json_path.read_text(encoding='utf-8')) == record
        sock = SimpleNamespace(sendto=lambda data, addr: events.append('packet'))
        return ps.test_loop(ip, task, sock=sock, clock=lambda: now, sleep=sleep, out=events.append,
                            allow_final_set=allow_final_set)

    assert ps.o1_main(IP, TASK, None, None, False, l140_csv=csv_path,
                      wait_gate=wait_gate, run_test=run_test, out=events.append) == 0
    assert events.count('run') == 1
    assert events[0] == 'gate' and events[2] == 'run' and events[3].startswith('#test_start,')
    assert events.index('packet') == 4
    assert [line for line in events if line.startswith('#l140,')] == [events[1]]
    assert events[1].startswith('#l140,status=pass,')
    fields = o1_cmd_path._kv(events[1])
    assert {key: unquote(value) for key, value in fields.items()} == {
        'status': 'pass', 'slope_deg_s': '0.01', 'threshold_deg_s': '0.015', 'waiting_s': '1.5',
        'n_hold': '1', 'timed_out': '0', 'csv': str(csv_path), 'json': str(json_path), 'reason': SPECIAL_TEXT,
    }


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


def test_json_created_during_wait_is_not_overwritten(tmp_path):
    json_path = tmp_path / 'log.csv.l140.json'
    lines = []

    def wait_gate(path, **options):
        json_path.write_bytes(b'other sender')
        return decision('pass')

    assert ps.o1_main(IP, TASK, None, None, False, l140_csv=tmp_path / 'log.csv',
                      wait_gate=wait_gate, run_test=forbidden, out=lines.append) == 2
    assert json_path.read_bytes() == b'other sender'
    assert len(lines) == 1 and lines[0].startswith('#l140,status=error,')
    assert 'could not write L140 JSON' in unquote(o1_cmd_path._kv(lines[0])['reason'])


def test_gate_follows_gain_and_swa(tmp_path):
    steps, lines = [], []

    def query(ip, path):
        steps.append(Path(path).name)
        return 0

    def wait_gate(path, **options):
        steps.append('gate')
        assert lines[-1] == '#gain_query,when=swa,exit=0'
        return decision('pass')

    def run_test(ip, task, **options):
        steps.append('schedule')
        assert lines[-1].startswith('#l140,status=pass,')

    assert ps.o1_main(
        IP, TASK, str(tmp_path), 'gain.json', False, pause_swa=True, l140_csv=tmp_path / 'log.csv',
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
    assert fields.keys() == {'tat', 'ly_do'} and fields['tat'] == '1'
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
def test_sender_replays_real_pre_run_csv(relative_path, status, tmp_path):
    source = C8_ROOT / relative_path
    if not source.is_file():
        pytest.skip(f'C8 session 2 log unavailable: {source}')
    csv_path = tmp_path / 'pre-run.csv'
    pre_run_csv(source, csv_path)
    expected = l140_yaw_gate.check(csv_path)
    assert expected['status'] == status
    runs, lines = [], []

    code = ps.o1_main(IP, TASK, None, None, False, l140_csv=csv_path, l140_het_gio=0,
                      run_test=lambda ip, task, **options: runs.append(task), out=lines.append)

    saved = json.loads((tmp_path / 'pre-run.csv.l140.json').read_text(encoding='utf-8'))
    waiting_s = saved.pop('waiting_s')
    assert saved.pop('timed_out') is (status == 'hold')
    assert saved.pop('holds') == ([{**expected, 'waiting_s': waiting_s}] if status == 'hold' else [])
    assert saved == expected
    assert len(lines) == 1 and lines[0].startswith(f'#l140,status={status},')
    assert (code, runs) == ((0, [TASK]) if status == 'pass' else (2, []))
