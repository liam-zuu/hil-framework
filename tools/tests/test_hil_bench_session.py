"""tools/hil_bench_session.py: the pure judging functions (no serial port, no SSH)."""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'rpi5'))
from protocol import FRAME_SIZE as FRAME_LEN  # noqa: E402  RS-4 P1: 48-byte frames
import hil_bench_session as hb  # noqa: E402
from protocol import encode_state, encode_torques  # noqa: E402


def frames(n=4000, v=0.2, w=0.2, ref_from=500, duty=0.2, jump_at=None):
    """Circle: the plant follows the setpoint exactly; MOSI carries world-frame velocity like hil_node."""
    mosi, miso = np.zeros((n, FRAME_LEN), np.uint8), np.zeros((n, FRAME_LEN), np.uint8)
    th = 0.0
    for k in range(n):
        on = k >= ref_from
        vb, wz = (v, w) if on else (0.0, 0.0)
        th = (th + wz * 1e-3 + math.pi) % (2 * math.pi) - math.pi
        st = [vb / 0.0485] * 4 + [0.0, 0.0, th, vb * math.cos(th), vb * math.sin(th), wz]
        mosi[k] = np.frombuffer(encode_state(st, traj_ref=(v, 0.0, w) if on else (0.0, 0.0, 0.0), seq=k & 0xFF), np.uint8)
        d = duty if on else 0.0
        if jump_at is not None and k == jump_at:
            d = 0.9
        b = encode_torques([d] * 4)
        miso[k, :len(b)] = np.frombuffer(b, np.uint8)
    return np.arange(n, dtype=np.int64) * 1_000_000, mosi, miso


def test_tracking_body_frame():
    t, mosi, miso = frames()
    r = hb.tracking(t, mosi, miso)
    assert r['moving_frames'] > 2000
    assert r['body'][0] == pytest.approx(0.2, abs=2e-3) and r['body'][2] == pytest.approx(0.2, abs=2e-3)
    assert r['rms_err'][0] < 3e-3 and r['rms_err'][1] < 3e-3     # world-frame vx alone would be ~0.2 off
    assert r['duty_max'] == pytest.approx(0.2, abs=1e-3) and r['duty_sat'] == 0


def test_tracking_duty_jump_reported():
    t, mosi, miso = frames(jump_at=3000)
    assert hb.tracking(t, mosi, miso)['duty_step_max'] == pytest.approx(0.7, abs=1e-3)


def test_tracking_no_setpoint():
    t, mosi, miso = frames(ref_from=10**9)
    assert hb.tracking(t, mosi, miso)['moving_frames'] == 0


def _rows(n=600, spike_at=None, motor_on_from=0):
    out = []
    for i in range(n):
        rpm = 40.0 + (25.0 if spike_at is not None and i == spike_at else 0.0)
        out.append(dict(motor_on='1' if i >= motor_on_from else '0', sp_vx='0.2', sp_vy='0', sp_wz='0',
                        fl_rpm=str(rpm), fr_rpm='40', rl_rpm='40', rr_rpm='40'))
    return out


def test_rpm_spike_found_and_clean():
    r = hb.rpm_spikes(_rows(spike_at=300))
    assert r['wheels']['fl']['over10'] == 1 and r['wheels']['fl']['dev_max'] == pytest.approx(25.0)
    assert r['wheels']['fr']['over10'] == 0
    assert hb.rpm_spikes(_rows())['wheels']['fl']['dev_max'] == 0.0
    assert hb.rpm_spikes(_rows(spike_at=50))['wheels']['fl']['over10'] == 0      # first 1 s skipped
    assert hb.rpm_spikes(_rows(motor_on_from=10**6))['moving_rows'] == 0


def test_h7_window_rise():
    L = [(0, 'Frame: unread=0  new seen=0 taken=0 repl=0 drop=0  applied=10 skipped=3 age_max=1us'),
         (0, 'SPIfix: stuck=5 stuck_err=0x0 restart_fail=0 down_req=0 svc=1..2 cyc (480 cyc/us)'),
         (0, 'Loop: max=400.0 us prn_max=400.0 us over500us=0 over1ms=0 passes=10'),
         (1, 'Frame: unread=0  new seen=0 taken=0 repl=0 drop=0  applied=20 skipped=3 age_max=1us'),
         (1, 'SPIfix: stuck=6 stuck_err=0x0 restart_fail=0 down_req=0 svc=1..2 cyc (480 cyc/us)'),
         (1, 'Loop: max=1200.5 us prn_max=1200.5 us over500us=2 over1ms=1 passes=10')]
    h = hb.h7_window(L)
    assert h == dict(lines=2, skipped_rise=0, stuck_rise=1, loop_max_us=1200.5, loop_over1ms=1)
    assert hb.h7_window([])['stuck_rise'] is None


def test_esp_window_and_judge():
    L = [(0, 'I (1) MOTOR: Motor enabled'), (1, 'I (2) MOTOR: Motor disabled'), (2, 'I (3) MOTOR: Motor enabled'),
         (3, 'I (4) MOTOR: Motor disabled')]
    e = hb.esp_window(L)
    assert e['motor_disabled_inside'] == 1 and e['bad']['POWERON'] == 0
    ok, why = hb.judge([], dict(stuck_rise=0, skipped_rise=0), e)
    assert not ok and 'Motor disabled' in why[0]
    assert hb.judge([], dict(stuck_rise=0, skipped_rise=0), hb.esp_window(L[:2])) == (True, [])
    assert hb.judge(['2 frame MISO sai CRC'], None, None)[0] is False
    assert hb.judge([], dict(stuck_rise=2, skipped_rise=0), None)[0] is False


def test_run_cmd_and_bad_args():
    c = hb.run_cmd('~/run14', 'b2_AL1', '--test A-L1', True)
    assert 'agv_logger.py --out ~/run14/b2_AL1.csv' in c and 'kill -INT $L' in c
    # 2026-11-09_run01: `&` must apply to the logger alone, not to a `mkdir && cd && logger` list ($! = a
    # background shell that ignores SIGINT -> logger never stops, ssh hangs)
    assert '|| exit 2; python3 tools/agv_logger.py' in c and '&& python3 tools/agv_logger.py' not in c
    assert '--test A-L1 --finite-run --frame-log ~/run14/b2_AL1_frames.npz' in c
    assert 'agv_logger' not in hb.run_cmd('~/r', 'x', '--test A-L1', False)
    for bad in ('--test A-L1; rm -rf ~', '--test $(x)', '--test `x`', '--x | y', '--x && y'):
        assert hb.BAD_ARG.search(bad)
    assert not hb.BAD_ARG.search('--traj circle --speed 0.3 --radius 0.5 --duration 60')


def test_i8_rules_only_for_i8_runs():
    one = [(0, 'I (1) MOTOR: Motor enabled'), (1, 'I (2) MOTOR: Motor disabled')]
    e = hb.esp_window(one)
    assert e['motor_enabled'] == 1 and e['off_after_on']
    sw = dict(cmd_on_frames=100, held_mismatch=0, unfollowed=0, unobserved=0, settle_frames=20)
    assert hb.judge([], None, e, sw, i8=True) == (True, [])
    # on with no off after it (I8-9)
    ok, why = hb.judge([], None, hb.esp_window(one[:1]), sw, i8=True)
    assert not ok and 'Motor disabled sau' in why[0]
    # the DUT never ran although the Pi sent SWA on
    ok, why = hb.judge([], None, hb.esp_window(one[1:]), sw, i8=True)
    assert not ok and 'Motor enabled 0' in why[0]
    # SWA off the whole run: the motors must not come on
    ok, why = hb.judge([], None, e, dict(sw, cmd_on_frames=0), i8=True)
    assert not ok and 'cần 0' in why[0]
    # the H7 status does not follow (I8-7)
    ok, why = hb.judge([], None, e, dict(sw, held_mismatch=5, mismatch_first=[30, 31, 32]), i8=True)
    assert not ok and 'status SWA' in why[0]
    ok, why = hb.judge([], None, e, dict(sw, unfollowed=1), i8=True)
    assert not ok and 'không làm theo' in why[0]
    # a run from before I8 (no swa_mode in the manifest): none of these rules (I8-9)
    assert hb.judge([], None, hb.esp_window(one[1:]), dict(sw, unfollowed=3), i8=False) == (True, [])


def test_i8_boot_motor_on_counted():
    assert hb.boot_motor_on(['I (1) MAIN: Boot done', 'I (2) MOTOR: Motor enabled']) == 1
    assert hb.boot_motor_on(['I (1) MAIN: Boot done', 'I (2) MOTOR: Motor disabled']) == 0


def test_i8_r2_3_unfinished_end_tail_is_not_clean():
    e = hb.esp_window([(0, 'I (1) MOTOR: Motor enabled'), (1, 'I (2) MOTOR: Motor disabled')])
    sw = dict(cmd_on_frames=100, held_mismatch=0, unfollowed=0, unobserved=0, settle_frames=20)
    done = dict(swa_mode='phase', swa_tail_sent=30, swa_tail_complete=True)
    assert hb.judge([], None, e, sw, i8=True, man=done) == (True, [])
    for man in (dict(done, swa_tail_complete=False, swa_tail_sent=7),
                {k: v for k, v in done.items() if k != 'swa_tail_complete'}):   # key missing: not clean either
        ok, why = hb.judge([], None, e, sw, i8=True, man=man)
        assert not ok and 'đuôi END' in why[0]
    # --swa arm (CODE_SWA 06/12) has the same END tail as 'phase'
    ok, why = hb.judge([], None, e, sw, i8=True, man=dict(swa_mode='arm', swa_tail_sent=7, swa_tail_complete=False))
    assert not ok and 'đuôi END' in why[0]
    assert hb.judge([], None, e, sw, i8=True, man=dict(done, swa_mode='arm')) == (True, [])
    # 'on' / 'off' have no tail rule (no lifecycle tail), and neither has a run from before I8
    assert hb.judge([], None, e, sw, i8=True, man=dict(swa_mode='on', swa_tail_complete=None)) == (True, [])
    assert hb.judge([], None, e, sw, i8=False, man={}) == (True, [])


class _FakeSerial:
    lines = {}

    def __init__(self, port, path):
        self.port = port

    def start(self):
        pass

    def stop(self):
        pass

    def pulse_rts(self):
        pass

    def since(self, t0, t1=None):
        return [x for x in self.lines.get(self.port, []) if x[0] >= t0 and (t1 is None or x[0] <= t1)]


def test_i8_10_boot_counts_motor_on_from_the_pi_start(tmp_path, monkeypatch):
    # Codex round 2 I8-10: the old ESP32 run sees the Pi start 4 s before the reset; a `Motor enabled`
    # there must stop the session too, not only one after the reset
    clock = dict(t=100.0)
    monkeypatch.setattr(hb, 'time', SimpleNamespace(time=lambda: clock['t'],
                                                   sleep=lambda s: clock.__setitem__('t', clock['t'] + s)))
    monkeypatch.setattr(hb, 'ssh', lambda *a, **k: (0, '## HEAD\nabc'))
    monkeypatch.setattr(hb.subprocess, 'Popen', lambda *a, **k: SimpleNamespace(wait=lambda timeout=None: 0))
    monkeypatch.setattr(hb, 'SerialLog', _FakeSerial)
    boot_ok = [(105.0, 'BNO085 init OK'), (105.1, 'Controller: LADRC'), (105.2, 'Boot done')]
    a = SimpleNamespace(out=str(tmp_path / 's1'), host='h', pi_dir='~/r', h7_port='COM3', esp_port='COM9',
                        boot=True, run=[], no_logger=True, run_timeout=10, pi_kill=[], pi_stop=[],
                        expect_esp32=None, esp32_ip=None, logger_loose=False, expect_h7=None)
    _FakeSerial.lines = {'COM9': [(102.0, 'I (9) MOTOR: Motor enabled')] + boot_ok}   # before the reset (104.0)
    assert hb.bench(a) == (2, [])
    clock['t'] = 100.0
    a.out = str(tmp_path / 's2')                     # one session per folder (A)
    _FakeSerial.lines = {'COM9': [(99.0, 'I (9) MOTOR: Motor enabled')] + boot_ok}    # before the Pi start
    assert hb.bench(a) == (0, [])


# ── A, B (Liam 09/11, "Làm cả A và B") ──

def _bench_env(monkeypatch, tmp_path, ssh_reply=None, out='s', **kw):
    """bench() with fake ssh/scp/serial/clock/Timer; returns (args, ssh calls, timers)."""
    calls, timers = [], []
    clock = dict(t=100.0)
    monkeypatch.setattr(hb, 'time', SimpleNamespace(time=lambda: clock['t'],
                                                   sleep=lambda s: clock.__setitem__('t', clock['t'] + s)))

    def fake_ssh(host, cmd, timeout=None):
        calls.append(cmd)
        return (ssh_reply or (lambda c: (0, '## HEAD\nabc')))(cmd)
    monkeypatch.setattr(hb, 'ssh', fake_ssh)
    monkeypatch.setattr(hb, 'scp', lambda *a: 0)
    monkeypatch.setattr(hb, 'SerialLog', _FakeSerial)

    class FakeTimer:
        def __init__(self, sec, fn):
            self.sec, self.fn, self.daemon = sec, fn, False
            timers.append(self)

        def start(self):
            self.fn()                                # fire at once: the stop goes out before the run returns

        def cancel(self):
            pass

        def join(self, t=None):
            pass
    monkeypatch.setattr(hb.threading, 'Timer', FakeTimer)
    _FakeSerial.lines = {}
    a = SimpleNamespace(out=str(tmp_path / out), host='h', pi_dir='~/r', h7_port='COM3', esp_port='COM9',
                        boot=False, run=[], no_logger=True, run_timeout=10, pi_kill=[], pi_stop=[],
                        expect_esp32=None, esp32_ip=None, logger_loose=False, expect_h7=None)
    for k, v in kw.items():
        setattr(a, k, v)
    if (kw.get('gain_file') or kw.get('gain_per_run')) and not any(
            k in kw for k in ('gain_s04_run', 'gain_nguon_tay', 'gain_nguon_per_run')):
        a.gain_nguon_tay = 'gain thu (test)'        # X5S-3: a gain set needs a declared source
    return a, calls, timers


# ── #fw: ESP32 firmware id (Liam 09/11, CODE) ──

FW_BOOT = 'I (1301) MAIN: #fw sha=1a2b3c4d5e6f dirty=0 env=ladrc'
FW_UDP = '2026-11-09T12:00:00.000001 #fw,sha=1a2b3c4d5e6f,dirty=0,env=ladrc'


def test_fw_lines_both_forms_and_distinct():
    fw = dict(sha='1a2b3c4d5e6f', dirty=0, env='ladrc')
    assert hb.fw_lines([FW_BOOT, 'x', FW_UDP, FW_UDP]) == [fw]
    assert hb.fw_lines(['I (1) S06: #fw sha=unknown dirty=1 env=s06_load']) == [dict(sha='unknown', dirty=1, env='s06_load')]
    assert hb.fw_lines(['#run_end,seq=3', 'Controller: ADRC']) == []


@pytest.mark.parametrize('fws, expect, ok', [
    ([], None, True),                                                      # no --expect-esp32: no rule
    ([dict(sha='1a2b3c4d5e6f', dirty=0, env='ladrc')], '1a2b3c4', True),   # short prefix
    ([dict(sha='1a2b3c4d5e6f', dirty=0, env='ladrc')], '1a2b3c4d5e6f7788', True),   # longer full SHA
    ([dict(sha='1a2b3c4d5e6f', dirty=0, env='ladrc')], 'ffd4a07', False),
    ([dict(sha='1a2b3c4d5e6f', dirty=1, env='ladrc')], '1a2b3c4', False),  # dirty build
    ([], '1a2b3c4', False),                                                # old firmware: no line
    ([dict(sha='unknown', dirty=1, env='ladrc')], 'unknown', False),
    ([dict(sha='1a2b3c4d5e6f', dirty=0, env='ladrc'), dict(sha='aaaaaaaaaaaa', dirty=0, env='ladrc')],
     '1a2b3c4', False),                                                    # two ids in one log
])
def test_fw_problem(fws, expect, ok):
    assert (hb.fw_problem(fws, expect) is None) == ok


def test_fw_boot_mismatch_stops_and_is_recorded(tmp_path, monkeypatch):
    boot = [(105.0, 'BNO085 init OK'), (105.1, 'Controller: ADRC'), (105.15, FW_BOOT), (105.2, 'Boot done')]
    for expect, code in (('ffd4a07', 2), ('1a2b3c4', 0)):
        a, calls, _ = _bench_env(monkeypatch, tmp_path, out=f'b_{expect}', boot=True, expect_esp32=expect)
        monkeypatch.setattr(hb.subprocess, 'Popen', lambda *x, **k: SimpleNamespace(wait=lambda timeout=None: 0))
        _FakeSerial.lines = {'COM9': boot}
        assert hb.bench(a)[0] == code
        import json as _j
        s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
        assert s['boot']['esp32_fw'] == [dict(sha='1a2b3c4d5e6f', dirty=0, env='ladrc')]


def test_fw_from_the_udp_events_of_a_run(tmp_path, monkeypatch):
    def fake_scp(host, remote, local_dir):
        if remote.endswith('.csv*'):                 # agv_logger files of the run
            with open(os.path.join(local_dir, 'x.csv.events.txt'), 'w', encoding='utf-8') as f:
                f.write(FW_UDP + '\n' + FW_UDP + '\n2026-11-09T12:00:09 #run_end,seq=9\n')
        return 0
    reply = lambda c: (0, '## HEAD\nabc') if 'git' in c else (1, '')  # noqa: E731
    a, calls, _ = _bench_env(monkeypatch, tmp_path, reply, run=['x=--test A-L1'], no_logger=False,
                             expect_esp32='ffd4a07')
    monkeypatch.setattr(hb, 'scp', fake_scp)
    hb.bench(a)
    import json as _j
    s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    assert s['runs'][0]['esp32_fw'] == [dict(sha='1a2b3c4d5e6f', dirty=0, env='ladrc')]


@pytest.mark.parametrize('old', ['session.json', 'bench_summary.json', 'h7_COM3.txt', 'esp32_COM5.txt',
                                 'frames/b2_AL1_frames.npz', 'pi/b2_AL1_pi.txt'])
def test_a_folder_with_results_is_refused_before_anything(tmp_path, monkeypatch, old):
    a, calls, _ = _bench_env(monkeypatch, tmp_path, run=['x=--test A-L1'])
    p = os.path.join(a.out, old)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, 'w') as f:
        f.write('kept')
    assert hb.bench(a) == (2, [])
    assert calls == []                               # no SSH, no port opened
    assert open(p).read() == 'kept'


def test_a_flash_folder_alone_is_allowed(tmp_path, monkeypatch):
    a, calls, _ = _bench_env(monkeypatch, tmp_path, run=['x=--test A-L1'])
    os.makedirs(os.path.join(a.out, 'flash'))
    open(os.path.join(a.out, 'flash', 'flash.json'), 'w').close()
    assert hb.existing_results(a.out) == []
    hb.bench(a)
    assert any('run_hil.py --test A-L1' in c for c in calls)
    assert os.path.exists(os.path.join(a.out, 'session.json'))


def test_a_serial_log_never_overwritten(tmp_path, monkeypatch):
    # second guard: even past existing_results(), the log file opens create-only
    class FakePort:
        def __init__(self):
            self.closed = False

        def open(self):
            pass

        def close(self):
            self.closed = True
    port = FakePort()
    monkeypatch.setitem(sys.modules, 'serial', SimpleNamespace(Serial=lambda: port))
    p = tmp_path / 'h7_COM3.txt'
    p.write_bytes(b'old')
    with pytest.raises(FileExistsError):
        hb.SerialLog('COM3', str(p))
    assert p.read_bytes() == b'old' and port.closed


def test_a_plan_refuses_repeats_and_bad_stops():
    assert hb.plan_runs(['a=--x', 'b=--y'], ['b=11']) == [('a', '--x', None), ('b', '--y', ('kill', 11.0))]
    assert hb.plan_runs(['a=--x'], [], ['a=2.5']) == [('a', '--x', ('stop', 2.5))]
    for runs, kills, stops in ((['a=--x', 'a=--y'], [], []),        # same name twice: files overwritten
                               (['a=--x'], ['b=3'], []), (['a=--x'], ['a=0'], []), (['a=--x'], ['a=x'], []),
                               (['a=--x'], ['a=3'], ['a=4']), (['a;b=--x'], [], []), (['a=--x; rm'], [], [])):
        with pytest.raises(ValueError):
            hb.plan_runs(runs, kills, stops)


def test_b_run_cmd_writes_the_pid_of_run_hil_itself():
    import re
    for logger in (True, False):
        c = hb.run_cmd('~/r', 'b5', '--test A-L1', logger)
        # run_hil.py is the single command put in the background (after `;`), so $! is its own PID
        assert re.search(r'\|\| exit 2; python3 run_hil\.py --test A-L1 --finite-run --frame-log ~/r/b5_frames\.npz '
                         r'& H=\$!; echo \$H > ~/r/b5\.pid; wait \$H; RC=\$\?', c), c
        assert 'rm -f ~/r/b5.pid' in c and c.endswith('exit $RC') and 'pkill' not in c


def test_b_stop_cmd_uses_the_pid_file_and_checks_it():
    k = hb.pi_stop_cmd('~/r', 'b5', 'kill')
    s = hb.pi_stop_cmd('~/r', 'b5', 'stop')
    for c in (k, s):
        assert 'cat ~/r/b5.pid' in c and '/proc/$P/cmdline' in c and "grep -q 'run_hil.py'" in c
        assert 'pkill' not in c and '|| exit 3' in c and '|| exit 4' in c
    assert 'kill -KILL $T' in k and 'T="$(d $P) $P"' in k           # descendants too
    assert 'kill -TERM $T' in s and 'T="$P"' in s                    # the main process only
    with pytest.raises(KeyError):
        hb.pi_stop_cmd('~/r', 'b5', 'int')


def test_b_leftovers():
    txt = ('812 python3 /usr/lib/x/other.py\n'
           '4750 python3 tools/agv_logger.py --out /home/u/run18/b3_kill.csv\n'
           '4751 python3 run_hil.py --test A-L1 --finite-run\n')
    assert hb.leftovers(txt) == ['4750 python3 tools/agv_logger.py --out /home/u/run18/b3_kill.csv',
                                 '4751 python3 run_hil.py --test A-L1 --finite-run']
    assert hb.leftovers('') == [] and 'python3' in hb.LEFT_CMD and 'run_hil' not in hb.LEFT_CMD


def test_b_leftover_before_the_session_stops_it(tmp_path, monkeypatch):
    reply = lambda c: (0, '4751 python3 run_hil.py --test A-L1') if c == hb.LEFT_CMD else (0, '## HEAD\nabc')  # noqa: E731
    a, calls, _ = _bench_env(monkeypatch, tmp_path, reply, run=['x=--test A-L1'])
    assert hb.bench(a) == (2, [])
    assert not any('run_hil.py --test A-L1 --finite-run' in c for c in calls)


def test_b_leftover_after_a_run_stops_the_next_runs(tmp_path, monkeypatch):
    n = dict(left=0)

    def reply(c):
        if c == hb.LEFT_CMD:
            n['left'] += 1
            return (0, '') if n['left'] == 1 else (0, '4750 python3 tools/agv_logger.py --out x')
        return (0, '## HEAD\nabc')
    a, calls, _ = _bench_env(monkeypatch, tmp_path, reply, run=['x=--test A-L1', 'y=--test A-L1'])
    code, _ = hb.bench(a)
    assert code == 2
    assert sum('python3 run_hil.py' in c for c in calls) == 1                   # y never ran
    import json as _j
    s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    assert s['runs'][0]['pi_leftovers'] == ['4750 python3 tools/agv_logger.py --out x']


def test_b_pi_kill_sends_the_stop_and_records_it(tmp_path, monkeypatch):
    def reply(c):
        if c.startswith('P=$(cat'):
            return (0, 'pid=4905 targets=4907 4908 4905\n1794197831.1')
        if 'run_hil.py' in c and 'finite-run' in c:
            return (137, 'killed')
        return (0, '## HEAD\nabc') if 'git' in c else (1, '')
    a, calls, timers = _bench_env(monkeypatch, tmp_path, reply, run=['k=--test A-L1'], pi_kill=['k=11'])
    code, _ = hb.bench(a)
    assert [t.sec for t in timers] == [11.0]
    stop = [c for c in calls if c.startswith('P=$(cat')]
    assert stop == [hb.pi_stop_cmd('~/r', 'k', 'kill')]
    import json as _j
    s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    r = s['runs'][0]
    assert r['ssh_exit'] == 137 and r['pi_stop']['kind'] == 'kill' and r['pi_stop']['after_s'] == 11.0
    assert r['pi_stop']['ssh_exit'] == 0 and 'pid=4905' in r['pi_stop']['out'] and 't_pc' in r['pi_stop']
    assert code == 1                                 # no frame log: expected with --pi-kill, still not clean


# ── A5: strict logger (Liam 09/11, CODE, STATUS_CODE L61 b) ──

def test_a5_run_cmd_strict_waits_for_ready():
    c = hb.run_cmd('~/r', 'b1', '--test A-L1', True, '192.168.1.181')
    assert ('python3 tools/agv_logger.py --out ~/r/b1.csv --strict --src-ip 192.168.1.181 '
            '--ready-file ~/r/b1.ready > ~/r/b1_logger.txt 2>&1 & L=$!;') in c
    # run_hil.py starts only after the ready check; no ready file = no run, exit 2
    i_ready, i_hil = c.index('[ -e ~/r/b1.ready ] ||'), c.index('python3 run_hil.py')
    assert i_ready < i_hil and 'echo logger_not_ready' in c[i_ready:i_hil] and 'exit 2; }' in c[i_ready:i_hil]
    assert 'kill -0 $L' in c[:i_hil]                 # a logger that died stops the wait at once
    loose = hb.run_cmd('~/r', 'b1', '--test A-L1', True)
    assert '--strict' not in loose and '.ready' not in loose
    assert loose == hb.run_cmd('~/r', 'b1', '--test A-L1', True, None)


def test_a5_logger_src():
    lines = ['I (2069) WIFI: Got IP: 192.168.1.181 (after 0 failed attempts)', 'x',
             'I (9) WIFI: Got IP: 192.168.1.190 (after 1 failed attempts)']
    assert hb.esp32_ip(lines) == '192.168.1.190'     # the last one: a reconnect may change it
    assert hb.esp32_ip(['I (1) MAIN: Controller: ADRC']) is None
    assert hb.logger_src('10.0.0.5', lines) == ('10.0.0.5', 'arg')
    assert hb.logger_src(None, lines) == ('192.168.1.190', 'serial')
    assert hb.logger_src(None, []) == ('first', 'first_packet')


def _lsum(**kw):
    s = dict(mode='strict', status='closed', src_ip='192.168.1.181', src_lock='fixed', data_lines=10, rejects={},
             segments=[dict(seq_holes=0), dict(seq_holes=2)])
    s.update(kw)
    return s


@pytest.mark.parametrize('summary, txt, strict, n_why', [
    (_lsum(), 'logger_exit=0', True, 0),
    (_lsum(rejects={'source': 5}), 'logger_exit=0', True, 0),          # other sender: refused, data unharmed
    (_lsum(rejects={'n_cols_66': 3}), 'logger_exit=0', True, 1),       # a data line missing from the CSV
    (_lsum(status='open'), 'logger_exit=3', True, 2),
    (_lsum(mode='loose'), 'logger_exit=0', True, 1),
    (_lsum(mode='loose'), 'logger_exit=0', False, 0),                  # --logger-loose: loose is expected
    (None, 'logger_not_ready\nlogger_exit=0', True, 2),
    (None, '', True, 1),
])
def test_a5_logger_problems(summary, txt, strict, n_why):
    assert len(hb.logger_problems(summary, txt, strict)) == n_why


def test_a5_logger_info_and_summary_line():
    info = hb.logger_info(_lsum())
    assert info['seq_holes'] == 2 and info['segments'] == 2 and info['mode'] == 'strict'
    assert hb.logger_info(None) is None


def test_a5_bench_uses_serial_ip_and_judges_the_logger(tmp_path, monkeypatch):
    import json as _j

    def fake_scp(host, remote, local_dir):
        if remote.endswith('.csv*'):
            with open(os.path.join(local_dir, 'x.csv.summary.json'), 'w', encoding='utf-8') as f:
                _j.dump(_lsum(rejects={'type': 1}), f)
        return 0
    reply = lambda c: (0, '## HEAD\nabc') if 'git' in c else (0, 'logger_exit=0')  # noqa: E731
    a, calls, _ = _bench_env(monkeypatch, tmp_path, reply, run=['x=--test A-L1'], no_logger=False)
    monkeypatch.setattr(hb, 'scp', fake_scp)
    _FakeSerial.lines = {'COM9': [(50.0, 'I (2069) WIFI: Got IP: 192.168.1.181 (after 0 failed attempts)')]}
    hb.bench(a)
    run = [c for c in calls if 'run_hil.py' in c and 'agv_logger' in c]
    assert run and '--strict --src-ip 192.168.1.181 --ready-file ~/r/x.ready' in run[0]
    s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    assert s['runs'][0]['logger_cmd'] == dict(strict=True, src_ip='192.168.1.181', src_from='serial')
    a2, calls2, _ = _bench_env(monkeypatch, tmp_path, reply, out='s2', run=['x=--test A-L1'], no_logger=False,
                               logger_loose=True)
    monkeypatch.setattr(hb, 'scp', fake_scp)
    hb.bench(a2)
    assert all('--strict' not in c for c in calls2)


# ── #fw H7 (Liam 09/11, CODE, 2e) ──

H7_FW = '#fw sha=45ec4cd0aaaa dirty=0 env=Debug'


@pytest.mark.parametrize('pre,post', [(True, True), (False, True), (True, False)])
def test_t12v3_9_wait_for_empty_ibus_at_both_edges(tmp_path, monkeypatch, pre, post):
    started = []

    def reply(cmd):
        if 'run_hil.py --test' in cmd:
            started.append(hb.time.time())
            hb.time.sleep(5)
        return 0, '## HEAD\nabc'

    args, _, _ = _bench_env(monkeypatch, tmp_path, run=['AB=--test A-L1'], wait_ibus_empty=True, ssh_reply=reply)
    hb.time.monotonic = hb.time.time
    class Port(_FakeSerial):
        def since(self, t0, t1=None):
            return super().since(t0, min(t1 or hb.time.time(), hb.time.time()))

    monkeypatch.setattr(hb, 'SerialLog', Port)
    idle = 'IBUS: win=1 on=0 frames=0 P=0.00..0.00 ms n=0 late=0 tgap=0 us en=0 total=197'
    busy = 'IBUS: win=2 on=1 frames=197 P=7.00..7.09 ms n=196 late=0 tgap=134 us en=1 total=394'
    # A stale empty window from before the wait cannot satisfy the precondition.
    lines = [(99, idle), (100, busy), (105, 'IBUS: win=3 on=0 frames=0')]
    if pre:
        lines += [(110, idle), (120, busy)]
        if post:
            lines += [(130, idle)]
    Port.lines = {'COM3': lines}
    code, _ = hb.bench(args)
    if pre:
        assert len(started) == 1 and 110 <= started[0] < 111
        assert hb.time.time() >= 130
        assert code == (1 if post else 2)  # fake scp leaves no NPZ
    else:
        assert code == 2 and started == []


@pytest.mark.parametrize('h7_lines, expect, code, ran', [
    ([(50.0, H7_FW)], '45ec4cd', None, True),                         # matching id seen: runs go on
    ([(50.0, H7_FW)], 'a4041a8', 2, False),                           # another commit: stop before runs
    ([(50.0, '#fw sha=45ec4cd0aaaa dirty=1 env=Debug')], '45ec4cd', 2, False),
    ([(50.0, 'Loop: max=600.0 us')], '45ec4cd', 2, False),            # no #fw within the wait (old H7)
    ([], None, None, True),                                           # no --expect-h7: no rule
])
def test_h7_expect(tmp_path, monkeypatch, h7_lines, expect, code, ran):
    import json as _j
    a, calls, _ = _bench_env(monkeypatch, tmp_path, run=['x=--test A-L1'], expect_h7=expect)
    _FakeSerial.lines = {'COM3': h7_lines}
    c, _ = hb.bench(a)
    if code is not None:
        assert c == code
    assert any('run_hil.py --test A-L1' in x for x in calls) == ran
    s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    if expect:
        assert s['h7_fw'] == hb.fw_lines([x for _, x in h7_lines])
    assert s['h7_fw_all'] == hb.fw_lines([x for _, x in h7_lines])


# ── L55: lifted-wheel test needs the wheels_lifted env (Liam 09/11, CODE) ──

@pytest.mark.parametrize('args, env, ok', [
    ('--test A-K1', 'wheels_lifted', True),
    ('--test A-K3', 'ladrc_wheels_lifted', True),
    ('--test A-K2', 'ladrc', False),                  # lifted test on the ground env
    ('--test A-L1', 'ladrc', True),
    ('--test A-L1', 'wheels_lifted', False),          # ground test on the lifted env
    ('--traj circle --speed 0.3', 'esp32-s3-devkitc-1', True),
])
def test_lifted_env_problem(args, env, ok):
    fws = [dict(sha='1a2b3c4d5e6f', dirty=0, env=env)]
    assert (hb.lifted_env_problem(args, fws) is None) == ok
    assert hb.lifted_env_problem(args, []) is None    # no id: fw_problem / --expect-esp32 judge that


# ── C5: --campaign-env (Liam 10/11, CODE local_85caf8b8, "Thêm cờ C5") ──

@pytest.mark.parametrize('args, env, ok', [
    ('--test A-K1', 'esp32-s3-devkitc-1', True),      # PID campaign env
    ('--test A-K2', 'ladrc', True),                   # LADRC campaign env
    ('--test A-K1', 'wheels_lifted', False),          # C5 asks the campaign binary, not the lifted env
    ('--test A-K3', 'ladrc_wheels_lifted', False),
    ('--test A-K1', 'mu_floor', False),               # another env
    ('--test A-L1', 'ladrc', True),                   # ground tests: as without the flag
    ('--test A-L1', 'wheels_lifted', False),
])
def test_lifted_env_problem_campaign(args, env, ok):
    fws = [dict(sha='54b7269abcde', dirty=0, env=env)]
    assert (hb.lifted_env_problem(args, fws, campaign_env=True) is None) == ok


def test_campaign_env_mixed_envs_refused():
    fws = [dict(sha='54b7269abcde', dirty=0, env='ladrc'), dict(sha='54b7269abcde', dirty=0, env='wheels_lifted')]
    assert hb.lifted_env_problem('--test A-K1', fws, campaign_env=True) is not None


def test_campaign_env_flag_parsed():
    import inspect
    assert 'campaign_env' in inspect.signature(hb.lifted_env_problem).parameters
    src = inspect.getsource(hb)
    assert "'--campaign-env'" in src and "r['campaign_env'] = bool(a.campaign_env)" in src


# ── --s06: S06 runs with tools/s06_logger.py (Liam 15/11, CODE_S06 'Mo rong hil_bench_session', 'Code ca hai') ──

def _plan(*runs):
    return hb.plan_runs(list(runs))


def test_s06_plan_parses_and_refuses():
    plan = _plan('t2=--load-schedule s.csv --steps 70000', 't5=--steps 620000')
    got = hb.plan_s06(['t2=heavy,60', 't5=zero,610,logger-first'], plan)
    assert got == dict(t2=dict(profile='heavy', duration=60, logger_first=False, steps=70000, marker='10hz',
                               add_marker=True),
                       t5=dict(profile='zero', duration=610, logger_first=True, steps=620000, marker='10hz',
                               add_marker=True))
    bad = ['x=heavy,60',                        # no such --run
           't2=fast,60', 't2=heavy,0', 't2=heavy,6x', 't2=heavy,60,plant-first', 't2=heavy']
    for spec in bad:
        with pytest.raises(ValueError):
            hb.plan_s06([spec], plan)
    with pytest.raises(ValueError):
        hb.plan_s06(['t2=heavy,60', 't2=heavy,60'], plan)            # given twice
    with pytest.raises(ValueError, match='70000'):                    # the trial-run lesson: plant >= run + 10 s
        hb.plan_s06(['t2=heavy,61'], plan)
    with pytest.raises(ValueError, match='--steps'):
        hb.plan_s06(['t2=heavy,60'], _plan('t2=--load-schedule s.csv'))
    with pytest.raises(ValueError, match='gain-query'):
        hb.plan_s06(['t2=heavy,60'], plan, gain_query=True)
    assert hb.plan_s06([], plan) == {}


def test_s06_no_auto_end_tag_for_the_t9_panel_run():
    """S06 T9 (Q6, CODE 04/12): the T2 run with the panel is started by hil_bench_session; the Pi ends it with STOP at
    t_rx(#run_start) + the seconds: s06_logger --no-auto-end. Tags in any order, each once."""
    plan = _plan('t9=--load-schedule s.csv --steps 620000')
    for spec in ('t9=heavy,610,no-auto-end', 't9=heavy,610,logger-first,no-auto-end',
                 't9=heavy,610,no-auto-end,logger-first'):
        got = hb.plan_s06([spec], plan)['t9']
        assert got['no_auto_end'] is True and got['logger_first'] == ('logger-first' in spec)
    assert 'no_auto_end' not in hb.plan_s06(['t9=heavy,610'], plan)['t9']      # other runs: session.json as before
    for spec in ('t9=heavy,610,no-auto-end,no-auto-end', 't9=heavy,610,auto-end', 't9=heavy,610,'):
        with pytest.raises(ValueError):
            hb.plan_s06([spec], plan)
    s = hb.plan_s06(['t9=heavy,610,no-auto-end'], plan)['t9']
    c = hb.s06_run_cmd('~/r', 't9', '--load-schedule s.csv --steps 620000', s, '10.0.0.2')
    assert '--profile heavy --duration 610 --no-auto-end --out ~/r/t9_esp' in c
    s = hb.plan_s06(['t9=heavy,610'], plan)['t9']
    assert '--no-auto-end' not in hb.s06_run_cmd('~/r', 't9', '--steps 620000', s, '10.0.0.2')


def test_s06_run_cmd_order_and_logger():
    s = dict(profile='heavy', duration=60, logger_first=False)
    c = hb.s06_run_cmd('~/r', 't2', '--steps 70000', s, '192.168.1.181')
    i_hil, i_log = c.index('run_hil.py'), c.index('s06_logger.py')
    assert i_hil < c.index('sleep 2') < i_log                          # plant first, logger 2 s after
    assert ('--esp32 192.168.1.181 --profile heavy --duration 60 --out ~/r/t2_esp > ~/r/t2_logger.txt' in c)
    assert 'echo $H > ~/r/t2.pid' in c and '--frame-log ~/r/t2_frames.npz' in c
    assert c.endswith('wait $H; RC=$?; exit $RC') and 'echo logger_exit=$?' in c
    c = hb.s06_run_cmd('~/r', 't5', '--steps 620000', dict(s, logger_first=True), '10.0.0.2')
    assert c.index('s06_logger.py') < c.index('sleep 4') < c.index('run_hil.py')     # T5: logger first
    assert 'wait $L; echo logger_exit=$?; exit $RC' in c
    assert 'agv_logger' not in c


def test_s06_leftover_logger_found():
    assert hb.leftovers('123 python3 tools/s06_logger.py --esp32 x') == ['123 python3 tools/s06_logger.py --esp32 x']


def test_s06_bench_runs_s06_logger_and_records(tmp_path, monkeypatch):
    import json as _j
    scps = []
    reply = lambda c: (0, '## HEAD\nabc') if 'git' in c else (0, 'logger_exit=0')  # noqa: E731
    a, calls, _ = _bench_env(monkeypatch, tmp_path, reply, run=['t2=--test A-L1 --steps 70000'], no_logger=False,
                             s06=['t2=heavy,60'], gain_query=False)
    monkeypatch.setattr(hb, 'scp', lambda host, remote, local, recursive=False: scps.append((remote, recursive)) or 0)
    _FakeSerial.lines = {'COM9': [(50.0, 'I (2069) WIFI: Got IP: 192.168.1.181 (after 0 failed attempts)')]}
    hb.bench(a)
    run = [c for c in calls if 'run_hil.py' in c]
    assert run and 's06_logger.py --esp32 192.168.1.181 --profile heavy --duration 60' in run[0]
    assert 'agv_logger' not in run[0]
    assert ('~/r/t2_esp', True) in scps
    s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    assert s['runs'][0]['s06'] == dict(profile='heavy', duration=60, logger_first=False, steps=70000,
                                       marker='10hz', add_marker=True, esp32_ip='192.168.1.181')
    assert 'logger_cmd' not in s['runs'][0]


def test_s06_bench_without_esp32_ip_stops(tmp_path, monkeypatch):
    a, calls, _ = _bench_env(monkeypatch, tmp_path, None, run=['t2=--test A-L1 --steps 70000'], s06=['t2=heavy,60'])
    code, _ = hb.bench(a)
    assert code == 2 and not [c for c in calls if 'run_hil.py' in c]


def test_s06_bench_bad_spec_stops_before_ssh(tmp_path, monkeypatch):
    a, calls, _ = _bench_env(monkeypatch, tmp_path, None, run=['t2=--test A-L1 --steps 1000'], s06=['t2=heavy,60'])
    assert hb.bench(a) == (2, []) and calls == []


def test_s06_analyze_run_matches_events_and_judges_the_check(tmp_path, monkeypatch):
    seen = {}
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'pi' / 't2_esp').mkdir(parents=True)
    (out / 'pi' / 't2_esp' / 'esp32_events.txt').write_text('')
    t, mosi, miso = frames(n=10)
    np.savez(out / 'frames' / 't2_frames.npz', t_send_ns=t, mosi=mosi, miso=miso)

    def fake_decode(ts, mo, mi, ev=None):
        seen['ev'] = ev
        return dict(frames=dict(frames=10, miso_crc_bad=0, empty_in_run=0, unanswered=0))
    monkeypatch.setattr(hb.dec, 'decode', fake_decode)
    monkeypatch.setattr(hb.dec, 'problems', lambda res: [])
    monkeypatch.setattr(hb.dec, 'conditions', lambda res: [])
    monkeypatch.setattr(hb, 'tracking', lambda *x: {})
    codes = iter([1, 0])
    monkeypatch.setattr(hb, 's06_check', lambda o, n, sub='check': seen.setdefault('sub', sub) and next(codes))
    r = hb.analyze_run(str(out), 't2', s06=True)
    assert seen['ev'].endswith(os.path.join('t2_esp', 'esp32_events.txt')) and seen['sub'] == 'check'
    assert not r['clean'] and any('s06_esp32_check mã 1' in w for w in r['why'])
    r = hb.analyze_run(str(out), 't2', s06=True)
    assert r['clean']
    seen.clear()
    r = hb.analyze_run(str(out), 't2')                               # not an S06 run: no events, no check
    assert seen['ev'] is None and 'sub' not in seen


def test_s06_check_writes_outside_the_raw_folder(tmp_path):
    out = tmp_path / 'o'
    assert hb.s06_check(str(out), 'nope') == 2                       # no pi/<name>_esp
    (out / 'pi' / 't2_esp').mkdir(parents=True)
    code = hb.s06_check(str(out), 't2')
    assert code in (1, 3) and (out / 'check' / 't2' / 'stdout.txt').exists()
    assert not (out / 'pi' / 't2_esp' / 'check').exists()
    assert hb.s06_check(str(out), 't2', 'check_analyze') == code and (out / 'check_analyze' / 't2').is_dir()


def test_s06_analyze_only_passes_s06_for_s06_runs_only(tmp_path, monkeypatch):
    import json as _j
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    for n in ('t2', 'k1'):
        (out / 'frames' / f'{n}_frames.npz').write_bytes(b'')
    (out / 'session.json').write_text(_j.dumps(dict(runs=[dict(name='t2', s06=dict(profile='heavy')),
                                                         dict(name='k1')])), encoding='utf-8')
    (out / 'pi').mkdir()
    (out / 'pi' / 't2_pi.txt').write_text('logger_exit=0\n', encoding='utf-8')
    seen = {}

    def fake(o, n, *x, **kw):
        seen[n] = kw
        return dict(name=n, clean=True, why=[])
    monkeypatch.setattr(hb, 'analyze_run', fake)
    monkeypatch.setattr(hb, 'summary_line', lambda r: r['name'])
    code, _ = hb.analyze_only(SimpleNamespace(out=str(out)))
    assert code == 0 and seen['t2']['s06'] is True and seen['k1'] == {}
    assert os.path.isabs(seen['t2']['check_sub']) and not os.path.exists(out / 'check_analyze')   # T3T-10: temp
    code, _ = hb.analyze_only(SimpleNamespace(out=str(out), write_summary=True))
    assert seen['t2']['check_sub'] == 'check_analyze'


# ── Codex Sol round 1 of feat/s06-t3-tools (Liam 15/11, CODE_S06 'Sua ca 10 + vong 2') ──

def test_t3t_1_s06_run_has_no_finite_run():
    """T3T-1: run_hil.py refuses --finite-run with --steps / --load-schedule / omega modes (_finite_run_config):
    an S06 run ends by --steps, so its command must not add --finite-run (0cb41c6 did: every --s06 run died)."""
    s = dict(profile='heavy', duration=60, logger_first=False, steps=70000)
    for lf in (False, True):
        c = hb.s06_run_cmd('~/r', 't2', '--load-schedule s.csv --steps 70000', dict(s, logger_first=lf), '10.0.0.2')
        assert '--finite-run' not in c and 'run_hil.py --load-schedule s.csv --steps 70000 --frame-log' in c


def test_t3t_4_s06_run_refuses_outputs_of_an_earlier_session():
    """T3T-4: same --pi-dir and run name as an earlier session: exit 2 before the logger opens its files (0cb41c6
    overwrote <name>_logger.txt and <name>_esp/)."""
    s = dict(profile='heavy', duration=60, logger_first=False, steps=70000)
    for lf in (False, True):
        c = hb.s06_run_cmd('~/r', 't2', '--steps 70000', dict(s, logger_first=lf), '10.0.0.2')
        g = c.index('s06_pi_exists')
        assert g < c.index('run_hil.py') and g < c.index('s06_logger.py')
        for f in ('~/r/t2_esp', '~/r/t2_logger.txt', '~/r/t2_frames.npz'):
            assert f in c[:g]
        assert 'echo $L > ~/r/t2_logger.pid' in c                        # T3T-5: logger PID for the cleanup


def test_t3t_5_timeout_from_the_run_length_and_cleanup(tmp_path, monkeypatch):
    """T3T-5: a 610 s run (--steps 620000) gets an ssh limit of 620 + 120 s, not the 600 s default; a run that times
    out (or ends non-zero) is followed by the cleanup of its run_hil.py and s06_logger.py by PID file."""
    assert hb.s06_timeout(600.0, dict(steps=620000)) == 740.0 and hb.s06_timeout(900.0, dict(steps=70000)) == 900.0
    c = hb.s06_cleanup_cmd('~/r', 't2')
    assert '~/r/t2.pid' in c and '~/r/t2_logger.pid' in c and "grep -q 'run_hil.py'" in c
    assert "grep -q 's06_logger.py'" in c and 'kill -TERM' in c and 'kill -KILL' in c
    import subprocess as sp
    a, calls, _ = _bench_env(monkeypatch, tmp_path, None, run=['t2=--test A-L1 --steps 620000'],
                             s06=['t2=heavy,610'], gain_query=False, esp32_ip='10.0.0.2', run_timeout=600.0)
    lims = []

    def fake_ssh(host, cmd, timeout=None):
        calls.append(cmd)
        if 'run_hil.py' in cmd and 's06_logger.py --esp32' in cmd:
            lims.append(timeout)
            raise sp.TimeoutExpired(cmd, timeout)
        return 0, ''
    monkeypatch.setattr(hb, 'ssh', fake_ssh)
    monkeypatch.setattr(hb, 'scp', lambda host, remote, local, recursive=False: 0)
    hb.bench(a)
    assert lims == [740.0]
    assert any('_logger.pid' in c and 'kill -TERM' in c for c in calls)


def test_t3t_9_steps_as_argparse_reads_them():
    """T3T-9: the last --steps wins, --steps=N counts, a non-number is refused (0cb41c6 took the first, missed =)."""
    assert hb.steps_of('--steps 70000 --steps 1') == 1 and hb.steps_of('--steps=70000') == 70000
    assert hb.steps_of("--steps '70000'") == 70000 and hb.steps_of('--test A-L1') is None
    with pytest.raises(ValueError):
        hb.steps_of('--steps x')
    with pytest.raises(ValueError, match='70000'):
        hb.plan_s06(['t2=heavy,60'], _plan('t2=--steps 70000 --steps 1'))
    assert hb.plan_s06(['t2=heavy,60'], _plan('t2=--steps=70000'))['t2']['steps'] == 70000


# ── Codex vòng 2 (T3T-R2-1, T3T-R2-2, T3T-9 còn lại; Liam 16/11 'chuyen phien, sau do sua 3 muc + vong 3') ──

def test_t3t_9_r2_steps_read_by_int_as_argparse():
    """T3T-9 (vòng 2): argparse type=int is int(): '+70000', '70_000' are 70000 (b6f23c2 refused them by isdigit)."""
    assert hb.steps_of('--steps=+70000') == 70000 and hb.steps_of('--steps 70_000') == 70000
    assert hb.plan_s06(['t2=heavy,60'], _plan('t2=--steps +70000'))['t2']['steps'] == 70000
    for bad in ('--steps x', '--steps 7.0', '--steps=', '--steps 0x10'):
        with pytest.raises(ValueError, match='không phải số nguyên'):
            hb.steps_of(bad)


SPAWN_CHILD = ('4908 python3 -c from multiprocessing.spawn import spawn_main; spawn_main(tracker_fd=6, '
               'pipe_handle=8) --multiprocessing-fork')
TRACKER = '4907 python3 -c from multiprocessing.resource_tracker import main;main(5)'


def test_t3t_r2_1_leftovers_see_multiprocessing_children():
    """T3T-R2-1: a 'spawn' plant child (and the resource tracker) of a dead run_hil.py is a leftover; b6f23c2 missed
    it (its cmdline does not name run_hil.py). An unrelated python3 is still not one."""
    txt = f'812 python3 /usr/lib/x/other.py\n{TRACKER}\n{SPAWN_CHILD}\n'
    assert hb.leftovers(txt) == [TRACKER, SPAWN_CHILD]


def test_t3t_r2_1_cleanup_lists_the_tree_before_the_term():
    """T3T-R2-1: the cleanup lists each script's tree (pgrep -P, recursive) before SIGTERM, and SIGKILLs the tree."""
    c = hb.s06_cleanup_cmd('~/r', 't2')
    assert 'pgrep -P' in c and c.index('pgrep -P') < c.index('kill -TERM')
    assert c.index('T="$P $(d $P)"') < c.index('kill -TERM $P') < c.index('kill -KILL $A')
    assert 'do echo "$c"; d "$c"; done' in c                          # child printed before its own children


def _posix_runner():
    """bash with /proc and pgrep: this machine (POSIX), or WSL on Windows; None = skip. Returns (argv, to_path)."""
    import shutil
    import subprocess as sp
    if os.name == 'posix' and os.path.isdir('/proc') and shutil.which('pgrep') and shutil.which('python3'):
        return ['bash', '-c'], str
    if os.name == 'nt' and shutil.which('wsl'):
        try:
            r = sp.run(['wsl', '-e', 'bash', '-c', 'command -v pgrep python3 >/dev/null && [ -d /proc ]'],
                       capture_output=True, timeout=60)
        except (OSError, sp.TimeoutExpired):
            return None
        if r.returncode == 0:
            def to_wsl(p):
                p = os.path.abspath(str(p))
                return '/mnt/' + p[0].lower() + p[2:].replace('\\', '/')
            return ['wsl', '-e', 'bash', '-c'], to_wsl
    return None


# PSC-1 (Codex 16/11 on ca843e8; Liam 16/11, CODE_S06 'Sua test PSC-1'): `kill -0` also succeeds on a zombie (dead,
# not yet reaped), so where nothing reaps it (a container whose PID 1 does not) a killed process looked alive. al PID:
# the process exists and its state (field after the last ') ' of /proc/PID/stat) is not Z.
# A non-number (an empty variable) is not a process: /proc//stat would read /proc/stat.
ALIVE_SH = ('al() { case "$1" in ""|*[!0-9]*) return 1;; esac; '
            's=$(sed "s/.*) //" /proc/$1/stat 2>/dev/null | cut -d" " -f1); [ -n "$s" ] && [ "$s" != Z ]; }; ')


def test_psc1_alive_check_treats_a_zombie_as_dead():
    """PSC-1: a zombie (its parent alive, not waiting) passes `kill -0` but not al(); a live process passes both."""
    import subprocess as sp
    r = _posix_runner()
    if r is None:
        pytest.skip('cần bash có /proc, pgrep, python3 (POSIX hay WSL)')
    argv, _ = r
    script = (ALIVE_SH + "python3 -c 'import os, sys, time\n"
              "z = os.fork()\n"
              "if z == 0: os._exit(0)\n"
              "print(z, flush=True); time.sleep(5)' > /tmp/psc1_$$.txt & H=$!; "
              'for i in $(seq 1 50); do [ -s /tmp/psc1_$$.txt ] && break; sleep 0.1; done; sleep 0.3; '
              'Z=$(cat /tmp/psc1_$$.txt); rm -f /tmp/psc1_$$.txt; echo "state=$(sed "s/.*) //" /proc/$Z/stat | cut -d" " -f1)"; '
              'kill -0 $Z 2>/dev/null && echo k0_zombie; al $Z && echo al_zombie; '
              'kill -0 $H 2>/dev/null && echo k0_live; al $H && echo al_live; kill $H; wait $H 2>/dev/null; true')
    out = sp.run(argv + [script], capture_output=True, timeout=60).stdout.decode('utf-8', 'replace')
    assert 'state=Z' in out and 'k0_zombie' in out, out               # kill -0 says the zombie is there
    assert 'al_zombie' not in out and 'k0_live' in out and 'al_live' in out, out


FAKE_RUN_HIL = '''import multiprocessing as mp, os, signal, sys, time
def child():
    signal.signal(signal.SIGTERM, signal.SIG_IGN)   # a plant child that does not stop on its own
    time.sleep(120)
if __name__ == '__main__':
    mp.set_start_method('spawn', force=True)
    p = mp.Process(target=child, daemon=True)
    p.start()
    with open(sys.argv[1] + '.tmp', 'w') as f:
        f.write(str(p.pid))
    os.replace(sys.argv[1] + '.tmp', sys.argv[1])
    if sys.argv[2] == 'orphan':                         # dies on SIGTERM without stopping its child
        signal.signal(signal.SIGTERM, lambda *a: os._exit(0))
    else:                                               # 'hang': ignores SIGTERM
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
    time.sleep(120)
'''


@pytest.mark.parametrize('mode', ['orphan', 'hang'])
def test_t3t_r2_1_cleanup_stops_the_real_process_tree(tmp_path, mode):
    """T3T-R2-1, real processes (POSIX bash or WSL): a run_hil.py with a multiprocessing 'spawn' child; the cleanup
    leaves neither alive. 'orphan': run_hil.py exits on SIGTERM and leaves the child (b6f23c2 left it running);
    'hang': run_hil.py ignores SIGTERM (both SIGKILLed). Before the cleanup, leftovers() sees the child."""
    import subprocess as sp
    r = _posix_runner()
    if r is None:
        pytest.skip('cần bash có /proc, pgrep, python3 (POSIX hay WSL)')
    argv, to = r
    d = tmp_path / 'r'
    d.mkdir()
    (d / 'run_hil.py').write_text(FAKE_RUN_HIL, encoding='utf-8', newline='\n')
    D = to(d)
    script = (f'D={D}; (python3 $D/run_hil.py $D/child.pid {mode} & echo $! > $D/t2.pid); '
              'for i in $(seq 1 100); do [ -s $D/child.pid ] && break; sleep 0.1; done; '
              'TP=$(cat $D/t2.pid); TC=$(cat $D/child.pid); echo "pids P=$TP C=$TC"; '
              'pgrep -u "$(id -u)" -a python3 | while read -r pid rest; do '
              '[ "$pid" = "$TC" ] && echo "left $pid $rest"; done; echo "## cleanup"; '
              # PSC-1: own names: the cleanup command sets P (empty for the missing logger PID file), c, A, T
              f'{hb.s06_cleanup_cmd(D, "t2")}; echo "## after"; ' + ALIVE_SH +
              'for i in $(seq 1 20); do al $TP || al $TC || break; sleep 0.1; done; '        # PSC-1: a zombie is dead
              'al $TP && echo alive_parent; al $TC && echo alive_child; '
              'kill -KILL $TP $TC 2>/dev/null; true')
    out = sp.run(argv + [script], capture_output=True, timeout=90).stdout.decode('utf-8', 'replace')
    assert 'pids P=' in out and '## after' in out, out
    left = [ln[len('left '):] for ln in out.splitlines() if ln.startswith('left ')]
    assert len(left) == 1 and hb.leftovers(left[0]) == left, out          # the child is seen as a leftover
    after = out.split('## after', 1)[1]
    assert 'alive_parent' not in after and 'alive_child' not in after, out
    cleanup = out.split('## cleanup', 1)[1].split('## after', 1)[0]
    assert 'stop run_hil.py pid=' in cleanup and 'kill run_hil.py pids=' in cleanup, out


FAKE_RUN_HIL_TREE = '''import os, subprocess, sys, time
if __name__ == '__main__':
    # run_hil.py -> child (python3) -> grandchild (sleep): a tree two levels deep
    c = subprocess.Popen([sys.executable, '-c', 'import subprocess, sys, time; '
                          'g = subprocess.Popen(["sleep", "120"]); '
                          'open(sys.argv[1] + ".tmp", "w").write(str(g.pid)); '
                          'import os; os.replace(sys.argv[1] + ".tmp", sys.argv[1]); time.sleep(120)', sys.argv[2]])
    with open(sys.argv[1] + '.tmp', 'w') as f:
        f.write(str(c.pid))
    os.replace(sys.argv[1] + '.tmp', sys.argv[1])
    time.sleep(120)
'''


def test_pi_kill_reaches_a_child_with_children(tmp_path):
    """Liam 16/11, CODE_S06 'Sua, kem test' (found in t3-tools round 3): --pi-kill SIGKILLs run_hil.py and every
    descendant of a tree two levels deep (run_hil.py -> child -> grandchild), real processes (POSIX bash or WSL).
    1f49fbc printed the grandchild twice and never the child (bash function variable is global): the child lived."""
    import subprocess as sp
    r = _posix_runner()
    if r is None:
        pytest.skip('cần bash có /proc, pgrep, python3 (POSIX hay WSL)')
    argv, to = r
    d = tmp_path / 'r'
    d.mkdir()
    (d / 'run_hil.py').write_text(FAKE_RUN_HIL_TREE, encoding='utf-8', newline='\n')
    D = to(d)
    script = (f'D={D}; (python3 $D/run_hil.py $D/child.pid $D/gchild.pid & echo $! > $D/t2.pid); '
              'for i in $(seq 1 100); do [ -s $D/child.pid ] && [ -s $D/gchild.pid ] && break; sleep 0.1; done; '
              'TP=$(cat $D/t2.pid); TC=$(cat $D/child.pid); TG=$(cat $D/gchild.pid); '
              'echo "pids P=$TP C=$TC G=$TG"; '
              f'echo "## kill"; ({hb.pi_stop_cmd(D, "t2", "kill")}); echo "kill_rc=$?"; echo "## after"; ' + ALIVE_SH +
              'for i in $(seq 1 20); do al $TP || al $TC || al $TG || break; sleep 0.1; done; '   # PSC-1: zombie = dead
              'al $TP && echo alive_parent; al $TC && echo alive_child; '
              'al $TG && echo alive_grandchild; kill -KILL $TP $TC $TG 2>/dev/null; true')
    out = sp.run(argv + [script], capture_output=True, timeout=90).stdout.decode('utf-8', 'replace')
    assert 'pids P=' in out and 'kill_rc=0' in out, out
    pids = dict(kv.split('=') for kv in out.split('pids ', 1)[1].splitlines()[0].split())
    targets = out.split('targets=', 1)[1].splitlines()[0].split()
    assert sorted(targets) == sorted([pids['P'], pids['C'], pids['G']]), out     # each once, the child included
    after = out.split('## after', 1)[1]
    assert 'alive' not in after, out


def test_pi_kill_tree_printed_child_first():
    c = hb.pi_stop_cmd('~/r', 'b5', 'kill')
    assert 'do echo "$c"; d "$c"; done' in c and 'd "$c"; echo "$c"' not in c


def test_t3t_r2_2_timeout_text_names_the_s06_formula_only_for_s06_runs(tmp_path, monkeypatch):
    """T3T-R2-2: an ssh time-out of a run without --s06 does not name the S06 formula (b6f23c2 did); an S06 run's
    still does."""
    import subprocess as sp
    a, calls, _ = _bench_env(monkeypatch, tmp_path, None, run=['x=--test A-L1', 't2=--test A-L1 --steps 620000'],
                             s06=['t2=heavy,610'], gain_query=False, esp32_ip='10.0.0.2', run_timeout=600.0)

    def fake_ssh(host, cmd, timeout=None):
        calls.append(cmd)
        if 'python3 run_hil.py' in cmd:
            raise sp.TimeoutExpired(cmd, timeout)
        return 0, ''
    monkeypatch.setattr(hb, 'ssh', fake_ssh)
    monkeypatch.setattr(hb, 'scp', lambda host, remote, local, recursive=False: 0)
    hb.bench(a)
    x = open(os.path.join(a.out, 'pi', 'x_pi.txt'), encoding='utf-8').read()
    assert 'ssh quá 600 s (--run-timeout)' in x and 'S06' not in x
    t2 = open(os.path.join(a.out, 'pi', 't2_pi.txt'), encoding='utf-8').read()
    assert 'ssh quá 740 s (--run-timeout, lượt S06: --steps/1000 + 120)' in t2


def _s06_out(tmp_path):
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'pi' / 't2_esp').mkdir(parents=True)
    (out / 'pi' / 't2_esp' / 'esp32_events.txt').write_text('')
    t, mosi, miso = frames(n=10)
    np.savez(out / 'frames' / 't2_frames.npz', t_send_ns=t, mosi=mosi, miso=miso)
    return out


def test_t3t_6_8_decoder_conditions_and_run_problem(tmp_path, monkeypatch):
    """T3T-6: the decoder's conditions (±1 s pad, TICK) make an S06 run not clean (0cb41c6 read problems only).
    T3T-8: a RunProblem (two #run_start) is judged, not raised (0cb41c6: the exception ended the session)."""
    out = _s06_out(tmp_path)
    res = dict(frames=dict(frames=10, miso_crc_bad=0, empty_in_run=0, unanswered=0))
    monkeypatch.setattr(hb.dec, 'problems', lambda r: [])
    monkeypatch.setattr(hb.dec, 'conditions', lambda r: ['thiếu đệm ±1 s'])
    monkeypatch.setattr(hb, 'tracking', lambda *x: {})
    monkeypatch.setattr(hb, 's06_check', lambda o, n, sub='check': 0)
    monkeypatch.setattr(hb.dec, 'decode', lambda *x: res)
    r = hb.analyze_run(str(out), 't2', s06=True)
    assert not r['clean'] and 'thiếu đệm ±1 s' in r['why']
    monkeypatch.setattr(hb.dec, 'conditions', lambda r: [])

    def dec2(ts, mo, mi, ev=None):
        if ev is not None:
            raise hb.dec.stm.RunProblem('2 #run_start')
        return res
    monkeypatch.setattr(hb.dec, 'decode', dec2)
    r = hb.analyze_run(str(out), 't2', s06=True)
    assert not r['clean'] and any('2 #run_start' in w for w in r['why'])


def test_t3t_7_analyze_only_reads_the_logger_exit_again(tmp_path, monkeypatch):
    """T3T-7: --analyze-only keeps an S06 run with s06_logger exit 1 (or none) not clean (0cb41c6 dropped it)."""
    import json as _j
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'frames' / 't2_frames.npz').write_bytes(b'')
    (out / 'pi').mkdir()
    (out / 'session.json').write_text(_j.dumps(dict(runs=[dict(name='t2', s06=dict(profile='heavy'))])),
                                      encoding='utf-8')
    monkeypatch.setattr(hb, 'analyze_run', lambda o, n, *x, **kw: dict(name=n, clean=True, why=[]))
    monkeypatch.setattr(hb, 'summary_line', lambda r: r['name'])
    for txt, ok in (('logger_exit=1\n', False), ('', False), ('logger_exit=0\n', True)):
        (out / 'pi' / 't2_pi.txt').write_text(txt, encoding='utf-8')
        code, res = hb.analyze_only(SimpleNamespace(out=str(out)))
        assert res[0]['clean'] is ok and code == (0 if ok else 1), (txt, res)


def test_t3t_10_analyze_only_writes_nothing_without_write_summary(tmp_path, monkeypatch):
    """T3T-10: s06_esp32_check output of --analyze-only goes to a temp folder; with --write-summary to a NEW
    check_analyze*/ each time (0cb41c6 wrote and overwrote check_analyze/ always)."""
    import json as _j
    out = _s06_out(tmp_path)
    (out / 'session.json').write_text(_j.dumps(dict(runs=[dict(name='t2', s06=dict(profile='heavy'))])),
                                      encoding='utf-8')
    (out / 'pi' / 't2_pi.txt').write_text('logger_exit=0\n', encoding='utf-8')
    before = sorted(os.listdir(out))
    hb.analyze_only(SimpleNamespace(out=str(out)))
    assert sorted(os.listdir(out)) == before
    hb.analyze_only(SimpleNamespace(out=str(out), write_summary=True))
    hb.analyze_only(SimpleNamespace(out=str(out), write_summary=True))
    assert (out / 'check_analyze' / 't2').is_dir() and (out / 'check_analyze_2' / 't2').is_dir()


# ── fault injection batch 2, iBUS loss (CODE_FAULT2, Codex FH1-3, FH1-5; CODE 17/11: judge and IBUS offon only) ──
IBUS_LINE = ('IBUS: win=5 on=5 frames=700 P=7.00..7.01 ms n=700 late=0 tgap=10 us en=1 total=7000 swa=700/700 chg=0 '
             'now=1 off={} offon={} offcyc=60..120')
MAN_I = dict(faults=dict(rows=[dict(id='I1', fault='ibus_loss', target='ibus', start_ms=5000, end_ms=6000)]))
ONE_STOP = [(0, 'I (1) MOTOR: Motor enabled'), (1, 'I (2) MOTOR: Motor disabled'), (2, 'I (3) MOTOR: Motor enabled'),
            (3, 'I (4) MOTOR: Motor disabled')]
SW = dict(cmd_on_frames=100, held_mismatch=0, unfollowed=0, unobserved=0, settle_frames=20)


FRAME_LINE = 'Frame: unread=0  new seen=5 taken=5 repl=0 drop=0  applied=9000 skipped=0 age_max=952us ibusoff={}'


def test_h7_window_offon_rise_from_the_frame_lines():
    """FH2-3: the samples are the Frame: lines' ibusoff (every block, about 0.5 s); the 10 s IBUS: line is not
    used; fewer than two samples give None, not 0; an H7 without the field gives no key."""
    L = [(0, FRAME_LINE.format(2)), (1, FRAME_LINE.format(2)), (2, FRAME_LINE.format(3)), (3, FRAME_LINE.format(3))]
    assert hb.h7_window(L)['offon_rise'] == 1
    assert hb.h7_window(L[:1])['offon_rise'] is None
    assert hb.h7_window(L + [(4, IBUS_LINE.format(1000, 9))])['offon_rise'] == 1
    assert 'offon_rise' not in hb.h7_window([(0, IBUS_LINE.format(1000, 3)), (1, IBUS_LINE.format(1000, 4))])
    assert 'offon_rise' not in hb.h7_window([(0, FRAME_LINE.split(' ibusoff=')[0])])   # H7 without the part
    h = hb.h7_window([(0, FRAME_LINE.format(0))] * 2)
    assert h['skipped_rise'] == 0 and h['lines'] == 2                    # the old fields still read


def test_judge_ibus_loss_stop_allowed_with_h7_evidence():
    e = hb.esp_window(ONE_STOP)
    for i8, sw in ((False, None), (True, SW)):
        assert hb.judge([], dict(offon_rise=1), e, sw, i8=i8, man=MAN_I) == (True, [])
        ok, why = hb.judge([], None, e, sw, i8=i8, man=MAN_I)                    # no H7 log
        assert not ok and 'H7 offon tăng None' in why[0]
        ok, why = hb.judge([], dict(offon_rise=0), e, sw, i8=i8, man=MAN_I)      # H7 ignored bit 4
        assert not ok and 'H7 offon tăng 0' in why[0]
        two = hb.esp_window(ONE_STOP[:2] + ONE_STOP)                              # 2 stops, schedule allows 1
        ok, why = hb.judge([], dict(offon_rise=1), two, sw, i8=i8, man=MAN_I)
        assert not ok and 'Motor disabled giữa lượt 2 lần (lịch mất iBUS cho tối đa 1)' in why[0]
    # I8: one Motor enabled more than the stops allow
    ok, why = hb.judge([], dict(offon_rise=1), hb.esp_window(ONE_STOP[:1] + ONE_STOP), SW, i8=True, man=MAN_I)
    assert not ok and 'Motor enabled 3 lần (cần 2)' in why[0]


def test_judge_without_ibus_loss_unchanged():
    e = hb.esp_window(ONE_STOP)
    for h7 in (None, dict(stuck_rise=0, skipped_rise=0), dict(offon_rise=0)):
        ok, why = hb.judge([], h7, e, man={})
        assert why == ['ESP32 Motor disabled giữa lượt 1 lần']
        assert hb.judge([], h7, hb.esp_window(ONE_STOP[2:]), SW, i8=True, man={}) == (True, [])
    ok, why = hb.judge([], dict(offon_rise=1), hb.esp_window(ONE_STOP[2:]), man={})
    assert not ok and why == ['H7 offon tăng 1 khi lịch không có mất iBUS']


def test_h7_window_offon_samples_must_cover_the_window():
    """FH3-2: a gap of more than OFFON_GAP_S between samples, or a window whose first / last H7 line is more than
    OFFON_GAP_S from the first / last sample, gives None (lost lines), not a rise counted on part of the run."""
    loop = 'Loop: max=400.0 us prn_max=400.0 us over500us=0 over1ms=0 passes=10'
    ok = [(0.0, loop)] + [(0.5 * k, FRAME_LINE.format(7 if k < 12 else 8)) for k in range(1, 20)] + [(10.0, loop)]
    assert hb.h7_window(ok)['offon_rise'] == 1
    head_lost = [(0.0, loop)] + [x for x in ok[1:] if x[0] >= 6.5]           # Codex's case: samples after the edge
    assert hb.h7_window(head_lost)['offon_rise'] is None
    tail_lost = [x for x in ok[:-1] if x[0] <= 5.0] + [(10.0, loop)]
    assert hb.h7_window(tail_lost)['offon_rise'] is None
    hole = [x for x in ok if not 3.0 < x[0] < 6.0]
    assert hb.h7_window(hole)['offon_rise'] is None


# ── --esp-port none (Liam 02/12 at CODE local_77ce588f: "Duyệt", "làm luôn, vậy cũng tốt") ──

def _wifi_rows(n=50, on=(10, 40), imu_init='0', bad=()):
    rows = []
    for k in range(n):
        rows.append(dict(motor_on=str(int(on[0] <= k < on[1])), imu_init=imu_init,
                         az='40.0' if k in bad else '9.809', gz='0.0'))
    return rows


def test_wifi_esp_window_counts_like_the_serial_lines():
    ev = ['2026-12-02T14:43:50 #us,ev=start,boot=eef60a25,on=0', '2026-12-02T14:44:23 #us_end,boot=eef60a25,on=0']
    w = hb.wifi_esp_window(_wifi_rows(), ev)
    assert (w['motor_enabled'], w['motor_disabled_inside'], w['off_after_on']) == (1, 0, True)
    assert w['bad'] == {'POWERON': 0, 'IMU_INIT_FAIL': 0, 'IMU FAIL STATE': 0}
    w = hb.wifi_esp_window(_wifi_rows(imu_init='2'), ev + ['x #gain,id=0,boot=11111111'])
    assert w['bad']['IMU_INIT_FAIL'] == 50 and w['bad']['POWERON'] == 1          # a reboot inside the run
    assert hb.wifi_esp_window(_wifi_rows(on=(10, 50)), ev)['off_after_on'] is False
    assert hb.imu_bad_rows(_wifi_rows(bad={3, 7})) == 2 and hb.imu_bad_rows(_wifi_rows()) == 0


@pytest.mark.parametrize('val', ['', None])
def test_s6k5_07_empty_imu_init_is_not_an_ok(val):
    # S6K5-07 (Sol round 5, v3.7 K16 (d)): only a positive init record (imu_init = 0) passes
    ev = ['2026-12-02T14:43:50 #us,ev=start,boot=eef60a25,on=0']
    rows = _wifi_rows(imu_init=val)
    if val is None:
        rows = [{k: v for k, v in r.items() if k != 'imu_init'} for r in rows]
    assert hb.wifi_esp_window(rows, ev)['bad']['IMU_INIT_FAIL'] == 50


def _analyze_env(tmp_path, monkeypatch, rows, events=''):
    import csv as _csv
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'pi').mkdir()
    t, mosi, miso = frames(n=10)
    np.savez(out / 'frames' / 'k1_frames.npz', t_send_ns=t, mosi=mosi, miso=miso)
    with open(out / 'pi' / 'k1.csv', 'w', newline='', encoding='utf-8') as f:
        w = _csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (out / 'pi' / 'k1.csv.events.txt').write_text(events, encoding='utf-8')
    monkeypatch.setattr(hb.dec, 'decode', lambda *x, **k: dict(frames=dict(frames=10, miso_crc_bad=0, empty_in_run=0,
                                                                            unanswered=0)))
    monkeypatch.setattr(hb.dec, 'problems', lambda res: [])
    monkeypatch.setattr(hb, 'tracking', lambda *x: {})
    monkeypatch.setattr(hb, 'rpm_spikes', lambda rows: None)
    return str(out)


def test_imu_bad_rows_make_any_run_not_clean(tmp_path, monkeypatch):
    # run05_cap_nap c9c: 147 / 6570 rows hit by the SPI4 slip and both runs were reported SẠCH
    out = _analyze_env(tmp_path, monkeypatch, _wifi_rows(bad={5}))
    r = hb.analyze_run(out, 'k1')
    assert not r['clean'] and r['imu_bad_rows'] == 1 and any('IMU không thể' in w for w in r['why'])
    out2 = _analyze_env(tmp_path / 'b', monkeypatch, _wifi_rows())
    assert hb.analyze_run(out2, 'k1')['clean']


def test_wifi_esp_checks_the_imu_init_of_the_run(tmp_path, monkeypatch):
    out = _analyze_env(tmp_path, monkeypatch, _wifi_rows(imu_init='3'))
    assert hb.analyze_run(out, 'k1')['clean']                           # serial mode: no ESP32 lines given
    r = hb.analyze_run(out, 'k1', wifi_esp=True)
    assert not r['clean'] and r['esp32']['source'] == 'wifi_log' and any('IMU_INIT_FAIL' in w for w in r['why'])


def test_no_port_needs_ip_expect_and_logger(tmp_path, monkeypatch):
    for i, kw in enumerate((dict(esp32_ip=None, expect_esp32='58b08be', no_logger=False),
                            dict(esp32_ip='10.0.0.9', expect_esp32=None, no_logger=False),
                            dict(esp32_ip='10.0.0.9', expect_esp32='58b08be', no_logger=True))):
        a, calls, _ = _bench_env(monkeypatch, tmp_path, out=f'n{i}',
                                 esp_port='none', run=['k1=--test A-K1'], **kw)
        assert hb.bench(a) == (2, []) and calls == []


def test_no_port_boot_resets_by_gpio27_and_opens_no_esp32_port(tmp_path, monkeypatch):
    opened, cmds = [], []

    class Ports(_FakeSerial):
        def __init__(self, port, path):
            opened.append(port)
            super().__init__(port, path)
    for reply, code in (('gpio27_reset done\n', 0), ('gpio27_reset skipped: lgpio not installed\n', 2)):
        a, calls, _ = _bench_env(monkeypatch, tmp_path, out=f'g{code}', esp_port='none', boot=True,
                                 esp32_ip='10.0.0.9', expect_esp32='58b08be', no_logger=False)
        monkeypatch.setattr(hb, 'SerialLog', Ports)

        def popen(argv, stdout=None, stderr=None, reply=reply):
            cmds.append(argv[-1])
            stdout.write(reply.encode())
            stdout.close()
            return SimpleNamespace(wait=lambda timeout=None: 0)
        monkeypatch.setattr(hb.subprocess, 'Popen', popen)
        assert hb.bench(a)[0] == code
        import json as _j
        s = _j.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
        assert s['esp_port'] is None and s['boot']['mode'] == 'gpio27'
    assert opened == ['COM3', 'COM3'] and 'reset_panel(gpio=27, low_s=0.2)' in cmds[0] and 'wait $P' in cmds[0]


def test_r3_1_h7_port_none_t2p_session_is_what_t9_reads(tmp_path, monkeypatch):
    # S6T9-R3-1: the T2 panel run after the ST-Link is unplugged still goes through bench(), and the files it
    # leaves are the files the T9 scorer ties together.
    import hashlib
    import json
    import shlex

    opened = []

    class Ports(_FakeSerial):
        def __init__(self, port, path):
            opened.append(port)
            super().__init__(port, path)

    pi = '/home/liam-zuu/s06_x/T2p'
    args = (f'--load-schedule /home/liam-zuu/s06_x/S06_load.csv --step-log {pi}/steps.csv --steps 625000 '
            '--enc-ripple off')
    reply = lambda c: (0, '## HEAD\nabc') if 'git' in c else (0, 'logger_exit=0')  # noqa: E731
    a, calls, _ = _bench_env(monkeypatch, tmp_path, reply, out='T2p', pi_dir=pi, host='liam-zuu@pi',
                             h7_port='none', esp_port='none', esp32_ip='192.168.1.181', expect_esp32='4b63f13',
                             expect_h7='5ccbd4a', no_logger=False, run=[f'T2p={args}'],
                             s06=['T2p=heavy,610,no-auto-end'], s06_serial='/dev/ttyX', gain_query=False)
    monkeypatch.setattr(hb, 'SerialLog', Ports)
    monkeypatch.setattr(hb, 'scp', lambda *x, **k: 0)
    hb.bench(a)

    assert opened == []
    run_cmds = [c for c in calls if 'run_hil.py' in c and 's06_logger.py' in c]
    assert len(run_cmds) == 1
    run = run_cmds[0]
    assert '--no-auto-end' in run and '--serial /dev/ttyX' in run
    s = json.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    assert s['h7_port'] is None
    assert s['h7_check'].startswith('H7 kiểm trước lượt') and '5ccbd4a' in s['h7_check']
    assert 'h7_fw' not in s and s['h7_fw_all'] == []
    assert not [p for p in os.listdir(a.out) if p.startswith('h7_') and p.endswith('.txt')]

    import s06_t9_check as t9
    argv = ['run_hil.py', *shlex.split(run.split('python3 run_hil.py ', 1)[1].split(' & H=$!', 1)[0])]
    cap_dir = os.path.join(a.out, 'pi', 'T2p_esp')
    os.makedirs(cap_dir, exist_ok=True)
    steps_csv = os.path.join(a.out, 'pi', 'steps.csv')
    csv_bytes = b'step,t_sched_us,t_start_us,t_done_us,t_end_us,miss\n0,1000,1001,1100,1101,0\n'
    with open(steps_csv, 'wb') as f:
        f.write(csv_bytes)
    with open(steps_csv + '.json', 'w', encoding='utf-8') as f:
        json.dump(dict(argv=argv, csv_sha256=hashlib.sha256(csv_bytes).hexdigest()), f)
    t9.check_step_identity(str(steps_csv), str(cap_dir))


def test_h7_port_default_still_opens_com_and_checks_fw(tmp_path, monkeypatch):
    import json
    opened = []

    class Ports(_FakeSerial):
        def __init__(self, port, path):
            opened.append(port)
            super().__init__(port, path)

    a, _, _ = _bench_env(monkeypatch, tmp_path, run=['x=--test A-L1'], expect_h7='45ec4cd')
    monkeypatch.setattr(hb, 'SerialLog', Ports)
    _FakeSerial.lines = {'COM3': [(50.0, H7_FW)]}
    hb.bench(a)
    assert opened[0] == 'COM3'
    s = json.load(open(os.path.join(a.out, 'session.json'), encoding='utf-8'))
    assert 'h7_port' not in s and 'h7_check' not in s
    assert s['h7_fw'] == [dict(sha='45ec4cd0aaaa', dirty=0, env='Debug')]


def test_no_port_session_judged_again_from_the_wifi_log(tmp_path, monkeypatch):
    import json as _j
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'frames' / 'k1_frames.npz').write_bytes(b'')
    (out / 'session.json').write_text(_j.dumps(dict(esp_port=None, runs=[dict(name='k1')])), encoding='utf-8')
    seen = {}
    monkeypatch.setattr(hb, 'analyze_run', lambda o, n, *x, **kw: seen.setdefault(n, kw) and
                        dict(name=n, clean=True, why=[]) or dict(name=n, clean=True, why=[]))
    monkeypatch.setattr(hb, 'summary_line', lambda r: r['name'])
    hb.analyze_only(SimpleNamespace(out=str(out)))
    assert seen['k1'] == {'wifi_esp': True}


def test_s6k08_logger_first_reaches_the_decoder_and_esp32_check(tmp_path, monkeypatch):
    # S6K-08: a --s06 TÊN=…,logger-first run is scored from the first Pi frame by the decoder and s06_esp32_check
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'pi' / 't5_esp').mkdir(parents=True)
    (out / 'pi' / 't5_esp' / 'esp32_events.txt').write_text('')
    t, mosi, miso = frames(n=10)
    np.savez(out / 'frames' / 't5_frames.npz', t_send_ns=t, mosi=mosi, miso=miso)
    seen = {}

    def fake_decode(ts, mo, mi, ev=None, **kw):
        seen['dec'] = kw
        return dict(frames=dict(frames=10, miso_crc_bad=0, empty_in_run=0, unanswered=0))
    monkeypatch.setattr(hb.dec, 'decode', fake_decode)
    monkeypatch.setattr(hb.dec, 'problems', lambda res: [])
    monkeypatch.setattr(hb.dec, 'conditions', lambda res: [])
    monkeypatch.setattr(hb, 'tracking', lambda *x: {})
    import s06_esp32_check as sec
    monkeypatch.setattr(sec, 'main', lambda argv: seen.setdefault('argv', argv) and 0)
    assert hb.analyze_run(str(out), 't5', s06=True, logger_first=True)['clean']
    assert seen['dec'] == {'logger_first': True} and seen['argv'][-1] == '--logger-first'
    seen.clear()
    hb.analyze_run(str(out), 't5', s06=True, check_sub='check2')
    assert seen['dec'] == {} and '--logger-first' not in seen['argv']


# ── S6T8-15: tag imu-loss của --s06 (lượt T8 mất IMU: thông lượng IMU liên tục chỉ báo, không chấm) ──

def test_s6t8_15_plan_s06_imu_loss_tag():
    plan = _plan('t8=--steps 40000')
    got = hb.plan_s06(['t8=heavy,30,logger-first,imu-loss'], plan)['t8']
    assert got['imu_loss'] is True and got['logger_first'] is True
    assert 'imu_loss' not in hb.plan_s06(['t8=heavy,30'], plan)['t8']        # other runs: session.json as before
    for spec in ('t8=heavy,30,imu-los', 't8=heavy,30,imu-loss,imu-loss', 't8=heavy,30,'):
        with pytest.raises(ValueError):
            hb.plan_s06([spec], plan)


def test_s6t8_15_imu_loss_reaches_esp32_check(tmp_path, monkeypatch):
    # S6T8-15: a --s06 TÊN=…,imu-loss run passes --imu-loss to s06_esp32_check; without the tag, no flag
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'pi' / 't8_esp').mkdir(parents=True)
    (out / 'pi' / 't8_esp' / 'esp32_events.txt').write_text('')
    t, mosi, miso = frames(n=10)
    np.savez(out / 'frames' / 't8_frames.npz', t_send_ns=t, mosi=mosi, miso=miso)
    seen = {}
    monkeypatch.setattr(hb.dec, 'decode', lambda *x, **kw: dict(frames=dict(frames=10, miso_crc_bad=0,
                                                                          empty_in_run=0, unanswered=0)))
    monkeypatch.setattr(hb.dec, 'problems', lambda res: [])
    monkeypatch.setattr(hb.dec, 'conditions', lambda res: [])
    monkeypatch.setattr(hb, 'tracking', lambda *x: {})
    import s06_esp32_check as sec
    monkeypatch.setattr(sec, 'main', lambda argv: seen.setdefault('argv', argv) and 0)
    assert hb.analyze_run(str(out), 't8', s06=True, imu_loss=True)['clean']
    assert '--imu-loss' in seen['argv']
    seen.clear()
    hb.analyze_run(str(out), 't8', s06=True, check_sub='check2')
    assert '--imu-loss' not in seen['argv']


def test_s6t8_15_analyze_only_forwards_imu_loss(tmp_path, monkeypatch):
    # S6T8-15: --analyze-only reads imu_loss from the s06 record of session.json, as logger_first
    import json as _j
    out = tmp_path / 'o'
    (out / 'frames').mkdir(parents=True)
    (out / 'frames' / 't8_frames.npz').write_bytes(b'')
    (out / 'frames' / 'k1_frames.npz').write_bytes(b'')
    (out / 'session.json').write_text(_j.dumps(dict(runs=[dict(name='t8', s06=dict(profile='heavy',
                                                                                 imu_loss=True)),
                                                        dict(name='k1')])), encoding='utf-8')
    seen = {}
    monkeypatch.setattr(hb, 'analyze_run', lambda o, n, *x, **kw: seen.update({n: kw}) or
                        dict(name=n, clean=True, why=[]))
    monkeypatch.setattr(hb, 'summary_line', lambda r: r['name'])
    hb.analyze_only(SimpleNamespace(out=str(out)))
    assert seen['t8']['imu_loss'] is True and 'imu_loss' not in seen['k1']
