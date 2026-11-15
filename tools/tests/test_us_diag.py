"""CODE_US ultrasonic diagnosis (Liam 14/11 session CODE_US 'Duyet, code luon (Recommended)'):
host check of AGV src/ultrasonic/us_diag.c of the edge-capture fix (#usp / #usb format, error returns)
round-tripped through tools/us_diag_report.py; the old busy-wait '#usr' line (feat/us-diag f841c43) and
the report's classification and stop chain on synthetic events + CSV.

Firmware tree: $AGV_FW (e.g. D:/HIL_WT/AGV_us-diag), else ../AGV_FIRMWARE next to this repo.
The C check is skipped when that tree has no src/ultrasonic/us_diag.c or gcc is missing;
FWSIM_REQUIRE=1 turns that skip into a failure. Run: python -m pytest tools/tests/test_us_diag.py"""
import io
import os
import shutil
import subprocess
import sys
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import us_diag_report as ur  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
FW = os.path.abspath(os.environ.get('AGV_FW', os.path.join(REPO, '..', 'AGV_FIRMWARE')))
US_DIR = os.path.join(FW, 'src', 'ultrasonic')
REQUIRE = os.environ.get('FWSIM_REQUIRE') == '1'

EXP_CYCLE = ('#usr,t=1234567890123,cyc=7,cyc_us=85123,drop=2,f=0/ok/512/8700/35/22000/149.2/3,'
             'b=1/norise/0/0/5002/15001/-1.0/0,l=0/tmo/480/12001/7/22500/12.3/1,r=0/rng/470/50/4/13000/-1.0/2\n')
EXP_PING = ('#usp,t=1234567890123,seq=7,drop=2,f=d/149.25/0/1/2/512/8700/10010/-/0,'
            'b=u/-1.00/1/0/0/0/0/10010/b/0,l=f/-1.00/1/0/0/0/0/10010/r/0,r=d/12.30/0/1/4/470/717/10010/-/1\n')
EXP_BLK = '#usb,t=99000001,seq=4321,drop=0,blk=1001,d=15.0/1000.0/230.5/19.9\n'


def _need_fw():
    ok = os.path.isfile(os.path.join(US_DIR, 'us_diag.c')) and shutil.which('gcc') is not None
    if not ok:
        if REQUIRE:
            pytest.fail(f'no us_diag.c in {US_DIR} or no gcc (FWSIM_REQUIRE=1)')
        pytest.skip(f'no us_diag.c in {US_DIR} or no gcc')


@pytest.fixture(scope='module')
def check_out(tmp_path_factory):
    _need_fw()
    exe = str(tmp_path_factory.mktemp('usd') / 'us_diag_check.exe')
    cmd = ['gcc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-I', US_DIR,
           os.path.join(US_DIR, 'us_diag.c'), os.path.join(HERE, 'us_diag_check.c'), '-o', exe]
    if not os.path.isfile(os.path.join(US_DIR, 'us_guard.h')):
        pytest.skip(f'{US_DIR} is the old busy-wait firmware (no us_guard.h)')
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, f'gcc failed:\n{r.stderr}'
    assert 'us_diag.c' not in r.stderr, f'warnings in us_diag.c:\n{r.stderr}'
    run = subprocess.run([exe], capture_output=True, text=True, timeout=30)
    assert run.returncode == 0, run.stderr
    print('firmware tree', FW)
    return run.stdout


def _line(out, tag):
    for l in out.splitlines(keepends=True):
        if l.startswith(tag + ' '):
            return l
    raise AssertionError(f'no {tag} in output:\n{out}')


def test_ping_line_exact(check_out):
    l = _line(check_out, 'PING')
    _, n, rest = l.split(' ', 2)
    assert rest == EXP_PING
    assert int(n) == len(EXP_PING)


def test_blk_line_exact(check_out):
    l = _line(check_out, 'BLK')
    _, n, rest = l.split(' ', 2)
    assert rest == EXP_BLK
    assert int(n) == len(EXP_BLK)


def test_errors_and_names(check_out):
    assert _line(check_out, 'ERR_NULL').split()[1] == '-1'
    assert _line(check_out, 'ERR_SMALL').split()[1] == '-1'
    assert _line(check_out, 'ERR_SMALL_TAIL').split()[1] == '-1'
    assert _line(check_out, 'KIND').split()[1:] == ['u', 'd', 'f', '?']


def test_firmware_lines_parse(check_out):
    rec = ur.parse_usp(_line(check_out, 'PING').split(' ', 2)[2])
    assert rec['t'] == 1234567890123 and rec['seq'] == 7 and rec['drop'] == 2
    f = rec['samples']['f']
    assert (f['res'], f['cm_log'], f['pre'], f['stage'], f['edges'], f['rise'], f['w'], f['dec'], f['why'],
            f['glitch']) == ('ok', 149.25, 0, 1, 2, 512, 8700, 10010, '-', 0)
    assert rec['samples']['b']['res'] == 'unk' and rec['samples']['b']['why'] == 'b'
    assert rec['samples']['l']['res'] == 'far' and rec['samples']['l']['why'] == 'r'
    assert rec['samples']['r']['edges'] == 4 and rec['samples']['r']['glitch'] == 1
    b = ur.parse_usb(_line(check_out, 'BLK').split(' ', 2)[2])
    assert b['blk'] == {'f': 1, 'b': 0, 'l': 0, 'r': 1} and b['d']['l'] == 230.5


# ── parser strictness ──────────────────────────────────────────────────────

def test_parse_accepts_pc_time_prefix():
    rec = ur.parse_usr('2026-11-14T16:30:49.744651 ' + EXP_CYCLE)
    assert rec['cyc'] == 7


@pytest.mark.parametrize('bad', [
    EXP_CYCLE.replace(',r=0/rng/470/50/4/13000/-1.0/2', ''),          # missing sensor
    EXP_CYCLE.replace('f=0/ok/', 'f=0/okk/'),                          # bad result name
    EXP_CYCLE.replace('cyc=7', 'cyc=7,cyc=8'),                         # duplicate field
    EXP_CYCLE.replace('/149.2/3', '/149.2'),                           # short sample
])
def test_parse_rejects(bad):
    with pytest.raises(ValueError):
        ur.parse_usr(bad)


def test_usb_rejects_bad_blk():
    with pytest.raises(ValueError):
        ur.parse_usb(EXP_BLK.replace('blk=1001', 'blk=102'))


# ── classification, openings, stop chain (synthetic) ──────────────────────

def _usr(t, cyc, f, b='0/tmo/480/12001/3/22000/-1.0/0', l='0/tmo/480/12001/3/22000/-1.0/0',
         r='0/tmo/480/12001/3/22000/-1.0/0', cyc_us=90000):
    return f'#usr,t={t},cyc={cyc},cyc_us={cyc_us},drop=0,f={f},b={b},l={l},r={r}'


def _args(**kw):
    a = dict(short_cm=20.0, gap_us=500, dtp_us=25000, rpm_stop=5.0, far_cm=40.0, episode_s=2.0)
    a.update(kw)
    return types.SimpleNamespace(**a)


def _write(tmp_path, events, csv_rows=None):
    ev = tmp_path / 'x.csv.events.txt'
    ev.write_text('\n'.join(events) + '\n', encoding='utf-8')
    cp = None
    if csv_rows is not None:
        cp = tmp_path / 'x.csv'
        with_seq = all(len(r) == 4 for r in csv_rows) and csv_rows
        lines = ['timestamp_us,fl_rpm,fr_rpm,rl_rpm,rr_rpm,pwm_fl,pwm_fr,pwm_rl,pwm_rr,motor_on'
                 + (',log_seq' if with_seq else '')]
        for row in csv_rows:
            t, pwm, rpm = row[:3]
            lines.append(','.join(map(str, [t] + list(rpm) + list(pwm) + [1] + ([row[3]] if with_seq else []))))
        cp.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return str(ev), (str(cp) if cp else None)


def test_classes_in_design_order(tmp_path):
    # w = 583 us -> 10.0 cm (short). pre wins over gap, gap over dtp; dtp 0 means "no previous TRIG".
    ev = [
        _usr(1_000_000, 1, '1/ok/0/583/900/1000/10.0/1'),        # G2 (pre, though gap and dtp too)
        _usr(2_000_000, 2, '0/ok/400/583/900/1000/10.0/1'),      # G4 (gap)
        _usr(3_000_000, 3, '0/ok/400/583/40/1000/10.0/1'),       # G3 (dtp < 25 ms)
        _usr(4_000_000, 4, '0/ok/400/583/40/40000/10.0/1'),      # G5 with PWM != 0, else UNX
        _usr(5_000_000, 5, '0/ok/400/583/40/0/10.0/1'),          # dtp 0 not G3 -> PWM 0 -> UNX
        _usr(6_000_000, 6, '0/ok/400/2915/40/40000/50.0/3'),     # 50 cm: not short
    ]
    e, c = _write(tmp_path, ev, [(3_900_000, (100, 100, 100, 100), (50, 50, 50, 50)),
                                 (4_900_000, (0, 0, 0, 0), (0, 0, 0, 0))])
    res = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(_args())))
    f = res['sensors']['f']
    assert f['short'] == 5
    assert [d['class'] for d in f['short_detail']] == ['G2', 'G4', 'G3', 'G5', 'UNX']
    assert f['short_by_class'] == {'G2': 1, 'G4': 1, 'G3': 1, 'NOISE': 0, 'G5': 1, 'UNX': 1}
    assert res['sensors']['b']['by_result']['tmo'] == 6
    # no CSV: the PWM case falls to UNX
    res2 = ur.report(types.SimpleNamespace(events=e, csv=None, **vars(_args())))
    assert res2['sensors']['f']['short_by_class']['G5'] == 0 and res2['sensors']['f']['short_by_class']['UNX'] == 2


def test_openings_count_nv1_and_stop_chain(tmp_path):
    # f: far, far, short (episode starts), short; flag opens after the 2nd short; PWM 0 one tick later,
    # wheels stop 3 ticks after that.
    ev = [
        _usr(1_000_000, 1, '0/ok/400/5830/40/40000/100.0/3'),
        _usr(1_090_000, 2, '0/ok/400/5830/40/40000/100.0/3'),
        _usr(1_180_000, 3, '0/ok/400/583/40/40000/100.0/3'),
        _usr(1_270_000, 4, '0/ok/400/583/40/40000/10.0/3'),
        '#usb,t=1300000,seq=10,drop=0,blk=1000,d=10.0/-1.0/-1.0/-1.0',
        _usr(1_360_000, 5, '0/ok/400/5830/40/40000/10.0/1', l='0/ok/400/583/40/40000/10.0/1'),
        '#usb,t=1400000,seq=20,drop=0,blk=1010,d=10.0/-1.0/10.0/-1.0',   # l opens, f already open
        '#usb,t=1500000,seq=30,drop=0,blk=0000,d=100.0/-1.0/100.0/-1.0',
    ]
    rows = [(1_300_000, (120, 120, 120, 120), (60, 60, 60, 60)),
            (1_310_000, (0, 0, 0, 0), (40, 40, 40, 40)),
            (1_320_000, (0, 0, 0, 0), (20, 20, 20, 20)),
            (1_330_000, (0, 0, 0, 0), (8, 8, 8, 8)),
            (1_340_000, (0, 0, 0, 0), (2, -3, 1, 0))]
    e, c = _write(tmp_path, ev, rows)
    res = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(_args())))
    op = res['flag_openings']
    assert [(o['sensor'], o['t']) for o in op] == [('f', 1_300_000), ('l', 1_400_000)]
    assert [o['nv'] for o in op] == [3, 1] and res['openings_nv1'] == 1
    ch = res['stop_chains'][0]
    assert ch['sensor'] == 'f'
    # first short of the episode = cycle 3, f TRIG at t + 0 (f is sensor 0): end = 1_180_000 + 400 + 583
    assert ch['raw_to_flag_ms'] == round((1_300_000 - 1_180_983) / 1000, 1)
    assert ch['far_to_flag_ms'] == round((1_300_000 - (1_090_000 + 400 + 5830)) / 1000, 1)
    assert ch['pwm0_ms'] == 10.0 and ch['stop_ms'] == 40.0


def test_trig_time_of_later_sensors_uses_dtp(tmp_path):
    ev = [_usr(1_000_000, 1, '0/ok/400/583/40/40000/10.0/1', b='0/ok/400/583/40/23000/10.0/1',
               l='0/ok/400/583/40/24000/10.0/1', r='0/ok/400/583/40/25000/10.0/1')]
    e, _ = _write(tmp_path, ev)
    res = ur.report(types.SimpleNamespace(events=e, csv=None, **vars(_args())))
    t = {k: res['sensors'][k]['short_detail'][0]['t_trig'] for k in ur.SENSORS}
    assert t == {'f': 1_000_000, 'b': 1_023_000, 'l': 1_047_000, 'r': 1_072_000}
    # dtp 23 and 24 ms are < 25 ms -> G3; 25 ms is not
    cls = {k: res['sensors'][k]['short_detail'][0]['class'] for k in ur.SENSORS}
    assert cls == {'f': 'UNX', 'b': 'G3', 'l': 'G3', 'r': 'UNX'}


def test_bad_lines_are_reported_not_fatal(tmp_path):
    e, _ = _write(tmp_path, [_usr(1, 1, '0/ok/1/2/3/4/5.0/1'), '#usr,t=x', '#us,ev=start,boot=1'])
    res = ur.report(types.SimpleNamespace(events=e, csv=None, **vars(_args())))
    assert res['usr_lines'] == 1 and len(res['bad_lines']) == 1


def test_cli_exit_codes(tmp_path, capsys):
    e, _ = _write(tmp_path, [_usr(1, 1, '0/ok/1/2/3/4/5.0/1')])
    assert ur.main(['--events', e, '--json', str(tmp_path / 'o.json')]) == 0
    assert (tmp_path / 'o.json').is_file()
    assert ur.main(['--events', str(tmp_path / 'missing.txt')]) == 2


def test_agv_logger_keeps_diag_lines_as_dut_events():
    """agv_logger (unchanged) files #usr / #usb as DUT events, not CSV data or rejects."""
    import agv_logger as al
    core = al.LoggerCore(strict=True, src_ip='first')
    assert core.feed(EXP_CYCLE.rstrip('\n'), '10.0.0.2') == ('dut_event', EXP_CYCLE.rstrip('\n'))
    assert core.feed(EXP_PING.rstrip('\n'), '10.0.0.2') == ('dut_event', EXP_PING.rstrip('\n'))
    assert core.feed(EXP_BLK.rstrip('\n'), '10.0.0.2')[0] == 'dut_event'
    assert core.summary().get('rejects', {}) == {}


# ── fix firmware '#usp' (synthetic) ───────────────────────────────────────

def _usp(t, seq, f, b='f/-1.0/0/2/1/480/29000', l='f/-1.0/0/2/1/480/29000', r='f/-1.0/0/2/1/480/29000',
         drop=0):
    """Samples given with 7 fields get dec / why '-' / gl 0 appended (format of 3b392e7 + US-16); dec is the
    collect time of the stage (stage 2: 29000, else 10000), as the firmware decides (US2-8 uses it)."""
    def fix(x):
        if x.count('/') != 6:
            return x
        return x + ('/29000' if x.split('/')[3] == '2' else '/10000') + '/-/0'
    return f'#usp,t={t},seq={seq},drop={drop},f={fix(f)},b={fix(b)},l={fix(l)},r={fix(r)}'


def test_usp_default_short_is_lock_distance_and_noise_class(tmp_path):
    ev = [_usp(1_000_000, 1, 'd/25.0/0/1/2/450/1458'),      # 25 cm: short for the fix (< 30), clean
          _usp(1_050_000, 2, 'd/25.0/0/1/5/450/1458'),      # 5 edges -> NOISE
          _usp(1_100_000, 3, 'd/35.0/0/1/2/450/2041'),      # 35 cm: not short
          _usp(1_150_000, 4, 'u/-1.0/1/0/0/0/0')]           # busy, unknown
    e, c = _write(tmp_path, ev, [(900_000, (0, 0, 0, 0), (0, 0, 0, 0))])
    a = _args()
    a.short_cm = None
    res = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))
    assert res['version'] == 'usp' and res['params']['short_cm'] == 30.0
    f = res['sensors']['f']
    assert f['by_result'] == {'ok': 3, 'far': 0, 'unk': 1} and f['noisy'] == 1
    assert [d['class'] for d in f['short_detail']] == ['UNX', 'NOISE']
    assert res['sensors']['b']['far_high_ms']['med'] == 29.0
    assert res['cyc_ms']['med'] == 50.0


def test_usp_stop_chain_skips_unknown_inside_episode(tmp_path):
    ev = [_usp(1_000_000, 1, 'f/-1.0/0/2/1/480/29000'),
          _usp(1_050_000, 2, 'd/20.0/0/1/2/450/1166'),
          _usp(1_100_000, 3, 'u/-1.0/1/0/0/0/0'),
          _usp(1_150_000, 4, 'd/19.0/0/1/2/450/1108'),
          '#usb,t=1160000,seq=10,drop=0,blk=1000,d=19.0/1000.0/1000.0/1000.0']
    e, c = _write(tmp_path, ev, [(1_160_000, (0, 0, 0, 0), (30, 30, 30, 30)),
                                 (1_200_000, (0, 0, 0, 0), (1, 1, 1, 1))])
    a = _args()
    a.short_cm = None
    res = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))
    ch = res['stop_chains'][0]
    # US2-8: decision times (t_trig + dec), not the echo pulse end
    assert ch['raw_to_flag_ms'] == round((1_160_000 - (1_050_000 + 10000)) / 1000, 1)
    assert ch['lock_to_flag_ms'] == round((1_160_000 - (1_150_000 + 10000)) / 1000, 1)
    assert ch['far_to_flag_ms'] == round((1_160_000 - (1_000_000 + 29000)) / 1000, 1)
    assert ch['pwm0_ms'] == 0.0 and ch['stop_ms'] == 40.0 and ch['diag_lost'] is False
    assert res['flag_openings'][0]['nv'] is None


def test_mixed_versions_is_an_input_error(tmp_path):
    e, _ = _write(tmp_path, [_usr(1, 1, '0/ok/1/2/3/4/5.0/1'), _usp(2, 1, 'd/25.0/0/1/2/450/1458')])
    assert ur.main(['--events', e]) == 2


def test_us15_boundary_1749us_is_short_from_w(tmp_path):
    """1749 us -> 29.995 cm in float32: firmware treats it as near (< 30) although the log rounds to 30.00."""
    assert ur.fw_cm(1749) < 30.0 and ur.fw_cm(1750) >= 30.0
    e, _ = _write(tmp_path, [_usp(1_000_000, 1, 'd/30.00/0/1/2/450/1749')])
    a = _args()
    a.short_cm = None
    res = ur.report(types.SimpleNamespace(events=e, csv=None, **vars(a)))
    assert res['sensors']['f']['short'] == 1


def test_us14_chain_bounded_to_lock_episode_and_rebound_counted(tmp_path):
    ev = [_usp(1_000_000, 1, 'f/-1.0/0/2/1/480/29000'),
          _usp(1_050_000, 2, 'd/35.0/0/1/2/450/2041'),            # mid-band: not far, not short
          _usp(1_100_000, 3, 'd/20.0/0/1/2/450/1166'),
          _usp(1_150_000, 4, 'd/20.0/0/1/2/450/1166'),
          '#usb,t=1160000,seq=10,drop=0,blk=1000,d=20.0/1000.0/1000.0/1000.0',
          '#usb,t=1300000,seq=20,drop=0,blk=0000,d=1000.0/1000.0/1000.0/1000.0']
    rows = [(1_160_000, (100, 100, 100, 100), (50, 50, 50, 50)),
            (1_170_000, (0, 0, 0, 0), (40, 40, 40, 40)),
            (1_180_000, (80, 80, 80, 80), (40, 40, 40, 40)),   # brake not held
            (1_190_000, (0, 0, 0, 0), (30, 30, 30, 30)),
            (5_000_000, (0, 0, 0, 0), (0, 0, 0, 0))]           # stop long after the flag cleared
    e, c = _write(tmp_path, ev, rows)
    a = _args()
    a.short_cm = None
    ch = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))['stop_chains'][0]
    assert ch['t_end'] == 1_300_000 and ch['pwm0_ms'] == 10.0 and ch['pwm_rebound_rows'] == 1
    assert ch['stop_ms'] is None                                   # no stop inside the episode
    assert ch['far_to_flag_ms'] == round((1_160_000 - (1_000_000 + 29000)) / 1000, 1)  # skips 35 cm
    assert ch['unlocked'] is True


def _lock_events(drop_after=0):
    return [_usp(1_000_000, 1, 'f/-1.0/0/2/1/480/29000'),
            _usp(1_100_000, 2, 'd/20.0/0/1/2/450/1166'),
            _usp(1_150_000, 3, 'd/20.0/0/1/2/450/1166'),
            '#usb,t=1163000,seq=10,drop=0,blk=1000,d=20.0/1000.0/1000.0/1000.0',
            '#usb,t=1304000,seq=20,drop=0,blk=0000,d=1000.0/1000.0/1000.0/1000.0',
            _usp(1_400_000, 6, 'f/-1.0/0/2/1/480/29000', drop=drop_after)]


def test_us28_row_of_the_lock_tick_counts(tmp_path):
    """US2-8, time fallback (CSV without log_seq): the CSV row of the tick that set the flag carries the tick
    START time (before the flag): it is part of the episode; the row one full tick earlier is not. US3-3:
    pwm0 is counted from the lock-tick row (0 ticks, 0 ms from its start), not as a negative latency."""
    rows = [(1_153_000, (0, 0, 0, 0), (50, 50, 50, 50)),     # previous tick (t_flag - 10 ms): outside
            (1_160_000, (0, 0, 0, 0), (40, 40, 40, 40)),     # lock tick (starts 3 ms before the flag)
            (1_170_000, (0, 0, 0, 0), (2, 2, 2, 2))]
    e, c = _write(tmp_path, _lock_events(), rows)
    a = _args()
    a.short_cm = None
    ch = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))['stop_chains'][0]
    assert ch['pwm0_ticks'] == 0 and ch['pwm0_ms'] == 0.0 and ch['stop_ms'] == 7.0
    assert ch['rows_by'] == 'time' and ch['csv_gap'] is None and ch['evidence_ok'] is False
    assert ch['lock_to_flag_ms'] == round((1_163_000 - (1_150_000 + 10000)) / 1000, 1)


def test_us28_row_of_the_unlock_tick_excluded(tmp_path):
    """US2-8: the row of the tick that cleared the flag already has the released command: not a rebound."""
    rows = [(1_160_000, (0, 0, 0, 0), (40, 40, 40, 40)),
            (1_290_000, (0, 0, 0, 0), (0, 0, 0, 0)),
            (1_294_000, (0, 0, 0, 0), (0, 0, 0, 0)),         # t_unlock - 10 ms: still inside
            (1_300_000, (90, 90, 90, 90), (0, 0, 0, 0))]     # unlock tick (starts before 1_304_000): outside
    e, c = _write(tmp_path, _lock_events(), rows)
    a = _args()
    a.short_cm = None
    ch = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))['stop_chains'][0]
    assert ch['unlocked'] is True and ch['pwm_rebound_rows'] == 0
    rows[2] = (1_294_000, (90, 90, 90, 90), (0, 0, 0, 0))   # a real rebound inside the episode is counted
    e, c = _write(tmp_path, _lock_events(), rows)
    ch = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))['stop_chains'][0]
    assert ch['pwm_rebound_rows'] == 1


def _seq_events():
    """Lock flag 12 ms into its tick (seq 101 = row of that tick), unlock 12 ms into its tick (seq 115)."""
    return [_usp(1_000_000, 1, 'f/-1.0/0/2/1/480/29000'),
            _usp(1_100_000, 2, 'd/20.0/0/1/2/450/1166'),
            _usp(1_150_000, 3, 'd/20.0/0/1/2/450/1166'),
            '#usb,t=1172000,seq=101,drop=0,blk=1000,d=20.0/1000.0/1000.0/1000.0',
            '#usb,t=1312000,seq=115,drop=0,blk=0000,d=1000.0/1000.0/1000.0/1000.0',
            _usp(1_400_000, 6, 'f/-1.0/0/2/1/480/29000')]


def _seq_rows():
    rows = [(1_150_000, (80, 80, 80, 80), (40, 40, 40, 40), 100)]
    rows += [(1_160_000 + 10_000 * n, (0, 0, 0, 0), (max(0, 30 - 10 * n),) * 4, 101 + n) for n in range(14)]
    rows += [(1_300_000, (90, 90, 90, 90), (0, 0, 0, 0), 115)]      # unlock tick: released command
    return rows


def _chain(tmp_path, events, rows):
    a = _args()
    a.short_cm = None
    e, c = _write(tmp_path, events, rows)
    return ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))['stop_chains'][0]


def test_us33_rows_by_log_seq_when_flag_late_in_tick(tmp_path):
    """US3-3 (Codex round 3): flag 12 ms after its tick start. By log_seq the lock-tick row (seq 101) is in,
    the unlock-tick row (seq 115) is out; by time both would be wrong."""
    ch = _chain(tmp_path, _seq_events(), _seq_rows())
    assert ch['rows_by'] == 'seq' and ch['csv_gap'] is False and ch['diag_lost'] is False
    assert ch['pwm0_ticks'] == 0 and ch['pwm_rebound_rows'] == 0 and ch['evidence_ok'] is True
    assert ch['stop_ms'] == round((1_190_000 - 1_172_000) / 1000, 1)
    rows = _seq_rows()
    rows[8] = (rows[8][0], (50, 50, 50, 50), rows[8][2], rows[8][3])    # brake not held inside the episode
    assert _chain(tmp_path, _seq_events(), rows)['pwm_rebound_rows'] == 1


def test_us33_csv_gap_is_missing_evidence(tmp_path):
    rows = _seq_rows()
    del rows[6]                                                         # lost row inside the episode
    ch = _chain(tmp_path, _seq_events(), rows)
    assert ch['csv_gap'] is True and ch['evidence_ok'] is False
    rows = _seq_rows()
    del rows[1]                                                         # the lock-tick row itself lost
    assert _chain(tmp_path, _seq_events(), rows)['csv_gap'] is True
    rows = _seq_rows()
    del rows[-1]                                                        # the unlock-tick row (seq 115) lost
    rows.append((1_310_000, (0, 0, 0, 0), (0, 0, 0, 0), 116))
    assert _chain(tmp_path, _seq_events(), rows)['csv_gap'] is True


def test_us34_lock_sample_is_the_second_short_of_the_run(tmp_path):
    """US3-4 (Codex round 3): three short samples taken in one control tick; us_guard locks on the 2nd."""
    ev = [_usp(950_000, 1, 'f/-1.0/0/2/1/480/29000'),
          _usp(1_000_000, 2, 'd/20.0/0/1/2/450/1166'),
          _usp(1_050_000, 3, 'd/20.0/0/1/2/450/1166'),
          _usp(1_100_000, 4, 'd/20.0/0/1/2/450/1166'),
          '#usb,t=1120500,seq=10,drop=0,blk=1000,d=20.0/1000.0/1000.0/1000.0']
    ch = _chain(tmp_path, ev, [(1_120_000, (0, 0, 0, 0), (0, 0, 0, 0))])
    assert ch['lock_to_flag_ms'] == 60.5
    assert ch['raw_to_flag_ms'] == round((1_120_500 - 1_010_000) / 1000, 1)


def test_us35_diag_drop_in_file_order(tmp_path):
    """US3-5 (Codex round 3): the '#usp' of an earlier ping is queued after the lock '#usb' and carries the
    drop of a lost unlock '#usb'. In time order that record would be the baseline (no loss seen)."""
    ev = [_usp(1_100_000, 2, 'd/20.0/0/1/2/450/1166'),
          '#usb,t=1163000,seq=10,drop=0,blk=1000,d=20.0/1000.0/1000.0/1000.0',
          _usp(1_150_000, 3, 'd/20.0/0/1/2/450/1166', drop=1),
          _usp(1_200_000, 4, 'f/-1.0/0/2/1/480/29000', drop=1)]
    ch = _chain(tmp_path, ev, [(1_160_000, (0, 0, 0, 0), (0, 0, 0, 0))])
    assert ch['diag_lost'] is True
    ev[3] = _usp(1_200_000, 4, 'f/-1.0/0/2/1/480/29000', drop=0)       # counter goes down: order not trusted
    assert _chain(tmp_path, ev, [(1_160_000, (0, 0, 0, 0), (0, 0, 0, 0))])['diag_lost'] is None


def test_us28_diag_lost_marks_missing_evidence(tmp_path):
    """US2-8: the drop counter of the next diagnosis record rose: a '#usb' (e.g. the unlock) may be missing."""
    rows = [(1_160_000, (0, 0, 0, 0), (40, 40, 40, 40))]
    a = _args()
    a.short_cm = None
    e, c = _write(tmp_path, _lock_events(drop_after=0), rows)
    assert ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))['stop_chains'][0]['diag_lost'] is False
    e, c = _write(tmp_path, _lock_events(drop_after=2), rows)
    res = ur.report(types.SimpleNamespace(events=e, csv=c, **vars(a)))
    assert res['stop_chains'][0]['diag_lost'] is True
    out = io.StringIO()
    ur.print_text(res, out)
    assert 'DIAG LOST' in out.getvalue()


def test_usp_why_and_dec_counted(tmp_path):
    e, _ = _write(tmp_path, [_usp(1_000_000, 1, 'u/-1.00/1/0/0/0/0/10010/b/0'),
                             _usp(1_050_000, 2, 'f/-1.00/1/0/0/0/0/10010/r/0'),
                             _usp(1_100_000, 3, 'u/-1.00/0/1/20/0/0/10010/e/0')])
    a = _args()
    a.short_cm = None
    f = ur.report(types.SimpleNamespace(events=e, csv=None, **vars(a)))['sensors']['f']
    assert f['why']['b'] == 1 and f['why']['r'] == 1 and f['why']['e'] == 1 and f['dec_ms']['med'] == 10.0
    assert f['far_high_ms'] is None                               # reused FAR is not a measured high time
