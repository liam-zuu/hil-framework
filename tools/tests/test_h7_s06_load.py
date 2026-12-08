"""S06 T10 H7 load accounting (stm32h7/Core/Src/s06_load.c) on the PC: nested
interrupts played as nested calls with a hand-set cycle counter
(stm32h7/pc_tests/s06_load/s06_load_sim.c), so exclusive times are exact.
Not covered: the real interrupt entry/exit cost and the effect of the masked
bookkeeping on latency (board measurements, spec S06 T10).
Run: python -m pytest tools/tests  (needs gcc on PATH)"""
import os
import shutil
import subprocess

import pytest

ROOT = os.path.join(os.path.dirname(__file__), '..', '..')
H7 = os.path.join(ROOT, 'stm32h7')
SIM = os.path.join(H7, 'pc_tests', 's06_load')
pytestmark = pytest.mark.skipif(shutil.which('gcc') is None, reason='gcc not on PATH')

CHECKS = ['outer_exclusive', 'middle_exclusive', 'inner_exclusive', 'sibling_exclusive',
          'primask_restored', 'wrap_inside_handler', 'count_sum_max', 'report_restarts_window',
          'idle_counted', 'report_restores_primask',
          # 08/11 (L51): one T10 line per call
          'print_next_idle', 'snapshot_restarts_window', 'print_next_lines', 'print_next_done',
          'print_keeps_next_window', 'print_next_one_handler', 'snapshot_restores_primask',
          # T10U-R6-2 (Liam 15/11, CODE_S06 'Sua du + vong 7'): main-loop poll
          'poll_waits_print', 'poll_takes_due', 'poll_not_twice', 'poll_not_early', 'poll_takes_at_10000',
          'poll_restores_primask']


@pytest.fixture(scope='module')
def result(tmp_path_factory):
    d = tmp_path_factory.mktemp('s06_load')
    for f in (os.path.join(SIM, 'stm32h7xx_hal.h'), os.path.join(SIM, 's06_load_sim.c'),
              os.path.join(H7, 'Core', 'Inc', 's06_load.h'), os.path.join(H7, 'Core', 'Src', 's06_load.c')):
        shutil.copy(f, d)
    exe = os.path.join(d, 's06_load_sim.exe')
    r = subprocess.run(['gcc', '-std=gnu11', '-O2', '-Wall', '-Werror', '-DS06_PC_TEST', '-I', str(d),
                        os.path.join(d, 's06_load_sim.c'), os.path.join(d, 's06_load.c'), '-o', exe],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    r = subprocess.run([exe], capture_output=True, text=True)
    res = {}
    for line in r.stdout.splitlines():
        status, _, rest = line.partition(' ')
        if status in ('PASS', 'FAIL'):
            res[rest.split(':')[0]] = status
    return r.returncode, res, r.stdout


@pytest.mark.parametrize('name', CHECKS)
def test_check(result, name):
    _, res, out = result
    assert res.get(name) == 'PASS', out


def test_exit_code(result):
    code, _, out = result
    assert code == 0, out


def test_t10_header_window_number_and_start(result):
    """T10U-R3-1 (Liam 15/11, CODE_S06 'H7 in so cua so + vong 6'): every 'T10:' header ends with wn (window
    number since boot) and t0_ms (HAL tick at the window start): Report at 10 s, snapshots at 20 s, 30 s."""
    import re
    _, _, out = result
    heads = [ln for ln in out.splitlines() if ln.startswith('T10:')]
    got = [tuple(int(x) for x in re.search(r' wn=(\d+) t0_ms=(\d+) lk=\d+ up_ms=\d+\s*$', h).groups())
           for h in heads]
    assert got[:3] == [(1, 0), (2, 10000), (3, 20000)], heads
    assert all(re.match(r'T10: win_ms=\d+ isr_us=\d+ idle_pass=\d+ idle_us_est=\d+ cal=\d+/\d+ ovh_cyc=\d+ ', h)
               for h in heads)                                         # older parsers still match the prefix


def test_t10_poll_window_tiles_and_link_count(result):
    """T10U-R6-2, R6-3 (Codex round 6; Liam 15/11, CODE_S06 'Sua du + vong 7'): with the tick advancing 1 ms per read,
    the polled windows are >= 10 000 ms, each starts where the previous one ended, and the header ends with
    lk = the link-up count passed in (fails on 60c69df: no S06Load_PollSnapshot, no lk)."""
    import re
    _, _, out = result
    rx = re.compile(r'T10: win_ms=(\d+) .* wn=(\d+) t0_ms=(\d+) lk=(\d+) up_ms=(\d+)\s*$')
    got = [tuple(int(x) for x in rx.search(ln).groups()) for ln in out.splitlines() if ln.startswith('T10:')]
    assert [g[3] for g in got] == [0, 0, 0, 7, 8], got
    assert got[3:] == [(10006, 4, 30000, 7, 12345), (10001, 5, 40006, 8, 45678)], got
    for p, q in zip(got[2:], got[3:]):
        assert q[2] == p[2] + p[0]                                       # windows tile
    assert all(g[0] >= 10000 for g in got[1:])


def test_link_period_line_and_poll_pass_up_tick():
    """Round 7 (Liam 15/11, CODE_S06 'Sua hep + vong 8'): main.c is not built by the PC sim, so its source is checked:
    the 'Link period' line ends with ' up_ms=' printed from _up_first_ms (the tick of 'SPI link up at t='), and the
    T10 poll gets the same tick (fails on 344f21f)."""
    import re
    src = open(os.path.join(H7, 'Core', 'Src', 'main.c'), encoding='utf-8').read()
    m = re.search(r'printf\("Link period: [^"]*\(Pi: %lu ms at 1 kHz\) up_ms=%lu\\r\\n",(.*?)\);', src, re.S)
    assert m, 'Link period printf without up_ms'
    assert m.group(1).rstrip().endswith('(unsigned long)_up_first_ms')
    assert 'S06Load_PollSnapshot(_n_link_up, _up_first_ms, _t10_pend)' in src
    assert re.search(r'printf\("SPI link up at t=%lu ms\\r\\n", \(unsigned long\)_up_first_ms\);', src)
