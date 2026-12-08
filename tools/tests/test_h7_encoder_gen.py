"""H7 EncoderGen (stm32h7/Core/Src/encoder_gen.c) on the PC: the unchanged C file against
fake 16-bit timers, 1 us ticks, random ISR latency, x4 decode like the ESP32 PCNT
(stm32h7/pc_tests/encgen/encgen_sim_main.c).

Bug H7-ENC-RETIME (28/10/2026, model 05_DATA/results/ENC_SCHED_MODEL/2026-10-28_run01):
before the fix a same-direction speed change only changed the half period, so (1) the
next edge after a speed-up came one OLD half period later and (2) the A/B offset stayed
half the old half period, so the ESP32 could decode the wheel backwards after a fast
speed-up or a start from rest. The same scenarios run on the old file (h7-relay-chk
cb91e7a) to show the test sees it.
Run: python -m pytest tools/tests  (needs gcc and git on PATH)"""
import os
import shutil
import subprocess

import pytest

ROOT = os.path.join(os.path.dirname(__file__), '..', '..')
H7 = os.path.join(ROOT, 'stm32h7')
SIM = os.path.join(H7, 'pc_tests', 'encgen')
OLD_REV = 'cb91e7a'          # h7-relay-chk, encoder_gen.c before the fix
pytestmark = pytest.mark.skipif(shutil.which('gcc') is None, reason='gcc not on PATH')

SMOOTH = ['step_up', 'ratio2_5', 'startup_slow', 'startup_fast', 'ramp_down', 'sine']
RESTART = ['reverse', 'stop_start']        # direction change / stop use _stop + _start_wheel
SEEDS = [1, 2, 3]
COUNT_TOL = 6                              # counts, as the Python model of the fix
RESTART_TOL = 10                           # forcing both pins low at a restart costs a few counts


def build(tmp, src_c, defines=()):
    """Copy next to the fake HAL header: a quoted #include looks in the including file's folder first."""
    for f in (os.path.join(H7, 'Core', 'Inc', 'encoder_gen.h'), os.path.join(SIM, 'stm32h7xx_hal.h'),
              os.path.join(SIM, 'encgen_sim_main.c')):
        shutil.copy(f, tmp)
    shutil.copy(src_c, os.path.join(tmp, 'encoder_gen.c'))
    exe = os.path.join(tmp, 'encgen_sim.exe')
    r = subprocess.run(['gcc', '-std=gnu11', '-O2', '-Wall', '-Werror', *defines, '-I', str(tmp),
                        os.path.join(tmp, 'encgen_sim_main.c'), os.path.join(tmp, 'encoder_gen.c'),
                        '-lm', '-o', exe], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return exe


PRE_PF3_REV = 'b907d98'      # int/h7v6-rs4, encoder_gen.c before the S06 T3 (i) PF3 mark (15/11)


@pytest.fixture(scope='module')
def sim_new(tmp_path_factory):
    return build(tmp_path_factory.mktemp('encgen_new'), os.path.join(H7, 'Core', 'Src', 'encoder_gen.c'),
                 ['-DENCGEN_SIM_MARKS'])


@pytest.fixture(scope='module')
def sim_pre_pf3(tmp_path_factory):
    d = tmp_path_factory.mktemp('encgen_pre_pf3')
    src = subprocess.run(['git', 'show', f'{PRE_PF3_REV}:stm32h7/Core/Src/encoder_gen.c'], cwd=ROOT,
                         capture_output=True, text=True, check=True).stdout
    p = os.path.join(d, 'encoder_gen_pre_pf3.c')
    with open(p, 'w', newline='\n') as f:
        f.write(src)
    return build(d, p, ['-DENCGEN_SIM_MARKS'])


@pytest.fixture(scope='module')
def sim_old(tmp_path_factory):
    d = tmp_path_factory.mktemp('encgen_old')
    src = subprocess.run(['git', 'show', f'{OLD_REV}:stm32h7/Core/Src/encoder_gen.c'], cwd=ROOT,
                         capture_output=True, text=True, check=True).stdout
    p = os.path.join(d, 'encoder_gen_old.c')
    with open(p, 'w', newline='\n') as f:
        f.write(src)
    return build(d, p, ['-DENCGEN_NO_HOOK'])      # no event hook before 29/10


def run(exe, scenario, seed):
    out = subprocess.run([exe, scenario, str(seed)], capture_output=True, text=True, check=True).stdout
    rows = []
    for line in out.splitlines():
        _, w, count, ideal, rev, wait_ex, _sec = line.split()
        rows.append(dict(wheel=int(w), count=int(count), ideal=float(ideal), rev=int(rev), wait_ex=int(wait_ex)))
    assert len(rows) == 4
    return rows


@pytest.mark.parametrize('seed', SEEDS)
@pytest.mark.parametrize('scenario', SMOOTH)
def test_fixed_counts_and_direction(sim_new, scenario, seed):
    for r in run(sim_new, scenario, seed):
        assert r['rev'] == 0, r
        assert abs(r['count'] - r['ideal']) <= COUNT_TOL, r


@pytest.mark.parametrize('seed', SEEDS)
@pytest.mark.parametrize('scenario', SMOOTH)
def test_fixed_next_edge_within_new_half_period(sim_new, scenario, seed):
    """S06 T3 / review #2: after a speed-up the next edge comes within one new half period."""
    for r in run(sim_new, scenario, seed):
        assert r['wait_ex'] <= 0, r


@pytest.mark.parametrize('seed', SEEDS)
@pytest.mark.parametrize('scenario', RESTART)
def test_fixed_restarts_unchanged(sim_new, sim_old, scenario, seed):
    """Direction change and stop/start go through _stop + _start_wheel, not changed by the fix."""
    for new, old in zip(run(sim_new, scenario, seed), run(sim_old, scenario, seed)):
        assert abs(new['count'] - new['ideal']) <= RESTART_TOL, new
        assert new['count'] == old['count'] and new['rev'] == old['rev'], (new, old)


@pytest.mark.parametrize('scenario', ['step_up', 'startup_slow'])
def test_old_code_shows_the_bug(sim_old, scenario):
    rows = [r for s in SEEDS for r in run(sim_old, scenario, s)]
    assert any(r['rev'] > 0 and abs(r['count'] - r['ideal']) > 100 for r in rows), rows
    if scenario == 'step_up':
        assert max(r['wait_ex'] for r in rows) > 0


def test_stop_holds_pin_level(sim_new):
    """29/10 (Liam: "Sửa giữ mức"): outputs enabled and forced low from boot;
    after a stop both channels are frozen with the output still enabled, so
    the pins stay driven (before, CCxE was cleared and the pins floated)."""
    r = subprocess.run([sim_new, 'regs', '1'], capture_output=True, text=True)
    assert r.returncode == 0 and 'REGS ok' in r.stdout, r.stdout


def test_old_stop_let_pins_float(sim_old):
    r = subprocess.run([sim_old, 'regs', '1'], capture_output=True, text=True)
    assert r.returncode == 1 and 'pin floats' in r.stdout, r.stdout


def test_start_stop_events_reach_hook(sim_new):
    """S06 T3b (Y5, V2-6): every _start_wheel/_stop call is counted and reported to the hook
    with the timer CNT of the call; without a hook still counted (encgen_sim_main.c 'events')."""
    r = subprocess.run([sim_new, 'events', '1'], capture_output=True, text=True)
    assert r.returncode == 0 and 'EVENTS ok' in r.stdout, r.stdout
    ev = [line.split() for line in r.stdout.splitlines() if line.startswith('EV ')]
    assert len(ev) == 4 * 7
    for w in range(4):
        kinds = ''.join(e[2] for e in ev if e[1] == str(w))
        assert kinds == 'SPSPSPS', kinds       # start, flip (stop + start), stop, start, stop, start


def test_retime_toggles_pf3_once(sim_new):
    """S06 T3 (i) (Liam 15/11, CODE_S06 "Duyệt, code luôn", "Mọi build"): PF3 toggles exactly once per
    same-direction speed change (_retime), inside the interrupts-off section and after the CCR writes;
    never on a start, stop, reverse or an unchanged omega (encgen_sim_main.c 'marks')."""
    r = subprocess.run([sim_new, 'marks', '1'], capture_output=True, text=True)
    assert r.returncode == 0 and 'MARKS ok' in r.stdout, r.stdout
    assert 'M 20' in r.stdout.splitlines()          # 5 edges per wheel x 4 wheels
    val = {ln.split()[0]: int(ln.split()[1]) for ln in r.stdout.splitlines() if ln.startswith('MD')}
    # PF3-2 round 2: a CCR changed at every mark, and each CCR at most marks, so each write is seen before it
    assert val['MD'] == 20 and val['MD1'] >= 15 and val['MD2'] >= 15, r.stdout


def test_pre_pf3_code_has_no_mark(sim_pre_pf3):
    """The same check fails on encoder_gen.c before the change (b907d98): no PF3 toggle at all."""
    r = subprocess.run([sim_pre_pf3, 'marks', '1'], capture_output=True, text=True)
    assert r.returncode == 1 and 'MARKS FAIL' in r.stdout and 'M 0' in r.stdout.splitlines(), r.stdout


@pytest.mark.parametrize('name, old, new', [
    # PF3-1 (Codex 15/11, 16/11; Liam 'Sua ca 4 + vong 2', 'Sua ca 4 + vong 3'): the ODR/BSRR model sees
    # the BSRR word the H7 code itself builds (round 2: a9c9f15 replaced that choice in the PC test)
    ('always_set', '? ((uint32_t)GPIO_PIN_3 << 16) : (uint32_t)GPIO_PIN_3)', '? (uint32_t)GPIO_PIN_3 : (uint32_t)GPIO_PIN_3)'),
    ('always_reset', '? ((uint32_t)GPIO_PIN_3 << 16) : (uint32_t)GPIO_PIN_3)',
     '? ((uint32_t)GPIO_PIN_3 << 16) : ((uint32_t)GPIO_PIN_3 << 16))'),
    ('read_wrong_bit', '(ENC_RETIME_ODR_LOAD() & (uint32_t)GPIO_PIN_3)', '(ENC_RETIME_ODR_LOAD() & 0x4u)'),
    ('reset_wrong_half', '? ((uint32_t)GPIO_PIN_3 << 16) :', '? ((uint32_t)GPIO_PIN_3 << 15) :'),
    ('no_low_at_init', 'HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3, GPIO_PIN_RESET);', ';'),
    ('pull_up', 'g.Pull = GPIO_NOPULL;', 'g.Pull = 1u;'),
    # PF3-2: the toggle moved before the CCR writes
    ('mark_before_ccr', '    ENC_RETIME_MARK(i);                /* S06 T3 (i): after the CCR writes, interrupts still off */\n',
     ''),
    # PF3-2 round 2: PRIMASK set to 0 in place of the value read on entry; restored before the toggle
    ('primask_zero', '__set_PRIMASK(primask);', '__set_PRIMASK(primask & 0u);'),
    ('mark_between_ccr', '    ENC_RETIME_MARK(i);                /* S06 T3 (i): after the CCR writes, interrupts still off */\n',
     ''),
    ('restore_before_mark', '    __set_PRIMASK(primask);\n', ''),
])
def test_pf3_mutants_fail(tmp_path, name, old, new):
    """Each mutant of encoder_gen.c must fail the 'marks' check (fails nothing on the code as it is)."""
    src = open(os.path.join(H7, 'Core', 'Src', 'encoder_gen.c'), encoding='utf-8').read()
    assert src.count(old) == 1, name
    src = src.replace(old, new)
    if name == 'mark_before_ccr':
        anchor = '    t->CCR1 = a_first ? n_at : f_at;\n'
        assert src.count(anchor) == 1
        src = src.replace(anchor, '    ENC_RETIME_MARK(i);\n' + anchor)
    if name == 'mark_between_ccr':
        anchor = '    t->CCR2 = a_first ? f_at : n_at;\n'
        assert src.count(anchor) == 1
        src = src.replace(anchor, '    ENC_RETIME_MARK(i);\n' + anchor)
    if name == 'restore_before_mark':
        anchor = '    ENC_RETIME_MARK(i);                /* S06 T3 (i): after the CCR writes, interrupts still off */\n'
        assert src.count(anchor) == 1
        src = src.replace(anchor, '    __set_PRIMASK(primask);\n' + anchor)
    p = tmp_path / 'encoder_gen_mut.c'
    p.write_text(src, encoding='utf-8')
    exe = build(str(tmp_path), str(p), ['-DENCGEN_SIM_MARKS'])
    r = subprocess.run([exe, 'marks', '1'], capture_output=True, text=True)
    assert r.returncode == 1 and 'MARKS FAIL' in r.stdout, (name, r.stdout)
