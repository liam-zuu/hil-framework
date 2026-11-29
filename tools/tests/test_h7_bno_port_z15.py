"""H7 bno_emu_port.c, S06 Z15 (1): PG12 toggles once per normal CS rise in EXTI4_IRQHandler, masked, never on
the missed-edge branches; the CS state machine (transactions, missed edges) is unchanged.

Written by Claude (CODE_S06 29/11). Builds stm32h7/pc_tests/bno_port/bno_port_sim_main.c (real bno_emu_port.c and
bno_emu.c on a HAL stand-in with a GPIOG register model) with the current file and with the file of f5b67e4 (before
PG12). Run: python -m pytest tools/tests/test_h7_bno_port_z15.py  (needs gcc and git on PATH)"""
import os
import shutil
import subprocess

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
H7 = os.path.join(ROOT, 'stm32h7')
SIM = os.path.join(H7, 'pc_tests', 'bno_port')
OLD_REV = 'f5b67e4'
pytestmark = pytest.mark.skipif(shutil.which('gcc') is None, reason='gcc not on PATH')


def build(tmp, old=False):
    inc = [os.path.join(SIM), os.path.join(H7, 'Core', 'Inc'), os.path.join(H7, 'Core', 'Src')]
    if old:
        for path in ('stm32h7/Core/Src/bno_emu_port.c', 'stm32h7/Core/Inc/bno_emu_port.h'):
            src = subprocess.run(['git', 'show', f'{OLD_REV}:{path}'], cwd=ROOT, capture_output=True, text=True,
                                 check=True).stdout
            with open(os.path.join(tmp, os.path.basename(path)), 'w', newline='\n') as f:
                f.write(src)
        shutil.copy(os.path.join(SIM, 'bno_port_sim_main.c'), tmp)
        main = os.path.join(tmp, 'bno_port_sim_main.c')
        inc = [str(tmp)] + inc
    else:
        main = os.path.join(SIM, 'bno_port_sim_main.c')
    exe = os.path.join(tmp, 'bno_port_sim.exe')
    cmd = ['gcc', '-std=gnu11', '-O2', '-Wall', '-Werror']
    for d in inc:
        cmd += ['-I', d]
    if old:
        cmd.append('-DOLD_PORT')
    cmd += [main, os.path.join(H7, 'Core', 'Src', 'bno_emu.c'), '-lm', '-o', exe]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return exe


def run(exe):
    r = subprocess.run([exe], capture_output=True, text=True)
    res = {}
    for line in r.stdout.splitlines():
        status, _, rest = line.partition(' ')
        if status in ('PASS', 'FAIL'):
            res[rest.split(':')[0]] = status
    return r.returncode, res, r.stdout


def test_current_marks_only_normal_rise(tmp_path):
    code, res, out = run(build(tmp_path))
    assert code == 0, out
    assert set(res.values()) == {'PASS'} and len(res) == 13, out


def test_old_file_has_no_mark_and_same_state_machine(tmp_path):
    code, res, out = run(build(tmp_path, old=True))
    assert code == 1, out
    for name in ('init_pg12_output_low', 'init_before_exti4', 'mark_on_normal_rise', 'toggle_back',
                 'mark_after_missed'):
        assert res[name] == 'FAIL', out
    # what the change must not alter: transactions and missed edges count the same on the same scenario (the
    # no_mark_* checks count marks from the new file's sequence, so on the old file they fail by construction)
    for name in ('xfers_unchanged', 'no_mark_on_fall', 'init_no_bsrr'):
        assert res[name] == 'PASS', out
    assert 'marks 0 missed 2 xfers 5' in out, out
