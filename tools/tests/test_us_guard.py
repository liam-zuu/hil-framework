"""CODE_US fix (Liam 14/11 session CODE_US 'Duyet, Codex truoc buoi (Recommended)'): host check of AGV
src/ultrasonic/us_guard.c (lock after 2 near samples, unlock after 6 far samples with the throttle
released inside that far run, slow zone 30..80 cm, UNKNOWN handling). Compiles tools/tests/us_guard_check.c.

Firmware tree: $AGV_FW (e.g. D:/HIL_WT/AGV_us-diag), else ../AGV_FIRMWARE next to this repo. Skipped when
that tree has no src/ultrasonic/us_guard.c or gcc is missing; FWSIM_REQUIRE=1 turns the skip into a failure.
Run: python -m pytest tools/tests/test_us_guard.py"""
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
FW = os.path.abspath(os.environ.get('AGV_FW', os.path.join(REPO, '..', 'AGV_FIRMWARE')))
US_DIR = os.path.join(FW, 'src', 'ultrasonic')


def test_us_guard_checks(tmp_path):
    if not (os.path.isfile(os.path.join(US_DIR, 'us_guard.c')) and shutil.which('gcc')):
        if os.environ.get('FWSIM_REQUIRE') == '1':
            pytest.fail(f'no us_guard.c in {US_DIR} or no gcc (FWSIM_REQUIRE=1)')
        pytest.skip(f'no us_guard.c in {US_DIR} or no gcc')
    exe = str(tmp_path / 'us_guard_check.exe')
    cmd = ['gcc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-I', US_DIR,
           os.path.join(US_DIR, 'us_guard.c'), os.path.join(HERE, 'us_guard_check.c'), '-o', exe, '-lm']
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, f'gcc failed:\n{r.stderr}'
    assert 'us_guard.c' not in r.stderr, f'warnings in us_guard.c:\n{r.stderr}'
    run = subprocess.run([exe], capture_output=True, text=True, timeout=30)
    lines = run.stdout.splitlines()
    fails = [l for l in lines if l.startswith('FAIL')]
    assert run.returncode == 0 and not fails, '\n'.join(fails) or run.stdout + run.stderr
    assert sum(l.startswith('PASS') for l in lines) >= 56, run.stdout
