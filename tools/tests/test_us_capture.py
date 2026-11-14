"""CODE_US edge capture (Liam 15/11 session CODE_US 'Sua ca 14 + vong 2 (Recommended)'): host check of AGV
src/ultrasonic/ultrasonic.c against the stubs in tools/tests/us_shim/ (the test drives clock, ECHO levels and
the GPIO ISR): clean echo, FAR reused once then UNKNOWN (US-1), short glitch skipped / extra edges UNKNOWN
(US-5), TRIG inside a critical section (US-7), edge budget (US-8), decision time (US-16), late rise, 400 cm
bound. Real ISR latency and preemption are board-only.

Firmware tree: $AGV_FW (e.g. D:/HIL_WT/AGV_us-diag), else ../AGV_FIRMWARE next to this repo. Skipped when that
tree has no src/ultrasonic/us_guard.h (old busy-wait firmware) or gcc is missing; FWSIM_REQUIRE=1 turns the
skip into a failure. Run: python -m pytest tools/tests/test_us_capture.py"""
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
FW = os.path.abspath(os.environ.get('AGV_FW', os.path.join(REPO, '..', 'AGV_FIRMWARE')))
US_DIR = os.path.join(FW, 'src', 'ultrasonic')
SHIM = os.path.join(HERE, 'us_shim')


def test_us_capture_checks(tmp_path):
    if not (os.path.isfile(os.path.join(US_DIR, 'us_guard.h')) and shutil.which('gcc')):
        if os.environ.get('FWSIM_REQUIRE') == '1':
            pytest.fail(f'no edge-capture ultrasonic.c in {US_DIR} or no gcc (FWSIM_REQUIRE=1)')
        pytest.skip(f'no edge-capture ultrasonic.c in {US_DIR} or no gcc')
    exe = str(tmp_path / 'us_capture_check.exe')
    cmd = ['gcc', '-std=gnu11', '-O2', '-Wall', '-Wextra', '-Wno-unused-parameter', '-I', SHIM, '-I', US_DIR,
           os.path.join(US_DIR, 'ultrasonic.c'), os.path.join(HERE, 'us_capture_check.c'), '-o', exe, '-lm']
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, f'gcc failed:\n{r.stderr}'
    assert 'ultrasonic.c' not in r.stderr, f'warnings in ultrasonic.c:\n{r.stderr}'
    run = subprocess.run([exe], capture_output=True, text=True, timeout=30)
    lines = run.stdout.splitlines()
    fails = [l for l in lines if l.startswith('FAIL')]
    assert run.returncode == 0 and not fails, '\n'.join(fails) or run.stdout + run.stderr
    assert sum(l.startswith('PASS') for l in lines) >= 25, run.stdout
