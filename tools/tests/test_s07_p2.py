"""S07 P2 tool (tools/s07_p2.py): plan rows, schedules, the e_perp window and the PWM zero run."""
import binascii
import os
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'rpi5'), str(ROOT / 'fwsim')]
import protocol as P


@pytest.fixture
def p2():
    import s07_p2
    return s07_p2


def man(p2, part):
    g = lambda c: dict(label=f'A-{c}', gain_set_id=f'A-{c}/G', sha256='0' * 64)
    return dict(part=part, mu=0.436, esp32_sha='f8bd538', h7_sha='5ccbd4a', pi_sha='2ded4ed',
                env=dict(PID='e1', LADRC='e2'), gains=dict(PID=g('PID'), LADRC=g('LADRC')),
                schedules={p2.schedule_name(t, w): 'x' for t in p2.TASKS for w in p2.WHEELS})


def test_plan_rows_counts(p2):
    cd, sua = p2.plan_rows(man(p2, 'CD')), p2.plan_rows(man(p2, 'SUA'))
    main = lambda rows, nen: [r for r in rows if r['main'] and (r['case'] == 'nen') == nen]
    assert (len(cd), len(sua)) == (29, 47)
    assert len(main(cd, False)) == len(main(sua, False)) == 24 and len(main(sua, True)) == 18
    assert not main(cd, True)
    rep = [r for r in sua if not r['main']]
    assert [(r['controller'], r['task'], r['case'], r['seed']) for r in rep] == \
        [('PID', 'O1-F05', 'enc_FL', j) for j in range(1, 6)]
    assert len({r['id'] for r in sua}) == len(sua)
    first = [r for r in sua if r['controller'] == 'PID'][:5]
    assert [r['case'] for r in first] == ['nen', 'enc_FL', 'enc_FR', 'enc_RL', 'enc_RR']   # luật chung 6
    assert '--faults' not in first[0]['args'] and '--faults ~/s07_p2/enc_FR_F02.csv' in first[2]['args']


def test_schedule_end_is_command_end(p2):
    import o1_tasks
    text = p2.schedule_text('O1-F05', 'FL')
    assert text.splitlines()[-1] == 'ENC-FL,enc_loss,FL,5000,13651,'           # the C3 / C5 schedule
    for t in p2.TASKS:
        assert p2.end_ms(t) <= o1_tasks.task(t)[0] * 1000 < p2.end_ms(t) + 1


def test_perp_window(p2):
    import hil_o1_score as s
    a, period = 3010.5, 1e-3
    k = np.arange(3011, 3011 + 2000)
    e = np.where(k < 4000, 0.02, np.where(k < 4500, 0.05, 0.2))
    w = s.perp_window(dict(t=(k - a) * period, e_perp=e), a, period, 4000, 4800)
    assert w['pre_max_m'] == 0.02 and w['post_max_m'] == 0.2 and w['crossing'] == 'vượt'
    assert w['first_over_d_ms'] == pytest.approx(500.0) and w['n_after'] == 800 and w['rows_cover_end']
    w = s.perp_window(dict(t=(k - a) * period, e_perp=e), a, period, 4000, 4400)
    assert w['crossing'] == 'không vượt' and w['first_over_d_ms'] is None


def reply(k, duty, rid=7, age=2):
    b = bytearray(P.encode_torques(duty, seq=k - age))
    struct.pack_into('<II', b, P.OFS_MISO_ID, rid, k - age)
    struct.pack_into('<H', b, P.OFS_MISO_CRC, binascii.crc_hqx(b[:8] + b[10:], 0xffff))
    return np.frombuffer(b, dtype=np.uint8)


def test_pwm_zero(p2):
    n = 1000
    mosi = np.stack([np.frombuffer(P.encode_state([0] * 10, run_id=7, seq=k), np.uint8) for k in range(n)])
    send = np.arange(n, dtype=np.int64) * 1_000_000
    miso = np.stack([reply(k, [0] * 4 if k >= 600 else [1] * 4) if k >= 2 else np.zeros(P.FRAME_SIZE, np.uint8)
                     for k in range(n)])
    r = p2.pwm_zero(miso, mosi, send, 500, 900)
    assert r['pwm_zero_step'] == 600 and r['pwm_L_ms'] == pytest.approx(100.0) and r['pwm_verdict'] == 'về 0'
    r = p2.pwm_zero(miso, mosi, send, 100, 500)
    assert r['pwm_zero_step'] is None and r['pwm_verdict'] == 'không về 0 trong cửa sổ'


def test_pwm_zero_without_valid_reply(p2):
    n = 300
    mosi = np.stack([np.frombuffer(P.encode_state([0] * 10, run_id=7, seq=k), np.uint8) for k in range(n)])
    send = np.arange(n, dtype=np.int64) * 1_000_000
    miso = np.stack([reply(k, [1] * 4, rid=8) if k >= 2 else np.zeros(P.FRAME_SIZE, np.uint8) for k in range(n)])
    r = p2.pwm_zero(miso, mosi, send, 100, 200)          # every reply of another run id: none accepted (S7P2-8)
    assert r['pwm_replies'] == 0 and r['pwm_verdict'] == 'không đủ quan sát' and r['pwm_L_ms'] is None


def test_first_rise_ignores_flag_on_at_fault(p2):
    ts = np.arange(0, 100, 10, dtype=float)
    flag = np.array([0, 1, 1, 1, 0, 0, 1, 1, 1, 1])
    rise, on_at = p2.first_rise(ts, flag, 25, 95)        # on before 25, off at 40, on again at 60 (S7P2-6)
    assert rise == 60 and on_at is True
    assert p2.first_rise(ts, flag, 65, 95) == (None, True)


def test_phase_and_verdict(p2):
    u = 6.0
    assert p2.phase_of(1004, 1000, 2000, u).startswith('chưa kết luận')       # S7P2-3: inside the clock bound
    assert p2.phase_of(990, 1000, 2000, u) == 'trước bơm'
    assert p2.phase_of(1500, 1000, 2000, u) == 'trong RUN'
    assert p2.phase_of(2501, 1000, 2000, u) == 'sau hết RUN'
    row = dict(part='SUA', case='enc_FL')
    v = lambda phase, crossing='không vượt', n=1: p2.run_verdict(row, dict(latch_phase=phase, crossing=crossing,
                                                                            latch_n=n))
    assert v('trong RUN') == 'đạt' and v('trong RUN', 'vượt') == 'không đạt (vượt D)'
    assert v('chưa kết luận (quanh hết RUN)', 'vượt') == 'không đạt (vượt D)'     # S7P2-R2-2
    tail = p2.run_verdict(row, dict(latch_phase='trong RUN', crossing='không vượt', latch_n=1, rows_cover_end=False))
    assert tail == 'chưa kết luận (đuôi RUN chưa chấm)'                          # S7P2-R2-1
    assert v('sau hết RUN') == 'không chốt trong RUN'                           # S7P2-4: latch in STOPPING
    assert v(None, n=0) == 'không chốt trong RUN' and v('trước bơm') == 'chốt trước bơm'
    assert v('chưa kết luận (quanh mốc bơm)') == 'chưa kết luận'
    nen = dict(part='SUA', case='nen')
    assert p2.run_verdict(nen, dict(crossing='không vượt', latch_n=1)) == 'phát hiện nhầm'
    assert p2.run_verdict(nen, dict(crossing='vượt', latch_n=0)) == 'không chốt'


AGV = Path(os.environ.get('AGV_REPO', r'D:\CLAUDE_THESIS\03_CODE\AGV_FIRMWARE'))


def strip_guard(text):
    """src/main.c as compiled without S07_ENC_GUARD: drop '#ifdef S07_ENC_GUARD' blocks, keep their '#else' part."""
    out, mode = [], None
    for line in text.splitlines():
        t = line.strip()
        if t == '#ifdef S07_ENC_GUARD' and mode is None:
            mode = 'if'
            continue
        if mode and t == '#else':
            mode = 'else'
            continue
        if mode and t == '#endif':
            mode = None
            continue
        if mode != 'if':
            out.append(line)
    return '\n'.join(out)


def test_fix_firmware_keeps_the_log_count_read(p2):
    """The RS-4 exception of SUA runs (module docstring): AGV SUA_ESP32 src/main.c without its S07_ENC_GUARD blocks is
    f8bd538's (blank lines aside), and src/encoder is the same tree."""
    import subprocess
    if not AGV.exists():
        pytest.skip(f'no AGV checkout at {AGV}')
    git = lambda *a: subprocess.run(['git', '-C', str(AGV), *a], capture_output=True, text=True, encoding='utf-8', check=True).stdout
    fix, base = git('show', f'{p2.SUA_ESP32}:src/main.c'), git('show', 'f8bd538:src/main.c')
    norm = lambda t: [l for l in t.splitlines() if l.strip()]
    assert norm(strip_guard(fix)) == norm(base)
    assert git('rev-parse', f'{p2.SUA_ESP32}:src/encoder') == git('rev-parse', 'f8bd538:src/encoder')
    h = git('show', f'{p2.SUA_ESP32}:src/motor/enc_guard.h')
    assert f'ENC_GUARD_DUTY_MIN  {p2.DUTY_MIN} ' in h and f'ENC_GUARD_T_US      {int(p2.T_ENC_MS)}000LL' in h
