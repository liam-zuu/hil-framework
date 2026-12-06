"""S07 P2 tool (tools/s07_p2.py): plan rows, schedules, the e_perp window and the PWM zero run."""
import binascii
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
