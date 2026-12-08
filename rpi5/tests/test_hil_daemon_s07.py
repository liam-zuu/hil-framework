"""The S07 fault cases on the panel (Liam 08/12 at CODE: "mấy cái lỗi mới, mở lại phiên PANEL để nó đưa hết
lên PANEL luôn nhé"): the schedules of spec S07 v6 byte for byte, on the S07 task, with the S07 run_hil.py
options; every one loads the way run_hil.main loads it."""
import sys
from fractions import Fraction
import time
from pathlib import Path

import pytest

import fault_schedule
import fault_tasks
import hil_daemon as hd
import o1_tasks
import panel_proto as pp
import run_hil
from hil_node import HILConfig

S07_DIR = Path(hd.HERE) / 'panel_faults' / 's07'

# SHA-256 (fault_schedule.file_sha256) of the files the S07 bench runs used, from the plan manifests in the thesis
# repo: 05_DATA/results/S07/2026-12-08_run14_P1_HIL/ke_hoach/p1_manifest.json (P1, = FAULT_C7/2026-11-14_run01/
# schedules), run15_P4_HIL/ke_hoach/p4_manifest.json (P4), run16_P2_CD_HIL/ke_hoach/p2_manifest.json (P2).
S07_SHA = {
    'p1_enc_FL.csv': '9176a69b25a4cdadbb2249ae189fb39f8f806ccc6b8cc62297850dd2e150ec1b',
    'p1_imu_loss.csv': 'd5f0f4cac741d9a102aa9e68c94848c2398e2d9542215abb07ac8f19b8597fd3',
    'p1_imu_delay100.csv': 'aaca2ebdea76e23470124a84c669f13f33f94a455de69a833f47cbd85be77f0c',
    'p1_gyro_s005.csv': '669799f667a1a45a36bfec11f2678ae8f3a06ec43fe7669929485feab2150f4e',
    'p1_gyro_s03.csv': 'c0675fcc28206d7c1f6949f9b0c471fa966f4b42b7bf8559feece8d3b26b0fc0',
    'p4_ibus_loss.csv': '70ebdc935be001e7b839933a7ed49a5ce74116d0cdcc191a69b5822573db2913',
    'p2_enc_FL_F02.csv': 'd87ef9c9fb674bc6d4bec23d2badde985462ce9b6e497a0abde40a048cb3cb9b',
    'p2_enc_FR_F02.csv': '755dcb0ea19dc8e8c181d24abe7f68d0770e3b63dfd9173c4c45c5b1a8b54d2e',
    'p2_enc_RL_F02.csv': '7853e8fbbdc9fc4fce4cf342f962bbe40808325d9db611927644185033f95c17',
    'p2_enc_RR_F02.csv': '9fccb236154f3dbec21670cb3300a3bc34a7fb608590afdebe09177ac56d24bd',
    'p2_enc_FL_F05.csv': '3f107b821ee87acea568596ddbbc2aa6bac0245600de8420ae9fd267541f14b4',
    'p2_enc_FR_F05.csv': '5469c1a932030bc1f7f9fcf2bae54744971477029642dadf13a098e636663c77',
    'p2_enc_RL_F05.csv': 'acac761c0f91a1993052efe0b9f6f6bd1eb876cc3c7e54296de0a75200870cb1',
    'p2_enc_RR_F05.csv': '538a6609f33326dfe491d6a4ebb4b0ba17a39f8a3edf53ae000ec3275a411285',
    'p2_enc_FL_F08.csv': 'f7eb8408a46570fcd342453d5644fa8b29b44f51ad2bb67e6bc334f3a3701856',
    'p2_enc_FR_F08.csv': '2c4829970ab04d8e2feba0d5ec6e57968826b15d62cc6770994369b6b2cd00e0',
    'p2_enc_RL_F08.csv': 'df8835330615ef3079342c29ca7474d7f522ec05a134603fdd328f0c27b5f97f',
    'p2_enc_RR_F08.csv': '73cd9fdd728c9adff6e3096a7795002c0f4cb5c19e7a38a7faafc7167956b94c',
}
# P3 has no bench run yet: its files are tools/s07_p3.py schedule_text (feat/s07-p3 dbed9dc), rebuilt here
P3 = (('imu_loss', 'imu', ''), ('imu_delay', 'imu', 'd_ms=100'), ('gyro_scale', 'gz', 's=0.3'))


def p3_text(fault, target, params):
    return (fault_schedule.MAGIC + '\n' + ','.join(fault_schedule.COLUMNS) +
            f'\nP3-{fault},{fault},{target},5000,7000,{params}\n')


def test_s07_files_are_the_s07_schedules_byte_for_byte():
    files = sorted(p.name for p in S07_DIR.glob('*.csv'))
    assert files == sorted([*S07_SHA, *(f'p3_{f}.csv' for f, _, _ in P3)])
    for name, digest in S07_SHA.items():
        assert fault_schedule.file_sha256((S07_DIR / name).read_bytes()) == digest, name
    for fault, target, params in P3:
        assert (fault_schedule.file_sha256((S07_DIR / f'p3_{fault}.csv').read_bytes())   # CRLF checkout too
                == fault_schedule.file_sha256(p3_text(fault, target, params).encode()))
    assert {s for _, _, s in hd.S07_TESTS} == set(files)          # every file has its panel entry


def test_s07_list_order_names_and_options():
    names = [n for n, _, _ in hd.S07_TESTS]
    assert names[:6] == ['S07-P1-ENC-FL', 'S07-P1-IMU-LOSS', 'S07-P1-IMU-D100', 'S07-P1-GYRO-005',
                         'S07-P1-GYRO-03', 'S07-P4-RC-LOSS']
    assert names[6:10] == ['S07-P2-FL-F02', 'S07-P2-FR-F02', 'S07-P2-RL-F02', 'S07-P2-RR-F02']
    assert names[-3:] == ['S07-P3-IMU-F08', 'S07-P3-DLY-F08', 'S07-P3-GYRO-F08']
    assert len(names) == 27 == len(set(names))
    assert all(len(n) <= pp.NAME_LEN and n.isascii() for n in names)
    tests = hd.panel_tests()
    assert len(tests) <= pp.PROFILE_MAX
    listed = dict(tests)
    for name, task, schedule in hd.S07_TESTS:
        args = listed[name]
        assert args[:2] == (['--test', 'A-W1'] if task == 'A-W1' else ['--o1', task])
        assert args[2:-2] == list(hd.S07_OPTS)
        assert args[-2:] == ['--faults', str(S07_DIR / schedule)]
    # the S07 bench argument line (tools/s07_p3.py run_args, S07 run16 p2_plan.csv) without the Pi paths
    assert ' '.join(hd.S07_OPTS) == '--seed 0 --imu-noise 20 --ground traction --mu 0.436 --swa arm'


P1_P4 = {   # name -> (fault, target, start_ms, end_ms, params) of spec S07 v6 P1 section 1, P4 section 1
    'S07-P1-ENC-FL': ('enc_loss', 'FL', 3000, 5000, {}),
    'S07-P1-IMU-LOSS': ('imu_loss', 'imu', 3000, 5000, {}),
    'S07-P1-IMU-D100': ('imu_delay', 'imu', 3000, 5000, {'d_ms': 100}),
    'S07-P1-GYRO-005': ('gyro_scale', 'gz', 3000, 5000, {'s': Fraction('0.05')}),
    'S07-P1-GYRO-03': ('gyro_scale', 'gz', 3000, 5000, {'s': Fraction('0.3')}),
    'S07-P4-RC-LOSS': ('ibus_loss', 'ibus', 3000, 7000, {}),
}
P3_SHORT = {'IMU': 'imu_loss', 'DLY': 'imu_delay', 'GYRO': 'gyro_scale'}


@pytest.mark.parametrize('name,task,schedule', hd.S07_TESTS)
def test_each_name_points_at_its_own_case(name, task, schedule):
    row, = fault_schedule.parse((S07_DIR / schedule).read_text(encoding='utf-8'))
    got = (row.fault, row.target, row.start_ms, row.end_ms, dict(row.params))
    part = name.split('-')[1]
    if part in ('P1', 'P4'):
        assert task == 'A-W1' and got == P1_P4[name]
    elif part == 'P2':                     # S07-P2-<wheel>-<speed>: that wheel's encoder from 5000 ms on
        _, _, wheel, speed = name.split('-')
        assert task == f'O1-{speed}' and got[:3] == ('enc_loss', wheel, 5000)
    else:                                  # S07-P3-<fault>-<speed>, window [5000, 7000) ms
        _, _, short, speed = name.split('-')
        assert part == 'P3' and task == f'O1-{speed}'
        assert (row.fault, row.start_ms, row.end_ms) == (P3_SHORT[short], 5000, 7000)


def _spec(parsed):
    return fault_tasks.make_spec(parsed.test) if parsed.test else o1_tasks.make_spec(parsed.o1)


@pytest.mark.parametrize('name,task,schedule', hd.S07_TESTS)
def test_every_s07_case_loads_like_run_hil(monkeypatch, name, task, schedule):
    args = dict(hd.panel_tests())[name]
    # the daemon adds --finite-run, --pose-log, --frame-log and, with --faults, --step-log (HilDaemon.start)
    monkeypatch.setattr(sys, 'argv', ['run_hil.py', *args, '--finite-run', '--pose-log', 'pose.csv',
                                     '--frame-log', 'frames.npz', '--step-log', 'steps.csv'])
    parsed = run_hil._parse_args()
    assert parsed.finite_run and not parsed.mock and parsed.swa == 'arm' and parsed.mu == 0.436
    assert (parsed.test or parsed.o1) == task
    cfg = HILConfig(imu_static=parsed.imu_static, imu_profile=parsed.imu_profile, swa_mode=parsed.swa)
    cfg.lifecycle, _ = run_hil._finite_run_config(parsed, _spec(parsed))
    sched = run_hil.load_faults(parsed, n_omega_modes=0, hil_cfg=cfg, load_schedule=False)
    expected = fault_schedule.parse((S07_DIR / schedule).read_text(encoding='utf-8'))
    assert [(r.fault, r.target, r.start_ms, r.end_ms, dict(r.params)) for r in sched.rows] == [
        (r.fault, r.target, r.start_ms, r.end_ms, dict(r.params)) for r in expected]
    assert sched.sha256 == fault_schedule.file_sha256((S07_DIR / schedule).read_bytes())


def test_banner_fits_for_every_s07_case():
    d = hd.HilDaemon.__new__(hd.HilDaemon)
    d.state = pp.ST_RUN
    for name, _, schedule in hd.S07_TESTS:
        row, = fault_schedule.parse((S07_DIR / schedule).read_text(encoding='utf-8'))
        d._fault_rows = (row,)
        d._run_ns = time.monotonic_ns() - row.start_ms * 1_000_000
        text = d._fault_text()
        assert text.startswith(hd.FAULT_NAMES[row.fault]) and text.endswith('s left') and len(text) <= 22, text
