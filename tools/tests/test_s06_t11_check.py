"""Tests of tools/s06_t11_check.py (S06 T11): the known-answer log, the Y12 comparison on a throw-away AGV git
repo, the chain check. Run: python -m pytest tools/tests/test_s06_t11_check.py -q"""
import csv
import json
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import s02_metrics as sm  # noqa: E402
import s06_t11_check as t11  # noqa: E402
from agv_logger import COLUMNS  # noqa: E402

PID = dict(kp_xy=1.5, ki_xy=0.05, kp_wz=1.0, ki_wz=0.05, pos_kp=6.0, pos_ki=3.0, k_psi=1.0)


def _write_known(tmp_path, rows):
    p = tmp_path / 'k.csv'
    with open(p, 'w', newline='') as f:
        f.write(','.join(COLUMNS) + '\n')
        for r in rows:
            f.write(t11._line(r) + '\n')
    return str(p)


def test_known_answer_equals_score_run_offline(tmp_path):
    grams, rows, meta = t11.make_known_lines()
    answer, chk = t11.known_answer(rows, meta)
    assert chk['separates'] and chk['gen_pauses'] > 0 and chk['lost'] > 0
    assert grams[0] == ','.join(COLUMNS) and grams.count(grams[t11.DUP_AT + 1]) == 2
    m = sm.score_run(sm.load_log(_write_known(tmp_path, rows)), t11.TEST, 'hil', sender_t0_us=float(t11.T0_US))
    res = t11.compare(answer, m, t11.REL_FULL)
    assert all(x['ok'] for x in res), [x for x in res if not x['ok']]
    assert answer['window_rows'] > 600 and 0 < answer['missing_pct'] < 1


def test_a_ticks_denominator_or_a_missing_metric_is_caught():
    _, rows, meta = t11.make_known_lines()
    answer, chk = t11.known_answer(rows, meta)
    got = dict(answer, pwm_tv=chk['pwm_tv_if_ticks'])
    bad = [x['metric'] for x in t11.compare(answer, got, t11.REL_CSV) if not x['ok']]
    assert bad == ['pwm_tv']
    got = {k: v for k, v in answer.items() if k != 'e_wz'}
    assert [x['metric'] for x in t11.compare(answer, got, t11.REL_CSV) if not x['ok']] == ['e_wz']
    got = dict(answer, window_rows=answer['window_rows'] + 1)        # counting the duplicate line
    assert [x['metric'] for x in t11.compare(answer, got, t11.REL_FULL) if not x['ok']] == ['window_rows']


def test_rounding_of_metrics_csv_is_inside_the_csv_tolerance():
    _, rows, meta = t11.make_known_lines()
    answer, _ = t11.known_answer(rows, meta)
    got = {k: float(f'{v:.6g}') for k, v in answer.items()}
    assert all(x['ok'] for x in t11.compare(answer, got, t11.REL_CSV))


def test_dap_an_end_to_end_through_the_logger(tmp_path):
    out = tmp_path / 'da'
    assert t11.main(['dap-an', '--out', str(out), '--speed', '1.5']) == 0
    res = json.loads((out / 'result.json').read_text(encoding='utf-8'))
    assert res['ok'] and res['logger_exit'] == 0 and res['metrics_exit'] == 0
    assert all(x['ok'] for x in res['csv']) and all(x['ok'] for x in res['full'])
    summ = json.loads((out / 'known.csv.summary.json').read_text(encoding='utf-8'))
    assert summ['mode'] == 'strict' and len(summ['segments']) == 1
    assert summ['segments'][0]['duplicates'] == 1
    assert t11.main(['dap-an', '--out', str(out)]) == t11.BAD         # one run, one folder


# ── Y12 on a throw-away AGV repo ──

INI = """[env:esp32-s3-devkitc-1]
build_flags =
    -I src/controller
    ; -DTEST_MODE
[env:ladrc]
extends = env:esp32-s3-devkitc-1
build_flags =
    ${env:esp32-s3-devkitc-1.build_flags}
    -DCTRL_MODE=CTRL_ADRC
[env:fast_imu]
extends = env:esp32-s3-devkitc-1
build_flags =
    ${env:esp32-s3-devkitc-1.build_flags}
    -DIMU_REPORT_PERIOD_US=10000UL
[env:odd]
extends = env:esp32-s3-devkitc-1
build_flags =
    ${env:esp32-s3-devkitc-1.build_flags}
    -DKD_HACK=1 ; a macro the control code reads
    -DS06_LOAD
"""


def _git(repo, *a):
    subprocess.run(['git', '-C', str(repo)] + list(a), check=True, capture_output=True)


def _commit(repo, files, msg):
    for p, text in files.items():
        f = repo / p
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(text, encoding='utf-8')
    _git(repo, 'add', '-A')
    _git(repo, '-c', 'user.name=t', '-c', 'user.email=t@t', 'commit', '-q', '-m', msg)
    return subprocess.run(['git', '-C', str(repo), 'rev-parse', 'HEAD'], capture_output=True, text=True,
                          check=True).stdout.strip()


@pytest.fixture
def agv(tmp_path):
    repo = tmp_path / 'agv'
    repo.mkdir()
    _git(repo, 'init', '-q')
    base = {'platformio.ini': INI, 'src/imu/imu.h': '#ifndef IMU_REPORT_PERIOD_US\n#define IMU_REPORT_PERIOD_US 50000UL\n#endif\n',
            'src/controller/vel_ctrl.h': '#ifndef CTRL_MODE\n#define CTRL_MODE CTRL_PID\n#endif\n',
            'src/controller/vel_ctrl.c': '#ifdef KD_HACK\nint kd = 1;\n#endif\n',
            'src/controller/gain_set.c': 'int range = 1;\n'}
    base.update({'src/' + s: f'/* {s} */\n' for s in t11.FW_SOURCES_DEFAULT if s != 'controller/vel_ctrl.c'})
    a = _commit(repo, base, 'A')
    b = _commit(repo, {'src/controller/gain_set.c': 'int range = 2;\n'}, 'B: not compiled into the DLL')
    c = _commit(repo, {'src/controller/pid.c': '/* kd changed */\n'}, 'C: control source changed')
    return repo, a, b, c


def _ga(tmp_path, dll_commit, rate=20.0, ground='traction', imu=True, gains=PID):
    d = tmp_path / 'ga'
    d.mkdir()
    meta = dict(tool_check=True, script=dict(commit='abc1234', dirty=False),
                fwsim_build=dict(esp32=dict(commit=dll_commit[:7], dirty=False), sources=t11.FW_SOURCES_DEFAULT),
                imu=dict(rate_hz=rate) if imu else None, plant_seed=1, s03_run='x',
                controllers=dict(PID=dict(plant_by_mu={'0.5': dict(ground_model=ground)})))
    (d / 'meta.yaml').write_text(''.join(f'{k}: {json.dumps(v)}\n' for k, v in meta.items()), encoding='utf-8')
    cols = ['kind', 'controller', 'lan_thu', 'feasible'] + [n + s for n in t11.glc.NAMES['PID'] for s in ('', '_f32')]
    with open(d / 'selected.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        row = dict(kind='send_to_HIL', controller='PID', lan_thu=1, feasible='True')
        for n, v in gains.items():
            row[n], row[n + '_f32'] = repr(v), repr(float(np.float32(v)))
        w.writerow(row)
    return d


def _hil(tmp_path, fw_sha, env='esp32-s3-devkitc-1', gains=PID, imu_init=0, ground='traction'):
    _, rows, _ = t11.make_known_lines()
    rows = rows[:300]
    for r in rows:
        r['imu_init'] = imu_init
    log = tmp_path / 'run.csv'
    with open(log, 'w', newline='') as f:
        f.write(','.join(COLUMNS) + '\n')
        f.writelines(t11._line(r) + '\n' for r in rows)
    first = next(r['log_seq'] for r in rows if r['motor_on'] == 1)
    body = ','.join(f'{n}={float(np.float32(gains[n])):.9g}' for n in t11.glc.NAMES['PID'])
    ev = [f'2026-12-04T10:00:00.00000{k} #gain,id=7,applied_n=1,ctrl=PID,{body},first_seq={first},line_drop=0,'
          f'boot=4753dc47' for k in range(3)]
    ev += [f'2026-12-04T10:00:00.01000{k} #us,ev=start,boot=4753dc47,on=0,swb=1500,first_seq={first},line_drop=0'
           for k in range(3)]
    ev += [f'2026-12-04T10:00:00.02000{k} #fw,sha={fw_sha[:12]},dirty=0,env={env}' for k in range(3)]
    (tmp_path / 'run.csv.events.txt').write_text('\n'.join(ev) + '\n', encoding='utf-8')
    ack = tmp_path / 'run_gain_ack.txt'
    ack.write_text(f'# ack tx=5,req_id=7,ok=1,err=none,sha={fw_sha[:12]},env={env},mac=aa:bb:cc:dd:ee:ff,'
                   f'boot=4753dc47,id=7,applied_n=1,ctrl=PID,{body}\n#ket_qua,ma=0\n', encoding='utf-8')
    pi = tmp_path / 'run_pi.txt'
    pi.write_text(f'INFO Plant RNG seed = 1, wheels_lifted = True, ground_model = {ground}, mu_hd = [0.5]\n',
                  encoding='utf-8')
    gf = tmp_path / 'gain.json'
    gf.write_text(json.dumps(dict(ctrl='PID', id=7, gains=gains)), encoding='utf-8')
    return str(log), str(ack), str(pi), str(gf)


def _y12(tmp_path, agv_repo, ga, hil, out='y12'):
    log, ack, pi, gf = hil
    return t11.main(['y12', '--ga', str(ga), '--ctrl', 'PID', '--gain-file', gf, '--log', log, '--ack', ack,
                     '--pi-log', pi, '--agv', str(agv_repo), '--out', str(tmp_path / out)])


def _bad(tmp_path, out='y12'):
    return json.loads((tmp_path / out / 'y12.json').read_text(encoding='utf-8'))['khong_dat']


def test_y12_all_match_also_across_a_commit_that_only_changes_non_compiled_files(tmp_path, agv):
    repo, a, b, _ = agv
    assert _y12(tmp_path, repo, _ga(tmp_path, a), _hil(tmp_path, b)) == 0, _bad(tmp_path)
    rows = list(csv.DictReader(open(tmp_path / 'y12' / 'y12.csv', encoding='utf-8')))
    assert {r['ket_qua'] for r in rows} <= {'khop', 'bao'} and len(rows) >= 16


@pytest.mark.parametrize('case, want', [
    ('src', 'control source'), ('rate', 'IMU rate Hz'), ('no_imu', 'IMU in the GA'), ('macro', '-DKD_HACK'),
    ('ground', 'ground_model'), ('gain', 'gain kp_wz (GA -> file)'), ('hil_imu', 'IMU in the HIL run'),
])
def test_y12_each_difference_fails(tmp_path, agv, case, want):
    repo, a, b, c = agv
    ga_kw, hil_kw, fw = {}, {}, b
    if case == 'src':
        fw = c
    elif case == 'rate':
        hil_kw['env'] = 'fast_imu'
    elif case == 'no_imu':
        ga_kw['imu'] = False
    elif case == 'macro':
        hil_kw['env'] = 'odd'
    elif case == 'ground':
        hil_kw['ground'] = 'rigid'
    elif case == 'gain':
        ga_kw['gains'] = dict(PID, kp_wz=1.0000001)
    elif case == 'hil_imu':
        hil_kw['imu_init'] = 2
    assert _y12(tmp_path, repo, _ga(tmp_path, a, **ga_kw), _hil(tmp_path, fw, **hil_kw)) == 1
    bad = _bad(tmp_path)
    assert any(x.startswith(want) for x in bad), bad
    if case == 'macro':
        assert not any('S06_LOAD' in x for x in bad)        # a macro the control code never names is not a config


def test_y12_ctrl_mode_of_the_env_is_reported_not_failed(tmp_path, agv):
    repo, a, b, _ = agv
    assert _y12(tmp_path, repo, _ga(tmp_path, a), _hil(tmp_path, b, env='ladrc')) == 0
    rows = list(csv.DictReader(open(tmp_path / 'y12' / 'y12.csv', encoding='utf-8')))
    assert any(r['muc'].startswith('CTRL_MODE') and r['ket_qua'] == 'bao' for r in rows)


def test_env_macros_resolve_extends_and_comments():
    m = t11.env_macros(INI, 'odd')
    assert m == {'KD_HACK': '1', 'S06_LOAD': None}
    assert t11.env_macros(INI, 'esp32-s3-devkitc-1') == {}
    with pytest.raises(t11.InputError):
        t11.env_macros(INI, 'nope')


def test_chain_reports_missing_stages(tmp_path, agv):
    repo, a, b, _ = agv
    ga = _ga(tmp_path, a)
    for n in ('lock.yaml', 'pareto.csv'):
        (ga / n).write_text('x\n', encoding='utf-8')
    log, ack, pi, gf = _hil(tmp_path, b)
    hil = tmp_path / 'hil'
    (hil / 'pi').mkdir(parents=True)
    os.replace(log, hil / 'pi' / 'k1.csv')
    os.replace(log + '.events.txt', hil / 'pi' / 'k1.csv.events.txt')
    os.replace(ack, hil / 'pi' / 'k1_gain_ack.txt')
    code = t11.main(['chuoi', '--ga', str(ga), '--ctrl', 'PID', '--gain-file', gf, '--hil', str(hil), '--run', 'k1',
                     '--metrics', str(tmp_path / 'm'), '--dap-an', str(tmp_path / 'd'), '--y12', str(tmp_path / 'y'),
                     '--out', str(tmp_path / 'c')])
    assert code == 1
    res = json.loads((tmp_path / 'c' / 't11.json').read_text(encoding='utf-8'))
    bad = res['khong_dat']
    assert 'HIL: file session.json' in bad and 'HIL: file k1.csv.summary.json' in bad
    assert 'phan tich: file metrics.csv' in bad and 'dap an: file result.json' in bad
    ok = {f"{x['khau']}: {x['muc']}" for x in res['items'] if x['ok']}
    assert {'GA: meta.yaml script commit, clean', 'GA: schema selected.csv (7 gains + _f32)',
            'gain: #gain_ack ok=1, ma=0', 'gain: schema gain file'} <= ok
