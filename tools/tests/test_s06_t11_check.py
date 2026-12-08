"""Tests of tools/s06_t11_check.py (S06 T11): the known-answer log, the Y12 comparison on a throw-away AGV git
repo, the chain check. Run: python -m pytest tools/tests/test_s06_t11_check.py -q"""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import s02_metrics as sm  # noqa: E402
import s06_t11_check as t11  # noqa: E402
from agv_logger import COLUMNS, LoggerCore, SEGMENT_COLUMNS  # noqa: E402

PID = dict(kp_xy=1.5, ki_xy=0.05, kp_wz=1.0, ki_wz=0.05, pos_kp=6.0, pos_ki=3.0, k_psi=1.0)


def _dump(path, value):
    path.write_text(json.dumps(value), encoding='utf-8')


@pytest.fixture(autouse=True)
def _sender_map_of_this_run(monkeypatch):
    # The synthetic frame logs here hold a manifest only, s02_plant_ticks.map_run cannot run on them: the map the
    # fixture wrote next to this run's log (<log stem>_plant_map.json) stands for the recomputed map (S6T11-3).
    def fake(frames, log, test):
        path = Path(log).with_name(Path(log).stem + '_plant_map.json')
        return json.loads(path.read_text(encoding='utf-8')) if path.is_file() else {}
    monkeypatch.setattr(t11, 'recompute_sender_map', fake)


def _frames(bench, **man):
    np.savez(bench / 'frames' / 'run_frames.npz', manifest=np.array(json.dumps(dict(proto='mosi_v4_miso_v6', **man))))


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


def test_S6T11_9_dap_an_end_to_end_through_the_logger(tmp_path, capsys):
    out = tmp_path / 'da'
    assert t11.main(['dap-an', '--out', str(out), '--speed', '1.5']) == 0
    res = json.loads((out / 'result.json').read_text(encoding='utf-8'))
    assert res['ok'] and res['logger_exit'] == 0 and res['metrics_exit'] == 0
    assert all(x['ok'] for x in res['csv']) and all(x['ok'] for x in res['full'])
    summ = json.loads((out / 'known.csv.summary.json').read_text(encoding='utf-8'))
    assert summ['mode'] == 'strict' and len(summ['segments']) == 1
    assert summ['segments'][0]['duplicates'] == 1
    assert summ['rejects'] == {'n_cols_85': 1}
    meta = json.loads((out / 'answer.json').read_text())['meta']
    assert all(int(r['log_seq']) != meta['rejected_seq'] for r in csv.DictReader((out / 'known.csv').open()))
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=0'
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


@pytest.fixture(scope='module')
def agv(tmp_path_factory):
    repo = tmp_path_factory.mktemp('agv')
    _git(repo, 'init', '-q')
    # Small C firmware API: read real initialized values in each build, including -D overrides.
    header = """
#include "imu.h"
#define CTRL_PID 0
#ifndef CTRL_MODE
#define CTRL_MODE CTRL_PID
#endif
typedef struct { float kd, integral_limit, output_limit; struct {float b0;} eso; } axis;
typedef struct { axis vx, vy, wz; } axes;
typedef struct { float wz_corr_max, e_psi_reset, t_age_us, t_settle_us, gyro_sat, n_back, sigma_gz, sigma_a,
                       omega_min, k_r, q_wz, t_slip_us, t_still_us, b_max, g_ref; } params;
axes *vel_ctrl_pid(void);
axes *vel_ctrl_adrc(void);
params *heading_params(void);
params *imu_fusion_params(void);
void vel_ctrl_init(void);
void vel_ctrl_set_mode(int mode);
"""
    init = """#include "vel_ctrl.h"
static axes axes0;
static params p = {.t_age_us=IMU_REPORT_PERIOD_US * 5 / 2};
axes *vel_ctrl_pid(void) {return &axes0;}
axes *vel_ctrl_adrc(void) {return &axes0;}
params *heading_params(void) {return &p;}
params *imu_fusion_params(void) {return &p;}
void vel_ctrl_set_mode(int mode) {}
extern float pid_kd(void);
void vel_ctrl_init(void) {
    axes0.vx.kd = pid_kd();
#ifdef KD_HACK
    axes0.vx.kd += KD_HACK;
#endif
}
"""
    base = {'platformio.ini': INI, 'src/imu/imu.h': '#ifndef IMU_REPORT_PERIOD_US\n#define IMU_REPORT_PERIOD_US 50000UL\n#endif\n',
            'src/controller/vel_ctrl.h': header, 'src/controller/vel_ctrl.c': init,
            'src/controller/gain_set.c': 'int range = 1;\n'}
    base.update({'src/' + s: f'/* {s} */\n' for s in t11.FW_SOURCES_DEFAULT if s != 'controller/vel_ctrl.c'})
    base['src/controller/pid.c'] = 'float pid_kd(void) {return 0.0f;}\n'
    base['src/controller/imu_fusion.c'] = 'int below(float ar, float r_th) {return ar < 0.5f * r_th;}\n'
    a = _commit(repo, base, 'A')
    b = _commit(repo, {'src/controller/gain_set.c': 'int range = 2;\n'}, 'B: not compiled into the DLL')
    c = _commit(repo, {'src/controller/pid.c': 'float pid_kd(void) {return 0.25f;}\n'}, 'C: different kd')
    return repo, a, b, c


def _ga(tmp_path, dll_commit, rate=20.0, ground='traction', imu=True, gains=PID):
    d = tmp_path / 'ga'
    d.mkdir()
    meta = dict(tool_check=True, script=dict(commit='abc1234', dirty=False),
                fwsim_build=dict(esp32=dict(commit=dll_commit[:7], dirty=False), sources=t11.FW_SOURCES_DEFAULT,
                                 dll_sha256='ab' * 32),
                imu=dict(rate_hz=rate) if imu else None, plant_seed=1, s03_run='x',
                controllers=dict(PID=dict(plant_by_mu={'0.5': dict(ground_model=ground, mu_hd=[0.5]*4,
                    wheels_lifted=True, io_delay_ms=0, imu_source='plant', imu_delay_ms=26)})))
    budget = dict(seeds=[1], pop=4, n_gen=2)
    _dump(d / 'lock.yaml', dict(common=dict(tool_check=True), controllers=dict(PID=dict(tool_check=True, **budget))))
    _dump(d / 'meta_PID.yaml', dict(tool_check=True, controller='PID', run=dict(phase='main', **budget),
                                    firmware=dict(dll_sha256='ab' * 32)))
    (d / 'pareto.csv').write_text('controller,feasible\nPID,True\n')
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
    bench = tmp_path / 'hil'
    tmp_path = bench / 'pi'
    tmp_path.mkdir(parents=True)
    (bench / 'frames').mkdir()
    _, rows, _ = t11.make_known_lines()
    rows = rows[:922]
    for i, r in enumerate(rows):
        r.update(log_seq=i + 100, timestamp_us=t11.T0_US - 100000 + i * 10000, tick=i)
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
    last = rows[-1]
    ev.append(f"2026-12-04T10:00:00 #run_start,first_data_seq={first},timestamp_us={t11.T0_US},duration_s=9.12")
    ev.append(f"2026-12-04T10:00:09 #run_end,seq={last['log_seq']+1},last_data_seq={last['log_seq']},"
              f"log_qdrop=0,log_send_err=0,timestamp_us={last['timestamp_us']+10000}")
    (tmp_path / 'run.csv.events.txt').write_text('\n'.join(ev) + '\n', encoding='utf-8')
    ack = tmp_path / 'run_gain_ack.txt'
    ack.write_text(f'# ack tx=5,req_id=7,ok=1,err=none,sha={fw_sha[:12]},env={env},mac=aa:bb:cc:dd:ee:ff,'
                   f'boot=4753dc47,id=7,applied_n=1,ctrl=PID,{body}\n#ket_qua,ma=0\n', encoding='utf-8')
    pi = tmp_path / 'run_pi.txt'
    pi.write_text(f'INFO Plant RNG seed = 1, wheels_lifted = True, ground_model = {ground}, mu_hd = [0.5]\n',
                  encoding='utf-8')
    _frames(bench, imu_source='plant', imu_delay_ms=26, io_delay_ms=0)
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
    ('src', 'control parameter vel_ctrl_pid()->vx.kd'), ('rate', 'IMU rate Hz'), ('no_imu', 'IMU in the GA'),
    ('macro', 'control parameter vel_ctrl_pid()->vx.kd'),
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


def _csv(path, records):
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)


@pytest.fixture
def chain(tmp_path, agv):
    repo, a, b, _ = agv
    ga = _ga(tmp_path, a)
    hil = _hil(tmp_path, b)
    log, _, _, gain = map(Path, hil)
    bench = log.parent.parent
    _dump(bench / 'session.json', dict(runs=[dict(name='run', args='--test A-K1')]))
    _dump(bench / 'meta.yaml', dict(firmware={k: dict(commit=b, dirty=False) for k in ('esp32', 'rpi5', 'h7')},
                                    script=dict(commit=a), inputs=[str(gain)]))
    _dump(bench / 'bench_summary.json', dict())
    data = list(csv.DictReader(log.open()))
    seg = Path(str(log) + '.segments.csv')
    _csv(seg, [dict(row=i, log_seq=r['log_seq'], timestamp_us=r['timestamp_us'], segment=0, status='ok')
               for i, r in enumerate(data, 1)])
    _dump(Path(str(log) + '.summary.json'), dict(mode='strict', status='closed', header='match',
          files={name: sm.file_digest(p) for name, p in [('csv', log), ('segments', seg)]},
          segments=[dict(segment=0, consistent=True, run_end_groups=[dict(last_data_seq=int(data[-1]['log_seq']))])]))
    assert _y12(tmp_path, repo, ga, hil) == 0
    metrics = tmp_path / 'metrics'
    metrics.mkdir()
    _csv(metrics / 'runs.csv', [dict(run_id='run', platform='hil', controller='PID', test_id='A-K1', file=str(log))])
    _dump(log.with_name('run_plant_map.json'), dict(ok=True, sender_t0_us=t11.T0_US, test='A-K1',
                                                   esp_log=log.name, frame_log='run_frames.npz'))
    scored, = sm.run_dir_metrics(str(metrics))
    assert scored['status'] == 'ok' and scored['t0_metric_method'] == 'sender'
    _dump(metrics / 'meta.yaml', dict(commit=b, inputs=['runs.csv', str(log)]))
    known = tmp_path / 'known'
    known.mkdir()
    _dump(known / 'result.json', dict(ok=True))
    _dump(known / 'meta.yaml', dict(commit=b, inputs=['known.csv', 'answer.json']))
    return ['chuoi', '--ga', str(ga), '--gain-file', str(gain), '--ctrl', 'PID', '--hil', str(bench),
            '--run', 'run', '--metrics', str(metrics), '--dap-an', str(known), '--y12', str(tmp_path / 'y12'),
            '--out', str(tmp_path / 'chain')]


@pytest.mark.parametrize('key,value', [('io_delay_ms', 2), ('imu_source', 'static'), ('imu_delay_ms', 0),
                                      ('mu_hd', [0.5, 0.5, 0.3, 0.5]), ('wheels_lifted', False)])
def test_S6T11_1_plant_difference(tmp_path, agv, key, value):
    repo, a, b, _ = agv
    ga, hil = _ga(tmp_path, a), _hil(tmp_path, b)
    if key in ('wheels_lifted', 'mu_hd'):
        pi = Path(hil[2])
        pi.write_text(pi.read_text().replace('True', str(value)) if key == 'wheels_lifted'
                      else pi.read_text().replace('[0.5]', str(value)))
    else:
        manifest = dict(io_delay_ms=0, imu_source='plant', imu_delay_ms=26)
        manifest[key] = value
        _frames(tmp_path / 'hil', **manifest)
    assert _y12(tmp_path, repo, ga, hil) == 1
    assert key in _bad(tmp_path)


@pytest.mark.parametrize('missing', ['GA', 'Pi', 'both'])
def test_S6T11_1_missing_delay_is_unknown(tmp_path, agv, missing, capsys):
    repo, a, b, _ = agv
    ga, hil = _ga(tmp_path, a), _hil(tmp_path, b)
    if missing in ('Pi', 'both'):
        _frames(tmp_path / 'hil', imu_source='plant', io_delay_ms=0)
    if missing in ('GA', 'both'):
        meta = yaml.safe_load((ga / 'meta.yaml').read_text())
        del meta['controllers']['PID']['plant_by_mu']['0.5']['imu_delay_ms']
        _dump(ga / 'meta.yaml', meta)
    assert _y12(tmp_path, repo, ga, hil) == 3
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=3,ly_do=thieu_bang_chung'


@pytest.mark.parametrize('ga_rev,pi_rev,manifest_delay,code', [
    ('a993f22', 'a993f22', 26, 0), ('a993f22', 'a993f22', None, 0),
    ('468442d', '468442d', None, 0), ('468442d', 'a993f22', None, 1),
    ('a993f22', '468442d', None, 1), ('a993f22', 'a993f22', 0, 1),
])
def test_S6T11_1_R2_1_recorded_plant_revisions(tmp_path, agv, ga_rev, pi_rev, manifest_delay, code):
    repo, a, b, _ = agv
    ga, hil = _ga(tmp_path, a), _hil(tmp_path, b)
    meta = yaml.safe_load((ga / 'meta.yaml').read_text())
    meta['script']['commit'] = ga_rev
    plant = meta['controllers']['PID']['plant_by_mu']['0.5']
    for field in ('io_delay_ms', 'imu_source', 'imu_delay_ms'):
        del plant[field]
    _dump(ga / 'meta.yaml', meta)
    bench = tmp_path / 'hil'
    _dump(bench / 'meta.yaml', dict(firmware=dict(rpi5=dict(commit=pi_rev, dirty=False))))
    _frames(bench, imu_source='plant', **({'imu_delay_ms': manifest_delay} if manifest_delay is not None else {}))
    assert _y12(tmp_path, repo, ga, hil) == code
    with (tmp_path / 'y12/y12.csv').open(encoding='utf-8') as f:
        rows = {r['muc']: r for r in csv.DictReader(f)}
    for field in ('io_delay_ms', 'imu_source', 'imu_delay_ms'):
        assert ga_rev in rows[field]['nguon']
    assert 's04_ga.py' in rows['io_delay_ms']['nguon'] and pi_rev in rows['io_delay_ms']['nguon']
    assert 'run_frames.npz' in rows['imu_source']['nguon']
    assert ('run_frames.npz' if manifest_delay is not None else pi_rev) in rows['imu_delay_ms']['nguon']
    assert rows['imu_delay_ms']['ket_qua'] == ('lech' if code else 'khop')


@pytest.mark.parametrize('bench_commit,code', [(None, 0), ('468442d', 2)])
def test_S6T11_1_pi_session_commit(tmp_path, agv, bench_commit, code):
    repo, a, b, _ = agv
    ga, hil = _ga(tmp_path, a), _hil(tmp_path, b)
    bench = tmp_path / 'hil'
    pi_sha = t11.full_sha(t11.REPO, 'a993f22')
    _dump(bench / 'session.json', dict(pi_git=['## main', pi_sha], runs=[dict(name='run')]))
    if bench_commit:
        _dump(bench / 'meta.yaml', dict(firmware=dict(rpi5=dict(commit=bench_commit, dirty=False))))
    _frames(bench, imu_source='plant')
    assert _y12(tmp_path, repo, ga, hil) == code
    if code == 0:
        rows = {r['muc']: r for r in t11.csv_rows(tmp_path / 'y12/y12.csv')}
        assert pi_sha in rows['imu_delay_ms']['nguon'] and 'session.json' in rows['io_delay_ms']['nguon']
        report = json.loads((tmp_path / 'y12/y12.json').read_text())
        assert report['inputs']['pi_session']['sha256'] == sm.file_digest(bench / 'session.json')['sha256']


@pytest.mark.parametrize('field', ['ga', 'gain_file', 'log', 'ack', 'pi_log', 'frames', 'bench_meta'])
def test_S6T11_2_wrong_y12_inputs(chain, tmp_path, field, capsys):
    capsys.readouterr()
    p = tmp_path / 'y12/y12.json'
    report = json.loads(p.read_text())
    if field in ('ga', 'gain_file', 'log'):
        report[field] = str(tmp_path / 'other-run')
    else:
        # A different record in the same canonical path (copied the wrong ACK/Pi evidence).
        files = dict(frames='frames/run_frames.npz', ack='pi/run_gain_ack.txt', pi_log='pi/run_pi.txt',
                     bench_meta='meta.yaml')
        target = tmp_path / 'hil' / files[field]
        with target.open('ab') as f:
            f.write(b'\n')
    _dump(p, report)
    assert t11.main(chain) == 2
    assert '#ket_qua' not in capsys.readouterr().out


@pytest.mark.parametrize('change,code', [('no map', 3), ('t0_metric_us', 3), ('window_s', 3), ('window_rows', 3),
                                        ('e_vx', 3), ('run_id', 2), ('platform', 1), ('controller', 1), ('test_id', 1)])
def test_S6T11_3_analysis_of_this_sender_run(chain, tmp_path, change, code):
    d = tmp_path / 'metrics'
    if change == 'no map':
        (tmp_path / 'hil/pi/run_plant_map.json').unlink()
        row, = sm.run_dir_metrics(str(d))
        assert row['status'] == 'ok' and 'no_sender_t0' in row['metric_reason']
    else:
        row, = csv.DictReader((d / 'metrics.csv').open())
        row[change] = {'window_rows': '1', 'window_s': '-1', 'test_id': 'A-L1'}.get(change, 'nan')
        _csv(d / 'metrics.csv', [row])
    assert t11.main(chain) == code


@pytest.mark.parametrize('key,other', [('esp_log', 'B.csv'), ('frame_log', 'B_frames.npz'), ('test', 'A-L1')])
def test_S6T11_3_wrong_plant_file(chain, tmp_path, key, other, capsys):
    d = tmp_path / 'metrics'
    run, = t11.csv_rows(d / 'runs.csv')
    _csv(d / 'runs.csv', [dict(run, plant_file='B_plant.csv')])
    sender = json.loads((tmp_path / 'hil/pi/run_plant_map.json').read_text())
    _dump(d / 'B_plant_map.json', {**sender, key: other})
    row, = sm.run_dir_metrics(str(d))
    assert np.isfinite(row['e_vx']) and row['t0_metric_method'] == 'sender'
    capsys.readouterr()
    assert t11.main(chain) == 2
    assert '#ket_qua' not in capsys.readouterr().out


def test_S6T11_4_bench_gain_handover():
    for term in ('send_to_HIL', '*_f32', '--gain-query --gain-file', '--gain-nguon-tay', 'pi/<RUN>_gain_ack.txt'):
        assert term in t11.__doc__


@pytest.mark.parametrize('change,code', [('drop', 1), ('send_err', 1), ('hole', 1), ('duplicate', 1),
                                         ('bad_end_time', 3), ('no_start', 3), ('gap', 3)])
def test_S6T11_5_log_evidence(chain, tmp_path, change, code):
    log = tmp_path / 'hil/pi/run.csv'
    events = Path(str(log) + '.events.txt')
    data = list(csv.DictReader(log.open()))
    ev = events.read_text().splitlines()
    if change == 'drop':
        ev[-1] = ev[-1].replace('log_qdrop=0', 'log_qdrop=1')
    elif change == 'send_err':
        ev[-1] = ev[-1].replace('log_send_err=0', 'log_send_err=1')
    elif change == 'hole':
        del data[150]
    elif change == 'duplicate':
        data.insert(150, data[150])
    elif change == 'gap':
        data[150]['timestamp_us'] = str(int(data[149]['timestamp_us']) + 20001)
    elif change == 'bad_end_time':
        ev[-1] = ev[-1].split(',timestamp_us=')[0] + f",timestamp_us={int(data[-1]['timestamp_us']) + 20001}"
    else:
        ev = [line for line in ev if '#run_start' not in line and '#us,ev=start' not in line]
    events.write_text('\n'.join(ev) + '\n')
    _csv(log, data)
    # Preserve the same run binding in this synthetic input. Only §4.3 should decide the outcome.
    _refresh_fixture_hashes(tmp_path, ('log', 'events'))
    assert t11.main(chain) == code


def _stop_tail(data):
    """The bench keeps SWA on through STOPPING (t_cmd + 1 s after the sender t0, S6T11-R3-1): motor-on DATA rows
    continue the known log at its own period until then, as a frozen-firmware run (no duration_s) records it."""
    import s02_ref
    period = int(data[-1]['timestamp_us']) - int(data[-2]['timestamp_us'])
    end = t11.T0_US + (s02_ref.t_cmd(t11.TEST) + t11.STOP_HOLD_S) * 1e6
    data = list(data)
    while int(data[-1]['timestamp_us']) < end:
        last = data[-1]
        data.append(dict(last, log_seq=str(int(last['log_seq']) + 1),
                         timestamp_us=str(int(last['timestamp_us']) + period)))
    return data


def _frozen_events(log, data, change='clean'):
    path = Path(str(log) + '.events.txt')
    events = [s for s in path.read_text().splitlines() if '#run_start' not in s and '#run_end' not in s]
    last = int(data[-1]['log_seq'])
    us_last = last - 1 if change == 'conflicting us_end' else last
    ticks = sum(r['motor_on'] == '1' for r in data)
    for _ in range(3):
        events.append('2026-12-04T10:00:09 #us_end,boot=4753dc47,on=0,swb=1500,changes=0,blk_ticks=0,'
                      f'cut_ticks=0,ticks={ticks},last_data_seq={us_last},line_drop=0')
    for i in (1, 2, 3):
        events.append(f'2026-12-04T10:00:09 #run_end,seq={last+i},last_data_seq={last},log_qdrop=0,'
                      f'log_send_err={int(change == "loss")},udp_drop=0,udp_take=0')
    path.write_text('\n'.join(events) + '\n')


@pytest.mark.parametrize('change,code', [('clean', 0), ('short', 3), ('idle boundary', 3), ('gap', 3),
                                         ('conflicting us_end', 3), ('loss', 1)])
def test_S6T11_5_R2_1_frozen_firmware(chain, tmp_path, change, code):
    log = tmp_path / 'hil/pi/run.csv'
    data = _stop_tail(t11.csv_rows(log))
    if change == 'short':
        data = data[:-20]                     # self-consistent seq and footer, ends 200 ms before STOPPING ends
    elif change == 'idle boundary':
        data[-1]['motor_on'] = '0'
    elif change == 'gap':
        data[150]['timestamp_us'] = str(int(data[149]['timestamp_us']) + 20001)
    _frozen_events(log, data, change)
    _csv(log, data)
    _refresh_fixture_hashes(tmp_path, ('log', 'events'))
    assert t11.main(chain) == code
    if change == 'clean':
        report = json.loads((tmp_path / 'chain/t11.json').read_text())
        assert any('duration_s' in s and 'timestamp_us' in s for s in report['gioi_han'])


def test_S6T11_R2_1_clean_producer_formats(chain, tmp_path, agv):
    ga, bench = tmp_path / 'ga', tmp_path / 'hil'
    log = bench / 'pi/run.csv'
    data = _stop_tail(t11.csv_rows(log))
    _frozen_events(log, data)
    _csv(log, data)
    seg = Path(str(log) + '.segments.csv')            # the logger writes one segment row per data row
    _csv(seg, [dict(row=i, log_seq=r['log_seq'], timestamp_us=r['timestamp_us'], segment=0, status='ok')
               for i, r in enumerate(data, 1)])
    _dump(Path(str(log) + '.summary.json'), dict(mode='strict', status='closed', header='match',
          files={name: sm.file_digest(p) for name, p in [('csv', log), ('segments', seg)]},
          segments=[dict(segment=0, consistent=True, run_end_groups=[dict(last_data_seq=int(data[-1]['log_seq']))])]))
    meta = t11.read_mapping(ga / 'meta.yaml')
    pi_sha = t11.full_sha(t11.REPO, 'a993f22')
    meta['script']['commit'] = 'a993f22'
    plant = meta['controllers']['PID']['plant_by_mu']['0.5']
    for key in ('io_delay_ms', 'imu_source', 'imu_delay_ms'):
        del plant[key]
    plant['wheels_lifted'] = False
    _dump(ga / 'meta.yaml', meta)
    session = t11.read_mapping(bench / 'session.json')
    _dump(bench / 'session.json', dict(session, pi_git=['## main', pi_sha]))
    meta = t11.read_mapping(bench / 'meta.yaml')
    meta['firmware']['rpi5']['commit'] = pi_sha[:7]
    _dump(bench / 'meta.yaml', meta)
    _frames(bench, imu_source='plant', imu_delay_ms=26)
    pi_log = log.with_name('run_pi.txt')
    pi_log.write_text(f'INFO Plant RNG seed = 1, wheels_lifted = False, ground_model = traction, '
                      f'mu_hd = [{", ".join(["np.float64(0.5)"] * 4)}]\n')
    hil = tuple(map(str, (log, log.with_name('run_gain_ack.txt'), pi_log, log.with_name('gain.json'))))
    assert _y12(tmp_path, agv[0], ga, hil, 'y12_frozen') == 0
    chain[chain.index('--y12') + 1] = str(tmp_path / 'y12_frozen')
    scored, = sm.run_dir_metrics(str(tmp_path / 'metrics'))
    assert scored['status'] == 'ok'
    assert t11.main(chain) == 0


def _refresh_fixture_hashes(folder, fields):
    log = folder / 'hil/pi/run.csv'
    summary = Path(str(log) + '.summary.json')
    s = json.loads(summary.read_text())
    s['files']['csv'] = sm.file_digest(log)
    _dump(summary, s)
    p = folder / 'y12/y12.json'
    report = json.loads(p.read_text())
    # The old checker has no hashes; the old command must run unchanged for the red regression.
    for k in fields:
        if 'inputs' in report:
            rec = report['inputs'][k]
            rec['sha256'] = sm.file_digest(rec['path'])['sha256']
    _dump(p, report)


@pytest.mark.parametrize('change,code', [('boot', 1), ('applied_n', 1), ('wrong_name', 2), ('absent', 3)])
def test_S6T11_6_ack_bound_to_run(tmp_path, agv, change, code):
    repo, a, b, _ = agv
    ga, (log, ack, pi, gain) = _ga(tmp_path, a), _hil(tmp_path, b)
    p = Path(ack)
    args = ['y12', '--ga', str(ga), '--ctrl', 'PID', '--gain-file', gain, '--log', log, '--pi-log', pi,
            '--agv', str(repo), '--out', str(tmp_path / 'y12')]
    if change == 'absent':
        p.unlink()
    elif change == 'wrong_name':
        other = p.with_name('old_gain_ack.txt')
        other.write_bytes(p.read_bytes())
        args += ['--ack', str(other)]
    else:
        p.write_text(p.read_text().replace('boot=4753dc47', 'boot=abc') if change == 'boot' else
                     p.read_text().replace('applied_n=1', 'applied_n=2'))
    assert t11.main(args) == code


@pytest.mark.parametrize('change', ['tool_check', 'controller', 'seeds', 'two_seeds', 'pop', 'n_gen', 'level'])
def test_S6T11_7_locked_ga(tmp_path, agv, change):
    repo, a, b, _ = agv
    ga, hil = _ga(tmp_path, a), _hil(tmp_path, b)
    path = ga / ('meta.yaml' if change == 'tool_check' else 'meta_PID.yaml')
    meta = yaml.safe_load(path.read_text())
    if change == 'tool_check':
        meta['tool_check'] = False
    elif change == 'controller':
        meta['controller'] = 'ADRC'
    elif change == 'two_seeds':
        lock = json.loads((ga / 'lock.yaml').read_text())
        lock['controllers']['PID']['seeds'] = meta['run']['seeds'] = [1, 2]
        _dump(ga / 'lock.yaml', lock)
    elif change == 'level':
        meta['run']['selection'] = dict(levels=[dict(budget_level=0, pop=100, generations=2)])
    else:
        meta['run'][change] = [2] if change == 'seeds' else 17
    _dump(path, meta)
    assert _y12(tmp_path, repo, ga, hil) == 1


def test_S6T11_8_metric_units(chain, tmp_path):
    path = tmp_path / 'metrics/metrics_columns.json'
    schema = json.loads(path.read_text())
    schema['columns']['pwm_tv']['unit'] = 'ms'
    _dump(path, schema)
    assert t11.main(chain) == 1


@pytest.mark.parametrize('cols', [[('fl_rpm', 'fr_rpm'), ('dpwm_fl', 'dpwm_fr'), ('sat_fl', 'sat_fr')],
                                  [('pwm_fl', 'pwm_fr')], [('fl_count', 'fr_count')]])
def test_S6T11_8_swapped_wheels_in_logger_output(tmp_path, monkeypatch, cols):
    def swapped(grams, out_csv, speed):
        for i, line in enumerate(grams):
            if not line[0].isdigit():
                continue
            fields = line.split(',')
            for left, right in cols:
                a, b = COLUMNS.index(left), COLUMNS.index(right)
                fields[a], fields[b] = fields[b], fields[a]
            grams[i] = ','.join(fields)
        return _receive_known(grams, out_csv, speed)
    monkeypatch.setattr(t11, 'play_through_logger', swapped)
    assert t11.main(['dap-an', '--out', str(tmp_path / 'out'), '--speed', '1.5']) == 1
    res = json.loads((tmp_path / 'out/result.json').read_text())
    assert any('wheel mapping' in reason for reason in res['why'])


def _receive_known(grams, out_csv, speed):
    """Feed the logger parser synchronously for fault injection. The UDP test uses the subprocess."""
    core = LoggerCore(strict=True)
    segments = out_csv + '.segments.csv'
    with (open(out_csv, 'w', newline='') as data, open(out_csv + '.events.txt', 'w') as events,
          open(segments, 'w', newline='') as marks):
        writer = csv.writer(data)
        writer.writerow(COLUMNS)
        seg = csv.writer(marks)
        seg.writerow(SEGMENT_COLUMNS)
        rx = 0
        for gram in grams:
            if gram[0].isdigit():
                rx = int(gram.split(',', 1)[0])
            kind, payload = core.feed_datagram(gram.encode(), '127.0.0.1', rx)
            if kind == 'data':
                writer.writerow(payload)
                seg.writerow([core.n_data, payload[COLUMNS.index('log_seq')], payload[0], *core.placement])
            elif kind == 'dut_event':
                events.write(payload + '\n')
    _dump(Path(out_csv + '.summary.json'), dict(core.summary(), status='closed',
          files={'csv': sm.file_digest(out_csv), 'segments': sm.file_digest(segments)}))
    return 0, ''


def test_S6T11_9_legacy_data_rejected_and_absent(tmp_path, monkeypatch):
    monkeypatch.setattr(t11, 'play_through_logger', _receive_known)
    out = tmp_path / 'out'
    assert t11.main(['dap-an', '--out', str(out)]) == 0
    summary = json.loads((out / 'known.csv.summary.json').read_text())
    assert summary['rejects'] == {'n_cols_85': 1}
    info = json.loads((out / 'answer.json').read_text())['meta']
    assert info['rejected_seq'] not in [int(r['log_seq']) for r in csv.DictReader((out / 'known.csv').open())]


def test_S6T11_10_metric_definitions_match_evaluators():
    tv, = [r for r in t11.METRIC_TABLE if r['metric'] == 'tv_duty']
    assert 'evaluate_fig8' in tv['nguon'] and 'evaluate_v7' in tv['nguon']
    assert tv['cua_so'] == '[0, t_end]' and 'sum' in tv['tong_hay_tb'].lower() and '1e-9' in tv['mau_so']
    table = str(t11.METRIC_TABLE)
    assert 'write_run' in table and 'agv_logger' in table and 'rms_vx' not in table


def test_S6T11_11_effective_kd(tmp_path, agv):
    repo, a, _, c = agv
    ga, hil = _ga(tmp_path, a), _hil(tmp_path, c)
    assert _y12(tmp_path, repo, ga, hil) == 1
    same = _commit(repo, {'src/controller/pid.c': '/* unchanged setting */\nfloat pid_kd(void) {return 0 / 2.0f;}\n'},
                   'D: same effective value')
    # HIL at D, DLL at A: different text and a different constant expression, same effective kd.
    another = tmp_path / 'other'
    another.mkdir()
    assert _y12(tmp_path, repo, ga, _hil(another, same), 'equal') == 0
    kd, = [r for r in csv.DictReader((tmp_path / 'y12/y12.csv').open())
           if r['muc'] == 'control parameter vel_ctrl_pid()->vx.kd']
    assert float(kd['phia_ga']) == 0 and float(kd['phia_hil']) == 0.25


@pytest.mark.parametrize('change,code', [('threshold', (1, 3)), ('target only', (1, 3)), ('target ABI', (1, 3)),
                                         ('env flag', (1, 3)), ('target header', (3,)), ('comment', (0,)),
                                         ('inline comment', (0,))])
def test_S6T11_11_R2_2_unprobed_imu_threshold(tmp_path, agv, change, code):
    repo, a, _, _ = agv
    src = 'src/controller/imu_fusion.c'
    original = t11.git(repo, 'show', f'{a}:{src}')
    modified = '/* slip threshold */\n' + original
    if change == 'threshold':
        modified = original.replace('0.5f', '0.8f')
    elif change == 'target only':
        modified = '#ifdef ESP_PLATFORM\n' + original.replace('0.5f', '0.8f') + '#else\n' + original + '#endif\n'
    elif change == 'target ABI':
        # The ESP32 uses 32-bit pointers. A 64-bit host can fold this change away.
        modified = original.replace('0.5f', '(sizeof(void *) == 4 ? 0.8f : 0.5f)')
    elif change == 'target header':
        modified = '#include "esp_target_only.h"\n' + original
    elif change == 'inline comment':
        modified = original.replace('below(', 'below/* S06_LOAD */(')
    ini = INI
    if change == 'env flag':
        modified = original.replace('0.5f', 'SLIP_THRESHOLD')
        modified = '#ifndef SLIP_THRESHOLD\n#define SLIP_THRESHOLD 0.5f\n#endif\n' + modified
        a = _commit(repo, {src: modified, 'src/controller/pid.c': t11.git(repo, 'show', f'{a}:src/controller/pid.c')},
                    'default threshold')
        ini = INI.replace('    ; -DTEST_MODE', '    -DSLIP_THRESHOLD=0.8f')
    hil_c = _commit(repo, {src: modified, 'platformio.ini': ini,
                           'src/controller/pid.c': t11.git(repo, 'show', f'{a}:src/controller/pid.c')}, 'slip')
    assert _y12(tmp_path, repo, _ga(tmp_path, a), _hil(tmp_path, hil_c)) in code


def test_S6T11_12_input_error_has_no_result(tmp_path, capsys):
    assert t11.main(['y12', '--ga', str(tmp_path / 'typo'), '--ctrl', 'PID', '--gain-file', 'g.json',
                     '--log', 'run.csv', '--out', str(tmp_path / 'out')]) == 2
    assert '#ket_qua' not in capsys.readouterr().out


@pytest.mark.parametrize('field', ['e_vx', 't0_metric_method', 'window_rows'])
def test_S6T11_12_R2_3_missing_metric_column(chain, tmp_path, capsys, field):
    path = tmp_path / 'metrics/metrics.csv'
    row, = t11.csv_rows(path)
    del row[field]
    _csv(path, [row])
    capsys.readouterr()
    assert t11.main(chain) == 2
    capture = capsys.readouterr()
    assert field in capture.err and '#ket_qua' not in capture.out


def test_S6T11_12_R2_3_dap_an_missing_metric_column(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(t11, 'play_through_logger', _receive_known)
    run = subprocess.run

    def omit_column(args, **kwargs):
        result = run(args, **kwargs)
        if Path(args[1]).name == 's02_metrics.py' and result.returncode == 0:
            path = Path(args[2]) / 'metrics.csv'
            row, = t11.csv_rows(path)
            del row['e_vx']
            _csv(path, [row])
        return result

    monkeypatch.setattr(subprocess, 'run', omit_column)
    assert t11.main(['dap-an', '--out', str(tmp_path / 'out')]) == 2
    captured = capsys.readouterr()
    assert 'e_vx' in captured.err and '#ket_qua' not in captured.out


def test_S6T11_12_unreadable_frame_has_no_result(chain, tmp_path, capsys):
    capsys.readouterr()
    (tmp_path / 'hil/frames/run_frames.npz').write_bytes(b'')
    assert t11.main(chain) == 2
    assert '#ket_qua' not in capsys.readouterr().out


def test_S6T11_12_scored_failure_has_final_result(chain, tmp_path, capsys):
    _dump(tmp_path / 'known/result.json', dict(ok=False))
    assert t11.main(chain) == 1
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=1'


def test_S6T11_13_missing_stage_meta(chain, tmp_path, capsys):
    (tmp_path / 'metrics/meta.yaml').unlink()
    assert t11.main(chain) == 3
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=3,ly_do=thieu_bang_chung'


def test_S6T11_13_chain_trace_csv(chain, tmp_path, capsys):
    assert t11.main(chain) == 0
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=0'
    with (tmp_path / 'chain/t11.csv').open(encoding='utf-8') as f:
        reader = csv.DictReader(f)
        assert reader.fieldnames == ['stage', 'input_files', 'output_files', 'commit', 'check', 'ok']
        rows = list(reader)
    assert {r['stage'] for r in rows} == {'fwsim', 'GA', 'gain', 'HIL', 'logger', 'phan tich', 'dap an', 'Y12'}
    assert all(json.loads(r['input_files']) and json.loads(r['output_files']) and r['commit'] and r['ok'] == 'True'
               for r in rows)
    dll_hash = yaml.safe_load((tmp_path / 'ga/meta.yaml').read_text())['fwsim_build']['dll_sha256']
    assert all('fwsim.dll' in r['output_files'] and dll_hash in r['output_files'] for r in rows if r['stage'] == 'fwsim')


@pytest.mark.parametrize('digest', [None, 'ab1234'])
def test_S6T11_13_unidentified_dll(chain, tmp_path, digest):
    path = tmp_path / 'ga/meta.yaml'
    meta = yaml.safe_load(path.read_text())
    if digest is None:
        del meta['fwsim_build']['dll_sha256']
    else:
        meta['fwsim_build']['dll_sha256'] = digest
    _dump(path, meta)
    _refresh_fixture_hashes(tmp_path, ('meta',))
    assert t11.main(chain) == 3
    res = json.loads((tmp_path / 'chain/t11.json').read_text())
    assert any(i['khau'] == 'fwsim' and i['code'] == 3 for i in res['items'])


# ── Sol vòng 3 (2026-12-08_Sol_S06_T11_vong3) ───────────────────────────────────────────────────────────────────

def test_S6T11_3_v3_map_of_another_session_same_names(chain, tmp_path, capsys):
    # runs.csv of A points to the map of session B: same file names and test, sender t0 1 ms off. Names alone pass;
    # the map recomputed from A's frame log and ESP32 log differs: wrong file, mã 2, no #ket_qua.
    d = tmp_path / 'metrics'
    run, = t11.csv_rows(d / 'runs.csv')
    other = tmp_path / 'other'
    other.mkdir()
    sender = json.loads((tmp_path / 'hil/pi/run_plant_map.json').read_text())
    _dump(other / 'run_plant_map.json', {**sender, 'sender_t0_us': t11.T0_US + 1000})
    _csv(d / 'runs.csv', [dict(run, plant_file='../other/run_plant.csv')])
    sm.run_dir_metrics(str(d))
    capsys.readouterr()
    assert t11.main(chain) == 2
    assert '#ket_qua' not in capsys.readouterr().out


@pytest.mark.parametrize('end_s, code', [(None, 0), (9.020, 3)])
def test_S6T11_R3_1_motor_on_through_stopping(chain, tmp_path, end_s, code):
    # f8bd538 (no duration_s): the bench holds SWA on 1 s in STOPPING after the 9 s sender schedule; motor-on DATA
    # that stops at t0 + 9.020 s with matching seq and markers and no loss is not a complete run (§4.3).
    log = tmp_path / 'hil/pi/run.csv'
    data = _stop_tail(t11.csv_rows(log))
    if end_s is not None:
        data = [r for r in data if int(r['timestamp_us']) <= t11.T0_US + end_s * 1e6]
    _frozen_events(log, data)
    _csv(log, data)
    _refresh_fixture_hashes(tmp_path, ('log', 'events'))
    assert t11.main(chain) == code
    report = json.loads((tmp_path / 'chain/t11.json').read_text())
    assert any('STOPPING' in s for s in report['khong_dat']) == bool(code)


def test_S6T11_12_v3_cut_metrics_row_is_input_error(chain, tmp_path, capsys):
    # header intact, the status=ok row cut before wz_src_enc_frac: a damaged file (CB1), mã 2 without #ket_qua
    p = tmp_path / 'metrics/metrics.csv'
    head, row = p.read_text(encoding='utf-8').splitlines()[:2]
    k = head.split(',').index('wz_src_enc_frac')
    p.write_text(head + '\n' + ','.join(row.split(',')[:k]) + '\n', encoding='utf-8')
    capsys.readouterr()
    assert t11.main(chain) == 2
    assert '#ket_qua' not in capsys.readouterr().out


def test_S6T11_R3_2_broken_run_is_a_scored_failure(chain, tmp_path, capsys):
    # s02_metrics writes a broken run (loss over 1 %) without its metric columns: a failure seen (Z19, CB3), mã 1
    p = tmp_path / 'metrics/metrics.csv'
    row, = csv.DictReader(p.open(encoding='utf-8'))
    _csv(p, [dict({k: row[k] for k in sm.ID_FIELDS}, status='broken',
                  status_reason='missing_over (2.52 % > 1 %, P2-5)', missing_pct='2.52', missing_over='1')])
    assert t11.main(chain) == 1
    assert capsys.readouterr().out.splitlines()[-1] == '#ket_qua,ma=1'


def test_S6T11_13_v3_stale_fwsim_build_sha(chain, tmp_path):
    # a fwsim_build.json left from an earlier build: 64 hex digits, not the DLL meta_PID.yaml says the GA ran
    path = tmp_path / 'ga/meta.yaml'
    meta = yaml.safe_load(path.read_text())
    meta['fwsim_build']['dll_sha256'] = 'cd' * 32
    _dump(path, meta)
    _refresh_fixture_hashes(tmp_path, ('meta',))
    assert t11.main(chain) == 3
    res = json.loads((tmp_path / 'chain/t11.json').read_text())
    assert any('meta_PID.yaml firmware.dll_sha256' in s for s in res['khong_dat'])


def test_stop_hold_matches_the_bench_lifecycle():
    sys.path.insert(0, os.path.join(HERE, '..', '..', 'rpi5'))
    from run_lifecycle import LifecycleConfig
    assert t11.STOP_HOLD_S == LifecycleConfig.stop_s


def test_chain_reports_missing_stages(chain, tmp_path):
    for name in ('hil/session.json', 'hil/pi/run.csv.summary.json', 'metrics/metrics.csv', 'known/result.json'):
        (tmp_path / name).unlink()
    assert t11.main(chain) == 3
    res = json.loads((tmp_path / 'chain/t11.json').read_text())
    assert {'HIL: file session.json', 'logger: file run.csv.summary.json', 'phan tich: file metrics.csv',
            'dap an: file result.json'} <= set(res['khong_dat'])
