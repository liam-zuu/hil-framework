"""S07 fault CLI. Set S07_FWSIM_DLL to select a build, or build in .s07/build."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys

import numpy as np
import pytest
import yaml

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import fault_run as F
import o1_feasibility as o1

HEAD = '# hil-fault-schedule v1\nid,fault,target,start_ms,end_ms,params\n'
PID = dict(kp_xy=1.23456789, ki_xy=0.02, kp_wz=1.1, ki_wz=0.05,
           pos_kp=5.12345678, pos_ki=3.0, k_psi=0.7654321)
G02 = dict(kp_xy=1.5, ki_xy=0.05, kp_wz=1.1, ki_wz=0.05, pos_kp=6, pos_ki=3, k_psi=1)
G10 = dict(omega_c_xy=12, omega_o_xy=28, omega_c_wz=70, omega_o_wz=16, pos_kp=5.5, pos_ki=2, k_psi=0.8)


@pytest.fixture(scope='module')
def dll():
    selected = os.environ.get('S07_FWSIM_DLL')
    if selected is not None:
        path = Path(selected).resolve()
        assert path.is_file(), f'S07_FWSIM_DLL does not exist: {path}'
        return path
    for path in (HERE.parent / '.s07/build/fwsim.dll', HERE / 'build/fwsim.dll'):
        if path.is_file():
            return path
    pytest.skip('build the S07 DLL in .s07/build or set S07_FWSIM_DLL')


def cli(monkeypatch, out, *args):
    monkeypatch.setattr(sys, 'argv', ['fault_run.py', '--out', str(out), *map(str, args)])
    F.main()


def gain_file(tmp_path, ctrl='PID', gain_id=9, gains=PID):
    path = tmp_path / 'gain.json'
    data = dict(ctrl=ctrl, id=gain_id, gains=gains)
    path.write_bytes(json.dumps(data, indent=2).replace('\n', '\r\n').encode())
    return path


def test_gain_ctrl_mismatch(tmp_path, monkeypatch):
    with pytest.raises(SystemExit, match='PID.*ADRC'):
        cli(monkeypatch, tmp_path / 'out', '--task', 'A-W1', '--mode', 'ADRC', '--baseline',
            '--gain-file', gain_file(tmp_path), '--seed-chung', 2)


@pytest.mark.parametrize('options', [('--o1', 'O1-F05'), ('--task', 'A-W1', '--gain-file', 'pid.json')])
@pytest.mark.parametrize('flag', [None, '--seed', '--imu-noise-seed', '--enc-ripple-seed'])
def test_s07_requires_shared_seed(tmp_path, monkeypatch, options, flag):
    with pytest.raises(SystemExit, match='--seed-chung N'):
        cli(monkeypatch, tmp_path / 'out', *options, '--mode', 'PID', '--baseline', *([flag, 3] if flag else []))


@pytest.mark.parametrize('options', [('--o1', 'O1-F05'), ('--task', 'A-W1', '--gain-file', 'pid.json')])
@pytest.mark.parametrize('flag', ['--seed', '--imu-noise-seed', '--enc-ripple-seed'])
def test_s07_rejects_even_equal_separate_seed(tmp_path, monkeypatch, options, flag):
    with pytest.raises(SystemExit, match='seed-chung.*' + flag):
        cli(monkeypatch, tmp_path / 'out', *options, '--mode', 'PID', '--baseline', '--seed-chung', 2, flag, 2)


@pytest.mark.parametrize(('options', 'after', 'limit'), [
    (('--o1', 'O1-F05'), 13653, 13652), (('--task', 'A-W1', '--gain-file', 'pid.json'), 8500, 8000)])
def test_window_must_end_within_run(tmp_path, monkeypatch, options, after, limit):
    sched = tmp_path / 'late.csv'
    sched.write_text(HEAD + f'L,imu_loss,imu,{limit},{after},\n')
    with pytest.raises(SystemExit, match=rf'ends at {after} ms.*{limit} ms'):
        cli(monkeypatch, tmp_path / 'out', *options, '--mode', 'PID', '--faults', sched, '--seed-chung', 0)


def test_hil_rounded_end_accepted(tmp_path, monkeypatch, dll):
    end = round(o1.Schedule(0.5).Tcmd * 1000)
    assert end == 13652
    sched, out = tmp_path / 'edge.csv', tmp_path / 'out'
    sched.write_text(HEAD + f'L,imu_loss,imu,5000,{end},\n')
    cli(monkeypatch, out, '--o1', 'O1-F05', '--mode', 'PID', '--faults', sched, '--seed-chung', 0, '--dll', dll)
    faults = json.loads((out / 'faults.json').read_bytes())
    assert faults['complete'] and faults['events'][-1] == [end, 'L', 0, 'off']


def test_legacy_task_seeds_and_tail(tmp_path, monkeypatch, dll):
    sched, out = tmp_path / 'tail.csv', tmp_path / 'out'
    sched.write_text(HEAD + 'L,imu_loss,imu,8000,8500,\n')
    cli(monkeypatch, out, '--task', 'A-W1', '--mode', 'PID', '--faults', sched, '--dll', dll,
        '--seed', 2, '--imu-noise-seed', 1, '--enc-ripple-seed', 3)
    cfg = yaml.safe_load((out / 'meta.yaml').read_bytes())['config']
    assert [cfg[k] for k in ('seed', 'imu_noise_seed', 'enc_ripple_seed')] == [2, 1, 3]


@pytest.mark.parametrize(('ctrl', 'gain_id', 'gains', 'error'), [
    ('PID', 9, dict(PID, kp_xy=999), 'upper bound'),
    ('ADRC', 10, dict(G10, omega_c_wz=100, omega_o_wz=50), '200 >= 200')])
def test_gain_table_refuses(tmp_path, ctrl, gain_id, gains, error):
    with pytest.raises(SystemExit, match=error):
        F.load_gain(gain_file(tmp_path, ctrl, gain_id, gains), ctrl)


def test_duplicate_gain_refused(tmp_path):
    p = gain_file(tmp_path)
    p.write_bytes(p.read_bytes().replace(b'"kp_xy":', b'"kp_xy": 1.5, "kp_xy":'))
    with pytest.raises(SystemExit, match='kp_xy.*given twice'):
        F.load_gain(p, 'PID')


def test_gain_hash_matches_file_read_by_parser(tmp_path, monkeypatch):
    import gain_send
    p = gain_file(tmp_path)
    load_file = gain_send.load_file

    def replace_after_read(path):
        parsed = load_file(path)
        gain_file(tmp_path, gains=G02)
        return parsed

    monkeypatch.setattr(gain_send, 'load_file', replace_after_read)
    with pytest.raises(SystemExit, match='gain file changed'):
        F.load_gain(p, 'PID')


def test_p2_window_and_strict_threshold():
    # The command ends before the last frame. At the injection frame e_perp equals D.
    frames = dict(t=np.array([4.99, 5., 5.01, 5.02]), e_perp=np.array([0.3, 0.1, 0.2, 1.0]))
    p = F.perp_summary(frames, 5000, 5.02)
    assert (p['pre_max_m'], p['post_max_m'], p['first_over_d_s']) == (0.3, 0.2, 5.01)
    p = F.perp_summary(frames, 5000, 5.01)
    assert p['first_over_d_s'] is None and p['crossing'] == 'không vượt'
    p = F.perp_summary(frames, 5015, 5.02)
    assert p['post_max_m'] is None and p['crossing'] == 'không có frame'


@pytest.mark.parametrize(('mode', 'gains', 'index', 'error'), [
    ('PID', PID, 0, 'kp_xy'), ('PID', PID, 2, 'vy.kd'), ('PID', PID, 3, 'vy.int_limit'),
    ('PID', PID, 4, 'vy.out_limit'), ('ADRC', G10, 2, 'vy.b0'), ('ADRC', G10, 3, 'vy.out_limit')])
def test_mismatched_readback_stops_before_plant(tmp_path, monkeypatch, dll, mode, gains, index, error):
    path = gain_file(tmp_path, mode, gains=gains)
    setter = 'set_pid' if mode == 'PID' else 'set_adrc'
    real = getattr(F.fwsim.FirmwareSim, setter)

    def wrong_y(fw, axis, *args):
        values = list(args)
        if axis == 1:
            values[index] = 0.125
        real(fw, axis, *values)

    def no_step(*args):
        pytest.fail('plant advanced before gain verification')

    monkeypatch.setattr(F.fwsim.FirmwareSim, setter, wrong_y)
    monkeypatch.setattr(F, '_REAL_PLANT_STEP', no_step)
    monkeypatch.setattr(F.fwsim, 'plant_step', no_step)
    with pytest.raises(ValueError, match=error):
        cli(monkeypatch, tmp_path / 'out', '--task', 'A-W1', '--mode', mode, '--baseline',
            '--gain-file', path, '--seed-chung', 3, '--dll', dll)
    assert not (tmp_path / 'out').exists()


def test_ladrc_file_spelling(tmp_path):
    for name in ('ADRC', 'LADRC'):
        p = gain_file(tmp_path, name, 10, G10)
        gains, meta = F.load_gain(p, 'ADRC')
        assert gains == {k: np.float32(v) for k, v in G10.items()} and meta['ctrl'] == name


def check_manifest(out, dll, path, mode, gains, seed):
    meta = yaml.safe_load((out / 'meta.yaml').read_bytes())
    assert Path(meta['dll']['path']) == dll
    assert meta['dll']['sha256'] == hashlib.sha256(dll.read_bytes()).hexdigest()
    build = dll.with_name('fwsim_build.json')
    assert meta['dll']['build_info'] == (json.loads(build.read_bytes()) if build.is_file() else {})
    gain = meta['gain']
    assert Path(gain['path']) == path and gain['sha256'] == hashlib.sha256(path.read_bytes()).hexdigest()
    assert gain['readback'] == {k: float(np.float32(v)) for k, v in gains.items()}
    fw = F.fwsim.FirmwareSim(dll=str(dll))
    fw.reset()
    fw.set_mode(mode)
    get_axis = fw.get_pid if mode == 'PID' else fw.get_adrc
    keys = ('kd', 'int_limit', 'out_limit') if mode == 'PID' else ('b0', 'out_limit')
    expected = {axis: {k: get_axis(i)[k] for k in keys} for i, axis in enumerate(('vx', 'vy', 'wz'))}
    assert gain['fixed_readback'] == gain['fixed_defaults'] == expected
    cfg = meta['config']
    assert [cfg[k] for k in ('seed', 'imu_noise_seed', 'enc_ripple_seed')] == [seed] * 3
    assert meta['run_validity']['run_bad'] == meta['run_validity']['pos_reset_mid'] == 0
    return meta


def test_real_ladrc_and_loaded_dll_hash(tmp_path, monkeypatch, dll):
    selected = tmp_path / 'ladrc.dll'
    shutil.copyfile(dll, selected)
    # A stale sidecar must not supply the measured DLL digest.
    selected.with_name('fwsim_build.json').write_text(json.dumps({'dll_sha256': '0' * 64}))
    path, out = gain_file(tmp_path, 'LADRC', 10, G10), tmp_path / 'out'
    sched = tmp_path / 'imu.csv'
    sched.write_text(HEAD + 'L,imu_loss,imu,3000,8000,\n')
    args = ('--task', 'A-W1', '--mode', 'ADRC', '--faults', sched, '--gain-file', path, '--seed-chung', 1,
            '--dll', selected)
    with pytest.raises(SystemExit, match='dll_sha256'):      # S7C5-2 round 2: stale build record refused
        cli(monkeypatch, out, *args)
    shutil.copyfile(Path(dll).with_name('fwsim_build.json'), selected.with_name('fwsim_build.json'))
    cli(monkeypatch, out, *args)
    meta = check_manifest(out, selected, path, 'ADRC', G10, 1)
    assert meta['dll']['sha256'] == meta['dll']['build_info']['dll_sha256']
    assert meta['firmware']['ctrl_mode'] == 'ADRC'
    assert meta['faults']['complete'] and meta['faults']['events'] == [[3000, 'L', 1, 'on'], [8000, 'L', 0, 'off']]


@pytest.mark.parametrize(('baseline', 'state', 'status', 'q'), [
    (True, 'dat', 'ok', [0.01016966, 0.01987763, 0.02330652, 5.889665]),
    (False, 'khong_dat', 'track_err', [1.23972276, 1.24031631, 1.27058899, 7.770964])])
def test_f05_g02_gates(tmp_path, monkeypatch, dll, baseline, state, status, q):
    path, out = gain_file(tmp_path, 'PID', 2, G02), tmp_path / 'out'
    args = ['--baseline']
    if not baseline:
        sched = tmp_path / 'enc_fl.csv'
        sched.write_text(HEAD + 'FL1,enc_loss,FL,5000,13651,\n')
        args = ['--faults', sched]
    cli(monkeypatch, out, '--o1', 'O1-F05', '--mode', 'PID', *args, '--ground', 'traction', '--mu', 0.436,
        '--gain-file', path, '--seed-chung', 0, '--dll', dll)
    meta = check_manifest(out, dll, path, 'PID', G02, 0)
    g = json.loads((out / 'o1_gate.json').read_bytes())
    assert g['validity'] == meta['run_validity'] and g['run_bad'] == 0
    assert g['decide'] == ['g1', 'g2', 'g3', 'g4', 'g5']
    assert [g[k]['state'] for k in g['decide']] == [state] * 5
    assert g['status'] == status and g['outcome'] == g['outcome_decide'] == state
    assert g['g1']['q'] == ('true' if baseline else 'false')
    assert [g[k]['q'] for k in g['decide'][1:]] == pytest.approx(q, abs=1e-6)
    assert g['e_perp']['start_ms'] == 5000 and g['e_perp']['first_over_d_s'] == (None if baseline else 5.77)
    if baseline:
        assert g['e_perp']['reference'] == 'baseline_5000_ms' and g['fault_phase'] == []
    else:
        phase, = g['fault_phase']
        assert phase['id'] == 'FL1' and 0 < phase['s_cmd_m'] < o1.Path8().S
        assert phase['wz_min_rad_s'] <= phase['wz_start_rad_s'] <= phase['wz_max_rad_s']


def test_pose_reset_writes_invalid_trial(tmp_path, monkeypatch, dll, capsys):
    import o1_gate
    out = tmp_path / 'bad'
    simulate = F.fwsim.simulate

    def with_reset(*args, **kwargs):
        log = simulate(*args, **kwargs)
        log['pos'][len(log['t']) // 2:, F.fwsim.POS_COLS.index('pos_reset_n')] += 1
        return log

    monkeypatch.setattr(F.fwsim, 'simulate', with_reset)
    monkeypatch.setattr(o1_gate, 'gate', lambda *a, **kw: pytest.fail('gate called on a pose reset'))
    with pytest.raises(SystemExit) as err:
        cli(monkeypatch, out, '--o1', 'O1-F08', '--mode', 'PID', '--baseline', '--seed-chung', 3, '--dll', dll)
    assert err.value.code == 3 and (out / 'log.csv').is_file()
    meta = yaml.safe_load((out / 'meta.yaml').read_bytes())
    g = json.loads((out / meta['o1_gate_file']).read_bytes())
    assert g['validity'] == meta['run_validity']
    assert g['status'] == 'run_bad' and g['validity']['pos_reset_mid'] == g['run_bad'] == 1
    assert g['run_bad_reason'] == g['validity']['run_bad_reason']
    assert 'pos_reset_n' in g['run_bad_reason'] and g['run_bad_reason'] in capsys.readouterr().err
    for key in ('g1', 'g2', 'g3', 'g4', 'g5', 'outcome', 'outcome_decide', 'complete', 'completed', 'track_err'):
        assert g[key] is None


def test_enc_fl_matches_baseline_and_preserves_ripple(tmp_path, monkeypatch, dll):
    base, loss = tmp_path / 'base', tmp_path / 'loss'
    sched = tmp_path / 'enc_fl.csv'
    sched.write_text(HEAD + 'FL,enc_loss,FL,3000,5000,\n')
    args = ('--task', 'A-W1', '--mode', 'PID', '--gain-file', gain_file(tmp_path, 'PID', 2, G02),
            '--seed-chung', 3, '--ground', 'traction', '--mu', 0.436, '--dll', dll)
    cli(monkeypatch, base, *args, '--baseline')

    simulate = F.fwsim.simulate
    wheel_speeds = []

    def capture(proxy, *args, **kw):
        assert kw['seed'] == kw['imu']['noise']._inner.seed == kw['enc_ripple'].seed == 3
        log = simulate(proxy, *args, **kw)
        wheel_speeds.extend(x[6:10] for x in proxy._o.X[1:])
        return log

    monkeypatch.setattr(F.fwsim, 'simulate', capture)
    cli(monkeypatch, loss, *args, '--faults', sched)

    def prefix(out):
        header, *rows = (out / 'log.csv').read_bytes().splitlines(keepends=True)
        return [header] + [r for r in rows if float(r.split(b',', 1)[0]) < 3.0]

    before = prefix(base)
    assert len(before) == 300 and prefix(loss) == before  # header and all 299 ticks before injection
    ticks = np.loadtxt(loss / 'faults_tick.csv', delimiter=',', skiprows=1)
    t, sent = ticks[:, 0], ticks[:, 6:10]
    # Reconstruct counts at the actual tick times from the loss run's 1 ms plant trajectory.
    theta = np.cumsum(np.asarray(wheel_speeds) * 0.001, axis=0)
    raw = theta[np.rint(t * 1000).astype(int) - 1] * F.fwsim.COUNTS_PER_REV / (2 * np.pi)
    replay = F.fwsim.EncoderRipple(3)
    expected = np.array([np.floor(r + replay.offset_counts(r)) for r in raw])
    np.testing.assert_array_equal(sent[t <= 3], expected[t <= 3])
    np.testing.assert_array_equal(sent[:, 1:], expected[:, 1:])
    assert np.all(sent[(t >= 3) & (t <= 5), 0] == sent[t == 3, 0])
    has_ripple = expected != np.floor(raw)
    assert has_ripple[t < 3].any(axis=0).all()
    for period in ((t >= 3) & (t < 5), t >= 5):
        assert has_ripple[period, 1:].any(axis=0).all()
