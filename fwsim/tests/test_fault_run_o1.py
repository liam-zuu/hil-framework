"""S07 fault CLI, with the same DLL entry point used for the campaign trials."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import fault_run as F
import o1_feasibility as o1

DLL = pytest.mark.skipif(not (HERE / 'build/fwsim.dll').is_file(), reason='fwsim.dll not built')
HEAD = '# hil-fault-schedule v1\nid,fault,target,start_ms,end_ms,params\n'
PID = dict(kp_xy=1.23456789, ki_xy=0.02, kp_wz=1.1, ki_wz=0.05,
           pos_kp=5.12345678, pos_ki=3.0, k_psi=0.7654321)


def cli(monkeypatch, out, *args):
    monkeypatch.setattr(sys, 'argv', ['fault_run.py', '--out', str(out), *map(str, args)])
    F.main()


def gain_file(tmp_path):
    path = tmp_path / 'pid.json'
    path.write_bytes(json.dumps(dict(ctrl='PID', id=9, gains=PID), indent=2).replace('\n', '\r\n').encode())
    return path


def test_gain_ctrl_mismatch(tmp_path, monkeypatch):
    with pytest.raises(SystemExit, match='PID.*ADRC'):
        cli(monkeypatch, tmp_path / 'out', '--task', 'A-W1', '--mode', 'ADRC', '--baseline',
            '--gain-file', gain_file(tmp_path))


@pytest.mark.parametrize('flag', ['--seed', '--imu-noise-seed', '--enc-ripple-seed'])
def test_shared_seed_conflict(tmp_path, monkeypatch, flag):
    with pytest.raises(SystemExit, match='seed-chung.*' + flag):
        cli(monkeypatch, tmp_path / 'out', '--task', 'A-W1', '--mode', 'PID', '--baseline',
            '--seed-chung', 2, flag, 0)


def test_o1_window_must_end_within_command(tmp_path, monkeypatch):
    after = int(o1.Schedule(0.5).Tcmd * 1000) + 1
    sched = tmp_path / 'late.csv'
    sched.write_text(HEAD + f'L,imu_loss,imu,5000,{after},\n')
    with pytest.raises(SystemExit, match=f'ends at {after} ms'):
        cli(monkeypatch, tmp_path / 'out', '--o1', 'O1-F05', '--mode', 'PID', '--faults', sched)


def test_p2_window_and_strict_threshold():
    # The command ends before the last frame. At the injection frame e_perp equals D.
    frames = dict(t=np.array([4.99, 5., 5.01, 5.02]), e_perp=np.array([0.3, 0.1, 0.2, 1.0]))
    p = F.perp_summary(frames, 5000, 5.02)
    assert (p['pre_max_m'], p['post_max_m'], p['first_over_d_s']) == (0.3, 0.2, 5.01)
    p = F.perp_summary(frames, 5000, 5.01)
    assert p['first_over_d_s'] is None and p['crossing'] == 'không vượt'
    p = F.perp_summary(frames, 5015, 5.02)
    assert p['post_max_m'] is None and p['crossing'] == 'không có frame'


@DLL
def test_mismatched_readback_stops_before_plant(tmp_path, monkeypatch):
    path = gain_file(tmp_path)
    real = F.fwsim.FirmwareSim.set_pid

    def wrong_y(fw, axis, kp, *args):
        real(fw, axis, 1.0 if axis == 1 else kp, *args)

    def no_step(*args):
        pytest.fail('plant advanced before gain verification')

    monkeypatch.setattr(F.fwsim.FirmwareSim, 'set_pid', wrong_y)
    monkeypatch.setattr(F, '_REAL_PLANT_STEP', no_step)
    monkeypatch.setattr(F.fwsim, 'plant_step', no_step)
    with pytest.raises(ValueError, match='kp_xy'):
        cli(monkeypatch, tmp_path / 'out', '--task', 'A-W1', '--mode', 'PID', '--baseline', '--gain-file', path)
    assert not (tmp_path / 'out').exists()


def test_ladrc_file_spelling(tmp_path):
    p = tmp_path / 'ladrc.json'
    g = dict(omega_c_xy=12, omega_o_xy=28, omega_c_wz=70, omega_o_wz=16, pos_kp=5.5, pos_ki=2, k_psi=0.8)
    for name in ('ADRC', 'LADRC'):
        p.write_text(json.dumps(dict(ctrl=name, id=10, gains=g)))
        gains, meta = F.load_gain(p, 'ADRC')
        assert gains == {k: np.float32(v) for k, v in g.items()} and meta['ctrl'] == name


@DLL
@pytest.mark.parametrize('reset_mid', [False, True])
def test_o1_gain_seed_and_gate(tmp_path, monkeypatch, reset_mid):
    path, out = gain_file(tmp_path), tmp_path / 'fault'
    sched = tmp_path / 'loss.csv'
    sched.write_text(HEAD + 'FL1,enc_loss,FL,1500,1800,\n')
    simulate = F.fwsim.simulate

    def check_inputs(*args, **kwargs):
        assert kwargs['seed'] == kwargs['imu']['noise']._inner.seed == kwargs['enc_ripple'].seed == 3
        log = simulate(*args, **kwargs)
        if reset_mid:  # exercise the reporting path with a reset in the captured firmware trace
            log['pos'][len(log['t']) // 2:, F.fwsim.POS_COLS.index('pos_reset_n')] += 1
        return log

    monkeypatch.setattr(F.fwsim, 'simulate', check_inputs)
    cli(monkeypatch, out, '--o1', 'O1-F08', '--mode', 'PID', '--faults', sched, '--gain-file', path,
        '--seed-chung', 3, '--imu-noise-seed', 3)
    meta = yaml.safe_load((out / 'meta.yaml').read_bytes())
    gain = meta['gain']
    assert gain['readback'] == {k: float(np.float32(v)) for k, v in PID.items()}
    assert Path(gain['path']) == path and gain['sha256'] == hashlib.sha256(path.read_bytes()).hexdigest()
    cfg = meta['config']
    assert [cfg[k] for k in ('seed', 'imu_noise_seed', 'enc_ripple_seed')] == [3, 3, 3]
    ticks = np.genfromtxt(out / 'faults_tick.csv', delimiter=',', names=True)
    assert np.array_equal(ticks['count_true_fl'][ticks['t'] <= 1.5], ticks['count_sent_fl'][ticks['t'] <= 1.5])
    assert np.all(ticks['count_sent_fl'][(ticks['t'] >= 1.5) & (ticks['t'] <= 1.8)] ==
                  ticks['count_sent_fl'][ticks['t'] == 1.5])
    assert np.array_equal(ticks['count_sent_fr'], ticks['count_true_fr'])
    g = json.loads((out / 'o1_gate.json').read_text(encoding='utf-8'))
    assert g['decide'] == ['g1', 'g2', 'g3', 'g4', 'g5']
    assert all(g[k]['state'] for k in g['decide']) and g['outcome'] == g['outcome_decide']
    assert g['status'] in ('ok', 'track_err') and g['validity']['run_bad'] == int(reset_mid)
    assert g['validity'] == meta['run_validity'] and g['validity']['pos_reset_mid'] == int(reset_mid)
    assert g['e_perp']['start_ms'] == 1500 and g['e_perp']['post_max_m'] >= 0
    phase, = g['fault_phase']
    assert phase['id'] == 'FL1' and 0 < phase['s_cmd_m'] < o1.Path8().S
    assert phase['wz_min_rad_s'] <= phase['wz_start_rad_s'] <= phase['wz_max_rad_s']
