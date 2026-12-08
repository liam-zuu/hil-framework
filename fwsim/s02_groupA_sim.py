"""
s02_groupA_sim.py: spec S02 P2, group A on the SIM platform (fwsim).

Runs every group A test (rpi5/trajectory_pub.GROUP_A) N times with one
controller, writes each run as an ESP32-format log (tools/agv_logger.py
COLUMNS) so tools/s02_metrics.py treats SIM, HIL and REAL the same way.

  python fwsim/s02_groupA_sim.py --controller PID  --out <05_DATA/results/S02/<date>_runNN>
  python fwsim/s02_groupA_sim.py --controller ADRC --out <...>

Per spec P2-2/P2-4/P2-5: seed = repetition number (1..N); test order shuffled
within each repetition block (order seed recorded); setpoint from
get_body_velocity held at 50 Hz; after the test duration the setpoint is 0 for
1 s (final stop, excluded by the metric window); A-K tests use the plant's
wheels-lifted mode.

IMU and plant (28/10, before DOE/GA): the firmware gets BNO085 reports from the plant
(QD 23: every firmware has the IMU; --imu-rate 20 or 100, --no-imu only to re-run the
21/10 runs) and the plant ground model is params.py's default (slip method A
'traction' since plant-slip-a 0928e78; --ground rigid, --mu to change). The log columns
of the IMU fusion / heading loop (AGV ctrl-imu, spec v2.2 section 8) come from the
firmware's own imu_fusion/heading outputs; log_seq counts the lines (no loss in SIM),
motor_on is the firmware's EN. Left empty: the raw chip columns ax..roll (fwsim does not
log the raw report values) and gyro_n, rv_n, reset_n (not exposed by fwsim.dll).

CODE_S02 (design 03_CODE/docs/2026-11-15_Thiet_ke_CODE_S02_v1.md sections 10.1, 11; Liam 15/11 CODE_S02
"3 s (Recommended)", "Duyet, code sau R134"; spec S02 v1.10 P2-2, P2-2b): --prep-s S (default 3) puts
S s of setpoint 0 before k = 0 of the test (rpi5/s02_sender.prep_spec, the HIL wrapper), so the SIM run
goes through the same preparation as HIL and the car after its cold start (fw.reset; run_active is 1 from
the first tick: the position loop resets before t = 0; declared difference, meta.yaml). Every run also
writes raw/<run_id>_plant.csv: the plant state at each firmware tick, same timestamp_us as the log line
(fwsim runs plant and firmware on one clock): x, y, theta, world and body velocity, wz, wheel speeds
w1..w4 in the plant order (rpi5/plant_step.py state 6..9).

Plant part 4 (Liam 03/12 at THESIS "kêu nó làm đi"; CODE local_e0f35cf9 gave it to CODE_KIEMCLIP):
--imu-motor-noise gives the A-K tests (LIFTED_TESTS) the gyro z noise of the motors turning
(rpi5/imu_model_motor.MotorImuNoise: |setpoint| > 0 plus STOP_TAIL_S, replay of CAR_LIFTED; same
seed as the static replay); the floor tests keep imu_model.ImuNoise. Off by default (old behaviour,
bit for bit). Per-run intervals and start rows: imu_motor_noise.json; meta.yaml imu_motor_noise.
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
import fwsim                                            # noqa: E402
from trajectory_pub import GROUP_A, LIFTED_TESTS, get_body_velocity   # noqa: E402
from agv_logger import COLUMNS                          # noqa: E402
import s02_metrics                                      # noqa: E402
from s02_sender import PREP_S_DEFAULT, prep_spec        # noqa: E402
from imu_model_motor import MotorImuNoise, motor_intervals   # noqa: E402  (rpi5/, on sys.path via fwsim)

STOP_TAIL_S = 1.0
# P2-SIM 02/12 (CODE local_7242d478 giao, Liam "Lam hom nay"; spec S02 P2-2 "Binary bai ke banh", P2-6 "File"):
# the env each run stands for, as the car's runs.csv (S02/2026-11-30_run01 env column). The SIM has one DLL for
# both conditions: the lifted mode goes in at run time (fwsim_set_run -> vel_ctrl_in.wheels_lifted, the only effect
# of RUN_WHEELS_LIFTED in AGV main.c / imu_fusion.c), so env here names the binary the run is compared with.
ENV = {('PID', 'lifted'): 'wheels_lifted', ('PID', 'floor'): 'esp32-s3-devkitc-1',
       ('ADRC', 'lifted'): 'ladrc_wheels_lifted', ('ADRC', 'floor'): 'ladrc'}


def condition_of(test_id):
    """'lifted' for the A-K tests (plant wheels-lifted mode), else 'floor' (runs.csv condition, as the car's)."""
    return 'lifted' if test_id in LIFTED_TESTS else 'floor'


PLANT_COLUMNS = ['timestamp_us', 'x', 'y', 'theta', 'vx_w', 'vy_w', 'vx_b', 'vy_b', 'wz', 'w1', 'w2', 'w3', 'w4']


def plant_rows(log):
    """raw/<run_id>_plant.csv rows: the plant state logged with each firmware tick (fwsim.simulate pose,
    v_true = body velocity, omega), same timestamp_us as log_rows."""
    for t, pose, vb, om in zip(log['t'], log['pose'], log['v_true'], log['omega']):
        c, s = np.cos(pose[2]), np.sin(pose[2])
        vxw, vyw = c * vb[0] - s * vb[1], s * vb[0] + c * vb[1]
        yield ([int(round(t * 1e6))] + [f'{v:.6f}' for v in (pose[0], pose[1], pose[2], vxw, vyw, vb[0], vb[1], vb[2])]
               + [f'{w:.5f}' for w in om])


def rep_imu(imu, rep):
    """IMU config of repetition `rep`: with the noise replay on, its seed (start row) is the
    repetition number, the same for every test and both controllers, and the HIL run of the
    same repetition uses the same seed (Liam 11/11 CODE local_7787e22f, as S05 v3.7 section 6.3:
    seed fixed in advance by condition and repetition, shared by every gain set). Before
    11/11 every repetition used seed 0, so the N runs got the same noise segment."""
    if not imu or imu.get('noise') != 'replay':
        return imu
    return dict(imu, noise_seed=int(rep))


def lifted_motor_imu(imu_r, sp, duration):
    """Plant part 4: imu_r with noise = MotorImuNoise over the motors-turning stretches of setpoint
    function sp (|setpoint| > 0 plus STOP_TAIL_S), seed = the repetition's noise_seed. imu_r itself
    stays JSON (not changed)."""
    if not imu_r or imu_r.get('noise') != 'replay':
        raise ValueError('--imu-motor-noise needs the IMU noise replay (--imu-noise replay)')
    iv = motor_intervals(sp, duration, STOP_TAIL_S)
    return dict(imu_r, noise=MotorImuNoise(imu_r.get('rate_hz', 20.0), int(imu_r['noise_seed']), iv))

# Logger column (agv_logger.COLUMNS after the 37 S02 columns) -> (fwsim.IMU_COLS name, format).
# None = not available in fwsim (left empty).
CTRL_IMU_COLS = {
    'wz_meas': ('wz_meas', '.4f'), 'wz_cmd': ('wz_cmd', '.4f'), 'gz_fused': ('gz', '.4f'),
    'yaw_rad': ('yaw', '.4f'), 'age_g_ms': ('age_g_ms', '.1f'), 'age_r_ms': ('age_r_ms', '.1f'),
    'gyro_n': None, 'rv_n': None, 'reset_n': None,
    'g_valid': ('g_valid', 'd'), 'r_valid': ('r_valid', 'd'), 'wz_src': ('wz_src', 'd'),
    'src_switch_count': ('src_switch_count', 'd'), 'psi_ref': ('psi_ref', '.4f'), 'e_psi': ('e_psi', '.4f'),
    'head_on': ('head_on', 'd'), 'psi_reset_count': ('psi_reset_count', 'd'),
    'slip_flag': ('slip_flag', 'd'), 'slip_on_count': ('slip_on_count', 'd'), 'r': ('r', '.4f'),
    'bias_gz': ('bias_gz', '.5f'), 'src_switch_dwz': ('src_switch_dwz', '.4f'),
    'bias_updates': ('bias_updates', 'd'), 'slip_eval': ('slip_eval', 'd'),
}
# Position-loop and wheel-slip logger columns (agv_logger.COLUMNS 67..85, campaign firmware:
# pos_* then ws_*) -> (fwsim.POS_COLS / fwsim.WS_COLS name, format as logger.c). Left empty
# when the DLL has no pos_ctrl.c / wheel_slip.c (Codex P17, merge int/post-g2 05/11).
POS_LOG_COLS = {
    'pos_on': ('pos_on', 'd'), 'pos_x': ('pos_x', '.4f'), 'pos_y': ('pos_y', '.4f'),
    'pos_th': ('pos_th', '.4f'), 'pos_x_ref': ('pos_x_ref', '.4f'), 'pos_y_ref': ('pos_y_ref', '.4f'),
    'pos_th_ref': ('pos_th_ref', '.4f'), 'pos_corr_vx': ('pos_corr_vx', '.4f'),
    'pos_corr_vy': ('pos_corr_vy', '.4f'), 'pos_th_src': ('pos_th_src', 'd'),
    'pos_in_pos': ('pos_in_pos', 'd'), 'still': ('still', 'd'), 'run_active': ('run_active', 'd'),
    'pos_reset_n': ('pos_reset_n', 'd'),
}
WS_LOG_COLS = {
    'ws_res': ('ws_res', '.0f'), 'ws_th': ('ws_th', '.1f'), 'ws_flag': ('ws_flag', 'd'),
    'ws_on_count': ('ws_on_count', 'd'), 'ws_eval': ('ws_eval', 'd'),
}


MOTOR_FILE_LINE = ('\n  - imu_motor_noise.json: "per A-K run: MotorImuNoise.describe() (static replay seed and start row, '
                   'motor replay file, SHA-256, start row, motors-turning intervals [s])"')


def motor_meta(motor_runs, on):
    """meta.yaml imu_motor_noise: None when the flag is off, else the shared part of the A-K runs."""
    if not on:
        return None
    m = next(iter(motor_runs.values()))['motor'] if motor_runs else {}
    return dict(on=True, tests=list(LIFTED_TESTS), model='rpi5/imu_model_motor.MotorImuNoise',
                file=m.get('file'), file_sha256=m.get('file_sha256'), n_rows=m.get('n_rows'),
                start_rule=m.get('start_rule'), tail_s=STOP_TAIL_S,
                rule='|setpoint| > 0 on some axis (50 Hz hold) plus tail_s; gz only, yaw/accel from ImuNoise',
                n_runs=len(motor_runs), per_run='imu_motor_noise.json')


def _fmt(v, spec):
    return format(int(round(v)), 'd') if spec == 'd' else format(v, spec)


def log_rows(log, use_imu=False):
    """One logger line per firmware tick, columns as tools/agv_logger.COLUMNS (campaign firmware, 86;
    traj_age_ms empty: fwsim has no command packets)."""
    n = len(log['t'])
    rpm = log['rpm']
    tail = COLUMNS[37:]
    imu_idx = {name: fwsim.IMU_COLS.index(name) for name in fwsim.IMU_COLS}
    pos_idx = {name: k for k, name in enumerate(fwsim.POS_COLS)}
    ws_idx = {name: k for k, name in enumerate(fwsim.WS_COLS)}
    has_pos, has_ws = 'pos' in log, 'ws' in log
    for i in range(n):
        extra = {'log_seq': str(i + 1), 'log_qdrop': '0', 'log_send_err': '0',
                 'motor_on': str(int(log['en'][i])), 'imu_init': '0' if use_imu else '',
                 'traj_age_ms': ''}
        for col, src in CTRL_IMU_COLS.items():
            extra[col] = _fmt(log['imu'][i][imu_idx[src[0]]], src[1]) if (src and use_imu) else ''
        for col, src in POS_LOG_COLS.items():
            extra[col] = _fmt(log['pos'][i][pos_idx[src[0]]], src[1]) if has_pos else ''
        for col, src in WS_LOG_COLS.items():
            extra[col] = _fmt(log['ws'][i][ws_idx[src[0]]], src[1]) if has_ws else ''
        yield ([int(round(log['t'][i] * 1e6))] + [int(c) for c in log['count'][i]] +
               [f'{x:.2f}' for x in rpm[i]] + [f'{x:.4f}' for x in log['v_fw'][i]] +
               [f'{x:.4f}' for x in log['sp'][i]] + [int(p) for p in log['pwm'][i]] +
               [''] * 9 + [int(log['tick'][i])] + [int(x) for x in log['dpwm'][i]] + [int(x) for x in log['sat'][i]] +
               [extra[c] for c in tail])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--controller', choices=['PID', 'ADRC'], required=True)
    ap.add_argument('--reps', type=int, default=5)
    ap.add_argument('--order-seed', type=int, default=1)
    ap.add_argument('--prep-s', type=float, default=PREP_S_DEFAULT,
                    help='setpoint 0 before k = 0 of every test [s], multiple of 0.02 (S02 P2-2: 3; 0 = none, '
                         'as before CODE_S02)')
    ap.add_argument('--imu-motor-noise', action='store_true',
                    help='plant part 4: A-K tests get the gyro z noise of the motors turning '
                         '(rpi5/imu_model_motor.py, 20 Hz only); default off = noise as before')
    fwsim.add_plant_imu_args(ap)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    imu = fwsim.imu_config(a)
    if imu and imu.get('noise') == 'replay' and a.imu_noise_seed != 0:
        sys.exit('--imu-noise-seed: S02 sets the noise seed to the repetition number (rep_imu)')
    if a.imu_motor_noise and not (imu and imu.get('noise') == 'replay'):
        sys.exit('--imu-motor-noise needs the IMU noise replay (--imu-noise replay, not --no-imu)')
    if os.path.isdir(a.out) and os.listdir(a.out):
        sys.exit(f'{a.out} already holds data: use a new folder.')
    os.makedirs(os.path.join(a.out, 'raw'), exist_ok=True)

    fw = fwsim.FirmwareSim()
    if fw.build_info.get('esp32', {}).get('dirty', True):
        print('WARNING: fwsim.dll was built from a dirty firmware tree; not usable as a main result')
    order_rng = np.random.default_rng(a.order_seed)
    runs, t_start = [], time.time()
    motor_runs = {}
    for rep in range(1, a.reps + 1):
        order = list(GROUP_A)
        order_rng.shuffle(order)
        for k_in_block, test_id in enumerate(order, 1):
            spec = GROUP_A[test_id]
            params = fwsim.plant_params(a, wheels_lifted=test_id in LIFTED_TESTS)
            run_spec = prep_spec(spec, a.prep_s, tail_s=0.0) if a.prep_s > 0 else spec
            sp = (lambda s: lambda t: get_body_velocity(t, s) if t < s.duration else (0.0, 0.0, 0.0))(run_spec)
            imu_r = rep_imu(imu, rep)
            run_id = f'{test_id}_{a.controller}_r{rep}'
            imu_sim = imu_r
            if a.imu_motor_noise and test_id in LIFTED_TESTS:
                imu_sim = lifted_motor_imu(imu_r, sp, run_spec.duration + STOP_TAIL_S)
                motor_runs[run_id] = imu_sim['noise'].describe()
            log = fwsim.simulate(fw, sp, run_spec.duration + STOP_TAIL_S, params, seed=rep, mode=a.controller,
                                 imu=imu_sim)
            path = os.path.join('raw', f'{run_id}.csv')
            with open(os.path.join(a.out, path), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(COLUMNS)
                w.writerows(log_rows(log, imu is not None))
            with open(os.path.join(a.out, 'raw', f'{run_id}_plant.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(PLANT_COLUMNS)
                w.writerows(plant_rows(log))
            cond = condition_of(test_id)
            runs.append(dict(run_id=run_id, block=rep, order_in_block=k_in_block, platform='sim',
                             controller=a.controller, condition=cond, env=ENV[(a.controller, cond)],
                             ground_model=params.ground_model, test_id=test_id,
                             speed_mps=spec.v, rep=rep, seed=rep,
                             noise_seed=(imu_r or {}).get('noise_seed', ''), v_batt_start='', v_batt_end='',
                             file=path, aborted=0, reason='ok', missing_pct=0, prep_s=a.prep_s,
                             plant_file=os.path.join('raw', f'{run_id}_plant.csv')))
    with open(os.path.join(a.out, 'runs.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(runs[0]))
        w.writeheader()
        w.writerows(runs)
    if motor_runs:
        with open(os.path.join(a.out, 'imu_motor_noise.json'), 'w', encoding='utf-8') as f:
            json.dump(motor_runs, f, indent=1)
            f.write('\n')
    s02_metrics.run_dir_metrics(a.out)

    b = fw.build_info
    p0 = fwsim.plant_params(a)
    gains = ({ax: fw.get_adrc(i) for i, ax in enumerate(['vx', 'vy', 'wz'])} if a.controller == 'ADRC'
             else {ax: fw.get_pid(i) for i, ax in enumerate(['vx', 'vy', 'wz'])})
    pos_loop = fwsim.pos_meta(fw)
    NOTE_NOISE = ('the plant has no random input (legacy slip model off; ground_model traction is deterministic); '
                  'the IMU noise replay (rpi5/imu_model.ImuNoise) starts at the row given by the repetition seed, '
                  'so repetitions differ by the noise segment; a re-run with the same seed is the same run bit for bit '
                  '(S02 v1.3 A-R2-2)')
    NOTE_NO_NOISE = 'no random input (plant deterministic, IMU noise off), so the repetitions give identical runs'
    fw.reset()
    with open(os.path.join(a.out, 'meta.yaml'), 'w', encoding='utf-8') as f:
        f.write(f"""spec: S02
part: groupA
date: {time.strftime('%Y-%m-%d')}
setup: sim                     # fwsim: ESP32 firmware C code (DLL) + rpi5/plant_step.py, NOT hardware
operator: Claude (phiên CODE)
controller: {a.controller}{'               # = LADRC (adrc.c); tools/s02_compare.py CONTROLLER_ALIAS' if a.controller == 'ADRC' else ''}
env: {json.dumps({c: ENV[(a.controller, c)] for c in ('lifted', 'floor')})}   # the car binary each condition stands for; one DLL, lifted mode at run time (fwsim_set_run, AGV RUN_WHEELS_LIFTED: bias estimation off only); runs.csv env per run
dll_sha256: {b.get('dll_sha256')}
blocks: "block = repetition (all 11 tests of one repetition in one shuffled order, both conditions; SIM keeps its order, S02 P2-2 'Thu tu'); runs.csv block, order_in_block, condition, env"
gains: {json.dumps(gains)}
pos_loop: {json.dumps(pos_loop)}     # pos_ctrl.c + standstill hold read back (on by default since 04/11); null = DLL without pos_ctrl.c
firmware:
  esp32: {json.dumps(b.get('esp32'))}
  hil_framework: {json.dumps(b.get('hil_framework'))}
  compiler: "{b.get('compiler')}"
  build_flags: "fwsim shim (no FreeRTOS); main.c glue repeated in fwsim/fw_sim.c"
  h7: null
  rpi5: null
plant: {fwsim.plant_meta(p0)}
plant_extra: {{motor_polarity: {p0.motor_polarity.tolist()}, lifted_tests: {list(LIFTED_TESTS)}}}
imu: {json.dumps(imu)}             # null = no IMU reports (--no-imu, only for pre-28/10 re-runs); noise_seed is set per repetition (seeds)
imu_motor_noise: {json.dumps(motor_meta(motor_runs, a.imu_motor_noise))}   # plant part 4 (--imu-motor-noise); null = off (A-K tests with the static replay, as before)
reps: {a.reps}
seeds: "plant seed = rep (1..{a.reps}); IMU noise replay seed = rep (rep_imu, runs.csv noise_seed); the HIL run of the same repetition uses the same seed"
order_seed: {a.order_seed}
setpoint: "{a.prep_s:g} s of 0 (preparation, S02 P2-2), then trajectory_pub.get_body_velocity held at 50 Hz, then 0 for {STOP_TAIL_S} s"
prep_s: {a.prep_s:g}           # CODE_S02; SIM cold start (fw.reset, run_active 1 from the first tick), then the preparation: declared difference with HIL and the car (reset when the motors turn on)
libraries: {json.dumps(fwsim.lib_versions())}
elapsed_s: {time.time() - t_start:.0f}
files:
  - raw/<run_id>.csv: "ESP32 logger format (tools/agv_logger.py COLUMNS, 86), 100 Hz; IMU fusion / heading columns from the firmware (empty with --no-imu); pos_* and ws_* from the firmware (empty with a DLL without pos_ctrl.c / wheel_slip.c); raw chip columns ax..roll and gyro_n, rv_n, reset_n, and traj_age_ms empty (not in fwsim)"
  - raw/<run_id>_plant.csv: "plant state at each firmware tick, same timestamp_us as the log (PLANT_COLUMNS: x, y, theta, world and body velocity, wz, wheel speeds w1..w4 in the plant order)"
  - runs.csv: "spec P2-6 columns + block, order_in_block, condition, env, ground_model, test_id, prep_s, plant_file"
  - metrics.csv: "tools/s02_metrics.py, one line per run"{MOTOR_FILE_LINE if motor_runs else ''}
notes: "{NOTE_NOISE if imu and imu.get('noise') == 'replay' else NOTE_NO_NOISE}"
""")
    print(f'{len(runs)} runs in {time.time() - t_start:.0f} s -> {a.out}')


if __name__ == '__main__':
    main()
