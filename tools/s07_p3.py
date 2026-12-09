"""S07 v6 P3, C6. Planner and scorer for the G1-G5 gates of the six final-check gain sets under IMU faults, HIL bench.

Spec (thesis repo 06_SPECS/2026-12-06_Spec_S07_Bom_loi_kiem_co_che_an_toan.md, P3 sections 1-4; luật chung 2-8):
  the six gain sets of the S05 final check (S05 4.6: A-PID, A-LADRC, B-PID, B-LADRC, RQ2-INIT-PID, RQ2-INIT-LADRC),
  O1 figure 8 F02, F05, F08, three faults in the fixed window [5000, 7000) ms from the first RUN step:
  imu_loss, imu_delay d_ms=100, gyro_scale s=0.3. 6 x 3 x 3 = 54 runs, one per cell, campaign binary (luật chung 3),
  plant mu 0.436, IMU 20 Hz with the replayed noise, seed 1: the noise seed of the final HIL run of the same gain set
  and speed at repetition 1 (S05 6.3 "Seed nhiễu": noise_seed = rep, tools/s05_kiem_cuoi_plan.py KS3-6).
  The six sets are read from the plan of the final HIL session (s05_kiem_cuoi_plan.json + ke_hoach.csv of its run
  folder, SHA-256 of ke_hoach.csv checked, platform hil), so P3 uses exactly the files the final check used; each
  gain file is read again and its SHA-256 compared with that plan.
Scoring (P3 section 1): as S05 4.6 "Cách chấm trên HIL": tools/hil_o1_score.py with the ESP32 log (RS-4 mapping),
  gate_v3 G1-G5 and its outcome (dat / khong_dat / chua_ket_luan); G1 by the original O1 rule, a slow run stays in the
  denominator. A run whose run_active edge mapping is refused is a run lost by the measuring system (S05 4.6), run
  again (luật chung 5). e_perp of the evaluator rows is also split at the fault step (perp_window, report only).
Written with each run (P3 section 2, S7-15): the phase of the figure 8 at the fault: nominal arc length and progress
  at 5000 ms of the O1 schedule on the RUN clock (*_danh_dinh), and the commanded wz the Pi sent (MOSI trajectory ref)
  at the fault step and its min / max over the fault steps (S7P3-7); the firmware state at the last ESP32 row before
  the fault (wz source, gyro valid, slip / wheel-speed flags; 'trạng thái đầu khác', luật chung 5, S7P3-10).
Output (P3 section 3): ghep gives one row per planned ID (counted P3 run or 'không thu đủ lượt') next to the final
  HIL run without fault of the same gain set and speed at repetition 1 (references(): the first run of the cell in log
  order with outcome dat / khong_dat / chua_ket_luan fills repetition 1; its score file is found by gate_json_sha256
  and must have noise seed 1), and compares the plant configuration of both runs (run_config: plant and source
  blobs, IMU noise and encoder ripple replay, SWA, ground model and mu as run or as params.py default). Results
  unfavourable to the GA gains are reported as any. The scoring folder must be the score output of the plan
  (SHA-256 of the manifest and of p3_runs.csv in p3_summary.json) and its sessions inside the run folder of the plan
  (<run>/ke_hoach, <run>/luot/<ID>; score writes them relative to that folder, so the run folder may be renamed).
  The initial-state label is 'chưa kết luận' when the state changes within the RS-4 bound of the fault step.
  The reference configuration is read only from its run folder layout
  (frames/<frame_log>, session.json); an unreadable one makes the cell not comparable, not the table fail.
Interpretations (written, not in the spec): (a) P3 runs no new run without fault (luật chung 6 "lượt nền trước"):
  P3 section 3 takes the final HIL run as the reference and section 1 counts 54 runs; (b) order: PID sets then LADRC
  sets (one ESP32 env change, as the final check sub-blocks), inside a controller the six-set label order
  (A, B, RQ2-INIT), speeds F02, F05, F08, faults in the order of section 1; (c) a gain file holding "s04_run" (B
  sets) is sent with --gain-s04-run of that folder, as P2 (hil_bench_session X5V2-2); the Liam reason the bench asks
  for (cho_liam of the hand-over) is the one of the final HIL session, given with plan --liam-da-quyet OWNER=LAN:LY_DO
  and printed as --gain-liam-da-quyet-per-run "{run}=LAN:LY_DO" ({run}: the runner puts the run ID);
  (d) only the bench part: the 54 fwsim runs of P3 section 1 (C5, fwsim/fault_run.py --o1) are not planned here
  (Sol S7P3-12 deferred: fwsim is being changed, CODE 07/12).
Validity (luật chung 5, 7) as s07_p2: run_hil arguments of the plan, Pi SHA (contains the L202 plant), ESP32 #fw SHA /
  dirty / env, H7 #fw, frame manifest (SWA arm, IMU plant 20 Hz, replay seed 1), gain applied before run_active,
  fault_check of the run, L50 counts, ESP32 log_seq without holes over [fault - 1 s, end of RUN], RS-4 mapping.

  python tools/s07_p3.py plan --kiem-cuoi <final HIL run dir> --esp32-sha .. --h7-sha .. --pi-sha ..
      [--liam-da-quyet B-PID=2:<lý do>] [--dataset ..] [--root ..] --out <run>/ke_hoach
  python tools/s07_p3.py score --plan <ke_hoach>/p3_plan.csv --manifest <ke_hoach>/p3_manifest.json
      --session <run>/luot/<ID> [--session ...] --out <run>/cham
  python tools/s07_p3.py score --adhoc NAME=O1-F05:imu_loss|... --session <folder> --out <dir>
      (measurements only, at the run's own --o1 task and fault rows, which must match NAME's)
  python tools/s07_p3.py ghep --cham <run>/cham --plan <ke_hoach>/p3_plan.csv --manifest <ke_hoach>/p3_manifest.json
      [--dataset 05_DATA/M7_dataset/m7_tuning_log.csv] [--root <thesis repo>] --out <dir>
Bench: one hil_bench_session.py --boot session per run (prefix line '# <set>' + one '--run'), as P1, P2, P4.
Last line: #ket_qua,ma=0 / 2 input error / 3 a cell without enough runs (score) or not comparable (ghep: no P3 run,
no reference, or another plant configuration). A bench session without bench_summary.json keeps its attempts as
lost runs (S7P3-2).
"""
import argparse
import csv
import hashlib
import io
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys

import numpy as np

import hil_o1_score                       # puts rpi5/ and fwsim/ on sys.path
import fault_c7_table as c7
import fault_check
import fault_schedule
import gain_line_check as glc
import hil_bench_session as bench
import hil_edge_map
from hil_node import HILConfig
from o1_feasibility import Path8, Schedule
import o1_gate
import o1_tasks
import protocol as P
import run_hil
import s07_p2 as p2
import s07_p4 as p4

START_MS, END_MS = 5000, 7000             # P3 section 1: the fixed window [5000, 7000) ms
FAULTS = (('imu_loss', 'imu', ''), ('imu_delay', 'imu', 'd_ms=100'), ('gyro_scale', 'gz', 's=0.3'))
FAULT_NAMES = tuple(f[0] for f in FAULTS)
TASKS = p2.TASKS
SEED = 1                                  # noise seed of the final HIL run at repetition 1 (module docstring)
CAMPAIGN_ESP32 = 'f8bd538'                # luật chung 3
ENV = {'PID': 'esp32-s3-devkitc-1', 'LADRC': 'ladrc'}
OWNERS = ('A-PID', 'A-LADRC', 'B-PID', 'B-LADRC', 'RQ2-INIT-PID', 'RQ2-INIT-LADRC')   # rq3_log.GAIN_OWNERS
CONTROLLERS = ('PID', 'LADRC')
PLANT_COMMIT = p2.PLANT_COMMIT
PI_DIR = '~/s07_p3'
ESP32_IP = p2.ESP32_IP
OUTCOMES = ('dat', 'khong_dat', 'chua_ket_luan')
RETRO_FLAG = 'sau_dung_hoi_to'            # rq3_log.RETRO_FLAG (S05 v3.38 4.3)
GATES = ('g1', 'g2', 'g3', 'g4', 'g5')
INVALID, MISSING, INPUT_ERRORS = p4.INVALID, p4.MISSING, p4.INPUT_ERRORS
NO_REF = 'chưa có lượt kiểm cuối HIL'


def controller_of(owner):
    return owner.rsplit('-', 1)[1]


def schedule_name(fault):
    return f'p3_{fault}.csv'


def schedule_text(fault):
    _, target, params = next(f for f in FAULTS if f[0] == fault)
    return (fault_schedule.MAGIC + '\n' + ','.join(fault_schedule.COLUMNS) +
            f'\nP3-{fault},{fault},{target},{START_MS},{END_MS},{params}\n')


def run_args(name, task, fault):
    return (f'--o1 {task} --seed {SEED} --imu-noise 20 --ground traction --mu 0.436 --swa arm '
            f'--faults {PI_DIR}/{schedule_name(fault)} --step-log {PI_DIR}/{name}_steps.csv')


def label_of(gain_set_id):
    return gain_set_id.replace('/', '_')


def command_phase(task, start_ms=START_MS):
    """P3 section 2, nominal part: the figure 8 schedule at 5000 ms of the RUN clock (arc length and progress as
    fwsim/fault_run.py fault_phase; S7P3-7: the ideal schedule, not the bench command, which the publisher sends at
    50 Hz and holds; the commanded wz of each run is read from its MOSI frames, wz_phase)."""
    path, sch = Path8(), Schedule(o1_tasks.FIG8[task])
    s_cmd = float(path.s_of_tau(sch.tau(start_ms / 1000)[0]))
    return dict(s_cmd_danh_dinh_m=s_cmd, progress_cmd_danh_dinh=s_cmd / path.S)


def wz_phase(mosi, k_lo, k_end):
    """P3 section 2, per run (S7P3-7): the commanded wz the Pi sent (MOSI trajectory ref) at the fault step and its
    min / max over the fault steps [k_lo, k_end)."""
    ref = hil_o1_score._int16(mosi, P.OFS_TRAJ_REF, 3) / 32767.0 * np.asarray(P.REF_RANGES)
    wz = ref[k_lo:k_end, 2]
    return dict(wz_cmd_fault_rad_s=float(wz[0]), wz_cmd_min_rad_s=float(wz.min()), wz_cmd_max_rad_s=float(wz.max()))


def resolve(name, root, ds_dir, sha=None, folder=False):
    """A path written in a plan or log row (S7P3-4, -6, as rq3_log read_gain / _results_dir): absolute, else in the
    dataset folder, the thesis repo, the working folder; the first that exists (and has the SHA-256, for a file)."""
    p = Path(name)
    for c in ([p] if p.is_absolute() else [ds_dir / p, root / p, Path.cwd() / p]):
        if folder and c.is_dir():
            return c
        if not folder and c.is_file() and (sha is None or hashlib.sha256(c.read_bytes()).hexdigest() == sha):
            return c
    return None


def read_final_plan(folder):
    """The six gain sets of the final HIL session plan (tools/s05_kiem_cuoi_plan.py write_plan), SHA-checked."""
    info = p4.read_json(folder / 's05_kiem_cuoi_plan.json')
    raw = (folder / 'ke_hoach.csv').read_bytes()
    if hashlib.sha256(raw).hexdigest() != info.get('ke_hoach_sha256'):
        raise ValueError('ke_hoach.csv differs from the SHA-256 in s05_kiem_cuoi_plan.json')
    if info.get('platform') != 'hil' or info.get('trial'):
        raise ValueError(f'{folder}: not the plan of the final HIL session (platform {info.get("platform")}, '
                         f'trial {info.get("trial")})')
    sets = info.get('sets') or {}
    if sorted(sets) != sorted(OWNERS):
        raise ValueError(f'final plan sets {sorted(sets)}, expected the six of S05 4.6')
    rows = list(csv.DictReader(io.StringIO(raw.decode('utf-8'))))
    for owner, s in sets.items():                  # the plan rows carry the same files (plan_rows of the planner)
        got = {(r['gain_set_id'], r['gain_file'], r['gain_sha256']) for r in rows if r['owner'] == owner}
        if got != {(s['gain_set_id'], s['gain_file'], s['gain_sha256'])}:
            raise ValueError(f'{owner}: ke_hoach.csv rows differ from the plan sets')
    return info, sets


def load_sets(folder, root, ds_dir):
    """{owner: dict(label, gain_set_id, gain_file, sha256, content)}; each file read again, SHA and controller checked."""
    info, sets = read_final_plan(folder)
    out = {}
    for owner in OWNERS:
        s, c = sets[owner], controller_of(owner)
        source = resolve(s['gain_file'], root, ds_dir, s['gain_sha256'])
        if source is None:
            raise ValueError(f'{owner}: no file {s["gain_file"]} with the SHA-256 of the final plan '
                             f'(tried {ds_dir}, {root}, {Path.cwd()})')
        raw = source.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        want = glc.parse_gain_file(raw, str(source))
        if want['ctrl'] != {'PID': 'PID', 'LADRC': 'ADRC'}[c]:
            raise ValueError(f'{owner}: gain file ctrl={want["ctrl"]}')
        out[owner] = dict(label=label_of(s['gain_set_id']), gain_set_id=s['gain_set_id'], gain_file=str(source),
                          sha256=digest, content=json.loads(raw))
    return info, out


def plan_rows(man):
    rows = []
    for c in CONTROLLERS:
        for owner in (o for o in OWNERS if controller_of(o) == c):
            g = man['gains'][owner]
            for task in TASKS:
                for fault in FAULT_NAMES:
                    name = f'P3-HIL-CD-{g["label"]}-{task[3:]}-{fault}-1'
                    rows.append(dict(id=name, owner=owner, controller=c, task=task, fault=fault, seed=SEED,
                                     mu=man['mu'], esp32_sha=man['esp32_sha'], env=man['env'][c],
                                     h7_sha=man['h7_sha'], pi_sha=man['pi_sha'], gain_set_id=g['gain_set_id'],
                                     gain_sha256=g['sha256'], schedule_sha256=man['schedules'][schedule_name(fault)],
                                     args=run_args(name, task, fault)))
    return rows


def plan(a):
    for sha in (a.esp32_sha, a.h7_sha, a.pi_sha):
        if not re.fullmatch(r'[0-9a-fA-F]{7,40}', sha):
            raise ValueError(f'expected Git SHA, got {sha!r}')
    if not a.esp32_sha.lower().startswith(CAMPAIGN_ESP32):
        raise ValueError(f'P3 runs the campaign binary {CAMPAIGN_ESP32} (luật chung 3), got {a.esp32_sha}')
    git = subprocess.run(['git', '-C', str(Path(__file__).resolve().parent), 'merge-base', '--is-ancestor',
                          PLANT_COMMIT, a.pi_sha], capture_output=True, text=True)
    if git.returncode != 0:
        raise ValueError(f'Pi SHA {a.pi_sha} does not contain the L202 plant {PLANT_COMMIT} ({git.stderr.strip()})')
    dataset = a.dataset or a.root / '05_DATA' / 'M7_dataset' / 'm7_tuning_log.csv'      # S7P3-R2 (S7P3-4)
    info, gains = load_sets(a.kiem_cuoi, a.root, dataset.parent)
    reasons = {}
    for spec in a.liam_da_quyet or []:                # S7P3-9: the reason the final HIL session gave for a B set
        owner, sep, rest = spec.partition('=')
        lan, sep2, why = rest.partition(':')
        if (not sep or not sep2 or owner not in OWNERS or not lan.strip().isdigit() or not why.strip()
                or not gains[owner]['content'].get('s04_run') or owner in reasons):
            raise ValueError(f'--liam-da-quyet {spec!r}: OWNER=LAN:LY_DO, once, for a set whose file holds s04_run')
        reasons[owner] = f'{int(lan)}:{why.strip()}'
    for task in TASKS:
        if not START_MS < END_MS < o1_tasks.task(task)[0] * 1000:
            raise ValueError(f'{task}: the fault window does not end inside the command (luật chung 4)')
    a.out.mkdir(parents=True, exist_ok=True)
    digests = {}
    for fault in FAULT_NAMES:
        path = a.out / schedule_name(fault)
        path.write_bytes(schedule_text(fault).encode())
        for task in TASKS:                         # load the schedule the way run_hil.py does for each command
            opts = argparse.Namespace(**c7.run_options(run_args('p3', task, fault) +
                                                       ' --finite-run --frame-log p3_frames.npz'))
            opts.faults = str(path)
            lifecycle, _ = run_hil._finite_run_config(opts, o1_tasks.make_spec(task))
            sched = run_hil.load_faults(opts, 0, HILConfig(lifecycle=lifecycle, swa_mode=opts.swa), False)
            if digests.setdefault(path.name, sched.sha256) != sched.sha256:
                raise ValueError(f'{path.name}: SHA-256 differs between tasks')
    man = dict(part='P3', esp32_sha=a.esp32_sha, h7_sha=a.h7_sha, pi_sha=a.pi_sha, dirty=0, env=dict(ENV),
               gains=gains, mu=0.436, seed=SEED, start_ms=START_MS, end_ms=END_MS, schedules=digests,
               plant_commit=PLANT_COMMIT, d_m=o1_gate.D, phase={t: command_phase(t) for t in TASKS},
               liam_da_quyet=reasons,
               kiem_cuoi=dict(folder=str(a.kiem_cuoi), ke_hoach_sha256=info['ke_hoach_sha256'],
                              seed_thu_tu=info.get('seed')))
    rows = plan_rows(man)
    p4.write_rows(a.out / 'p3_plan.csv', rows)
    p4.write_json(a.out / 'p3_manifest.json', man)
    for owner in dict.fromkeys(r['owner'] for r in rows):      # S7P3-13: the order of p3_plan.csv
        g = gains[owner]
        src = g['content'].get('s04_run')
        source_arg = f'--gain-s04-run "{src}"' if src else f'--gain-nguon-tay "{g["gain_set_id"]}"'
        if owner in reasons:                                   # {run}: the runner puts the run ID of the session
            source_arg += f' --gain-liam-da-quyet-per-run "{{run}}={reasons[owner]}"'
        elif src:
            print(f'#! {owner}: gain from S04 {src}; if the bench asks for a Liam reason, give the one of the final '
                  'HIL session with plan --liam-da-quyet')
        print(f'# {owner}  --boot --esp-port none --esp32-ip {ESP32_IP} --pi-dir {PI_DIR} '
              f'--expect-esp32 {a.esp32_sha} --expect-h7 {a.h7_sha} --gain-query --gain-file "{g["gain_file"]}" '
              f'{source_arg}')
        for r in rows:
            if r['owner'] == owner:
                print(f'--run "{r["id"]}={r["args"]}"')
    return 0


def check_manifest(session, rec, row, man, fm, esp, events, steps_path):
    name = rec['name']
    expected = run_args(name, row['task'], row['fault'])
    p4.check_args(rec['args'], expected)
    argv = fault_check.step_log_argv(str(steps_path))
    if not isinstance(argv, list) or not argv:
        raise ValueError('no run_hil argv in step log JSON')
    p4.check_args(shlex.join(argv[1:]), expected + f' --finite-run --frame-log {name}_frames.npz')
    git = session.get('pi_git') or []
    if not git or not git[-1].lower().startswith(man['pi_sha'].lower()):
        raise ValueError(f'Pi SHA: {git}')
    fw = bench.fw_lines(Path(events).read_text(encoding='utf-8').splitlines())
    for label, actual in [('ESP32', fw), ('H7', rec.get('h7_fw') or session.get('h7_fw'))]:
        why = bench.fw_problem(actual, man[label.lower() + '_sha'])
        if why:
            raise ValueError(f'{label}: {why}')
    if fw[0]['env'] != man['env'][row['controller']]:
        raise ValueError(f'ESP32 env {fw[0]["env"]}, expected {man["env"][row["controller"]]}')
    imu = fm.get('imu_noise') or {}
    if (fm.get('swa_mode') != 'arm' or fm.get('imu_source') != 'plant' or imu.get('rate_hz') != 20
            or imu.get('seed') != SEED or (fm.get('enc_ripple') or {}).get('seed') != SEED):
        raise ValueError('frame manifest: SWA, IMU or replay seed differs from plan')
    g, first, _ = c7.read_gain(events)
    frozen = man['gains'][row['owner']]
    why = glc.gain_mismatch(g, glc.parse_gain_file(json.dumps(frozen['content']).encode(), frozen['gain_set_id']))
    if why:
        raise ValueError('#gain: ' + ', '.join(why))
    on = np.flatnonzero(esp['motor_on'] == 1)
    active = hil_edge_map.rising_edges(esp['run_active'])
    if (not len(on) or not len(active) or on[0] == 0 or on[0] > active[0]
            or first != esp['log_seq'][on[0]] or int(g['applied_n']) <= 0):
        raise ValueError('#gain: application before run_active not shown')
    return dict(gain_first_seq=first, gain_applied_n=int(g['applied_n']), esp32_fw=fw[0]['sha'],
                esp32_env=fw[0]['env'], h7_fw=(rec.get('h7_fw') or session['h7_fw'])[0]['sha'], pi_sha=git[-1])


def gate_fields(sc):
    gv = sc['gate_v3']
    out = dict(outcome=gv.get('outcome'), completed=sc.get('completed'), status=sc.get('status'),
               e_perp_max_m=sc.get('e_perp_max'), u_t_s=gv.get('u_t'))
    for c in GATES:
        out[f'{c}_state'] = (gv.get(c) or {}).get('state')
        out[f'{c}_q'] = (gv.get(c) or {}).get('q')
    return out


def initial_state(esp, t_lo, u=0.0):
    """Luật chung 5 (S7P3-10): the firmware state at the last ESP32 row before the fault; 'trạng thái đầu khác' when
    wz is not from the IMU (WZ_SRC_IMU = 1, AGV f8bd538 imu_fusion.h 61) or a slip / wheel-speed flag is on. The run
    stays valid; reported apart. S7P3-R2-3: the row is taken before t_lo - u (u the RS-4 bound, us), so it is before
    the fault for every step the mapping allows; S7P3-R3-2: when that row is as expected but a row within
    [t_lo - u, t_lo + u] is not, the label is 'chưa kết luận' (the change may come before or after the fault)."""
    ts = esp['timestamp_us']
    before = np.flatnonzero(ts < t_lo - u)
    if not len(before):
        raise ValueError('no ESP32 row before the fault')
    keys = ('wz_src', 'g_valid', 'slip_flag', 'ws_flag')
    other = lambda j: esp['wz_src'][j] != 1 or bool(esp['slip_flag'][j]) or bool(esp['ws_flag'][j])
    i = before[-1]
    vals = {k: (int(esp[k][i]) if k in esp else None) for k in keys}
    near = np.flatnonzero((ts >= t_lo - u) & (ts <= t_lo + u))
    label = ('trạng thái đầu khác' if other(i) else
             'chưa kết luận (đổi trong khoảng sai số mốc bơm)' if any(other(j) for j in near) else 'như dự kiến')
    return dict(**{f'{k}_truoc_bom': v for k, v in vals.items()}, trang_thai_dau=label)


def params_defaults(blob):
    """ground_model and mu_hd of a params.py blob (git hash-object, frame manifest plant_src) from the hil repo; None
    when the blob is not there or the lines are not found."""
    git = subprocess.run(['git', '-C', str(Path(__file__).resolve().parent), 'cat-file', '-p', blob or 'x'],
                         capture_output=True, text=True, encoding='utf-8')
    g = re.search(r"self\.ground_model\s*=\s*'(\w+)'", git.stdout) if git.returncode == 0 else None
    m = re.search(r'self\.mu_hd\s*=\s*np\.full\(4,\s*([0-9.]+)\)', git.stdout) if git.returncode == 0 else None
    return (g[1] if g else None), (float(m[1]) if m else None)


def run_config(fm, args):
    """S7P3-1: the plant configuration a run used, comparable between a P3 run and its final HIL reference: plant and
    its source blobs, IMU noise and encoder ripple replay blocks (files, SHA-256, seed, start rows), SWA, IMU source,
    and ground model / mu as given or, when not given, the defaults of that params.py blob."""
    opts = c7.run_options(args)
    src = fm.get('plant_src') or {}
    ground, mu = opts.get('ground'), opts.get('mu')
    if ground is None or mu is None:
        d_ground, d_mu = params_defaults(src.get('params_py'))
        ground = ground if ground is not None else d_ground
        mu = mu if mu is not None else d_mu
    return dict(plant=fm.get('plant'), plant_src=src, imu_noise=fm.get('imu_noise'), enc_ripple=fm.get('enc_ripple'),
                swa_mode=fm.get('swa_mode'), imu_source=fm.get('imu_source'), ground=ground,
                mu=None if mu is None else float(mu))


def esp_window(esp, em, k_run, k_lo, k_hi, period=1e-3):
    """ESP32 times of the fault step and of the end of RUN (RS-4 mapping; without it the raw run_active edge at the
    RUN step, used only for the log coverage check of a run that is lost anyway), as s07_p2.detection."""
    ts = esp['timestamp_us']
    if em.get('ok'):
        a, t_a, u = float(em['edge_step']), float(em['edge_timestamp_us']), float(em['u_t_s']) * 1e6
    else:
        act = hil_edge_map.rising_edges(esp['run_active'])
        if not len(act):
            raise ValueError('ESP32 log without a run_active edge')
        a, t_a, u = float(k_run), float(ts[act[0]]), hil_edge_map.BRACKET_MAX_STEPS * 1e3
    return t_a + (k_lo - a) * period * 1e6, t_a + (k_hi - a) * period * 1e6, u


def score_attempt(folder, session, rec, summary, row, man, schedule):
    name = rec['name']
    frames = folder / 'frames' / f'{name}_frames.npz'
    esp_path = folder / 'pi' / f'{name}.csv'
    events = Path(str(esp_path) + '.events.txt')
    steps = folder / 'steps' / f'{name}_steps.csv'
    esp, _ = c7.read_esp(esp_path, required_cols=c7.ESP_COLS + ('motor_on',))
    with np.load(frames, allow_pickle=False) as z:
        fm, phases, mosi, _ = c7.bench_frames(name, z)
        miso = z['miso']
    if fm['step_first'] != 0 or fm.get('run_id') != P.miso_id(mosi[0])[0]:
        raise ValueError('frame ID differs from manifest or step_first != 0')
    k_run, k_hi = int(phases['RUN']), int(phases['STOPPING'])
    faults = fm.get('faults')
    want = [row['fault']]
    got = [x.get('fault') for x in (faults or {}).get('rows', [])]
    if man is None:                                   # S7P3-8: adhoc measures at the run's own task and fault rows
        task = c7.run_options(rec.get('args') or '').get('o1')
        if got != want or task != row['task']:
            raise ValueError(f'{name}: --adhoc {row["task"]}:{row["fault"]} differs from the run '
                             f'(--o1 {task}, faults {got})')
        k_lo, k_end = k_run + faults['rows'][0]['start_ms'], k_run + faults['rows'][0]['end_ms']
    else:
        k_lo, k_end = k_run + START_MS, k_run + END_MS
    if not k_run < k_lo < k_end < k_hi <= len(mosi):
        raise ValueError('frame log does not cover the fault window inside RUN')
    sc = hil_o1_score.score(str(frames), row['task'], esp_log=str(esp_path), perp_steps=(k_lo, k_hi))
    w, em = sc['e_perp_window'], sc['edge_map']
    cfg = run_config(fm, rec.get('args') or '')
    r = dict(k_run=k_run, k_fault=k_lo, k_fault_end=k_end, k_run_end=k_hi, t0_src=sc['t0_src'],
             map_ok=bool(em.get('ok')), map_reason=em.get('reason', ''), frame_run_id=fm['run_id'],
             config_sha256=hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest(),
             config=json.dumps(cfg, sort_keys=True, ensure_ascii=False),
             **gate_fields(sc), e_perp_pre_max_m=w['pre_max_m'], e_perp_post_max_m=w['post_max_m'],
             first_over_d_ms=w['first_over_d_ms'], **wz_phase(mosi, k_lo, k_end))
    if row['task'] in o1_tasks.FIG8:
        r.update(command_phase(row['task'], k_lo - k_run))
    issues = []
    try:
        if got != want:
            raise ValueError(f'fault manifest rows {faults}')
        if not all(k_run + x['start_ms'] == k_lo and k_run + x['end_ms'] == k_end for x in faults['rows']):
            raise ValueError('fault window differs from [5000, 7000) ms of RUN')
        if not em.get('ok'):                          # S05 4.6: a refused mapping is a run lost by the measuring system
            issues.append(f'RS-4 không ánh xạ: {em.get("reason")}')
        t_lo, t_hi, u = esp_window(esp, em, k_run, k_lo, k_hi)
        r.update(initial_state(esp, t_lo, u))
        if not (esp['timestamp_us'][0] <= t_lo - 1e6 - u and esp['timestamp_us'][-1] >= t_hi + u):
            issues.append('log ESP32 không phủ [bơm - 1 s, hết RUN]')
        else:
            p4.check_esp_span(esp, str(events), t_lo - 1e6 - u, t_hi + u)
        fail = fault_check.run_end_problem(fm, len(mosi))
        if fail:
            issues.append(fail)
        _, crc, empty = fault_check.miso_counts(miso)
        if crc or empty:
            issues.append(f'L50 CRC={crc} empty={empty}')
        counts = summary.get('frames') or {}
        if counts.get('miso_crc_bad') or counts.get('empty_in_run'):
            issues.append(f'L50 bench_summary: {counts}')
        h7, _ = p4.h7_evidence(folder, session, rec, summary)
        if h7.get('stuck_rise') or (man is not None and h7.get('stuck_rise') is None):
            issues.append(f'H7 SPIfix stuck rise={h7.get("stuck_rise")}')
        if man is not None:
            if rec.get('ssh_exit') != 0:
                raise ValueError(f'bench exit {rec.get("ssh_exit")}')
            r.update(check_manifest(session, rec, row, man, fm, esp, events, steps))
            fc = fault_check.check(str(frames), str(schedule), str(steps))
            r['fault_check_ok'] = fc['ok']
            if not fc['ok']:
                raise ValueError(f'fault_check: {fc.get("error") or fc.get("fails")}')
    except INPUT_ERRORS as exc:
        issues.append(str(exc))
    if man is None:
        r.update(bench_clean=summary.get('clean'), valid=None,
                 reason='; '.join(issues) or 'adhoc: chưa kiểm hiệu lực', verdict=r['outcome'])
        return r
    r.update(bench_clean=summary.get('clean'), valid=not issues, reason='; '.join(issues),
             verdict=INVALID if issues else r['outcome'])
    return r


def load_plan(a):
    man = p4.read_json(a.manifest)
    if (man.get('part') != 'P3' or man['mu'] != 0.436 or man['dirty'] != 0 or man['seed'] != SEED
            or (man['start_ms'], man['end_ms']) != (START_MS, END_MS) or man.get('plant_commit') != PLANT_COMMIT
            or not man['esp32_sha'].lower().startswith(CAMPAIGN_ESP32) or sorted(man['gains']) != sorted(OWNERS)):
        raise ValueError('plan manifest differs from P3')
    for fault in FAULT_NAMES:
        path = a.manifest.parent / schedule_name(fault)
        digest = fault_schedule.file_sha256(path.read_bytes())
        if (digest != man['schedules'][path.name]
                or digest != fault_schedule.file_sha256(schedule_text(fault).encode())):
            raise ValueError(f'{path.name} differs from the plan manifest or from P3')
    rows = plan_rows(man)
    with a.plan.open(encoding='utf-8-sig', newline='') as f:
        if list(csv.DictReader(f)) != [{k: str(v) for k, v in r.items()} for r in rows]:
            raise ValueError('p3_plan.csv differs from the expected manifest')
    return rows, man


def summary_of(plan, attempts):
    counted, missing = [], []
    for row in plan:
        tries = sorted(attempts[row['id']], key=lambda r: r['attempt'])
        used = False
        for j, r in enumerate(tries, 1):
            r['counted'] = not used and r['valid'] and j == r['attempt']
            if r['counted']:
                counted.append(r)
                used = True
        if not used:
            missing.append(row['id'])
    by = {}
    for r in counted:
        by.setdefault(r['owner'], {}).setdefault(r['verdict'], 0)
        by[r['owner']][r['verdict']] += 1
    return dict(n_planned=len(plan), n_counted=len(counted), missing_ids=' '.join(missing), outcomes_by_set=by,
                verdict=MISSING if missing else 'có kết quả')


def score(a):
    adhoc = a.adhoc is not None
    if adhoc:
        name, sep, rest = a.adhoc.partition('=')
        task, _, fault = rest.partition(':')
        if (not sep or not re.fullmatch(r'[A-Za-z0-9_-]+', name) or task not in TASKS
                or fault not in FAULT_NAMES + ('enc_loss',) or a.plan or a.manifest or len(a.session) != 1):
            raise ValueError('--adhoc NAME=O1-Fxx:FAULT needs one session')
        plan_list = [dict(id=name, owner=None, controller=None, task=task, fault=fault, seed=None,
                          gain_set_id=None)]
        man = None
    else:
        if not a.plan or not a.manifest:
            raise ValueError('score needs --plan and --manifest or --adhoc')
        plan_list, man = load_plan(a)
    run_dir = a.manifest.resolve().parent.parent if man is not None else None
    planned = {r['id']: r for r in plan_list}
    attempts = {n: [] for n in planned}
    results, seen = [], set()
    for folder in a.session:
        sess = p4.read_json(folder / 'session.json')
        records = p4.by_name(sess['runs'])
        one = adhoc or (len(records) == 1 and '--boot' in (sess.get('argv') or [])
                        and (sess.get('boot') or {}).get('pi_exit') == 0)
        path = folder / 'bench_summary.json'
        # S7P3-2: a bench session that stopped before its summary keeps its attempts, as lost runs
        summary = p4.by_name(p4.read_json(path)) if path.exists() else (None if not adhoc else {})
        for actual, rec in records.items():
            if adhoc and actual != name:
                continue
            match = re.fullmatch(r'(.+)_r([23])', actual) if not adhoc else None
            key, n = (match[1], int(match[2])) if match else (actual, 1)
            if key not in planned or actual in seen:
                raise ValueError(f'unknown or duplicate attempt {actual}')
            seen.add(actual)
            row = planned[key]
            schedule = a.manifest.parent / schedule_name(row['fault']) if man is not None else None
            result = dict(id=key, name=actual, attempt=n, owner=row['owner'], controller=row['controller'],
                          gain_set_id=row['gain_set_id'], task=row['task'], fault=row['fault'], seed=row['seed'],
                          session=session_ref(folder, run_dir), counted=False)
            try:
                if not one:
                    raise ValueError(f'{folder}: {len(records)} runs or no --boot record in the bench session '
                                     '(one --boot run each)')
                if summary is None:
                    raise ValueError(f'{folder}: no bench_summary.json (bench session stopped)')
                result.update(score_attempt(folder, sess, rec, summary.get(actual, {}), row, man, schedule))
            except INPUT_ERRORS as exc:
                if adhoc:
                    raise
                result.update(valid=False, verdict=INVALID, reason=str(exc))
            attempts[key].append(result)
            results.append(result)
    if adhoc and not results:
        raise ValueError(f'{name} absent from the session')
    summ = None if adhoc else summary_of(plan_list, attempts)
    a.out.mkdir(parents=True, exist_ok=True)
    p4.write_rows(a.out / 'p3_runs.csv', results, ('id', 'name', 'attempt', 'valid', 'counted', 'verdict', 'reason'))
    p4.write_json(a.out / 'p3_summary.json', dict(
        mode='adhoc' if adhoc else 'plan', d_m=o1_gate.D, summary=summ, runs=results if adhoc else None,
        manifest_sha256=None if adhoc else hashlib.sha256(a.manifest.read_bytes()).hexdigest(),
        runs_sha256=hashlib.sha256((a.out / 'p3_runs.csv').read_bytes()).hexdigest()))
    print(json.dumps(results[0] if adhoc else summ, ensure_ascii=False))
    return 3 if summ and summ['verdict'] == MISSING else 0


def session_ref(folder, run_dir):
    """S7P3-5, R3-1: a session of a planned run as a path relative to the run folder of the plan (<run>/ke_hoach,
    <run>/luot/<ID>), so a renamed run folder still pairs; absolute when outside it (ghep refuses those)."""
    full = folder.resolve()
    if run_dir is not None and full.is_relative_to(run_dir):
        return full.relative_to(run_dir).as_posix()
    return str(full)


def find_score_file(results_dir, sha):
    """S7P3-6, as rq3_log.h0_file: the file under results_dir (any name, up to 16 MiB) whose SHA-256 is the
    gate_json_sha256 of the row; score.json first."""
    first = results_dir / 'score.json'
    cands = [first] + sorted(p for p in results_dir.rglob('*') if p != first)
    for p in cands:
        if p.is_file() and p.stat().st_size <= 16 * 2 ** 20 and hashlib.sha256(p.read_bytes()).hexdigest() == sha:
            return p
    return None


def reference_config(results_dir, sc):
    """The run_config of a final HIL run: its frame log (score 'frame_log') and the bench args of that run, read only
    from the bench session layout of its results_dir (frames/<frame_log>, session.json with exactly one run of that
    name; S7P3-R2-1: no search, so a copy in a sub-folder is never taken). None when either is not there."""
    frames = results_dir / 'frames' / Path(sc.get('frame_log') or '-').name
    sess = results_dir / 'session.json'
    if not frames.is_file() or not sess.is_file():
        return None
    name = frames.name.removesuffix('_frames.npz')
    recs = [rec for rec in p4.read_json(sess).get('runs') or [] if rec.get('name') == name]
    if len(recs) != 1 or not recs[0].get('args'):
        return None
    args = recs[0]['args']
    with np.load(frames, allow_pickle=False) as z:
        fm, _, _, _ = c7.bench_frames(name, z)
    return run_config(fm, args)


def references(dataset, root, gain_ids):
    """{(gain_set_id, task): reference} (S7P3-3). The rows of a cell (stage final_hil, platform HIL) in log order, rows
    flagged RETRO_FLAG left out (rq3_log): the first run with outcome dat / khong_dat / chua_ket_luan fills the earliest
    item of the cell (s05_kiem_cuoi_plan: a run fills the earliest item not yet filled), the item of repetition 1; its
    noise seed must be 1 (KS3-6), else the cell has no reference. Three lost runs in a row before it: the cell stopped
    (S05 4.6)."""
    ds_dir = dataset.resolve().parent
    cells = {}
    with dataset.open(encoding='utf-8-sig', newline='') as f:
        for r in csv.DictReader(f):
            key = (r.get('gain_set_id'), r.get('trajectory'))
            if (r.get('stage') == 'final_hil' and r.get('platform') == 'HIL' and key[0] in gain_ids
                    and key[1] in TASKS and not r.get(RETRO_FLAG)):
                cells.setdefault(key, []).append(r)
    refs = {}
    for key, rows in cells.items():
        lost = 0
        for r in rows:
            if r.get('run_outcome') == 'hong_he_do':
                lost += 1
                if lost >= 3:
                    refs[key] = dict(status=MISSING, run_uid=r.get('run_uid'))
                    break
                continue
            if r.get('run_outcome') not in OUTCOMES:
                continue
            lost = 0
            d = resolve(r.get('results_dir') or '-', root, ds_dir, folder=True)
            path = find_score_file(d, r.get('gate_json_sha256') or '-') if d is not None else None
            if path is None:
                refs[key] = dict(status='không thấy file chấm (gate_json_sha256)', run_uid=r.get('run_uid'))
                break
            sc = json.loads(path.read_text(encoding='utf-8'))
            seed = (sc.get('imu_noise') or {}).get('seed')
            try:
                cfg = reference_config(d, sc)
            except Exception:                          # S7P3-R2-2, R3: any unreadable frame log (np.load may raise
                cfg = None                             # NotImplementedError on a damaged zip): not comparable
            refs[key] = dict(status='có' if seed == SEED else f'seed lượt mẫu lần lặp 1 là {seed}',
                             run_uid=r.get('run_uid'), outcome=r.get('run_outcome'), score_file=str(path),
                             completed=sc.get('completed'), e_perp_max_m=sc.get('e_perp_max'),
                             config_sha256=(hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest()
                                            if cfg is not None else None),
                             **{f'{c}_state': (sc['gate_v3'].get(c) or {}).get('state') for c in GATES},
                             **{f'{c}_q': (sc['gate_v3'].get(c) or {}).get('q') for c in GATES})
            break
    return refs


def ghep(a):
    """P3 section 3 (S7P3-5): one row per planned ID; the scoring folder must be the score output of this plan."""
    plan_list, man = load_plan(a)
    summ = p4.read_json(a.cham / 'p3_summary.json')
    runs_path = a.cham / 'p3_runs.csv'
    if (summ.get('mode') != 'plan' or summ.get('manifest_sha256') != hashlib.sha256(a.manifest.read_bytes()).hexdigest()
            or summ.get('runs_sha256') != hashlib.sha256(runs_path.read_bytes()).hexdigest()):
        raise ValueError(f'{a.cham}: not the score output of this plan manifest (p3_summary.json SHA-256)')
    with runs_path.open(encoding='utf-8-sig', newline='') as f:
        counted = {r['id']: r for r in csv.DictReader(f) if r['counted'] == 'True'}
    away = [r['id'] for r in counted.values() if Path(r['session']).is_absolute()]    # S7P3-5, R3-1: session_ref
    if away:
        raise ValueError(f'{len(away)} scored sessions outside the run folder of the plan (e.g. {away[0]})')
    root = a.root or a.dataset.resolve().parents[2]
    refs = references(a.dataset, root, {g['gain_set_id'] for g in man['gains'].values()})
    cols = ('verdict', 'completed', 'e_perp_max_m', *(f'{c}_state' for c in GATES), *(f'{c}_q' for c in GATES),
            'trang_thai_dau', 'progress_cmd_danh_dinh', 'wz_cmd_fault_rad_s', 'wz_cmd_min_rad_s', 'wz_cmd_max_rad_s')
    rows = []
    for p in plan_list:
        r = counted.get(p['id'])
        ref = refs.get((p['gain_set_id'], p['task'])) or dict(status=NO_REF)
        row = dict(owner=p['owner'], gain_set_id=p['gain_set_id'], task=p['task'], fault=p['fault'], seed=p['seed'],
                   id=p['id'], p3=MISSING if r is None else 'có', **{f'p3_{c}': (r or {}).get(c, '') for c in cols},
                   ref=ref['status'], ref_run_uid=ref.get('run_uid', ''), ref_outcome=ref.get('outcome', ''),
                   ref_completed=ref.get('completed', ''), ref_e_perp_max_m=ref.get('e_perp_max_m', ''),
                   **{f'ref_{c}_state': ref.get(f'{c}_state', '') for c in GATES},
                   **{f'ref_{c}_q': ref.get(f'{c}_q', '') for c in GATES})
        row['cung_cau_hinh'] = (None if r is None or ref['status'] != 'có'
                                else ref.get('config_sha256') is not None
                                and ref['config_sha256'] == r.get('config_sha256'))
        row['so_sanh'] = 'được' if row['cung_cau_hinh'] else 'không'
        rows.append(row)
    a.out.mkdir(parents=True, exist_ok=True)
    p4.write_rows(a.out / 'p3_ghep.csv', rows)
    n_ok = sum(r['so_sanh'] == 'được' for r in rows)
    p4.write_json(a.out / 'p3_ghep.json', dict(n_planned=len(rows), n_comparable=n_ok,
                                               refs={f'{k[0]}|{k[1]}': v for k, v in sorted(refs.items())}))
    print(f'{len(rows)} ô P3, {n_ok} so được với lượt kiểm cuối HIL cùng cấu hình')
    return 0 if n_ok == len(rows) else 3


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='command', required=True)
    pp = sub.add_parser('plan')
    pp.add_argument('--kiem-cuoi', required=True, type=Path, help='run folder of the final HIL session plan')
    for opt in ('esp32-sha', 'h7-sha', 'pi-sha'):
        pp.add_argument('--' + opt, required=True)
    pp.add_argument('--root', type=Path, default=Path.cwd(), help='thesis repo (gain_file paths start at 05_DATA)')
    pp.add_argument('--dataset', type=Path, default=None,
                    help='m7 log (default <root>/05_DATA/M7_dataset/m7_tuning_log.csv); its folder is tried first '
                         'for relative gain_file paths (rq3_log.read_gain)')
    pp.add_argument('--liam-da-quyet', action='append', metavar='OWNER=LAN:LY_DO',
                    help='the Liam reason of the final HIL session for a B set from S04 (bench X5V3-3)')
    ps = sub.add_parser('score')
    ps.add_argument('--plan', type=Path)
    ps.add_argument('--manifest', type=Path)
    ps.add_argument('--session', required=True, type=Path, action='append')
    ps.add_argument('--adhoc', metavar='NAME=O1-Fxx:FAULT')
    pg = sub.add_parser('ghep')
    pg.add_argument('--cham', required=True, type=Path, help='score output folder (p3_runs.csv, p3_summary.json)')
    pg.add_argument('--plan', required=True, type=Path)
    pg.add_argument('--manifest', required=True, type=Path)
    pg.add_argument('--dataset', type=Path, default=Path('05_DATA/M7_dataset/m7_tuning_log.csv'))
    pg.add_argument('--root', type=Path, help='thesis repo (default: three levels above --dataset)')
    for parser in (pp, ps, pg):
        parser.add_argument('--out', required=True, type=Path)
    try:
        a = p.parse_args(argv)
        code = {'plan': plan, 'score': score, 'ghep': ghep}[a.command](a)
    except SystemExit as exc:
        if exc.code == 0:
            return 0
        if isinstance(exc.code, str):
            print(exc.code, file=sys.stderr)
        code = 2
    except INPUT_ERRORS as exc:
        print(str(exc), file=sys.stderr)
        code = 2
    print(f'#ket_qua,ma={code}' + {0: '', 2: ',ly_do=loi_dau_vao', 3: ',ly_do=thieu_luot_hay_tham_chieu'}[code])
    return code


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')
    raise SystemExit(main())
