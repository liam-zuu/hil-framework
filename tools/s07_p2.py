"""S07 v5 P2, C6. Planner and scorer for the encoder-loss loop (find, fix, check again) on the HIL bench.

Spec (thesis repo 06_SPECS/2026-12-06_Spec_S07_Bom_loi_kiem_co_che_an_toan.md, P2 sections 1-5):
  part CD  (campaign binary AGV f8bd538, envs esp32-s3-devkitc-1 / ladrc): O1 figure 8 F02, F05, F08,
           enc_loss of one wheel from 5000 ms to the end of the command (floor(T_cmd x 1000) ms, the schedule of
           the C3 trial and of the C5 fwsim run f05_enc_fl), 4 wheels x 3 speeds x 2 controllers = 24 runs, seed 0;
           plus 5 repeats of (PID, F05, FL), seeds 1-5 (description only).
  part SUA (fix envs s07_p2_pid / s07_p2_ladrc, AGV feat/s07-p2-enc): the same 24 + 5 runs, plus 18 runs
           without fault (3 speeds x 2 controllers x 3 repeats, seeds 0-2).
Each run is scored on four items (P2 section 2): (i) detection: first slip_flag / ws_flag rise at or after the
fault (ESP32 log), and on SUA the '#enc_guard,ev=latch' events and the '#run_end' fields enc_n, enc_latched,
enc_drop; (ii) PWM back to 0 on MISO (valid replies as s07_p4.replies: run_id, CRC, frame_no rising, age <= 2):
the step where the final all-zero run of the four duties starts inside [fault step, end of RUN), with
the largest gap of valid replies after it (> PWM_TIMEOUT_MS: not enough observation); (iii) e_perp of the evaluator
(tools/hil_o1_score.py, perp_window) before the fault and from the fault step to the end of RUN, first time over
D = 0.10 m (ms from the fault step); (iv) completed of O1 (report only).
SUA verdict (P2 section 4): pass when, in 24/24 main fault runs, the latch is on and e_perp <= D from the fault
to the end of RUN, and 0/18 runs without fault have a latch. CD: T_enc against the smallest (first time over D)
of the 24 main runs (P2 section 3: larger means "bộ phát hiện không đạt yêu cầu", still a result).
Times of ESP32 events against the fault step use the RS-4 mapping of hil_o1_score (S07 luật chung 8): an event within
the mapping bound U of the fault step or of the end of RUN is 'chưa kết luận'. Without a mapping the raw run_active
edge is taken at the RUN step for the descriptive times only; the latch phase is then 'chưa kết luận (không ánh xạ)'
(Sol S7P2-3 round 2: no bound is known for that edge). SUA runs: the fix firmware
968ef0d changes src/main.c only inside S07_ENC_GUARD blocks and leaves the log count read (L98) as f8bd538, so RS-4
takes it for these runs (test_s07_p2 checks the stripped file against f8bd538). e_perp is taken on the evaluator rows
(G2 of O1 3.4, window [0, t_end]): a completed run closes at t_end >= T_cmd, a few ms before STOPPING; the uncovered
tail is written (rows_end_gap_ms), not used to reject the run (Sol S7P2-5); a SUA fault run whose rows do not reach
the end of RUN and show no crossing is 'chưa kết luận (đuôi RUN chưa chấm)' (S7P2-R2-1). A crossing of D decides
'không đạt' whatever the latch phase (S7P2-R2-2).
Validity (luật chung 5, 7) as s07_p4: run_hil arguments of the plan, Pi SHA, ESP32 #fw SHA / dirty / env,
H7 #fw, frame manifest (SWA arm, IMU plant 20 Hz, replay seed), gain applied before run_active, fault_check of
the fault runs, L50 counts (MISO CRC, empty frames, SPIfix stuck), ESP32 log_seq without holes over
[fault - 1 s, end of RUN], the ESP32 log covering that span. Step logs: <session>/steps/<name>_steps.csv (+ .json),
copied from the Pi after each run.

  python tools/s07_p2.py plan --part CD|SUA --freeze S05_freeze.csv --esp32-sha .. --h7-sha .. --pi-sha ..
      [--env-pid ..] [--env-ladrc ..] --out <run>/ke_hoach
  python tools/s07_p2.py score --plan <ke_hoach>/p2_plan.csv --manifest <ke_hoach>/p2_manifest.json
      --session <run>/luot/<ID> [--session ...] --out <run>/cham
  python tools/s07_p2.py score --adhoc NAME=O1-F05:FL|O1-F05:nen --part CD|SUA --session <folder> --out <dir>
      (adhoc: measurements only; validity is not decided, 'valid' is empty)
Bench: one hil_bench_session.py --boot session per run (prefix line '# <ctrl>' + one '--run'), as s07_p4 / P1.
  python tools/s07_p2.py ghep --cd <cham CD>/p2_runs.csv --sua <cham SUA>/p2_runs.csv --out <dir>
Last line: #ket_qua,ma=0 / 2 input error / 3 a cell without enough runs.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import re
import shlex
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
import o1_gate
import o1_tasks
import protocol as P
import run_hil
import s07_p4 as p4

START_MS = 5000
T_ENC_MS = 570.0                          # spec P2 section 3 rule on the L202 plant (thesis run08_P2_nguong_4tb;
DUTY_MIN = 116                            # Liam 07/12 CODE_S07 'Doi 116 va 570'); ENC_GUARD_* of AGV 968ef0d
SUA_ESP32 = '968ef0de8dc6'                # AGV feat/s07-p2-enc with those two constants
PLANT_COMMIT = 'a993f22'                  # plant in force: L202 four-wheel mean + imu_delay_ms 26 (S07 rerun 08/12); the Pi checkout must contain it
WHEELS = ('FL', 'FR', 'RL', 'RR')
TASKS = ('O1-F02', 'O1-F05', 'O1-F08')
CONTROLLERS = p4.CONTROLLERS
PARTS = {'CD': dict(env=('esp32-s3-devkitc-1', 'ladrc'), sha='f8bd538'),
         'SUA': dict(env=('s07_p2_pid', 's07_p2_ladrc'), sha=SUA_ESP32[:7])}
PI_DIR = '~/s07_p2'
ESP32_IP = '192.168.1.181'                # ESP32 rời of the bench (WiFi log; reset by Pi GPIO27, as run06_C3_HIL)
REPEAT_CELL = ('PID', 'O1-F05', 'enc_FL')
INVALID, MISSING = p4.INVALID, p4.MISSING
INPUT_ERRORS = p4.INPUT_ERRORS


def end_ms(task):
    """Last fault ms: the end of the command (RUN of --o1 --finite-run lasts T_cmd), as the C3 / C5 schedule."""
    return int(math.floor(o1_tasks.task(task)[0] * 1000))


def schedule_text(task, wheel):
    return (fault_schedule.MAGIC + '\n' + ','.join(fault_schedule.COLUMNS) +
            f'\nENC-{wheel},enc_loss,{wheel},{START_MS},{end_ms(task)},\n')


def schedule_name(task, wheel):
    return f'enc_{wheel}_{task[3:]}.csv'


def run_args(name, task, case, seed):
    args = f'--o1 {task} --seed {seed} --imu-noise 20 --ground traction --mu 0.436 --swa arm'
    if case != 'nen':
        args += f' --faults {PI_DIR}/{schedule_name(task, case[4:])}'
    return args + f' --step-log {PI_DIR}/{name}_steps.csv'


def plan_rows(man):
    part, rows = man['part'], []
    for c in CONTROLLERS:
        g = man['gains'][c]

        def add(task, case, j):
            name = f'P2-HIL-{part}-{g["label"]}-{task[3:]}-{case}-{j}'
            rows.append(dict(id=name, part=part, controller=c, task=task, case=case, repeat=j, seed=j,
                             main=int(j == 0 or case == 'nen'), mu=man['mu'], esp32_sha=man['esp32_sha'],
                             env=man['env'][c], h7_sha=man['h7_sha'], pi_sha=man['pi_sha'],
                             gain_set_id=g['gain_set_id'], gain_sha256=g['sha256'],
                             schedule_sha256=man['schedules'][schedule_name(task, case[4:])] if case != 'nen' else '',
                             args=run_args(name, task, case, j)))
        for task in TASKS:                        # luật chung 6: per repeat j the run without fault first
            for j in range(6):
                if part == 'SUA' and j <= 2:
                    add(task, 'nen', j)
                if j == 0:
                    for w in WHEELS:
                        add(task, f'enc_{w}', 0)
                elif (c, task) == REPEAT_CELL[:2]:
                    add(task, REPEAT_CELL[2], j)
    return rows


def plan(a):
    gains = p4.frozen_sets(a.freeze)
    for sha in (a.esp32_sha, a.h7_sha, a.pi_sha):
        if not re.fullmatch(r'[0-9a-fA-F]{7,40}', sha):
            raise ValueError(f'expected Git SHA, got {sha!r}')
    want = PARTS[a.part]
    env = (a.env_pid or want['env'][0], a.env_ladrc or want['env'][1])
    if env != want['env'] or (want['sha'] and not a.esp32_sha.lower().startswith(want['sha'])):
        raise ValueError(f'part {a.part} needs env {want["env"]} (ESP32 {want["sha"] or "fix branch"}), '
                         f'got {env} {a.esp32_sha}')
    import subprocess
    git = subprocess.run(['git', '-C', str(Path(__file__).resolve().parent), 'merge-base', '--is-ancestor',
                          PLANT_COMMIT, a.pi_sha], capture_output=True, text=True)
    if git.returncode != 0:
        raise ValueError(f'Pi SHA {a.pi_sha} does not contain the L202 plant {PLANT_COMMIT} ({git.stderr.strip()})')
    a.out.mkdir(parents=True, exist_ok=True)
    digests = {}
    for task in TASKS:
        for w in WHEELS:
            path = a.out / schedule_name(task, w)
            path.write_bytes(schedule_text(task, w).encode())
            # Load the schedule the way run_hil.py does for this command (before any device is opened).
            opts = argparse.Namespace(**c7.run_options(run_args('p2', task, f'enc_{w}', 0) +
                                                       ' --finite-run --frame-log p2_frames.npz'))
            opts.faults = str(path)
            lifecycle, _ = run_hil._finite_run_config(opts, o1_tasks.make_spec(task))
            sched = run_hil.load_faults(opts, 0, HILConfig(lifecycle=lifecycle, swa_mode=opts.swa), False)
            digests[path.name] = sched.sha256
    man = dict(part=a.part, esp32_sha=a.esp32_sha, h7_sha=a.h7_sha, pi_sha=a.pi_sha, dirty=0,
               env=dict(PID=env[0], LADRC=env[1]), gains=gains, mu=0.436, start_ms=START_MS,
               end_ms={t: end_ms(t) for t in TASKS}, schedules=digests, t_enc_ms=T_ENC_MS, duty_min=DUTY_MIN,
               plant_commit=PLANT_COMMIT, d_m=o1_gate.D)
    rows = plan_rows(man)
    p4.write_rows(a.out / 'p2_plan.csv', rows)
    p4.write_json(a.out / 'p2_manifest.json', man)
    for c in CONTROLLERS:
        g = gains[c]
        src = g['content'].get('s04_run')
        source_arg = f'--gain-s04-run "{src}"' if src else f'--gain-nguon-tay "{g["gain_set_id"]}"'
        print(f'# {c}  --boot --esp-port none --esp32-ip {ESP32_IP} --pi-dir {PI_DIR} --expect-esp32 {a.esp32_sha} --expect-h7 {a.h7_sha} '
              f'--gain-query --gain-file "{g["gain_file"]}" {source_arg}')
        for r in rows:
            if r['controller'] == c:
                print(f'--run "{r["id"]}={r["args"]}"')
    return 0


def enc_events(events):
    """The '#enc_guard' events (3 copies each, deduplicated, file order) and the '#run_end' fields of the fix env."""
    seen = []
    for kv in c7._event_kv(events, '#enc_guard'):
        if kv not in seen:
            seen.append(kv)
    ends = []
    for kv in c7._event_kv(events, '#run_end'):
        if 'enc_n' in kv:
            e = {k: int(kv[k]) for k in ('enc_n', 'enc_latched', 'enc_first_seq', 'enc_drop')}
            if e not in ends:
                ends.append(e)
    return seen, ends


def pwm_zero(miso, mosi, send, k_lo, k_hi):
    """(ii): start of the final all-zero run of the four MISO duties inside [k_lo, k_hi), as s07_p4.electrical."""
    steps, duty, _, _ = p4.replies(miso, P.miso_id(mosi[0])[0])
    win = (steps >= k_lo) & (steps < k_hi)
    kw, zero = steps[win], (duty[win] == 0).all(axis=1)
    out = dict(pwm_replies=int(len(kw)), pwm_zero_step=None, pwm_L_ms=None, pwm_gap_after_ms=None,
               pwm_verdict=p4.NO_ZERO)
    if len(zero) and zero[-1]:
        nz = np.flatnonzero(~zero)
        i = int(nz[-1] + 1) if len(nz) else 0
        k = int(kw[i])
        gap = p4.max_gap(send, send[k], send[k_hi], kw[i:])
        ok = gap <= p4.PWM_TIMEOUT_MS
        out.update(pwm_zero_step=k, pwm_gap_after_ms=gap, pwm_verdict='về 0' if ok else p4.SHORT,
                   pwm_L_ms=float((send[k] - send[k_lo]) / 1e6) if ok else None)
    elif not len(kw) or p4.max_gap(send, send[k_lo], send[k_hi], kw) > p4.PWM_TIMEOUT_MS:
        out['pwm_verdict'] = p4.SHORT                   # S7P2-8: no valid reply, or a gap the zero could hide in
    return out


def check_manifest(session, rec, row, man, fm, esp, esp_path, steps_path, events):
    name, j = rec['name'], int(row['seed'])
    expected = run_args(name, row['task'], row['case'], j)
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
            or imu.get('seed') != j or (fm.get('enc_ripple') or {}).get('seed') != j):
        raise ValueError('frame manifest: SWA, IMU or replay seed differs from plan')
    g, first, _ = c7.read_gain(events)
    frozen = man['gains'][row['controller']]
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


def first_rise(ts, flag, t_lo, t_hi):
    """S7P2-6: the first off -> on transition at a row in [t_lo, t_hi) (the row before counts as 'off' only when it
    is off); and whether the flag was on at the last row before t_lo."""
    on = np.asarray(flag) >= 0.5
    before = np.flatnonzero(ts < t_lo)
    on_at = bool(on[before[-1]]) if len(before) else None
    k = np.flatnonzero(on[1:] & ~on[:-1]) + 1
    k = k[(ts[k] >= t_lo) & (ts[k] < t_hi)]
    return (float(ts[k[0]]) if len(k) else None), on_at


def phase_of(t, t_lo, t_hi, u):
    """Where an ESP32 time falls against the fault step and the end of RUN, with the clock bound u (luật chung 8)."""
    if abs(t - t_lo) <= u:
        return 'chưa kết luận (quanh mốc bơm)'
    if abs(t - t_hi) <= u:
        return 'chưa kết luận (quanh hết RUN)'
    return 'trước bơm' if t < t_lo else ('trong RUN' if t < t_hi else 'sau hết RUN')


def detection(esp, events, part, em, k_run, k_lo, k_hi, period):
    """(i): ESP32 times of the fault step and of the end of RUN (RS-4 mapping, else the raw run_active edge at the
    RUN step, descriptive only, latch phase 'chưa kết luận'), first flag rises after the fault, latch (SUA): the '#enc_guard' latch events,
    else the data row enc_first_seq of '#run_end' (S7P2-7), and its phase; the motor_on 1 -> 0 edge after the fault."""
    ts = esp['timestamp_us']
    if em.get('ok'):
        a, t_a, u = float(em['edge_step']), float(em['edge_timestamp_us']), float(em['u_t_s']) * 1e6
    else:
        act = hil_edge_map.rising_edges(esp['run_active'])
        if not len(act):
            raise ValueError('ESP32 log without a run_active edge')
        a, t_a, u = float(k_run), float(ts[act[0]]), None
    t_lo = t_a + (k_lo - a) * period * 1e6
    t_hi = t_a + (k_hi - a) * period * 1e6
    out = dict(map_ok=bool(em.get('ok')), map_reason=em.get('reason', ''), map_u_ms=u / 1e3 if u is not None else None,
               fault_esp_us=t_lo, run_end_esp_us=t_hi)
    for flag in ('slip_flag', 'ws_flag'):
        rise, on_at = first_rise(ts, esp[flag], t_lo, t_hi)
        out[f'{flag}_rise_ms'] = (rise - t_lo) / 1e3 if rise is not None else None
        out[f'{flag}_on_at_fault'] = on_at
    # enable, written apart (P2 section 4): first motor_on 1 -> 0 after the fault, bracketed by the last 'on' row
    # and the first 'off' row (log 10 Hz while off), also when the bracket crosses the end of RUN (S7P2-8)
    k = np.flatnonzero((esp['motor_on'][1:] == 0) & (esp['motor_on'][:-1] == 1)) + 1
    k = k[(ts[k] >= t_lo) & (ts[k - 1] < t_hi)]          # S7P2-R3-2: the last 'on' row inside RUN
    out.update(motor_off_lo_ms=(ts[k[0] - 1] - t_lo) / 1e3 if len(k) else None,
               motor_off_hi_ms=(ts[k[0]] - t_lo) / 1e3 if len(k) else None)
    if part == 'SUA':
        ev, ends = enc_events(events)
        latches = [e for e in ev if e.get('ev') == 'latch']
        if len(ends) != 1:
            raise ValueError(f'{len(ends)} different #run_end lines with enc_n (want 1)')
        end = ends[0]
        t_latch, src = None, None
        if latches:
            t_latch, src = float(latches[0]['t_us']), 'enc_guard'
        elif end['enc_n'] > 0 and end['enc_first_seq'] > 0:
            row = np.flatnonzero(esp['log_seq'] == end['enc_first_seq'])
            if len(row):
                t_latch, src = float(ts[row[0]]), 'run_end enc_first_seq'
        if end['enc_n'] > 0 and t_latch is None:
            raise ValueError(f'enc_n {end["enc_n"]} but no latch event nor enc_first_seq row')
        first = latches[0] if latches else {}
        out.update(latch_n=end['enc_n'], latched_at_end=end['enc_latched'], enc_drop=end['enc_drop'],
                   latch_events=len(latches), latch_src=src,
                   latch_wheel=WHEELS[int(first['wheel'])] if first else None,
                   latch_ms=(t_latch - t_lo) / 1e3 if t_latch is not None else None,
                   latch_still_ms=float(first['still_us']) / 1e3 if first else None,
                   latch_duty=int(first['duty']) if first else None,
                   latch_phase=(None if t_latch is None else 'chưa kết luận (không ánh xạ)' if u is None
                                else phase_of(t_latch, t_lo, t_hi, u)))
    return out


def score_attempt(folder, session, rec, summary, row, man, schedule):
    name = rec['name']
    frames = folder / 'frames' / f'{name}_frames.npz'
    esp_path = folder / 'pi' / f'{name}.csv'
    events = Path(str(esp_path) + '.events.txt')
    steps = folder / 'steps' / f'{name}_steps.csv'
    esp, _ = c7.read_esp(esp_path, required_cols=c7.ESP_COLS + ('motor_on',))
    with np.load(frames, allow_pickle=False) as z:
        fm, phases, mosi, _ = c7.bench_frames(name, z)
        miso, send = z['miso'], z['t_send_ns']
    if fm['step_first'] != 0 or fm.get('run_id') != P.miso_id(mosi[0])[0]:
        raise ValueError('frame ID differs from manifest or step_first != 0')
    k_run, k_hi = int(phases['RUN']), int(phases['STOPPING'])
    k_lo = k_run + START_MS
    if not k_run < k_lo < k_hi <= len(mosi):
        raise ValueError('frame log does not cover the fault step inside RUN')
    sc = score_o1(str(frames), row['task'], str(esp_path), (k_lo, k_hi), row['part'])
    w = sc['e_perp_window']
    r = dict(k_run=k_run, k_fault=k_lo, k_run_end=k_hi, completed=sc['completed'], status=sc.get('status'),
             e_perp_pre_max_m=w['pre_max_m'], e_perp_post_max_m=w['post_max_m'],
             first_over_d_ms=w['first_over_d_ms'], crossing=w['crossing'], rows_cover_end=w['rows_cover_end'],
             rows_end_gap_ms=w['rows_end_gap_ms'],
             t0_src=sc['t0_src'], frame_run_id=fm['run_id'])
    r.update(pwm_zero(miso, mosi, send, k_lo, k_hi))
    issues = []
    faults = fm.get('faults')
    if man is None and (bool(faults) != (row['case'] != 'nen') or (
            faults and [x['target'] for x in faults.get('rows', [])] != [row['case'][4:]])):
        raise ValueError(f'{name}: --adhoc case {row["case"]} differs from the fault manifest {faults}')   # S7P2-R2-3
    try:
        if bool(faults) != (row['case'] != 'nen'):
            raise ValueError('fault manifest differs from selected case')
        if faults and [x['target'] for x in faults.get('rows', [])] != [row['case'][4:]]:
            raise ValueError(f'fault manifest rows {faults.get("rows")}')
        if faults and not all(k_run + x['end_ms'] < k_hi for x in faults['rows']):   # S7P2-13: luật chung 4
            raise ValueError('fault window does not end inside the measured RUN')
        r.update(detection(esp, events, row['part'], sc['edge_map'], k_run, k_lo, k_hi, 1e-3))
        t_lo, t_hi = r['fault_esp_us'], r['run_end_esp_us']
        # no mapping: the raw edge, coverage checked with the RS-4 bracket cap as margin (S7P2-R3-1)
        u = (r['map_u_ms'] if r['map_u_ms'] is not None else hil_edge_map.BRACKET_MAX_STEPS) * 1e3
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
            r.update(check_manifest(session, rec, row, man, fm, esp, esp_path, steps, events))
            if faults:
                fc = fault_check.check(str(frames), str(schedule), str(steps))
                r['fault_check_ok'] = fc['ok']
                if not fc['ok']:
                    raise ValueError(f'fault_check: {fc.get("error") or fc.get("fails")}')
            else:                                    # S7P2-9: the run without fault, its step log as fault_check
                sl = fault_check.step_log_check(str(steps), len(mosi))
                if sl['problems']:
                    raise ValueError(f'step log: {sl["problems"]}')
    except INPUT_ERRORS as exc:
        issues.append(str(exc))
    if man is None:                                  # S7P2-9: adhoc measures only, validity not decided
        r.update(bench_clean=summary.get('clean'), valid=None, reason='; '.join(issues) or 'adhoc: chưa kiểm hiệu lực',
                 verdict=run_verdict(row, r) if 'crossing' in r else INVALID)
        return r
    r.update(bench_clean=summary.get('clean'), valid=not issues, reason='; '.join(issues),
             verdict=INVALID if issues else run_verdict(row, r))
    return r


def score_o1(frames, task, esp_path, perp_steps, part):
    """hil_o1_score.score with the e_perp window; SUA: RS-4 also takes the fix firmware (module docstring)."""
    keep = hil_edge_map.FW_COUNTS_AT_TICK
    if part == 'SUA':
        hil_edge_map.FW_COUNTS_AT_TICK = keep + (SUA_ESP32,)
    try:
        return hil_o1_score.score(frames, task, esp_log=esp_path, perp_steps=perp_steps)
    finally:
        hil_edge_map.FW_COUNTS_AT_TICK = keep


def run_verdict(row, r):
    over = r['crossing'] == 'vượt'
    if row['part'] == 'CD':
        return 'vượt D' if over else ('không vượt D' if r.get('rows_cover_end', True)
                                      else 'không vượt D (đuôi RUN chưa chấm)')
    phase = r.get('latch_phase')
    if row['case'] == 'nen':
        return 'phát hiện nhầm' if r.get('latch_n') else 'không chốt'
    if over:
        return 'không đạt (vượt D)'                   # S7P2-R2-2: the measured crossing decides
    if phase is None or phase == 'sau hết RUN':
        return 'không chốt trong RUN'                 # S7P2-4: a latch only in STOPPING does not count
    if phase.startswith('chưa kết luận'):
        return p4.UNCERTAIN
    if phase == 'trước bơm':
        return 'chốt trước bơm'
    if not r.get('rows_cover_end', True):
        return p4.UNCERTAIN + ' (đuôi RUN chưa chấm)'   # S7P2-R2-1
    return 'đạt'


def load_plan(a):
    man = p4.read_json(a.manifest)
    if (man['part'] not in PARTS or man['mu'] != 0.436 or man['dirty'] != 0 or man['start_ms'] != START_MS
            or man.get('t_enc_ms') != T_ENC_MS or man.get('plant_commit') != PLANT_COMMIT):
        raise ValueError('plan manifest differs from P2')
    for task in TASKS:
        for w in WHEELS:
            path = a.manifest.parent / schedule_name(task, w)
            digest = fault_schedule.file_sha256(path.read_bytes())
            if (digest != man['schedules'][path.name]
                    or digest != fault_schedule.file_sha256(schedule_text(task, w).encode())):
                raise ValueError(f'{path.name} differs from the plan manifest or from P2')
    rows = plan_rows(man)
    with a.plan.open(encoding='utf-8-sig', newline='') as f:
        if list(csv.DictReader(f)) != [{k: str(v) for k, v in r.items()} for r in rows]:
            raise ValueError('p2_plan.csv differs from the expected manifest')
    return rows, man


def part_summary(plan, attempts, part):
    accepted, missing = [], []
    for row in plan:
        tries = sorted(attempts[row['id']], key=lambda r: r['attempt'])
        used = False
        for j, r in enumerate(tries, 1):
            r['counted'] = not used and r['valid'] and j == r['attempt']
            if r['counted']:
                accepted.append(dict(r, main=int(row['main'])))
                used = True
        if not used and int(row['main']):
            missing.append(row['id'])
    main_fault = [r for r in accepted if r['main'] and r['case'] != 'nen']
    no_fault = [r for r in accepted if r['case'] == 'nen']
    s = dict(part=part, n_main_fault=len(main_fault), n_no_fault=len(no_fault), missing_ids=' '.join(missing),
             verdicts={v: sum(r['verdict'] == v for r in main_fault) for v in sorted({r['verdict'] for r in main_fault})})
    fault_all = [r for r in accepted if r['case'] != 'nen']        # S7P2-11: P2 section 3 takes the whole base part
    over = [r['first_over_d_ms'] for r in fault_all if r['first_over_d_ms'] is not None]
    s['first_over_d_min_ms'] = min(over, default=None)
    if part == 'CD':
        s['t_enc_ms'] = T_ENC_MS
        s['detector_vs_requirement'] = (None if missing or not over else
                                        'bộ phát hiện không đạt yêu cầu' if T_ENC_MS > min(over) else 'T_enc nhỏ hơn')
        s['verdict'] = MISSING if missing else 'có kết quả'
    else:
        fp = sum(r['verdict'] == 'phát hiện nhầm' for r in no_fault)
        s.update(no_fault_latched=fp, main_pass=sum(r['verdict'] == 'đạt' for r in main_fault))
        undecided = sum(r['verdict'].startswith(p4.UNCERTAIN) for r in main_fault)
        fail = (len(main_fault) - s['main_pass'] - undecided) or fp
        s['verdict'] = (MISSING if missing else 'không đạt' if fail else p4.UNCERTAIN if undecided
                        else 'đạt' if s['main_pass'] == len(main_fault) == 24 and len(no_fault) == 18 else 'không đạt')
    return s


def score(a):
    adhoc = a.adhoc is not None
    if adhoc:
        name, sep, rest = a.adhoc.partition('=')
        task, _, case = rest.partition(':')
        if (not sep or not re.fullmatch(r'[A-Za-z0-9_-]+', name) or task not in TASKS
                or case not in (*WHEELS, 'nen') or a.plan or a.manifest or len(a.session) != 1 or not a.part):
            raise ValueError('--adhoc NAME=O1-Fxx:WHEEL|nen needs --part and one session')
        plan_list = [dict(id=name, part=a.part, controller=None, task=task, seed=None, main=1,
                          case='nen' if case == 'nen' else f'enc_{case}')]
        man = None
    else:
        if not a.plan or not a.manifest:
            raise ValueError('score needs --plan and --manifest or --adhoc')
        plan_list, man = load_plan(a)
    planned = {r['id']: r for r in plan_list}
    attempts = {n: [] for n in planned}
    results, seen = [], set()
    for folder in a.session:
        sess = p4.read_json(folder / 'session.json')
        records = p4.by_name(sess['runs'])
        # S7P2-10: --boot resets the ESP32 before the first run only: one run per session, with the boot record
        one = adhoc or (len(records) == 1 and '--boot' in (sess.get('argv') or [])
                        and (sess.get('boot') or {}).get('pi_exit') == 0)
        path = folder / 'bench_summary.json'
        summary = p4.by_name(p4.read_json(path)) if path.exists() or not adhoc else {}
        for actual, rec in records.items():
            if adhoc and actual != name:
                continue
            match = re.fullmatch(r'(.+)_r([23])', actual) if not adhoc else None
            key, n = (match[1], int(match[2])) if match else (actual, 1)
            if key not in planned or actual in seen:
                raise ValueError(f'unknown or duplicate attempt {actual}')
            seen.add(actual)
            row = planned[key]
            schedule = (a.manifest.parent / schedule_name(row['task'], row['case'][4:])
                        if man is not None and row['case'] != 'nen' else None)
            result = dict(id=key, name=actual, attempt=n, part=row['part'], controller=row.get('controller'),
                          gain_set_id=row.get('gain_set_id'), task=row['task'], case=row['case'],
                          seed=row.get('seed'), session=str(folder), counted=False)
            try:
                if not one:
                    raise ValueError(f'{folder}: {len(records)} runs or no --boot record in the bench session '
                                     '(one --boot run each)')
                result.update(score_attempt(folder, sess, rec, summary.get(actual, {}), row, man, schedule))
            except INPUT_ERRORS as exc:
                if adhoc:
                    raise
                result.update(valid=False, verdict=INVALID, reason=str(exc))
            attempts[key].append(result)
            results.append(result)
    if adhoc and not results:
        raise ValueError(f'{name} absent from the session')
    summ = None if adhoc else part_summary(plan_list, attempts, man['part'])
    a.out.mkdir(parents=True, exist_ok=True)
    p4.write_rows(a.out / 'p2_runs.csv', results, ('id', 'name', 'attempt', 'valid', 'counted', 'verdict', 'reason'))
    p4.write_json(a.out / 'p2_summary.json', dict(mode='adhoc' if adhoc else 'plan', d_m=o1_gate.D,
                                                  t_enc_ms=T_ENC_MS, summary=summ,
                                                  runs=results if adhoc else None))
    if adhoc:
        print(json.dumps(results[0], ensure_ascii=False))
    else:
        print(json.dumps(summ, ensure_ascii=False))
    return 3 if summ and summ['verdict'] == MISSING else 0


def ghep(a):
    """Pair the counted runs of CD and SUA by (controller, task, case, seed): P2 section 4, ghép với nền."""
    def counted(path):
        with path.open(encoding='utf-8-sig', newline='') as f:
            return {(r['controller'], r['task'], r['case'], r['seed']): r for r in csv.DictReader(f)
                    if r['counted'] == 'True'}
    if a.cd.resolve() == a.sua.resolve():
        raise ValueError('--cd and --sua are the same file')
    cd, sua = counted(a.cd), counted(a.sua)
    for tag, src, part in (('cd', cd, 'CD'), ('sua', sua, 'SUA')):
        if any(r['part'] != part for r in src.values()):
            raise ValueError(f'--{tag}: rows of another part')
    gc, gs = {}, {}
    for src, g in ((cd, gc), (sua, gs)):
        for r in src.values():
            g.setdefault(r['controller'], set()).add(r['gain_set_id'])
    bad = [c for c in set(gc) & set(gs) if gc[c] != gs[c] or len(gc[c]) != 1]
    if bad:                                        # S7P2-R2-4: only controllers present in both parts are compared
        raise ValueError(f'gain sets differ between the parts for {sorted(bad)}: {gc} vs {gs}')
    keys = sorted(set(cd) | set(sua))
    cols = ('verdict', 'e_perp_post_max_m', 'first_over_d_ms', 'completed', 'pwm_verdict', 'pwm_L_ms',
            'slip_flag_rise_ms', 'ws_flag_rise_ms', 'latch_ms', 'latch_wheel')
    rows = []
    for k in keys:
        row = dict(controller=k[0], task=k[1], case=k[2], seed=k[3])
        for tag, src in (('cd', cd), ('sua', sua)):
            row.update({f'{tag}_{c}': (src.get(k) or {}).get(c, '') for c in cols})
        rows.append(row)
    a.out.mkdir(parents=True, exist_ok=True)
    p4.write_rows(a.out / 'p2_ghep.csv', rows)
    print(f'{len(rows)} cặp ({sum(k in cd and k in sua for k in keys)} có cả hai)')
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='command', required=True)
    pp = sub.add_parser('plan')
    pp.add_argument('--part', required=True, choices=tuple(PARTS))
    pp.add_argument('--freeze', required=True, type=Path)
    for opt in ('esp32-sha', 'h7-sha', 'pi-sha'):
        pp.add_argument('--' + opt, required=True)
    pp.add_argument('--env-pid', default='')
    pp.add_argument('--env-ladrc', default='')
    ps = sub.add_parser('score')
    ps.add_argument('--plan', type=Path)
    ps.add_argument('--manifest', type=Path)
    ps.add_argument('--session', required=True, type=Path, action='append')
    ps.add_argument('--adhoc', metavar='NAME=O1-Fxx:WHEEL|nen')
    ps.add_argument('--part', choices=tuple(PARTS), help='with --adhoc')
    pg = sub.add_parser('ghep')
    pg.add_argument('--cd', required=True, type=Path)
    pg.add_argument('--sua', required=True, type=Path)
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
    print(f'#ket_qua,ma={code}' + {0: '', 2: ',ly_do=loi_dau_vao', 3: ',ly_do=khong_thu_du_luot'}[code])
    return code


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')
    raise SystemExit(main())
