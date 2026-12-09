"""S07 v4 §0, P4, C2. Offline planner and scorer for A-W1 on the HIL bench.

Sources checked at hil 5ccbd4a and AGV f8bd538 (paths starting with src/).
H7: stm32h7/Core/Inc/pwm_capture.h:41 and Core/Src/pwm_capture.c:138
configure 50 ms without edges. Core/Src/pwm_edges.c:181-185 then reads
HIGH as 1, LOW as 0. Core/Src/pwm_capture.c:340-343 subtracts [w] from
[w+4]. Core/Src/main.c:678-691 returns these net duties on MISO.
Core/Inc/ibus_gen.h:41-46,127 and Core/Src/ibus_gen.c:59-61,85-89,125-140:
32 bytes, 7 ms period, three agreeing applied frames, in-flight TX finishes.
Core/Src/usart.c:42-46 sets UART4 to 115200 8N1 (320 bit times = 2.778 ms).
Core/Src/main.c:634-641,786,329 counts and prints ibusoff on gate closure.
tools/hil_bench_session.py:241-266 derives the per-run offon_rise.

AGV src/ibus/ibus.c:96-104,151-159,174-179 and src/ibus/ibus_age.h:13-19:
20 ms without a byte or >50 ms since parsing the last checksum-valid frame.
src/main.c:387,417,437-451,641-653,699 checks has_rc/SWA each nominal 10 ms tick,
disables the motor, stops all wheels and emits an idle row every ten ticks. src/motor/motor.c:64-79,
139-152,163-167 sets both comparators to PWM_RESOLUTION for motor_set(i, 0).
Both pins settle to the same level, hence net duty zero after capture timeout.
src/main.c:631-638 refuses setting gains while enabled.

rpi5/hil_node.py:69-77,495-501: nominal N+2 return at 1 kHz. H7
Core/Src/spi1_handler.c:151-164,173-175 encodes net duties at 0..7,
copies replied-to MOSI bytes 40..47 and signs the reply with CRC.
rpi5/protocol.py:234-240,309-320,322-336 decodes the ID, duties and CRC.
Thus L_ret <= 50 + 2 ms in the P4 estimate. UART RX, parser scheduling and
overwritten H7 frames are outside that estimate.

Plan prints bench arguments only. Use the printed --pi-dir and put ibus_loss.csv
there. Keep each run's Pi step CSV and .json in session/steps/ (as in FAULT_C7).
Use --boot and the frozen gain options per run. score --adhoc NAME=nen|bom
reads an archived run without a plan or a cell verdict. Rejected RS-4 fits
with a finite bracket give descriptive estimates only in this mode.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re
import shlex
import sys
from zipfile import BadZipFile

import numpy as np

import fault_c7_table as c7
import fault_check
import fault_schedule
import fault_tasks
import gain_line_check as glc
import hil_bench_session as bench
import hil_edge_map
from hil_node import HILConfig
import protocol as P
import run_hil
import s06_z8_check


START, END = 3000, 7000
PWM_TIMEOUT_MS = 50
FILTER_FRAMES, RETURN_FRAMES = 3, 2
MAX_FRAME_AGE_MS = 50
FRAME_BYTES, BAUD = 32, 115200
T_FRAME_MS = FRAME_BYTES * 10 * 1000 / BAUD
FIXED_MS = FILTER_FRAMES + T_FRAME_MS + MAX_FRAME_AGE_MS + PWM_TIMEOUT_MS + RETURN_FRAMES
SCHEDULE = (fault_schedule.MAGIC + '\n' + ','.join(fault_schedule.COLUMNS) +
            f'\nIBUS-LOSS,ibus_loss,ibus,{START},{END},\n')
SHORT = 'không đủ quan sát'
NO_ZERO = 'không về 0 trong cửa sổ'
WITHIN, OVER = 'trong cận ước', 'vượt cận ước'
INVALID, MISSING, UNCERTAIN = 'hỏng do hệ đo', 'không thu đủ lượt', 'chưa kết luận'
CONTROLLERS = ('PID', 'LADRC')
CAMPAIGN_ESP32 = 'f8bd538'
CAMPAIGN_ENV = ('esp32-s3-devkitc-1', 'ladrc')
CASES = ('nen', 'ibus_loss')
PI_DIR = '~/s07_p4'


def prereq():
    return dict(pwm_timeout_ms=PWM_TIMEOUT_MS, duty_held_high=1, duty_held_low=0,
                duty_net='duty[w+4] - duty[w]', filter_frames=FILTER_FRAMES,
                frame_bytes=FRAME_BYTES, baud=BAUD, uart='8N1', frame_ms=T_FRAME_MS,
                frame_period_ms=7, byte_timeout_ms=20, parsed_frame_age_ms=MAX_FRAME_AGE_MS,
                log_motor_on_hz=100, log_motor_off_hz=10, reply_frames=RETURN_FRAMES,
                L_ret_est_ms=PWM_TIMEOUT_MS + RETURN_FRAMES, L_max_fixed_ms=FIXED_MS,
                sources=__doc__.split('Plan prints')[0].strip())


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def write_json(path, content):
    path.write_text(json.dumps(content, indent=2, ensure_ascii=False, allow_nan=False) + '\n',
                    encoding='utf-8')


def write_rows(path, rows, columns=()):
    keys = dict.fromkeys([*columns, *(k for row in rows for k in row)])
    with path.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def frozen_sets(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    by_label = {r['campaign']: r for r in rows}
    if len(by_label) != len(rows):
        raise ValueError('duplicate campaign in freeze')
    family = 'B' if all('B-' + c in by_label for c in CONTROLLERS) else 'A'
    sets = {}
    for c in CONTROLLERS:
        label = f'{family}-{c}'
        row = by_label[label]
        # Thesis freeze paths start at the directory containing 05_DATA.
        rel = Path(row['gain_file'])
        parent = next((p.parent for p in path.resolve().parents if p.name.upper() == '05_DATA'),
                      path.parent) if rel.parts[:1] == ('05_DATA',) else path.parent
        source = (parent / rel).resolve()
        raw = source.read_bytes()
        want = glc.parse_gain_file(raw, str(source))
        if want['ctrl'] != {'PID': 'PID', 'LADRC': 'ADRC'}[c]:
            raise ValueError(f'{label}: gain file ctrl={want["ctrl"]}')
        digest = hashlib.sha256(raw).hexdigest()
        if digest != row['gain_sha256']:
            raise ValueError(f'{label}: wrong gain SHA-256 in {path}')
        sets[c] = dict(label=label, gain_set_id=row['gain_set_id'], gain_file=str(source),
                       sha256=digest, content=json.loads(raw))
    return sets


def run_args(name, case, seed):
    args = f'--test A-W1 --seed {seed} --imu-noise 20 --ground traction --mu 0.436 --swa arm'
    if case == 'ibus_loss':
        args += f' --faults {PI_DIR}/ibus_loss.csv'
    return args + f' --step-log {PI_DIR}/{name}_steps.csv'


def plan_rows(man):
    rows = []
    for c in CONTROLLERS:
        g = man['gains'][c]
        for j in range(5):
            for case in CASES:
                name = f'P4-HIL-CD-{g["label"]}-A-W1-{case}-{j}'
                rows.append(dict(id=name, controller=c, case=case, repeat=j, seed=j, mu=man['mu'],
                                 esp32_sha=man['esp32_sha'], env=man['env'][c], h7_sha=man['h7_sha'],
                                 pi_sha=man['pi_sha'],
                                 gain_set_id=g['gain_set_id'], gain_sha256=g['sha256'],
                                 schedule_sha256=man['schedule_sha256'] if case == 'ibus_loss' else '',
                                 args=run_args(name, case, j)))
    return rows


def plan(a):
    gains = frozen_sets(a.freeze)
    for sha in (a.esp32_sha, a.h7_sha, a.pi_sha):
        if not re.fullmatch(r'[0-9a-fA-F]{7,40}', sha):
            raise ValueError(f'expected Git SHA, got {sha!r}')
    # S7C2-4: P4 runs the campaign binary f8bd538 with the campaign env of each controller (luật chung 3)
    if not a.esp32_sha.lower().startswith(CAMPAIGN_ESP32) or (a.env_pid, a.env_ladrc) != CAMPAIGN_ENV:
        raise ValueError(f'P4 needs ESP32 {CAMPAIGN_ESP32} env {CAMPAIGN_ENV}, got {a.esp32_sha} '
                         f'{(a.env_pid, a.env_ladrc)}')
    a.out.mkdir(parents=True, exist_ok=True)
    schedule = a.out / 'ibus_loss.csv'
    schedule.write_bytes(SCHEDULE.encode())
    # Exercise the finite-run/schedule path of the actual command. These two
    # configuration functions run before any bench process or device is opened.
    opts = argparse.Namespace(**c7.run_options(run_args('p4', 'ibus_loss', 0) +
                                               ' --finite-run --frame-log p4_frames.npz'))
    opts.faults = str(schedule)
    lifecycle, _ = run_hil._finite_run_config(opts, fault_tasks.make_spec(opts.test))
    sched = run_hil.load_faults(opts, 0, HILConfig(lifecycle=lifecycle, swa_mode=opts.swa), False)
    man = dict(part='P4', esp32_sha=a.esp32_sha, h7_sha=a.h7_sha, pi_sha=a.pi_sha, dirty=0,
               env=dict(PID=a.env_pid, LADRC=a.env_ladrc), gains=gains, seeds=list(range(5)),
               mu=0.436, schedule_sha256=sched.sha256, prereq=prereq())
    rows = plan_rows(man)
    write_rows(a.out / 'p4_plan.csv', rows)
    write_json(a.out / 'p4_manifest.json', man)
    for r in rows:
        print(f'--run "{r["id"]}={r["args"]}"')
    for c in CONTROLLERS:
        g = gains[c]
        src = g['content'].get('s04_run')
        source_arg = f'--gain-s04-run "{src}"' if src else f'--gain-nguon-tay "{g["gain_set_id"]}"'
        print(f'# {c}  --boot --pi-dir {PI_DIR} --expect-esp32 {a.esp32_sha} --expect-h7 {a.h7_sha} '
              f'--gain-query --gain-file "{g["gain_file"]}" {source_arg}')
    return 0


def replies(miso, rid):
    """Return receiving indices and decoded duties. Rejected replies never advance the accepted cursor."""
    steps, duties, ages = [], [], []
    last = -1
    max_seen = None
    for k, frame in enumerate(miso):
        if P.miso_check(frame) != P.MISO_OK:
            continue
        run_id, seq = P.miso_id(frame)
        if run_id != rid:
            continue
        age = k - seq
        max_seen = max(max_seen, age) if max_seen is not None else age
        if not 0 <= age <= RETURN_FRAMES or seq <= last:
            continue
        last = seq
        steps.append(k)
        duties.append(P.decode_torques(frame))
        ages.append(age)
    return np.array(steps, dtype=int), np.array(duties).reshape(-1, 4), max(ages, default=None), max_seen


def max_gap(send, start_ns, end_ns, indices):
    times = np.r_[start_ns, send[indices], end_ns]
    return float(np.diff(times).max() / 1e6)


def electrical(mosi, miso, send, run, stop, case):
    start, end = run + START, run + END
    if not 0 <= run < start < end < stop < len(send):
        raise ValueError('frame log does not cover the P4 window inside RUN')
    if (send.dtype.kind not in 'iu' or send.shape != (len(mosi),) or np.any(send[1:] <= send[:-1])
            or miso.shape != mosi.shape or miso.dtype != np.uint8):
        raise ValueError('invalid MISO frame array or t_send_ns')
    flags = mosi[:, P.OFS_FAULT]
    bit = np.flatnonzero(flags & P.CMD_IBUS_OFF)
    bit_ok = not len(bit) if case == 'nen' else np.array_equal(bit, np.arange(start, end))
    t0 = int(bit[0]) if len(bit) else None
    if t0 is not None:
        if not run <= t0 < end:
            raise ValueError(f'first MOSI iBUS bit at step {t0} outside measurement interval')
        start = t0
    steps, duty, age, seen = replies(miso, P.miso_id(mosi[0])[0])
    pre_ns = send[start] - 100_000_000
    pre = (send[steps] >= pre_ns) & (steps < start)
    win = (steps >= start) & (steps < end)
    kw, zero = steps[win], (duty[win] == 0).all(axis=1)
    gap = max_gap(send, send[start], send[end], kw)
    # First observation of the final all-zero suffix (an intermediate zero is insufficient).
    candidate = None
    gap_after = None
    before = None          # S7C2-1: last valid reply with a non-zero duty before the final zero run
    if len(zero) and zero[-1]:
        nz = np.flatnonzero(~zero)
        i = int(nz[-1]+1) if len(nz) else 0
        candidate = int(kw[i])
        gap_after = max_gap(send, send[candidate], send[end], kw[i:])
        before = int(kw[i-1]) if i > 0 else start
    sufficient = (gap_after if gap_after is not None else gap) <= PWM_TIMEOUT_MS
    t1 = candidate if sufficient and t0 is not None else None
    # The first four MOSI int16 are signed wheel speeds. All eight bytes zero
    # is exactly the observable zero, at the resolution of the plant wire format.
    wheel_zero = np.flatnonzero(~mosi[start:, :8].any(axis=1))
    plant = start + int(wheel_zero[0]) if len(wheel_zero) else None
    return dict(bit_window_ok=bit_ok, t0_step=t0, t0_send_ns=int(send[t0]) if t0 is not None else None,
                candidate_zero_step=candidate, t1_step=t1, t1_send_ns=int(send[t1]) if t1 is not None else None,
                L_ms=float((send[t1]-send[t0])/1e6) if t1 is not None else None,
                L_lo_ms=float((send[before]-send[t0])/1e6) if t1 is not None else None,
                initial_duty_ok=bool(pre.any() and np.all(duty[pre] != 0)
                                     and max_gap(send, pre_ns, send[start], steps[pre]) <= PWM_TIMEOUT_MS),
                initial_valid_replies=int(pre.sum()), window_replies=len(kw),
                max_valid_age_frames=age, max_seen_age_frames=seen, window_gap_ms=gap,
                gap_after_t1_ms=gap_after if t0 is not None else None, sufficient=sufficient,
                baseline_zero_seen=bool(zero.any()) if case == 'nen' else None,
                plant_zero_step=plant, plant_zero_send_ns=int(send[plant]) if plant is not None else None,
                plant_zero_in_window=(plant < end) if plant is not None else None)


def map_s07(frames, esp_path, first_active_period):
    """S07 luật chung 8: the RS-4 interval is the clock error band (it widens L_max_lo/hi and the 1 s window of
    delta_tick). hil_edge_map.BRACKET_MAX_STEPS is an O1 validity cap (Liam 13/11); A-W1 starts with 2 s of wz 0,
    a looser PWM-side fit. When the first fit is refused for its width only, fit again with the cap lifted, so
    every other RS-4 check (PWM cross-check, both lag bounds) still applies (S7C2-3, CODE_S07 06/12).
    Count side only (Liam 07/12 at CODE_S07 local_5a03546d, box "P4 RS-4": "Dùng phía số đếm"): in an iBUS-loss run
    the motors stop about 3.05 s after RUN, so the PWM side of the first active period fits only its 1 s window and
    RS-4 refuses with 'PWM side: 1 distinct window(s) (need 2)' (8 of 10 bench runs of 07/12). For that reason only,
    the count-side bracket is the clock band, provided the one PWM window left passes the two time-direction checks
    of hil_edge_map.map_edge (a duty cannot precede its write; lag <= PWM_LAG_MAX_STEPS); s07_count_only is written."""
    edge = hil_edge_map.map_run(frames, esp_path, first_active_period=first_active_period)
    edge['s07_usable'], edge['s07_over_cap'], edge['s07_count_only'] = bool(edge['ok']), False, False
    if not edge['ok'] and str(edge.get('reason') or '').startswith('bracket '):
        cap = hil_edge_map.BRACKET_MAX_STEPS
        hil_edge_map.BRACKET_MAX_STEPS = float('inf')
        try:
            wide = hil_edge_map.map_run(frames, esp_path, first_active_period=first_active_period)
        finally:
            hil_edge_map.BRACKET_MAX_STEPS = cap
        if wide['ok']:
            edge = dict(wide, ok=False, reason=edge['reason'], s07_usable=True, s07_over_cap=True,
                        s07_count_only=False)
        elif count_only(wide, first_active_period):
            edge = dict(wide, ok=False, reason=edge['reason'] + '; cap lifted: ' + str(wide['reason']),
                        s07_usable=True, s07_over_cap=True, s07_count_only=True)
        else:
            edge['reason'] += '; cap lifted: ' + str(wide['reason'])
    elif count_only(edge, first_active_period):
        edge.update(s07_usable=True, s07_count_only=True)
    return edge


ONE_WINDOW = 'PWM cross-check failed: PWM side: 1 distinct window(s) (need 2)'


def count_only(edge, first_active_period):
    """map_s07 docstring: the refusal is the missing PWM window only, and the one window left agrees in time."""
    if not first_active_period or edge.get('ok') or edge.get('reason') != ONE_WINDOW or 'edge_step' not in edge:
        return False
    fits = list(((edge.get('pwm_side') or {}).get('fits') or {}).values())
    if len(fits) != 1:
        return False
    w = fits[0]
    return (edge['early_step'] <= w['a_hi'] + hil_edge_map.PWM_SLACK_STEPS
            and w['a_lo'] - edge['late_step'] <= hil_edge_map.PWM_LAG_MAX_STEPS)


def rs4_usable(edge):
    return bool(edge.get('s07_usable', edge['ok']))


def esp_metrics(esp, edge, start, end, mosi, descriptive):
    ts, motor = esp['timestamp_us'], esp['motor_on']
    if (not len(ts) or not np.all(np.isfinite(ts)) or np.any(np.diff(ts) <= 0)
            or not np.isin(motor, (0, 1)).all()):
        raise ValueError('invalid timestamp_us / motor_on')
    out = dict(map_ok=edge['ok'], map_wide_used=not edge['ok'] and rs4_usable(edge), map_count_only=bool(edge.get('s07_count_only')),
               map_reason=edge['reason'], map_u_ms=None, initial_motor_ok=None,
               delta_tick_ms=None, L_max_ms=None, motor_off_lo_us=None, motor_off_hi_us=None,
               motor_reenabled=None, motor_back_us=None, esp_coverage=False)
    if 'edge_step' not in edge or not (rs4_usable(edge) or descriptive):
        return out
    period = edge['period_s'] * 1e6
    t = edge['edge_timestamp_us'] + (start-edge['edge_step']) * period
    end_us = t + (end-start)*period
    swa_off = np.flatnonzero((mosi[start:, P.OFS_FAULT] & P.CMD_SWA_ON) == 0)
    swa_end = start + int(swa_off[0]) if len(swa_off) else len(mosi)
    swa_end_us = t + (swa_end-start)*period
    u = edge['u_t_s'] * 1e6
    pre = (t-u-100_000 <= ts) & (ts < t+u)       # S7C2-2: union of the possible windows
    # Consecutive log rows, both with motors on. Filtering on motor first could bridge an off interval.
    tick = np.diff(ts) / 1000
    pairs = (motor[:-1] == 1) & (motor[1:] == 1)

    def delta(at):
        d = tick[pairs & (ts[:-1] >= at-1e6) & (ts[1:] < at)]
        return float(d.max()) if len(d) else None

    dt = delta(t)
    # A moving 1 s window changes its pairs only as one endpoint passes a log row.
    changes = np.r_[ts[1:], ts[:-1]+1e6]
    limits = np.unique(np.r_[t-u, changes[(changes > t-u) & (changes < t+u)], t+u])
    values = [delta(x) for x in np.r_[limits, (limits[1:]+limits[:-1])/2]]
    covered = ts[0] <= t-u-1e6 and ts[-1] >= end_us+u and None not in values
    out.update(map_u_ms=u/1000, map_edge_step=edge['edge_step'], map_edge_us=edge['edge_timestamp_us'],
               window_start_esp_us=t, window_start_lo_us=t-u, window_start_hi_us=t+u,
               initial_motor_ok=bool(pre.any() and np.all(motor[pre] == 1)),
               esp_coverage=bool(covered), delta_tick_ms=dt, L_max_ms=FIXED_MS+dt if dt is not None else None,
               L_max_lo_ms=FIXED_MS+min(values) if covered else None,
               L_max_hi_ms=FIXED_MS+max(values) if covered else None)
    for last, off, back in c7.motor_stop_rows(motor == 1, esp['log_seq']):
        if ts[off] < t or ts[last] >= end_us or motor[off] != 0:
            continue
        if out['motor_off_lo_us'] is None:
            out.update(motor_off_lo_us=int(ts[last]), motor_off_hi_us=int(ts[off]))
        if back is not None and end_us <= ts[back] < swa_end_us:
            out.update(motor_back_us=int(ts[back]), motor_reenabled=True)
            break
        if swa_end > end and ts[-1] >= swa_end_us:
            out['motor_reenabled'] = False
    return out


def measure(mosi, miso, send, run, stop, esp, edge, case, descriptive=False):
    r = electrical(mosi, miso, send, run, stop, case)
    start = r['t0_step'] if r['t0_step'] is not None else run+START
    r.update(esp_metrics(esp, edge, start, run+END, mosi, descriptive))
    r['initial_ok'] = (r['initial_duty_ok'] and r['initial_motor_ok'])
    why = []
    if not r['bit_window_ok']:
        why.append('bit iBUS trong MOSI khác lịch')
    if not r['initial_ok']:
        why.append('điều kiện đầu PWM/motor_on')
    if not rs4_usable(edge):
        why.append('RS-4: ' + edge['reason'])
    if not r['esp_coverage']:
        why.append('log ESP32 không phủ cửa sổ')
    if why:
        verdict = INVALID
    elif not r['sufficient']:
        why.append(SHORT)
        verdict = SHORT
    elif case == 'nen':
        verdict = 'bốn duty có về 0' if r['baseline_zero_seen'] else NO_ZERO
    elif r['L_ms'] is None:
        verdict = NO_ZERO
    elif r['L_ms'] <= r['L_max_lo_ms']:
        verdict = WITHIN
    elif r['L_lo_ms'] > r['L_max_hi_ms']:
        verdict = OVER
    else:
        verdict = UNCERTAIN
    return dict(r, verdict=verdict, valid=not why, reason='; '.join(why))


def h7_evidence(folder, session, rec, summary):
    """Keep the actual counter lines when available, using the same PC window as the bench summary."""
    h7 = dict(summary.get('h7') or {})
    files = list(folder.glob('h7_*.txt'))
    samples = []
    if len(files) == 1 and 'started' in session and 't0' in rec and 't1' in rec:
        lines, _, fmt = s06_z8_check.read_h7_lines(files[0])
        lo, hi = s06_z8_check.session_window(session, rec, fmt)
        window = [(t / 1e6, line) for t, line in lines if lo <= t <= hi + 1e6]
        if window:
            h7 = bench.h7_window(window)
            samples = [f'{t:.3f} {line}' for t, line in window if 'ibusoff=' in line]
    return h7, ' | '.join(samples)


def check_args(args, expected):
    # run_hil supplies the effective option values. Run-specific files may be relocated on the Pi.
    seen, want = c7.run_options(args), c7.run_options(expected)
    for key in want:
        a, b = seen[key], want[key]
        if key in ('faults', 'step_log', 'frame_log'):
            a, b = Path(a or '').name, Path(b or '').name
        if a != b:
            raise ValueError(f'run_hil --{key}: {a!r} (plan {b!r})')


def check_manifest(session, rec, row, man, fm, esp, esp_path, steps_path):
    c, name, j = row['controller'], rec['name'], row['seed']
    expected = run_args(name, row['case'], j)
    check_args(rec['args'], expected)
    argv = fault_check.step_log_argv(str(steps_path))
    if not isinstance(argv, list) or not argv:
        raise ValueError('no run_hil argv in step log JSON')
    check_args(shlex.join(argv[1:]), expected + f' --finite-run --frame-log {name}_frames.npz')
    git = session.get('pi_git') or []
    if not git or not git[-1].lower().startswith(man['pi_sha'].lower()):
        raise ValueError(f'Pi SHA: {git}')
    events = Path(str(esp_path) + '.events.txt')
    fw = bench.fw_lines(events.read_text(encoding='utf-8').splitlines())
    for label, actual in [('ESP32', fw), ('H7', rec.get('h7_fw') or session.get('h7_fw'))]:
        why = bench.fw_problem(actual, man[label.lower() + '_sha'])
        if why:
            raise ValueError(f'{label}: {why}')
    if fw[0]['env'] != man['env'][c]:
        raise ValueError(f'ESP32 env {fw[0]["env"]}, expected {man["env"][c]}')
    imu = fm.get('imu_noise') or {}
    if (fm.get('swa_mode') != 'arm' or fm.get('imu_source') != 'plant' or imu.get('rate_hz') != 20
            or imu.get('seed') != j or (fm.get('enc_ripple') or {}).get('seed') != j):
        raise ValueError('frame manifest: SWA, IMU or replay seed differs from plan')
    g, first, _ = c7.read_gain(events, restarts=row['case'] == 'ibus_loss')
    frozen = man['gains'][c]
    want = glc.parse_gain_file(json.dumps(frozen['content']).encode(), frozen['gain_set_id'])
    why = glc.gain_mismatch(g, want)
    if why:
        raise ValueError('#gain: ' + ', '.join(why))
    # #gain first_seq is latched when the motor turns on (possibly in ARM).
    # A positive applied_n already at that row proves application before run_active:
    # firmware refuses a set with motor enabled, including on the enable tick.
    on = np.flatnonzero(esp['motor_on'] == 1)
    active = hil_edge_map.rising_edges(esp['run_active'])
    if (not len(on) or not len(active) or on[0] == 0 or on[0] > active[0]
            or first != esp['log_seq'][on[0]] or int(g['applied_n']) <= 0):
        raise ValueError('#gain: application before run_active not shown')
    return dict(gain_first_seq=first, gain_applied_n=int(g['applied_n']),
                first_active_seq=int(esp['log_seq'][active[0]]), esp32_fw=fw[0]['sha'],
                h7_fw=(rec.get('h7_fw') or session['h7_fw'])[0]['sha'], pi_sha=git[-1])


def check_esp_span(esp, events, start_us, end_us):
    """A firmware footer consumes three log_seq numbers. Other missing rows leave a hole."""
    ts, seq = esp['timestamp_us'], esp['log_seq']
    lo = max(0, ts.searchsorted(start_us, side='right') - 1)
    hi = min(len(ts)-1, ts.searchsorted(end_us))
    jumps = lo + np.flatnonzero(np.diff(seq[lo:hi+1]) != 1)
    if len(jumps):
        ends = c7.read_run_ends(events)
        for i in jumps:
            a, b = seq[i:i+2]
            if not (b == a+4 and esp['motor_on'][i] == 1 and ends.get(a)
                    and all(a < s <= a+3 for s in ends[a])):
                raise ValueError(f'ESP32 log_seq gap {a:g} -> {b:g}')


def score_attempt(folder, session, rec, summary, row, manifest, schedule):
    name = rec['name']
    frames = folder/'frames'/f'{name}_frames.npz'
    esp_path = folder/'pi'/f'{name}.csv'
    steps = folder/'steps'/f'{name}_steps.csv'
    esp, _ = c7.read_esp(esp_path)
    with np.load(frames, allow_pickle=False) as z:
        fm, phases, mosi, _ = c7.bench_frames(name, z)
        miso, send = z['miso'], z['t_send_ns']
    if fm['step_first'] != 0 or fm.get('run_id') != P.miso_id(mosi[0])[0]:
        raise ValueError('frame ID differs from manifest or step_first != 0')
    faults = fm.get('faults')
    if manifest is None:
        actual = (faults or {}).get('rows', [])
        expected = fault_schedule.rows_as_json(fault_schedule.parse(SCHEDULE)) if row['case'] == 'ibus_loss' else []
        if actual != expected or bool(faults) != bool(expected):
            raise ValueError(f'{name}: fault manifest differs from --adhoc case')
    edge = map_s07(str(frames), str(esp_path), row['case'] == 'ibus_loss')
    r = measure(mosi, miso, send, phases['RUN'], phases['STOPPING'], esp, edge, row['case'],
                descriptive=manifest is None)
    h7, lines = h7_evidence(folder, session, rec, summary)
    r.update(ibusoff_rise=h7.get('offon_rise'), ibusoff_lines=lines, frame_run_id=fm['run_id'])
    r.update(bench_clean=summary.get('clean'), bench_why='; '.join(summary.get('why', [])))
    issues = [r['reason']] if r['reason'] else []
    fail = fault_check.run_end_problem(fm, len(mosi))
    if fail:
        issues.append(fail)
    _, crc, empty = fault_check.miso_counts(miso)
    if crc or empty:
        issues.append(f'L50 CRC={crc} empty={empty}')
    counts = summary.get('frames') or {}
    if counts.get('miso_crc_bad') or counts.get('empty_in_run'):
        issues.append(f'L50 bench_summary: {counts}')
    if h7.get('stuck_rise') or (manifest is not None and h7.get('stuck_rise') is None):
        issues.append(f'H7 SPIfix stuck rise={h7.get("stuck_rise")}')
    if manifest is not None and row['case'] == 'ibus_loss' and not lines:
        # S7C2-11: P4 section 2 needs the ibusoff line of the H7 log of this run, not only bench_summary
        issues.append('không có dòng ibusoff trong log H7 thô của lượt (chỉ có bench_summary)')
    try:
        c7.check_h7_ibus(dict(name=name, faults=faults), h7)
        if bool(faults) != (row['case'] == 'ibus_loss'):
            raise ValueError('fault manifest differs from selected case')
        if manifest is not None:
            if rec.get('ssh_exit') != 0:
                raise ValueError(f'bench exit {rec.get("ssh_exit")}')
            r.update(check_manifest(session, rec, row, manifest, fm, esp, esp_path, steps))
            if faults:
                fc = fault_check.check(str(frames), str(schedule), str(steps))
                r['fault_check_ok'] = fc['ok']
                if not fc['ok']:
                    raise ValueError(f'fault_check: {fc.get("error") or fc.get("fails")}')
        if r['esp_coverage']:
            t, u = r['window_start_esp_us'], 1000*r['map_u_ms']
            check_esp_span(esp, str(esp_path)+'.events.txt', t-1e6-u, t+(END-START)*1000+u)
    except INPUT_ERRORS as exc:
        issues.append(str(exc))
    if issues:
        r.update(valid=False, reason='; '.join(issues))
        if r['verdict'] != SHORT:
            r['verdict'] = INVALID
    return r


INPUT_ERRORS = (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError, EOFError,
                BadZipFile, csv.Error, c7.TableError)


def load_plan(a):
    man = read_json(a.manifest)
    schedule = a.manifest.parent/'ibus_loss.csv'
    digest = fault_schedule.file_sha256(schedule.read_bytes())
    if (man['part'] != 'P4' or man['schedule_sha256'] != digest
            or digest != fault_schedule.file_sha256(SCHEDULE.encode()) or man['mu'] != 0.436
            or man['dirty'] != 0 or man['seeds'] != list(range(5))):
        raise ValueError('plan manifest or ibus_loss.csv differs from P4')
    rows = plan_rows(man)
    with a.plan.open(encoding='utf-8-sig', newline='') as f:
        if list(csv.DictReader(f)) != [{k: str(v) for k, v in r.items()} for r in rows]:
            raise ValueError('p4_plan.csv differs from the expected manifest')
    return rows, man, schedule


def cell_results(plan, attempts):
    cells = []
    for c in CONTROLLERS:
        for case in CASES:
            group = [r for r in plan if r['controller'] == c and r['case'] == case]
            accepted = []
            missing = []
            for row in group:
                tries = sorted(attempts[row['id']], key=lambda r: r['attempt'])
                used = False
                for j, r in enumerate(tries, 1):
                    r['counted'] = not used and r['valid'] and j == r['attempt']
                    if r['counted']:
                        accepted.append(r)
                        used = True
                if not used:
                    missing.append(row['id'])
            counts = {s: sum(r['verdict'] == s for r in accepted) for s in
                      (WITHIN, OVER, NO_ZERO, UNCERTAIN, 'bốn duty có về 0')}
            if missing:
                verdict = MISSING
            elif case == 'nen':
                verdict = 'bốn duty có về 0' if counts['bốn duty có về 0'] else NO_ZERO
            else:
                verdict = next(s for s in (OVER, NO_ZERO, UNCERTAIN, WITHIN) if counts[s])
            ls = [r['L_ms'] for r in accepted if r['L_ms'] is not None]
            cells.append(dict(controller=c, case=case, n_valid=len(accepted), required=5, verdict=verdict,
                              missing_ids=' '.join(missing), L_min_ms=min(ls, default=None),
                              L_max_observed_ms=max(ls, default=None), **counts))
    return cells


def by_name(records):
    result = {r['name']: r for r in records}
    if len(result) != len(records):
        raise ValueError('duplicate run name in session or bench summary')
    return result


def score(a):
    adhoc = a.adhoc is not None
    if adhoc:
        name, sep, case = a.adhoc.partition('=')
        if (not sep or not re.fullmatch(r'[A-Za-z0-9_-]+', name) or case not in ('nen', 'bom')
                or a.plan or a.manifest or len(a.session) != 1):
            raise ValueError('--adhoc NAME=nen|bom needs one session')
        plan = [dict(id=name, case='nen' if case == 'nen' else 'ibus_loss')]
        man = schedule = None
    else:
        if not a.plan or not a.manifest:
            raise ValueError('score needs --plan and --manifest or --adhoc')
        plan, man, schedule = load_plan(a)
    planned = {r['id']: r for r in plan}
    attempts = {name: [] for name in planned}
    results, seen = [], set()
    for folder in a.session:
        if adhoc and not (folder/'session.json').exists():
            sess = dict(runs=[dict(name=name)])
        else:
            sess = read_json(folder/'session.json')
        records = by_name(sess['runs'])
        if adhoc and name not in records:
            raise ValueError(f'{name} absent from {folder}/session.json')
        path = folder/'bench_summary.json'
        summary = by_name(read_json(path)) if path.exists() or not adhoc else {}
        for actual, rec in records.items():
            if adhoc and actual != name:
                continue
            match = re.fullmatch(r'(.+)_r([23])', actual) if not adhoc else None
            key, n = (match[1], int(match[2])) if match else (actual, 1)
            if key not in planned or actual in seen:
                raise ValueError(f'unknown or duplicate attempt {actual}')
            seen.add(actual)
            row = planned[key]
            result = dict(id=key, name=actual, attempt=n, case=row['case'], controller=row.get('controller'),
                          seed=row.get('seed'), session=str(folder), counted=False)
            try:
                result.update(score_attempt(folder, sess, rec, summary.get(actual, {}), row, man, schedule))
            except INPUT_ERRORS as exc:
                if adhoc:
                    raise
                result.update(valid=False, verdict=INVALID, reason=str(exc))
            attempts[key].append(result)
            results.append(result)
    cells = [] if adhoc else cell_results(plan, attempts)
    a.out.mkdir(parents=True, exist_ok=True)
    write_rows(a.out/'p4_runs.csv', results, ('id', 'name', 'attempt', 'valid', 'verdict', 'reason'))
    write_rows(a.out/'p4_cells.csv', cells, ('controller', 'case', 'n_valid', 'required', 'verdict'))
    write_json(a.out/'p4_summary.json', dict(mode='adhoc' if adhoc else 'plan', prereq=prereq(),
               attempts=len(results), cells=cells, measurements=results if adhoc else None))
    if adhoc:
        print(json.dumps(results[0], ensure_ascii=False))
    return 3 if any(c['verdict'] == MISSING for c in cells) else 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='command', required=True)
    pp = sub.add_parser('plan')
    pp.add_argument('--freeze', required=True, type=Path)
    for opt in ('esp32-sha', 'h7-sha', 'pi-sha'):
        pp.add_argument('--'+opt, required=True)
    pp.add_argument('--env-pid', default='esp32-s3-devkitc-1')
    pp.add_argument('--env-ladrc', default='ladrc')
    ps = sub.add_parser('score')
    ps.add_argument('--plan', type=Path)
    ps.add_argument('--manifest', type=Path)
    ps.add_argument('--session', required=True, type=Path, action='append')
    ps.add_argument('--adhoc', metavar='NAME=nen|bom')
    for parser in (pp, ps):
        parser.add_argument('--out', required=True, type=Path)
    try:
        a = p.parse_args(argv)
        code = plan(a) if a.command == 'plan' else score(a)
    except SystemExit as exc:
        if exc.code == 0:
            return 0
        if isinstance(exc.code, str):
            print(exc.code, file=sys.stderr)
        code = 2
    except INPUT_ERRORS as exc:
        print(str(exc), file=sys.stderr)
        code = 2
    print(f'#ket_qua,ma={code}' + {0:'', 2:',ly_do=loi_dau_vao', 3:',ly_do=khong_thu_du_luot'}[code])
    return code


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')
    raise SystemExit(main())
