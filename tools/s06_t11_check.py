#!/usr/bin/env python3
"""
s06_t11_check.py: S06 T11, the PC tool chain (claim C1; spec S06 v3.7 line 137, Y12, Z18).
CODE 04/12/2026 (local_6051a2db) gave CODE_PLANT_CHIEU this tool after Liam 04/12 ~04:10: "Mấy này HIL chạy
vài tiếng là xong mà, phải làm chứ"; guide 03_CODE/docs/2026-12-04_Huong_dan_buoi_ban_S06_day_du_v1.md section 4
(thesis repo). CODE decided Q8 (small GA = fwsim/s04_ga.py --tool-check, PID, fixed seed, locked before the run)
and Q9 (the ESP32 binary on the bench at run time).

Three commands, exit code 0 pass, 1 fail, 3 bad input / tool error (as the other S06 tools):

  dap-an  --out DIR [--speed X]
      (2) a log with a KNOWN ANSWER sent through the logger path itself: this script starts tools/agv_logger.py
      --strict on 127.0.0.1, plays the DUT lines over UDP at the DUT clock rate (--speed 1, real time), then
      runs the metric script twice on the logger output, untouched: the command line `python tools/s02_metrics.py
      DIR` (metrics.csv, %.6g) and score_run in process (full precision). The answer is computed here from the
      printed text of the lines with plain Python arithmetic (no s02_metrics code; the reference r(t) is the
      schedule table s02_ref.samples, indexed here with integer microseconds). The log has an IRREGULAR rhythm
      (periods 8-12 ms, generation pauses of 25 ms, a lost tick every 151, motor-off 10 Hz lines before and
      after, one duplicated datagram), so a metric divided by the tick count x 10 ms instead of the DUT time
      (pwm_tv), or by the sent instead of the kept lines, misses the answer: the script checks that the two
      denominators differ by more than 1 % on this log before it uses it. Output: DIR/known.csv (+ the logger
      files), runs.csv, known_plant_map.json (sender t = 0 of the HIL path), metrics.csv, answer.json,
      result.json.

  y12  --ga S04_RUN --ctrl PID --gain-file F --log pi/RUN.csv [--ack pi/RUN_gain_ack.txt] [--pi-log pi/RUN_pi.txt]
       [--agv REPO] --out DIR
      (1) controller and run configuration, GA (fwsim) against the firmware that ran on the HIL bench. GA side:
      <S04_RUN>/meta.yaml (fwsim_build: firmware commit of the DLL, dirty; imu; controllers.<ctrl>.plant_by_mu:
      ground_model) and the latest send_to_HIL row of selected.csv. HIL side: the '#fw' and '#gain' lines of the
      run's events file, the '#gain_ack' of the gain setting, the Pi log line 'ground_model = ..', the IMU columns
      of the log, and the build of the '#fw' commit read from the AGV repo with git (platformio.ini env flags, the
      control sources). kd, the integral / output limits, b0, out_limit, the heading and IMU fusion parameters are
      constants of the control sources the DLL compiles (fwsim/build_fwsim.py FW_SOURCES + the headers of its
      include folders), so they are compared as "the same source at both commits" (git diff empty) plus every
      -D macro of the env that names something in those files (IMU_REPORT_PERIOD_US: the IMU rate; CTRL_MODE:
      the boot controller, the running one is the '#gain' ctrl; any other: a mismatch). GA without IMU fails.
      Output DIR/y12.csv (muc, phia_ga, phia_hil, ket_qua khop / lech / thieu / bao, nguon), DIR/y12.json.

  chuoi --ga S04_RUN --ctrl PID --gain-file F --hil DIR --run NAME --metrics DIR --dap-an DIR --y12 DIR --out DIR
      the T11 chain: each stage's files are there, each meta.yaml records commit and inputs, the schema of each
      stage is the one locked in SCHEMA below (logger header and mode, frame log protocol, metrics columns
      version, selected.csv gain columns), the metric script ran on the HIL log byte for byte as the logger
      wrote it (sha256 against the logger summary), and the dap-an and y12 results passed. Output DIR/t11.json.

Limits (written in the outputs too): T11 is one functional run, not statistics; the GA side reads what the GA
recorded (a DLL rebuilt after the GA run is not detected here; fwsim_build.json is the GA's record); the Pi side
of ground_model is the run log line of rpi5/run_hil.py (one line per run). Quantities differ by design between
stages (GA: true plant velocity; HIL: encoder velocity) and are not compared (spec (4)); METRIC_TABLE below is the
definition table of spec (5).
"""
import argparse
import configparser
import csv
import hashlib
import json
import math
import os
import re
import socket
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import gain_line_check as glc  # noqa: E402
from agv_logger import COLUMNS, INT_RANGES  # noqa: E402

PASS, FAIL, BAD = 0, 1, 3
TEST = 'A-K1'                       # group A test of the known-answer log (9 s schedule, a step of vx)
T0_US = 7_000_003                   # DUT clock at the sender t = 0 of the known log
CELL_US = 20_000                    # s02_ref: r(t) = u[floor(t / 20 ms)]
R_WHEEL = 0.0485                    # kinematics.h, s02_ref.R_WHEEL
L_SUM = 0.24                        # LX + LY
PWM_MAX = 1000.0
TICK_US = 10_000
PAT_US = (10_000, 10_000, 9_000, 11_000, 10_000, 12_000, 8_000, 25_000, 10_000, 10_000, 9_500, 10_500)
LOST_EVERY = 151                    # one tick in 151 never sent (0.66 % < the 1 % of P2-5)
DUP_AT = 400                        # this sent line is sent twice (the logger marks the copy duplicate)
EDGE_GUARD_US = 50                  # no line this close to a window edge (1 s, T_cmd): no float-rounding question
DENOM_MIN_REL = 0.01                # the two pwm_tv denominators must differ by more than this on the log
REL_FULL = 1e-9                     # score_run in process: float rounding only
REL_CSV = 6e-6                      # metrics.csv %.6g: 6 significant digits
ABS_TOL = 1e-12
COMPARED = ('e_vx', 'e_vy', 'e_wz', 'rms_w_err', 'e_yaw_imu', 'pwm_tv', 'sat_pct', 'wz_src_enc_frac',
            'window_s', 'window_rows', 'missing_pct', 'gen_pause_n', 'missing_seq_pct')
WHEELS = ('fl', 'fr', 'rl', 'rr')

# (3) schema of each stage, locked here (spec S06 line 137 (3)); chuoi checks the files against it
SCHEMA = dict(
    logger=dict(columns=len(COLUMNS), header='match', mode='strict', status='closed'),
    frames=dict(proto='mosi_v4_miso_v6'),
    metrics=dict(version='s02_metrics_v3', columns=('run_id', 'platform', 'controller', 'test_id', 'status') +
                 COMPARED[:8]),
    selected=dict(gains={'PID': glc.NAMES['PID'], 'ADRC': glc.NAMES['ADRC']}, f32_suffix='_f32'),
    gain_file=dict(keys=('ctrl', 'id', 'gains')),
)

# (4), (5) quantity and metric definition of each stage (spec S06 line 137 (4), (5)); written by dap-an
METRIC_TABLE = [
    dict(khau='GA (fwsim, fwsim.metrics / s03_doe)', metric='tv_duty', dai_luong='duty of the plant input',
         tong_hay_tb='SUM over the 4 wheels of |d duty|', mau_so='simulation time t[-1] - t[0] of the window',
         cua_so='t >= t_from', nguon='fwsim/fwsim.py metrics()'),
    dict(khau='GA (fwsim)', metric='e_perp_max, rms_vx', dai_luong='TRUE plant velocity / pose',
         tong_hay_tb='max / RMS over samples', mau_so='number of simulation samples', cua_so='gate window',
         nguon='fwsim/o1_gate_eval.py, fwsim/fwsim.py'),
    dict(khau='HIL (tools/s02_metrics.py score_run)', metric='pwm_tv', dai_luong='pwm/1000 from the dpwm counters',
         tong_hay_tb='MEAN over the 4 wheels', mau_so='DUT time timestamp_us[i1] - timestamp_us[i0] (not ticks x 10 ms)',
         cua_so='motor-on lines with 1 s <= t <= T_cmd from the sender t = 0', nguon='s02_metrics.score_run'),
    dict(khau='HIL (s02_metrics)', metric='e_vx, e_vy, e_wz, rms_w_err, e_yaw_imu',
         dai_luong='ENCODER velocity (wz_meas: source the controller chose; gz_fused for e_yaw_imu)',
         tong_hay_tb='RMS over window lines; rms_w_err mean over wheels', mau_so='number of KEPT window lines',
         cua_so='as pwm_tv', nguon='s02_metrics.score_run'),
    dict(khau='HIL (s02_metrics)', metric='sat_pct', dai_luong='sat counters', tong_hay_tb='MEAN over the 4 wheels',
         mau_so='controller ticks tick[i1] - tick[i0]', cua_so='as pwm_tv', nguon='s02_metrics.score_run'),
    dict(khau='HIL (s02_metrics)', metric='missing_pct, gen_pause_n', dai_luong='motor-on tick stream',
         tong_hay_tb='-', mau_so='tick span last - first + 1', cua_so='whole log', nguon='s02_metrics.tick_loss'),
]


class InputError(Exception):
    pass


# ── known-answer log (2) ────────────────────────────────────────────────────────────────────────────────────────

def _schedule():
    import s02_ref
    return [tuple(float(x) for x in row) for row in s02_ref.samples(TEST)], float(s02_ref.t_cmd(TEST))


def _ref(u, d_us):
    """r at DUT time d_us from t = 0: u[floor(d / 20 ms)] inside the schedule, 0 outside (integer arithmetic)."""
    if d_us < 0:
        return (0.0, 0.0, 0.0)
    k = d_us // CELL_US
    return u[k] if k < len(u) else (0.0, 0.0, 0.0)


def _ik(vx, vy, wz):
    k = 1.0 / R_WHEEL
    return (k * (vx - vy - L_SUM * wz), k * (vx + vy + L_SUM * wz),
            k * (vx + vy - L_SUM * wz), k * (vx - vy + L_SUM * wz))


def _f(x):
    return f'{x:.6f}'


def _line(vals):
    """One 86-column DUT line from {column: value}; ints as ints, floats %.6f, missing columns 0."""
    out = []
    for c in COLUMNS:
        v = vals.get(c, 0)
        out.append(str(int(v)) if c in INT_RANGES else _f(float(v)))
    return ','.join(out)


def make_known_lines():
    """(datagrams in send order, data lines as dicts of the printed values, meta). The DUT clock starts at
    T0_US - 2.5 s; motor-off 10 Hz lines until T0_US - 1.5 s and after the motor-on part."""
    u, T = _schedule()
    t_end_us = T0_US + int(round(T * 1e6)) + 1_000_000          # motor on until 1 s after T_cmd
    lines = []
    seq = 100
    ts = T0_US - 2_500_000
    while ts < T0_US - 1_500_000:                               # motor off, 10 Hz, before the run
        lines.append(dict(timestamp_us=ts, log_seq=seq, motor_on=0, tick=0, vx=9.0, sp_vx=0.0))
        seq += 1
        ts += 100_000
    tick = 1000
    cnt = {f'{k}_{w}': 0 for k in ('dpwm', 'sat') for w in WHEELS}
    i = 0
    lost = []
    ts = T0_US - 1_500_000 + 7
    while ts <= t_end_us:
        p = PAT_US[i % len(PAT_US)]
        for j, w in enumerate(WHEELS):                          # counters advance every tick, sent or not
            cnt[f'dpwm_{w}'] += (i * 13 + j * 7) % 50
            cnt[f'sat_{w}'] += 1 if (i + 3 * j) % 7 == 0 else 0
        d = ts - T0_US
        if abs(d - 1_000_000) < EDGE_GUARD_US or abs(d - int(round(T * 1e6))) < EDGE_GUARD_US:
            ts += EDGE_GUARD_US * 2                              # keep every line clear of the window edges
            d = ts - T0_US
        r = _ref(u, d)
        e = (0.011 * math.sin(0.7 * i), -0.007 * math.cos(0.31 * i), 0.019 * math.sin(0.13 * i + 1.0))
        wref = _ik(*r)
        row = dict(timestamp_us=ts, log_seq=seq, motor_on=1, tick=tick, imu_init=0, g_valid=1, r_valid=1,
                   sp_vx=r[0], sp_vy=r[1], sp_wz=r[2],
                   vx=r[0] + e[0], vy=r[1] + e[1], wz=r[2] + e[2],
                   wz_meas=r[2] + 0.8 * e[2] + 0.002 * ((i % 9) - 4),
                   gz_fused=r[2] - 0.5 * e[2] + 0.003 * ((i % 5) - 2), gz=r[2],
                   wz_src=0 if i % 5 else 1, run_active=1, **cnt)
        for j, w in enumerate(WHEELS):
            row[f'{w}_rpm'] = (wref[j] + 0.05 * math.sin(0.2 * i + j)) * 60.0 / (2 * math.pi)
        if (i + 1) % LOST_EVERY == 0:
            lost.append(seq)                                    # taken by the DUT, never sent (queue drop)
        else:
            lines.append(row)
        seq += 1
        tick += 1
        ts += p
        i += 1
    ts = lines[-1]['timestamp_us'] + 100_000
    for _ in range(5):                                          # motor off after the run
        lines.append(dict(timestamp_us=ts, log_seq=seq, motor_on=0, tick=tick, vx=-9.0))
        seq += 1
        ts += 100_000
    last_data = lines[-1]['log_seq']
    texts = [_line(r) for r in lines]
    grams = [','.join(COLUMNS)]
    for k, t in enumerate(texts):
        grams.append(t)
        if k == DUP_AT:
            grams.append(t)
    grams += [f'#run_end,seq={last_data + k},last_data_seq={last_data},log_qdrop=0,log_send_err=0,'
              f'udp_drop=0,udp_take=0' for k in (1, 2, 3)]
    parsed = [dict(zip(COLUMNS, (int(x) if c in INT_RANGES else float(x) for c, x in zip(COLUMNS, t.split(',')))))
              for t in texts]
    return grams, parsed, dict(test=TEST, t0_us=T0_US, t_cmd_s=T, lost_seq=lost, dup_at_line=DUP_AT,
                               last_data_seq=last_data, n_lines=len(texts), n_datagrams=len(grams))


def _rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs))


def known_answer(rows, meta):
    """The metric values of the known log, from the printed values, by the definitions of METRIC_TABLE."""
    u, T = _schedule()
    on = sorted((r for r in rows if r['motor_on'] == 1), key=lambda r: r['log_seq'])
    win = [r for r in on if 1_000_000 <= r['timestamp_us'] - T0_US <= T * 1e6]
    if len(win) < 2:
        raise InputError('known log: fewer than 2 window lines')
    ref = [_ref(u, r['timestamp_us'] - T0_US) for r in win]
    a = {}
    a['e_vx'] = _rms([rf[0] - r['vx'] for rf, r in zip(ref, win)])
    a['e_vy'] = _rms([rf[1] - r['vy'] for rf, r in zip(ref, win)])
    a['e_wz'] = _rms([rf[2] - r['wz_meas'] for rf, r in zip(ref, win)])
    a['e_yaw_imu'] = _rms([rf[2] - r['gz_fused'] for rf, r in zip(ref, win)])
    a['wz_src_enc_frac'] = sum(1 for r in win if r['wz_src'] == 0) / len(win)
    per = []
    for j, w in enumerate(WHEELS):
        per.append(_rms([_ik(*rf)[j] - r[f'{w}_rpm'] * 2 * math.pi / 60.0 for rf, r in zip(ref, win)]))
    a['rms_w_err'] = sum(per) / 4
    r0, r1 = win[0], win[-1]
    dt_s = (r1['timestamp_us'] - r0['timestamp_us']) * 1e-6
    dticks = r1['tick'] - r0['tick']
    a['pwm_tv'] = sum((r1[f'dpwm_{w}'] - r0[f'dpwm_{w}']) / PWM_MAX / dt_s for w in WHEELS) / 4
    a['sat_pct'] = sum((r1[f'sat_{w}'] - r0[f'sat_{w}']) / dticks * 100 for w in WHEELS) / 4
    a['window_s'] = dt_s
    a['window_rows'] = len(win)
    ticks = sorted({r['tick'] for r in on})
    a['missing_pct'] = (1 - len(ticks) / (ticks[-1] - ticks[0] + 1)) * 100
    by_tick = sorted(on, key=lambda r: r['tick'])
    a['gen_pause_n'] = sum(1 for p, q in zip(by_tick, by_tick[1:])
                           if q['tick'] - p['tick'] == 1 and q['timestamp_us'] - p['timestamp_us'] > 2 * TICK_US)
    seqs = sorted({r['log_seq'] for r in rows})
    L = meta['last_data_seq']
    footer = {L + 1, L + 2, L + 3}
    s0, s1 = seqs[0], max(seqs[-1], L)
    expected = (s1 - s0 + 1) - sum(1 for s in footer if s0 <= s <= s1)
    a['missing_seq_pct'] = (1 - sum(1 for s in seqs if s not in footer) / expected) * 100
    # the irregular rhythm must separate the denominators (else the log proves nothing about them)
    tv_ticks = sum((r1[f'dpwm_{w}'] - r0[f'dpwm_{w}']) / PWM_MAX / (dticks * TICK_US * 1e-6) for w in WHEELS) / 4
    rel = abs(tv_ticks - a['pwm_tv']) / abs(a['pwm_tv'])
    chk = dict(pwm_tv_if_ticks=tv_ticks, rel_diff=rel, separates=rel > DENOM_MIN_REL,
               lines_sent_in_window=len(win), gen_pauses=a['gen_pause_n'], lost=len(meta['lost_seq']))
    return a, chk


def compare(answer, got, rel):
    """[{metric, dap_an, script, ok}] of COMPARED."""
    out = []
    for k in COMPARED:
        want = float(answer[k])
        try:
            have = float(got.get(k, 'nan'))
        except (TypeError, ValueError):
            have = float('nan')
        ok = math.isfinite(have) and abs(have - want) <= max(ABS_TOL, rel * abs(want))
        out.append(dict(metric=k, dap_an=want, script=have, ok=bool(ok)))
    return out


def _free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


TAIL_S = 2.0                        # the logger runs this long after the last datagram is due


def play_through_logger(grams, out_csv, speed=1.0, python=sys.executable):
    """Start agv_logger.py --strict on 127.0.0.1 with --duration (it stops by itself and writes its summary), send
    the datagrams at the DUT clock rate x speed (a datagram without a timestamp goes with the line before it);
    returns (logger exit code, its stdout)."""
    stamps = []
    last = None
    for g in grams:
        if g and g[0].isdigit():
            last = int(g.split(',', 1)[0])
        stamps.append(last)
    first = next(s for s in stamps if s is not None)
    stamps = [first if s is None else s for s in stamps]
    span_s = (stamps[-1] - first) * 1e-6 / speed
    port = _free_port()
    ready = out_csv + '.ready'
    cmd = [python, os.path.join(HERE, 'agv_logger.py'), '--strict', '--bind', '127.0.0.1', '--port', str(port),
           '--src-ip', '127.0.0.1', '--out', out_csv, '--ready-file', ready, '--duration', f'{span_s + 3 * TAIL_S:.3f}']
    env = dict(os.environ, PYTHONIOENCODING='utf-8')
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
    t_wait = time.monotonic() + 10
    while not os.path.exists(ready):
        if proc.poll() is not None or time.monotonic() > t_wait:
            if proc.poll() is None:
                proc.kill()
            out = proc.communicate(timeout=5)[0]
            raise InputError(f'agv_logger did not open: {out.decode("utf-8", "replace")[-500:]}')
        time.sleep(0.02)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    t_start = time.monotonic()
    for g, s in zip(grams, stamps):
        lag = t_start + (s - first) * 1e-6 / speed - time.monotonic()
        if lag > 0:
            time.sleep(lag)
        tx.sendto(g.encode('utf-8'), ('127.0.0.1', port))
    tx.close()
    try:
        out = proc.communicate(timeout=6 * TAIL_S + 10)[0]
    except subprocess.TimeoutExpired:
        proc.kill()
        out = proc.communicate()[0]
    return proc.returncode, out.decode('utf-8', 'replace')


def _make_dir(path):
    if os.path.exists(path) and os.listdir(path):
        raise InputError(f'{path} exists and is not empty: one run, one folder')
    os.makedirs(path, exist_ok=True)


def cmd_dap_an(a):
    _make_dir(a.out)
    grams, rows, meta = make_known_lines()
    answer, chk = known_answer(rows, meta)
    if not chk['separates']:
        raise InputError(f'the known log does not separate the pwm_tv denominators ({chk["rel_diff"]:.3g})')
    with open(os.path.join(a.out, 'answer.json'), 'x', encoding='utf-8') as f:
        json.dump(dict(answer=answer, check=chk, meta=meta, metric_table=METRIC_TABLE), f, indent=1)
    out_csv = os.path.join(a.out, 'known.csv')
    code, text = play_through_logger(grams, out_csv, a.speed)
    with open(os.path.join(a.out, 'logger_stdout.txt'), 'x', encoding='utf-8') as f:
        f.write(text)
    with open(out_csv + '.summary.json', encoding='utf-8') as f:
        summ = json.load(f)
    why = []
    if code != 0 or summ.get('status') != 'closed' or summ.get('mode') != 'strict':
        why.append(f'logger exit {code}, status {summ.get("status")}, mode {summ.get("mode")}')
    if summ.get('data_lines') != meta['n_lines'] + 1:            # + the duplicate datagram
        why.append(f'logger kept {summ.get("data_lines")} data lines, sent {meta["n_lines"] + 1} (UDP loss on '
                   'localhost: run again; not a metric result)')
    with open(os.path.join(a.out, 'runs.csv'), 'x', newline='') as f:
        w = csv.writer(f)
        w.writerow(['run_id', 'platform', 'controller', 'test_id', 'speed_mps', 'rep', 'file'])
        w.writerow(['known', 'hil', 'PID', TEST, '0', '1', 'known.csv'])
    with open(os.path.join(a.out, 'known_plant_map.json'), 'x', encoding='utf-8') as f:
        json.dump(dict(ok=True, sender_t0_us=T0_US, note='S06 T11 known-answer log: sender t = 0 set by the '
                       'generator (no frame log)'), f)
    res = dict(ok=False, why=why, logger_exit=code, n_datagrams=meta['n_datagrams'])
    if not why:
        r = subprocess.run([sys.executable, os.path.join(HERE, 's02_metrics.py'), a.out], capture_output=True,
                           text=True, env=dict(os.environ, PYTHONIOENCODING='utf-8'))
        res['metrics_exit'] = r.returncode
        with open(os.path.join(a.out, 'metrics_stdout.txt'), 'x', encoding='utf-8') as f:
            f.write(r.stdout + r.stderr)
        rows_m = []
        if r.returncode == 0 and os.path.isfile(os.path.join(a.out, 'metrics.csv')):
            with open(os.path.join(a.out, 'metrics.csv'), newline='') as f:
                rows_m = list(csv.DictReader(f))
        if len(rows_m) != 1 or rows_m[0].get('status') != 'ok':
            why.append(f's02_metrics.py: exit {r.returncode}, rows {[x.get("status") for x in rows_m]}')
        else:
            res['csv'] = compare(answer, rows_m[0], REL_CSV)
        import s02_metrics as sm
        log = sm.load_log(out_csv)
        m = sm.score_run(log, TEST, 'hil', sender_t0_us=float(T0_US))
        res['full'] = compare(answer, m, REL_FULL)
        for part in ('csv', 'full'):
            bad = [x['metric'] for x in res.get(part, []) if not x['ok']]
            if bad:
                why.append(f'{part}: metric differs from the answer: {bad}')
    res['ok'] = not why
    with open(os.path.join(a.out, 'result.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    print(f'#dap_an,ok={int(res["ok"])},why={json.dumps(why, ensure_ascii=True)}')
    return PASS if res['ok'] else FAIL


# ── Y12 configuration comparison (1) ────────────────────────────────────────────────────────────────────────────

FW_SOURCES_DEFAULT = ['encoder/encoder.c', 'motor/motor.c', 'kinematics/kinematics.c', 'controller/pid.c',
                      'controller/adrc.c', 'controller/imu_fusion.c', 'controller/heading.c', 'controller/vel_ctrl.c']
FW_INCLUDES = ('motor', 'encoder', 'kinematics', 'controller', 'imu')    # fwsim/build_fwsim.py FW_INCLUDES
KNOWN_MACROS = ('IMU_REPORT_PERIOD_US', 'CTRL_MODE')


def git(repo, *args):
    r = subprocess.run(['git', '-C', repo] + list(args), capture_output=True, text=True, encoding='utf-8')
    if r.returncode != 0:
        raise InputError(f'git {" ".join(args)} in {repo}: {r.stderr.strip()[:300]}')
    return r.stdout


def full_sha(repo, sha):
    return git(repo, 'rev-parse', '--verify', f'{sha}^{{commit}}').strip()


def compiled_files(repo, commit, sources):
    """The DLL's compiled sources + every header of its include folders at one commit (paths from the repo root)."""
    out = {'src/' + s for s in sources}
    for d in FW_INCLUDES:
        for p in git(repo, 'ls-tree', '--name-only', commit, f'src/{d}/').split():
            if p.endswith('.h'):
                out.add(p)
    return sorted(out)


def env_macros(ini_text, env):
    """{name: value or None} of the -D flags of [env:<env>] (extends and ${env:X.build_flags} resolved)."""
    cp = configparser.ConfigParser(interpolation=None, comment_prefixes=(';', '#'), inline_comment_prefixes=(';',),
                                   strict=False)
    cp.read_string(ini_text)

    def flags(sec, depth=0):
        if depth > 10:
            raise InputError(f'platformio.ini: extends loop at {sec}')
        if not cp.has_section(sec):
            raise InputError(f'platformio.ini: no [{sec}]')
        if cp.has_option(sec, 'build_flags'):
            text = cp.get(sec, 'build_flags')
        elif cp.has_option(sec, 'extends'):
            return flags(cp.get(sec, 'extends').strip(), depth + 1)
        else:
            return ''
        return re.sub(r'\$\{([^}.]+)\.build_flags\}', lambda m: flags(m.group(1), depth + 1), text)
    toks = []
    for line in flags(f'env:{env}').splitlines():
        line = line.split(';', 1)[0]
        toks += line.split()
    out = {}
    for t in toks:
        if t.startswith('-D'):
            name, _, val = t[2:].partition('=')
            out[name] = val or None
    return out


def _c_int(text):
    m = re.fullmatch(r'\s*\(?\s*(\d+)\s*[uUlL]*\s*\)?\s*', text or '')
    return int(m.group(1)) if m else None


def firmware_imu_rate(repo, commit, macros):
    """(rate Hz or None, source) of IMU_REPORT_PERIOD_US: the env flag, else the default of src/imu/imu.h."""
    if 'IMU_REPORT_PERIOD_US' in macros:
        p = _c_int(macros['IMU_REPORT_PERIOD_US'])
        return (1e6 / p if p else None), f'-DIMU_REPORT_PERIOD_US={macros["IMU_REPORT_PERIOD_US"]} (env)'
    h = git(repo, 'show', f'{commit}:src/imu/imu.h')
    m = re.search(r'#define\s+IMU_REPORT_PERIOD_US\s+([^\n/]+)', h)
    p = _c_int(m.group(1)) if m else None
    return (1e6 / p if p else None), f'src/imu/imu.h default {m.group(1).strip() if m else "?"}'


def read_events_fw(events_path):
    """Distinct (sha, dirty, env) of the '#fw,' lines of an events file."""
    seen = set()
    with open(events_path, encoding='utf-8', errors='replace') as f:
        for line in f:
            i = line.find('#fw,')
            if i < 0:
                continue
            kv = dict(p.partition('=')[::2] for p in line[i + 4:].strip().split(','))
            seen.add((kv.get('sha', ''), kv.get('dirty', ''), kv.get('env', '')))
    return sorted(seen)


def latest_send_row(sel_path, ctrl):
    with open(sel_path, newline='', encoding='utf-8') as f:
        rows = [r for r in csv.DictReader(f) if r.get('kind') == 'send_to_HIL' and r.get('controller') == ctrl]
    if not rows:
        raise InputError(f'{sel_path}: no send_to_HIL row of {ctrl}')
    top = max(int(r.get('lan_thu') or 0) for r in rows)
    rows = [r for r in rows if int(r.get('lan_thu') or 0) == top]
    if len(rows) != 1:
        raise InputError(f'{sel_path}: {len(rows)} send_to_HIL rows of {ctrl} at lan_thu {top}')
    return rows[0]


def _bits(x):
    return struct.pack('<f', float(x))


def pi_ground_model(pi_log):
    """Distinct ground_model values of the 'ground_model = X,' lines of a run_hil.py log."""
    with open(pi_log, encoding='utf-8', errors='replace') as f:
        return sorted(set(re.findall(r'ground_model = (\w+)', f.read())))


def y12_rows(a):
    rows = []

    def add(muc, ga, hil, ok, nguon, kq=None):
        rows.append(dict(muc=muc, phia_ga='' if ga is None else str(ga), phia_hil='' if hil is None else str(hil),
                         ket_qua=kq or ('khop' if ok else 'lech'), nguon=nguon))

    import yaml
    meta_p = os.path.join(a.ga, 'meta.yaml')
    with open(meta_p, encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    if not isinstance(meta, dict):
        raise InputError(f'{meta_p}: not a mapping')
    add('ga_tool_check', meta.get('tool_check'), None, True, 'meta.yaml tool_check', kq='bao')
    # controller and gains
    sel = latest_send_row(os.path.join(a.ga, 'selected.csv'), a.ctrl)
    if str(sel.get('feasible')).strip().lower() != 'true':
        add('selected_feasible', sel.get('feasible'), None, False, 'selected.csv send_to_HIL')
    want = glc.load_gain_file(a.gain_file)
    add('controller', a.ctrl, want['ctrl'], want['ctrl'] == a.ctrl, 'selected.csv / gain file')
    for n in glc.NAMES[a.ctrl]:
        v = sel.get(n + '_f32') or sel.get(n)
        ga_bits = _bits(v) if v not in (None, '') else None
        add(f'gain {n} (GA -> file)', v, struct.unpack('<f', want['gains'][n])[0] if n in want['gains'] else None,
            ga_bits is not None and ga_bits == want['gains'].get(n), 'selected.csv *_f32 / gain file, float32 bits')
    events = a.log + '.events.txt'
    g = glc.check(a.log, gain_file=a.gain_file, events_path=events)
    add('#gain = gain file (id, ctrl, 7 gains, bits)', want['id'], g.get('line_id'), g.get('ok') is True,
        'gain_line_check.check: ' + '; '.join(g.get('why') or []) if g.get('why') else 'gain_line_check.check')
    fws = read_events_fw(events)
    fw = fws[0] if len(fws) == 1 else None
    add('#fw (one line content per run)', None, fws, fw is not None, 'events #fw')
    ack = glc.read_ack(a.ack) if a.ack else None
    if a.ack:
        if ack is None:
            add('#gain_ack', None, None, False, f'{a.ack}: no ok=1 ack with ma=0', kq='thieu')
        else:
            same = ack.get('ctrl') == want['ctrl'] and ack.get('id') == str(want['id']) and all(
                n in ack and _bits(ack[n]) == want['gains'][n] for n in glc.NAMES[want['ctrl']])
            add('#gain_ack = gain file (id, ctrl, bits)', want['id'], ack.get('id'), same, a.ack)
            if fw is not None:
                add('#gain_ack sha/env = #fw', None, f'{ack.get("sha")}/{ack.get("env")} vs {fw[0]}/{fw[2]}',
                    (ack.get('sha') or '')[:7] == fw[0][:7] and ack.get('env') == fw[2], 'ack / events #fw')
    # firmware source of the DLL against the HIL binary
    fb = meta.get('fwsim_build') or {}
    esp = fb.get('esp32') or {}
    if not esp.get('commit'):
        add('fwsim DLL firmware commit', None, None, False, 'meta.yaml fwsim_build.esp32', kq='thieu')
    if fw is None or not esp.get('commit'):
        return rows, meta
    add('dirty (DLL, HIL)', esp.get('dirty'), fw[1], esp.get('dirty') is False and fw[1] == '0',
        'fwsim_build.esp32.dirty / #fw dirty')
    ga_c, hil_c = full_sha(a.agv, esp['commit']), full_sha(a.agv, fw[0])
    sources = fb.get('sources') or FW_SOURCES_DEFAULT
    files = sorted(set(compiled_files(a.agv, ga_c, sources)) | set(compiled_files(a.agv, hil_c, sources)))
    diff = git(a.agv, 'diff', '--name-only', ga_c, hil_c, '--', *files).split()
    add('control source (kd, limits, b0, out_limit, heading, IMU fusion constants)', esp['commit'], fw[0],
        not diff, f'git diff {ga_c[:7]} {hil_c[:7]} over {len(files)} compiled files: '
        + (', '.join(diff) if diff else 'none'))
    ini = git(a.agv, 'show', f'{hil_c}:platformio.ini')
    macros = env_macros(ini, fw[2])
    texts = {p: git(a.agv, 'show', f'{hil_c}:{p}') for p in compiled_files(a.agv, hil_c, sources)}
    for name, val in sorted(macros.items()):
        hit = [p for p, t in texts.items() if re.search(rf'\b{re.escape(name)}\b', t)]
        if not hit:
            continue
        if name == 'CTRL_MODE':
            add('CTRL_MODE (boot controller of the env)', None, val, True,
                'the running controller is the #gain ctrl (row above)', kq='bao')
        elif name not in KNOWN_MACROS:
            add(f'-D{name} in control code', '(DLL: not defined)', val, False, f'env {fw[2]}: ' + ', '.join(hit))
    imu = meta.get('imu')
    ga_rate = imu.get('rate_hz') if isinstance(imu, dict) else None
    add('IMU in the GA (no IMU = fail)', imu, None, isinstance(ga_rate, (int, float)) and ga_rate > 0,
        'meta.yaml imu')
    fw_rate, src = firmware_imu_rate(a.agv, hil_c, macros)
    add('IMU rate Hz', ga_rate, fw_rate, ga_rate is not None and fw_rate is not None and abs(ga_rate - fw_rate) < 1e-9,
        f'meta.yaml imu.rate_hz / {src}')
    import s02_metrics as sm
    log = sm.load_log(a.log)
    ii = log['_all'].get('imu_init')
    gv = log['_all'].get('g_valid')
    imu_ok = ii is not None and gv is not None and len(ii) and all(x == 0 for x in ii) and any(x == 1 for x in gv)
    add('IMU in the HIL run (imu_init 0 every line, g_valid 1 seen)', None, imu_ok, bool(imu_ok), a.log)
    pbm = ((meta.get('controllers') or {}).get(a.ctrl) or {}).get('plant_by_mu') or {}
    ga_gm = sorted({str(v.get('ground_model')) for v in pbm.values() if isinstance(v, dict)})
    hil_gm = pi_ground_model(a.pi_log) if a.pi_log else []
    if not a.pi_log:
        add('ground_model', ga_gm, None, False, 'no --pi-log', kq='thieu')
    else:
        add('ground_model', ga_gm, hil_gm, len(ga_gm) == 1 and ga_gm == hil_gm,
            'meta.yaml controllers.<ctrl>.plant_by_mu / run_hil log')
    return rows, meta


def cmd_y12(a):
    _make_dir(a.out)
    rows, _ = y12_rows(a)
    with open(os.path.join(a.out, 'y12.csv'), 'x', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=['muc', 'phia_ga', 'phia_hil', 'ket_qua', 'nguon'])
        w.writeheader()
        w.writerows(rows)
    bad = [r['muc'] for r in rows if r['ket_qua'] in ('lech', 'thieu')]
    res = dict(ok=not bad, khong_dat=bad, n_rows=len(rows), ga=os.path.abspath(a.ga), log=os.path.abspath(a.log),
               gain_file=os.path.abspath(a.gain_file))
    with open(os.path.join(a.out, 'y12.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    for r in rows:
        print(f"{r['ket_qua']:5s} {r['muc']}: GA {r['phia_ga']} | HIL {r['phia_hil']}")
    print(f'#y12,ok={int(res["ok"])},khong_dat={json.dumps(bad, ensure_ascii=True)}')
    return PASS if res['ok'] else FAIL


# ── the chain (bộ kiểm chuỗi T11) ───────────────────────────────────────────────────────────────────────────────

def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def chain_items(a):
    import yaml
    items = []

    def item(khau, muc, ok, chi_tiet=''):
        items.append(dict(khau=khau, muc=muc, ok=bool(ok), chi_tiet=str(chi_tiet)))

    def exists(khau, path):
        ok = os.path.isfile(path)
        item(khau, f'file {os.path.basename(path)}', ok, path)
        return ok

    # GA
    mp = os.path.join(a.ga, 'meta.yaml')
    if exists('GA', mp):
        with open(mp, encoding='utf-8') as f:
            meta = yaml.safe_load(f) or {}
        sc = meta.get('script') or {}
        item('GA', 'meta.yaml script commit, clean', sc.get('commit') and sc.get('dirty') is False, sc)
        esp = (meta.get('fwsim_build') or {}).get('esp32') or {}
        item('GA', 'meta.yaml fwsim_build firmware commit, clean', esp.get('commit') and esp.get('dirty') is False, esp)
        item('GA', 'meta.yaml inputs (s03_run, imu, plant_seed)',
             all(meta.get(k) is not None for k in ('s03_run', 'imu', 'plant_seed')),
             {k: meta.get(k) for k in ('s03_run', 'imu', 'plant_seed')})
    for n in ('lock.yaml', 'pareto.csv'):
        exists('GA', os.path.join(a.ga, n))
    sp = os.path.join(a.ga, 'selected.csv')
    if exists('GA', sp):
        with open(sp, newline='', encoding='utf-8') as f:
            head = next(csv.reader(f), [])
        need = [n + s for n in SCHEMA['selected']['gains'][a.ctrl] for s in ('', SCHEMA['selected']['f32_suffix'])]
        item('GA', 'schema selected.csv (7 gains + _f32)', all(n in head for n in need),
             [n for n in need if n not in head])
    # gain
    if exists('gain', a.gain_file):
        with open(a.gain_file, encoding='utf-8') as f:
            gj = json.load(f)
        item('gain', 'schema gain file', isinstance(gj, dict) and all(k in gj for k in SCHEMA['gain_file']['keys']),
             sorted(gj) if isinstance(gj, dict) else gj)
    ack = os.path.join(a.hil, 'pi', f'{a.run}_gain_ack.txt')
    if exists('gain', ack):
        item('gain', '#gain_ack ok=1, ma=0', glc.read_ack(ack) is not None, ack)
    # HIL
    for n in ('session.json', 'bench_summary.json'):
        exists('HIL', os.path.join(a.hil, n))
    hm = os.path.join(a.hil, 'meta.yaml')
    if exists('HIL', hm):
        with open(hm, encoding='utf-8') as f:
            hmeta = yaml.safe_load(f) or {}
        fwm = hmeta.get('firmware') or {}
        for b in ('rpi5', 'h7', 'esp32'):
            e = fwm.get(b) or {}
            item('HIL', f'meta.yaml firmware.{b} commit, dirty false', e.get('commit') and e.get('dirty') is False, e)
    log = os.path.join(a.hil, 'pi', f'{a.run}.csv')
    for suf in ('', '.summary.json', '.segments.csv', '.events.txt'):
        exists('HIL', log + suf)
    if os.path.isfile(log + '.summary.json'):
        with open(log + '.summary.json', encoding='utf-8') as f:
            summ = json.load(f)
        L = SCHEMA['logger']
        item('HIL', 'schema logger (strict, header match, closed)',
             summ.get('mode') == L['mode'] and summ.get('header') == L['header'] and summ.get('status') == L['status'],
             {k: summ.get(k) for k in ('mode', 'header', 'status')})
    fr = os.path.join(a.hil, 'frames', f'{a.run}_frames.npz')
    if exists('HIL', fr):
        import numpy as np
        man = json.loads(str(np.load(fr)['manifest']))
        item('HIL', 'schema frame log proto', man.get('proto') == SCHEMA['frames']['proto'], man.get('proto'))
    # analysis: s02_metrics on the HIL log as the logger wrote it
    mc = os.path.join(a.metrics, 'metrics.csv')
    rc = os.path.join(a.metrics, 'runs.csv')
    if exists('phan tich', mc) and exists('phan tich', rc):
        with open(rc, newline='', encoding='utf-8') as f:
            runs = list(csv.DictReader(f))
        with open(mc, newline='', encoding='utf-8') as f:
            mrows = list(csv.DictReader(f))
        files = [os.path.join(a.metrics, r['file']) for r in runs]
        same = [p for p in files if os.path.isfile(p) and os.path.isfile(log) and sha256_file(p) == sha256_file(log)]
        item('phan tich', 'metric input = HIL log byte for byte (sha256)', len(same) == 1, same)
        cols = mrows[0].keys() if mrows else []
        item('phan tich', 'schema metrics.csv columns', all(c in cols for c in SCHEMA['metrics']['columns']),
             [c for c in SCHEMA['metrics']['columns'] if c not in cols])
        item('phan tich', 'metrics.csv row status ok', len(mrows) == 1 and mrows[0].get('status') == 'ok',
             [r.get('status') for r in mrows])
        cj = os.path.join(a.metrics, 'metrics_columns.json')
        if exists('phan tich', cj):
            with open(cj, encoding='utf-8') as f:
                item('phan tich', 'schema metrics version', json.load(f).get('version') == SCHEMA['metrics']['version'])
    for khau, d, n in (('dap an', a.dap_an, 'result.json'), ('Y12', a.y12, 'y12.json')):
        p = os.path.join(d, n)
        if exists(khau, p):
            with open(p, encoding='utf-8') as f:
                r = json.load(f)
            item(khau, f'{n} ok', r.get('ok') is True, r.get('why') or r.get('khong_dat') or '')
    return items


def cmd_chuoi(a):
    _make_dir(a.out)
    items = chain_items(a)
    bad = [f"{x['khau']}: {x['muc']}" for x in items if not x['ok']]
    res = dict(ok=not bad, khong_dat=bad, items=items, schema=SCHEMA,
               gioi_han=['one functional run, not statistics (spec S06 T11)',
                         'GA side read from what the GA recorded (meta.yaml, fwsim_build); a DLL rebuilt later is '
                         'not seen here'])
    with open(os.path.join(a.out, 't11.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1, default=str)
    for x in items:
        print(f"{'dat ' if x['ok'] else 'KHONG'} {x['khau']}: {x['muc']}")
    print(f'#t11,ok={int(res["ok"])},khong_dat={len(bad)}')
    return PASS if res['ok'] else FAIL


def main(argv=None):
    for s in (sys.stdout, sys.stderr):
        try:
            s.reconfigure(encoding='utf-8', errors='replace')
        except (AttributeError, ValueError):
            pass
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('dap-an')
    p.add_argument('--out', required=True)
    p.add_argument('--speed', type=float, default=1.0, help='send rate x DUT clock (<= 1.5 keeps one logger segment)')
    p = sub.add_parser('y12')
    for k in ('--ga', '--gain-file', '--log', '--out'):
        p.add_argument(k, required=True)
    p.add_argument('--ctrl', required=True, choices=sorted(glc.NAMES))
    p.add_argument('--ack')
    p.add_argument('--pi-log')
    p.add_argument('--agv', default=os.path.join(REPO, '..', 'AGV_FIRMWARE'))
    p = sub.add_parser('chuoi')
    for k in ('--ga', '--gain-file', '--hil', '--run', '--metrics', '--dap-an', '--y12', '--out'):
        p.add_argument(k, required=True)
    p.add_argument('--ctrl', required=True, choices=sorted(glc.NAMES))
    a = ap.parse_args(argv)
    try:
        return dict(**{'dap-an': cmd_dap_an, 'y12': cmd_y12, 'chuoi': cmd_chuoi})[a.cmd](a)
    except (InputError, glc.InputError, OSError, ValueError, KeyError) as e:
        print(f'#loi,{type(e).__name__}: {e}', file=sys.stderr)
        return BAD


if __name__ == '__main__':
    sys.exit(main())
