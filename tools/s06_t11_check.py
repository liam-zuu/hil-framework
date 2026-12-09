#!/usr/bin/env python3
"""
s06_t11_check.py: S06 T11, the PC tool chain (claim C1; spec S06 v3.7 line 137, Y12, Z18).
CODE 04/12/2026 (local_6051a2db) gave CODE_PLANT_CHIEU this tool after Liam 04/12 ~04:10: "Mấy này HIL chạy
vài tiếng là xong mà, phải làm chứ"; guide 03_CODE/docs/2026-12-04_Huong_dan_buoi_ban_S06_day_du_v1.md section 4
(thesis repo). CODE decided Q8 (small GA = fwsim/s04_ga.py --tool-check, PID, fixed seed, locked before the run)
and Q9 (the ESP32 binary on the bench at run time).

Exit codes (CB1/CB2): 0 pass, 1 fail, 2 invalid input, 3 insufficient evidence.

  dap-an  --out DIR [--speed X]
      (2) a log with a KNOWN ANSWER sent through the logger path itself: this script starts tools/agv_logger.py
      --strict on 127.0.0.1, plays the DUT lines over UDP at the DUT clock rate (--speed 1, real time), then
      runs the metric script twice on the logger output, untouched: the command line `python tools/s02_metrics.py
      DIR` (metrics.csv, %.6g) and score_run in process (full precision). The answer is computed here from the
      printed text of the lines with plain Python arithmetic (no s02_metrics code; the reference r(t) is the
      schedule table s02_ref.samples, indexed here with integer microseconds). The log has an IRREGULAR rhythm
      (periods 8-12 ms, generation pauses of 25 ms, a lost tick every 151, motor-off 10 Hz lines before and
      after, one duplicated datagram and one obsolete 85-column DATA), so a metric divided by the tick count
      x 10 ms instead of the DUT time (pwm_tv), or by the sent instead of the kept lines, misses the answer: the two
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
      include folders). For different builds, read the initialized parameters of both revisions with the
      fwsim shim and the HIL env flags. Compare the plant fields from plant_by_mu, RUN_pi.txt and
      frames/RUN_frames.npz. Recover omitted plant settings from the recorded GA script and Pi firmware revisions.
      For the T11 tool-check, export the selected.csv PID send_to_HIL row (latest lan_thu) to a gain JSON
      with ctrl, id and the seven gains from *_f32. Use hil_bench_session.py with the bench arguments and
      --gain-query --gain-file FILE --gain-nguon-tay "T11 GA <run folder>, PID, lan_thu <n>".
      The session records the ACK in pi/<RUN>_gain_ack.txt.
      Output DIR/y12.csv (muc, phia_ga, phia_hil, ket_qua khop / lech / thieu / bao, nguon), DIR/y12.json.

  chuoi --ga S04_RUN --ctrl PID --gain-file F --hil DIR --run NAME --metrics DIR --dap-an DIR --y12 DIR --out DIR
      the T11 chain: each stage's files are there, each meta.yaml records commit and inputs, the schema of each
      stage is the one locked in SCHEMA below (logger header and mode, frame log protocol, metrics columns
      version, selected.csv gain columns), the metric script ran on the HIL log byte for byte as the logger
      wrote it (sha256 against the logger summary), and the dap-an and y12 results passed. The analysis
      folder's meta.yaml records script.commit (or commit) and inputs (the paths of runs.csv and the
      analyzed log, relative to that folder or absolute). HIL meta.yaml records firmware, inputs and the
      bench script commit for the PC gain sender. The Pi firmware record identifies the logger revision.
      Output DIR/t11.json and DIR/t11.csv.

Limits (written in the outputs too): T11 is one functional run, not statistics; the GA side reads what the GA
recorded (a DLL rebuilt after the GA run is not detected here; fwsim_build.json is the GA's record); the Pi side
of ground_model is the run log line of rpi5/run_hil.py (one line per run). Quantities differ by design between
stages (GA: true plant velocity; HIL: encoder velocity) and are not compared (spec (4)); METRIC_TABLE below is the
definition table of spec (5).
"""
import argparse
import ast
import configparser
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import socket
import struct
import subprocess
import sys
import tempfile
import time
from zipfile import BadZipFile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import gain_line_check as glc  # noqa: E402
from agv_logger import COLUMNS, INT_RANGES  # noqa: E402
from s06_stream import report_result  # noqa: E402

PASS, FAIL, BAD, MISSING = 0, 1, 2, 3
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
LOGGER_COLUMNS = """timestamp_us fl_count fr_count rl_count rr_count fl_rpm fr_rpm rl_rpm rr_rpm
vx vy wz sp_vx sp_vy sp_wz pwm_fl pwm_fr pwm_rl pwm_rr ax ay az gx gy gz yaw pitch roll
tick dpwm_fl dpwm_fr dpwm_rl dpwm_rr sat_fl sat_fr sat_rl sat_rr log_seq log_qdrop log_send_err motor_on imu_init
wz_meas wz_cmd gz_fused yaw_rad age_g_ms age_r_ms gyro_n rv_n reset_n g_valid r_valid wz_src src_switch_count
psi_ref e_psi head_on psi_reset_count slip_flag slip_on_count r bias_gz src_switch_dwz bias_updates slip_eval
pos_on pos_x pos_y pos_th pos_x_ref pos_y_ref pos_th_ref pos_corr_vx pos_corr_vy pos_th_src pos_in_pos still
run_active pos_reset_n ws_res ws_th ws_flag ws_on_count ws_eval traj_age_ms""".split()
METRIC_UNITS = dict(e_vx='m/s', e_vy='m/s', e_wz='rad/s', rms_w_err='rad/s', e_yaw_imu='rad/s',
                    pwm_tv='1/s', sat_pct='%', wz_src_enc_frac='1', t0_metric_us='us', window_s='s',
                    window_rows='', missing_pct='%', gen_pause_n='count', missing_seq_pct='%')

# (3) schema of each stage, locked here (spec S06 line 137 (3)); chuoi checks the files against it
SCHEMA = dict(
    logger=dict(columns=LOGGER_COLUMNS, header='match', mode='strict', status='closed', wheels=WHEELS,
                wheel_units=dict(count='encoder counts', rpm='rpm', pwm='PWM counts', dpwm='PWM counts', sat='ticks')),
    frames=dict(proto='mosi_v4_miso_v6'),
    metrics=dict(version='s02_metrics_v3', columns=('run_id', 'platform', 'controller', 'test_id', 'status') +
                 ('t0_metric_method', 't0_metric_us', 'window_s', 'window_rows') + COMPARED[:8], units=METRIC_UNITS),
    selected=dict(gains={'PID': ('kp_xy', 'ki_xy', 'kp_wz', 'ki_wz', 'pos_kp', 'pos_ki', 'k_psi')}, f32_suffix='_f32'),
    gain_file=dict(keys=('ctrl', 'id', 'gains')),
)

# (4), (5) quantity and metric definition of each stage (spec S06 line 137 (4), (5)); written by dap-an
METRIC_TABLE = [
    dict(khau='S04 run_gate', metric='tv_duty', dai_luong='simulate() arrays t (s), duty[:, FL FR RL RR]',
         tong_hay_tb='sum |delta duty| over samples and all four wheels; f2: mean over speeds, max over mu',
         mau_so='max(t_last - t_first, 1e-9) seconds', cua_so='[0, t_end]',
         nguon='o1_gate_eval.evaluate_fig8 -> o1_feasibility.evaluate_v7'),
    dict(khau='S04 run_gate', metric='e_perp_max', dai_luong='true plant pose (and true velocity for stop)',
         tong_hay_tb='max cross-track error over evaluated frames; f1: max over runs', mau_so='none',
         cua_so='[0, t_end]', nguon='o1_gate_eval.evaluate_fig8 -> o1_feasibility.evaluate_v7'),
    dict(khau='S04 run_gate', metric='e_bao_max', dai_luong='footprint relative to the figure-eight lane',
         tong_hay_tb='max over tied headings per frame, then max over frames', mau_so='none',
         cua_so='[0, t_end]', nguon='o1_gate_eval.evaluate_fig8 on the frames of evaluate_v7'),
    dict(khau='fwsim.write_run() (separate export)', metric='log.csv, metrics.json',
         dai_luong='v_* true plant, vfw_* firmware, duty_* and omega_* by wheel', tong_hay_tb='-', mau_so='-',
         cua_so='simulation', nguon='S04 evaluates simulate() arrays directly; s02_metrics reads agv_logger CSV'),
    dict(khau='HIL (tools/s02_metrics.py score_run)', metric='pwm_tv', dai_luong='pwm/1000 from the dpwm counters',
         tong_hay_tb='MEAN over the 4 wheels', mau_so='DUT time timestamp_us[i1] - timestamp_us[i0] (not ticks x 10 ms)',
         cua_so='motor-on lines with 1 s <= t <= T_cmd from the sender t = 0', nguon='s02_metrics.score_run'),
    dict(khau='HIL (s02_metrics)', metric='e_vx, e_vy, e_wz, rms_w_err, e_yaw_imu',
         dai_luong='ENCODER velocity (wz_meas: source the controller chose; gz_fused for e_yaw_imu)',
         tong_hay_tb='RMS over window lines; rms_w_err mean over wheels', mau_so='number of KEPT window lines',
         cua_so='as pwm_tv', nguon='s02_metrics.score_run'),
    dict(khau='HIL (s02_metrics)', metric='sat_pct', dai_luong='sat counters', tong_hay_tb='MEAN over the 4 wheels',
         mau_so='controller ticks tick[i1] - tick[i0]', cua_so='as pwm_tv', nguon='s02_metrics.score_run'),
    dict(khau='HIL (s02_metrics)', metric='wz_src_enc_frac', dai_luong='wz_src == encoder',
         tong_hay_tb='fraction of kept window rows', mau_so='window_rows', cua_so='as pwm_tv', nguon='score_run'),
    dict(khau='HIL (s02_metrics)', metric='missing_pct', dai_luong='motor-on tick stream',
         tong_hay_tb='100 * (1 - distinct ticks / span)', mau_so='last - first + 1', cua_so='whole log',
         nguon='s02_metrics.tick_loss'),
    dict(khau='HIL (s02_metrics)', metric='gen_pause_n', dai_luong='motor-on tick stream',
         tong_hay_tb='count adjacent ticks with timestamp gap > 20 ms', mau_so='none', cua_so='whole log',
         nguon='s02_metrics.tick_loss'),
    dict(khau='HIL (s02_metrics)', metric='missing_seq_pct', dai_luong='all DATA sequences and footer range',
         tong_hay_tb='100 * (1 - distinct DATA / expected DATA)', mau_so='seq span excluding run_end copies',
         cua_so='whole log', nguon='s02_metrics.log_loss'),
    dict(khau='HIL (s02_metrics)', metric='window_s, window_rows', dai_luong='DUT timestamps, kept motor-on rows',
         tong_hay_tb='last minus first time in seconds, number of rows', mau_so='none', cua_so='as pwm_tv',
         nguon='s02_metrics.score_run'),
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
    cnt = {f'{k}_{w}': (j + 1) * 100 for k in ('dpwm', 'sat') for j, w in enumerate(WHEELS)}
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
            row[f'pwm_{w}'] = (j + 1) * 100 + i % 100
            row[f'{w}_count'] = (j + 1) * (1000 + i)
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
    old = dict(lines[-1], log_seq=last_data + 4)
    grams.append(_line(old).rsplit(',', 1)[0])                  # distinct 85-column DATA after a matching header
    grams += [f'#run_end,seq={last_data + k},last_data_seq={last_data},log_qdrop=0,log_send_err=0,'
              f'udp_drop=0,udp_take=0' for k in (1, 2, 3)]
    parsed = [dict(zip(COLUMNS, (int(x) if c in INT_RANGES else float(x) for c, x in zip(COLUMNS, t.split(',')))))
              for t in texts]
    return grams, parsed, dict(test=TEST, t0_us=T0_US, t_cmd_s=T, lost_seq=lost, dup_at_line=DUP_AT,
                               last_data_seq=last_data, rejected_seq=old['log_seq'],
                               n_lines=len(texts), n_datagrams=len(grams))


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
    # agv_logger binds the socket before opening/flushing its CSV headers. UDP is already queued
    # at this point, including on Windows filesystems without hard links for --ready-file.
    ready = Path(out_csv + '.segments.csv')
    cmd = [python, os.path.join(HERE, 'agv_logger.py'), '--strict', '--bind', '127.0.0.1', '--port', str(port),
           '--src-ip', '127.0.0.1', '--out', out_csv, '--duration', f'{span_s + 3 * TAIL_S:.3f}']
    env = dict(os.environ, PYTHONIOENCODING='utf-8')
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
    t_wait = time.monotonic() + 10
    while not (ready.is_file() and ready.stat().st_size):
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


def write_stage_meta(out, inputs):
    record = dict(commit=git(REPO, 'rev-parse', 'HEAD').strip(), inputs=[str(p) for p in inputs])
    with (Path(out) / 'meta.yaml').open('x', encoding='utf-8') as f:
        yaml.safe_dump(record, f)


def check_known_csv(path, summary, meta):
    why = []
    # First two motor-on ticks. Independent of the serialization loop and symmetric wheel averages.
    counters = {110: ([100, 207, 314, 421], [101, 200, 300, 400], [100, 200, 300, 400], [1000, 2000, 3000, 4000]),
                111: ([113, 227, 341, 455], [101, 200, 301, 400], [101, 201, 301, 401], [1001, 2002, 3003, 4004])}
    seen = set()
    with open(path, newline='', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != LOGGER_COLUMNS:
            return ['logger CSV column order']
        for row in reader:
            seq = int(row['log_seq'])
            if seq == meta['rejected_seq']:
                why.append('85-column DATA reached the CSV')
            if seq in counters:
                seen.add(seq)
                dpwm, sat, pwm, count = counters[seq]
                for j, wheel in enumerate(WHEELS):
                    rpm = float(_f(0.05 * math.sin(0.2 * (seq - 110) + j) * 60 / (2 * math.pi)))
                    got = (float(row[f'{wheel}_rpm']), int(row[f'dpwm_{wheel}']), int(row[f'sat_{wheel}']),
                           int(row[f'pwm_{wheel}']), int(row[f'{wheel}_count']))
                    if got != (rpm, dpwm[j], sat[j], pwm[j], count[j]):
                        why.append(f'wheel mapping: seq {seq}, {wheel}')
    if seen != counters.keys():
        why.append('missing wheel reference rows')
    if summary.get('rejects', {}).get('n_cols_85') != 1:
        why.append('strict logger must reject one 85-column DATA')
    return why


def metric_schema_errors(schema):
    errors = [k for k, unit in METRIC_UNITS.items() if schema['columns'].get(k, {}).get('unit') != unit]
    if schema.get('version') != SCHEMA['metrics']['version']:
        errors.append('version')
    return errors


def cmd_dap_an(a):
    if not math.isfinite(a.speed) or a.speed <= 0:
        raise InputError('--speed must be finite and positive')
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
    why = check_known_csv(out_csv, summ, meta)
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
            rows_m = csv_rows(Path(a.out) / 'metrics.csv', dict.fromkeys(SCHEMA['metrics']['columns'] + COMPARED))
        if len(rows_m) != 1 or rows_m[0].get('status') != 'ok':
            why.append(f's02_metrics.py: exit {r.returncode}, rows {[x.get("status") for x in rows_m]}')
        else:
            res['csv'] = compare(answer, rows_m[0], REL_CSV)
            wrong = metric_schema_errors(read_mapping(Path(a.out) / 'metrics_columns.json'))
            if wrong:
                why.append(f'metrics_columns.json: {wrong}')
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
    write_stage_meta(a.out, [Path(a.out) / n for n in ('answer.json', 'known.csv', 'runs.csv', 'known_plant_map.json')])
    print(f'#dap_an,ok={int(res["ok"])},why={json.dumps(why, ensure_ascii=True)}')
    return PASS if res['ok'] else FAIL


# ── Y12 configuration comparison (1) ────────────────────────────────────────────────────────────────────────────

FW_SOURCES_DEFAULT = ['encoder/encoder.c', 'motor/motor.c', 'kinematics/kinematics.c', 'controller/pid.c',
                      'controller/adrc.c', 'controller/imu_fusion.c', 'controller/heading.c', 'controller/vel_ctrl.c']
FW_INCLUDES = ('motor', 'encoder', 'kinematics', 'controller', 'imu')    # fwsim/build_fwsim.py FW_INCLUDES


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


def control_source_diff(paths, left, right, flags):
    """Ignore comments. Host assembly alone cannot establish equivalence of arbitrary ESP32 code."""
    changed, unverified, used_flags = [], [], set()
    # An unconditional floating-point getter returning literal arithmetic has no target or shim inputs.
    # Its emitted value can be compared even if a constant was written as a different expression.
    constant_functions = re.compile(r'(?:\s*float\s+\w+\s*\(\s*void\s*\)\s*\{\s*return\s+'
                                    r'[\d.fF+*/()\s-]+;\s*\}\s*)+')
    # A comment can add space next to punctuation. Preserve literals, compound operators,
    # directive boundaries and the significant absence of space in a function-like #define.
    tokens = re.compile(r"""(?:u8|[uUL])?(?:"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')"""
                        r'|(?:\d|\.\d)(?:[eEpP][+-]|[\w.])*|\w+|%:%:|>>=|<<=|\.\.\.'
                        r'|->|\+\+|--|<<|>>|&&|\|\||\#\#|<:|:>|<%|%>|%:|[+*/%&|^!<>=-]=|\S')

    def source_tokens(text):
        result = []
        for line in text.splitlines():
            parts = tokens.findall(line)
            if parts[:1] == ['#']:
                function_macro = bool(re.match(r'^\s*#\s*define\s+\w+\(', line))
                result.append((function_macro, parts))
            else:
                result.extend(parts)
        return result

    def uncomment(source, path):
        # Preserve directives and target-only branches. Strip comments and generated line markers.
        result = subprocess.run(['gcc', '-E', '-P', '-dD', '-fpreprocessed', '-x', 'c', '-'],
                                input=source.replace('\\\n', ''), capture_output=True, text=True, encoding='utf-8')
        if result.returncode:
            raise InputError(f'controller source {path}: {result.stderr[:1000]}')
        return result.stdout

    for path in sorted(set(paths) | right.keys()):
        source = right.get(path, '')
        candidates = [k for k in flags if k in source]
        if path not in paths and not candidates:
            continue
        hil = uncomment(source, path)
        used_flags.update(k for k in candidates if re.search(rf'\b{re.escape(k)}\b', hil))
        if path not in paths:
            continue
        ga = uncomment(left.get(path, ''), path)
        if ga == hil or source_tokens(ga) == source_tokens(hil):
            continue
        changed.append(path)
        if not path.endswith('.c') or not all(constant_functions.fullmatch(s) for s in (ga, hil)):
            unverified.append(path)
    return changed, unverified, sorted(used_flags)


def controller_values(texts, macros, out_dir):
    """Read initialized fields and retain the compiler's assembly for code outside the parameter API."""
    fields = {}
    for axis in ('vx', 'vy', 'wz'):
        fields[f'vel_ctrl_pid()->{axis}.'] = 'kd integral_limit output_limit'
        fields[f'vel_ctrl_adrc()->{axis}.'] = 'eso.b0 output_limit'
    fields['heading_params()->'] = 'wz_corr_max e_psi_reset'
    fields['imu_fusion_params()->'] = ('t_age_us t_settle_us gyro_sat n_back sigma_gz sigma_a omega_min '
                                      'k_r q_wz t_slip_us t_still_us b_max g_ref')
    if 'src/controller/pos_ctrl.h' in texts:
        fields['pos_params()->'] = 'on v_corr_max e_win e_exit'
        fields['vel_ctrl_still_params()->'] = 'on v_still t_still_us'
    if 'src/controller/wheel_slip.h' in texts:
        fields['wheel_slip_params()->'] = 'win_ticks n_min k_rel act_min t_hold_us'
    expressions = [prefix + name for prefix, names in fields.items() for name in names.split()]
    with tempfile.TemporaryDirectory(dir=out_dir) as tmp:
        root = Path(tmp).resolve()
        for name, source in texts.items():
            path = root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(source, encoding='utf-8')
        probe = root / 'params.c'
        body = [f'printf("%.17g\\n", (double)({expr}));' for expr in expressions]
        probe.write_text('#include <stdio.h>\n#include "vel_ctrl.h"\nint main(void) {\n'
                         'vel_ctrl_init(); vel_ctrl_set_mode(CTRL_PID);\n' + '\n'.join(body) +
                         '\nreturn 0;\n}', encoding='utf-8')
        shim = Path(REPO) / 'fwsim/shim'
        flags = [f'-D{k}={v}' if v is not None else f'-D{k}' for k, v in macros.items()]
        exe = root / 'params.exe'
        cmd = ['gcc', '-std=gnu11', '-ffp-contract=off', '-fkeep-inline-functions', '-save-temps=obj',
               *flags, '-I' + str(shim),
               *['-Isrc/' + d for d in FW_INCLUDES],
               *[n for n in texts if n.endswith('.c')], shim / 'fw_shim.c', probe.name, '-lm', '-o', exe.name]
        for args in (cmd, [exe]):
            result = subprocess.run(args, cwd=root, capture_output=True, text=True, encoding='utf-8', errors='replace')
            if result.returncode:
                raise InputError(f'controller parameter probe: {result.stderr[:1000]}')
        assembly = {p.name: sha256_file(p) for p in root.glob('*.s')}
        return dict(zip(expressions, map(float, result.stdout.split()), strict=True)), assembly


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


def read_mapping(path):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) if Path(path).suffix == '.yaml' else json.load(f)
    if not isinstance(data, dict):
        raise InputError(f'{path}: expected a mapping')
    return data


def run_inputs(ga, gain, log):
    log = Path(log).resolve()
    stem = log.stem
    paths = dict(meta=Path(ga) / 'meta.yaml', selected=Path(ga) / 'selected.csv',
                 lock=Path(ga) / 'lock.yaml', main=Path(ga) / 'meta_PID.yaml',
                 gain_file=Path(gain), log=log, events=Path(str(log) + '.events.txt'),
                 ack=log.with_name(stem + '_gain_ack.txt'), pi_log=log.with_name(stem + '_pi.txt'),
                 bench_meta=log.parent.parent / 'meta.yaml',
                 frames=log.parent.parent / 'frames' / (stem + '_frames.npz'))
    session = log.parent.parent / 'session.json'
    if session.is_file() and read_mapping(session).get('pi_git'):
        paths['pi_session'] = session
    return paths


def input_record(paths):
    return {k: dict(path=str(p.resolve()), sha256=sha256_file(p) if p.is_file() else None)
            for k, p in paths.items()}


def frame_manifest(path):
    import numpy as np
    with np.load(path, allow_pickle=False) as frames:
        return json.loads(str(frames['manifest']))


PLANT_FIELDS = ('ground_model', 'mu_hd', 'io_delay_ms', 'wheels_lifted', 'imu_source', 'imu_delay_ms')


def plant_value(key, value):
    if value is None:
        return None
    if key == 'mu_hd':
        if isinstance(value, dict):
            value = [value[w] for w in WHEELS]
        xs = [float(x) for x in value] if isinstance(value, (list, tuple)) else [float(value)]
        if len(xs) not in (1, 4) or not all(math.isfinite(x) for x in xs):
            raise InputError(f'invalid mu_hd: {value}')
        return xs * 4 if len(xs) == 1 else xs
    if key in ('imu_delay_ms', 'io_delay_ms'):
        delay = float(value)
        if not math.isfinite(delay) or delay < 0:
            raise InputError(f'invalid {key}: {value}')
        return delay
    if key == 'wheels_lifted' and type(value) is not bool:
        raise InputError(f'invalid {key}: {value}')
    return value


def recorded_plant_defaults(record, side):
    """Read the code that supplied omitted settings. Only recognize the plant paths used by S04 and run_hil."""
    sha = record.get('commit')
    if not isinstance(sha, str) or not re.fullmatch('[0-9a-fA-F]{7,40}', sha) or record.get('dirty'):
        return {}

    def module(path):
        try:
            return ast.parse(git(REPO, 'show', f'{sha}:{path}'))
        except (InputError, SyntaxError):
            return None

    def definition(tree, *names):
        for name in names:
            if tree is None:
                break
            tree = next((n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name == name),
                        None)
        return tree

    def code(node):
        return ast.unparse(node) if node is not None else ''

    result = {}
    if side == 'GA':
        driver = module('fwsim/s04_ga.py')
        gate = code(definition(driver, 'run_gate'))
        consumer = 'fwsim/fwsim.py'
        sim = code(definition(module(consumer), 'simulate'))
        if 'io_delay_ms=GA_IO_DELAY_MS' in gate:
            for n in driver.body:
                if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'GA_IO_DELAY_MS':
                    if isinstance(n.value, ast.Constant) and type(n.value.value) is int:
                        result['io_delay_ms'] = (n.value.value, f'{sha}:fwsim/s04_ga.py GA_IO_DELAY_MS')
        if 'imu=dict(s3.IMU)' in gate and ' = imu_from_plant(' in sim:
            result['imu_source'] = ('plant', f'{sha}:fwsim/s04_ga.py run_gate / {consumer} imu_from_plant')
        reads_delay = "getattr(p, 'imu_delay_ms', 0)" in sim
        direct = 'imu_from_plant(x, x_prev, dt, p.g)' in sim
    else:
        consumer = 'rpi5/hil_node.py'
        node = definition(module(consumer), 'HILNode')
        tick = definition(node, '_tick')
        tick_code = code(tick)
        # This is the injected plant I/O delay, not a measurement of the SPI transport latency.
        if ('torques = decode_torques(miso)' in tick_code and 'self.plant.step(torques)' in tick_code
                and sum(isinstance(n, ast.Name) and n.id == 'torques' for n in ast.walk(tick)) == 2):
            result['io_delay_ms'] = (0, f'{sha}:{consumer} _tick, current MISO to plant.step')
        reads_delay = "getattr(PARAMS, 'imu_delay_ms', 0)" in code(definition(node, '__init__'))
        direct = 'imu_from_plant(state, self._prev_state,' in code(definition(node, '_imu_sample'))

    init = definition(module('rpi5/params.py'), 'MecanumParams', '__init__')
    if init is None:
        return result
    source = f'{sha}:rpi5/params.py / {consumer}'
    setters = [n for n in ast.walk(init) if isinstance(n, ast.Attribute)
               and n.attr == 'imu_delay_ms' and isinstance(n.ctx, ast.Store)]
    if not setters and (reads_delay or direct):
        result['imu_delay_ms'] = (0, source + (' getattr default 0' if reads_delay else ' current plant state'))
    elif reads_delay and len(setters) == 1:
        for n in init.body:
            if isinstance(n, ast.Assign) and n.targets == setters and isinstance(n.value, ast.Constant):
                delay = n.value.value
                if type(delay) in (int, float) and math.isfinite(delay) and delay >= 0:
                    result['imu_delay_ms'] = (int(delay), source)
    return result


def compare_plants(add, meta, ctrl, paths):
    pi, pi_sources = {}, {}

    def observe(k, v, source):
        v = plant_value(k, v)
        if v is not None:
            if k in pi and pi[k] != v:
                raise InputError(f'conflicting Pi records for {k}: {pi[k]} / {v}')
            pi[k] = v
            pi_sources.setdefault(k, []).append(source)

    if paths['frames'].is_file():
        man = frame_manifest(paths['frames'])
        for k in PLANT_FIELDS:
            if k != 'imu_delay_ms' or man.get('imu_source') == 'plant':
                observe(k, man.get(k), paths['frames'].name)
    if paths['pi_log'].is_file():
        fields = '|'.join(PLANT_FIELDS)
        for k, raw in re.findall(rf'\b({fields})\s*=\s*(\[[^\]\n]*\]|[^,\s]+)',
                                 paths['pi_log'].read_text(encoding='utf-8')):
            # run_hil prints a Python list of numpy scalars (NumPy 2 includes the type in repr).
            observe(k, yaml.safe_load(re.sub(r'np\.float(?:32|64)\(([^()]+)\)', r'\1', raw)), paths['pi_log'].name)
    fallback_fields = ('io_delay_ms', 'imu_source', 'imu_delay_ms')
    if any(k not in pi for k in fallback_fields):
        bench = read_mapping(paths['bench_meta']) if paths['bench_meta'].is_file() else {}
        record = (bench.get('firmware') or {}).get('rpi5') or {}
        revision_source = 'meta.yaml firmware.rpi5'
        if 'pi_session' in paths:
            # hil_bench_session records the status line followed by git log -1 --format=%H on the Pi.
            lines = read_mapping(paths['pi_session'])['pi_git']
            if isinstance(lines, list) and lines and re.fullmatch(r'[0-9a-fA-F]{40}', str(lines[-1])):
                sha = lines[-1].lower()
                if record.get('commit') and not sha.startswith(str(record['commit']).lower()):
                    raise InputError(f'Pi commit differs between {paths["pi_session"]} and {paths["bench_meta"]}')
                record = dict(record, commit=sha)
                revision_source = 'session.json pi_git'
        for k, (value, source) in recorded_plant_defaults(record, 'Pi').items():
            if k not in pi and (k != 'imu_delay_ms' or pi.get('imu_source') == 'plant'):
                observe(k, value, revision_source + ' ' + source)
    pbm = meta.get('controllers', {}).get(ctrl, {}).get('plant_by_mu') or {}
    plants = []
    for mu, plant in pbm.items():
        imu = meta.get('imu') or {}
        values = {**meta, **imu, **plant}
        values.setdefault('mu_hd', plant.get('mu', mu))   # S04 keys plant_by_mu by the scalar used for all wheels
        values.setdefault('imu_source', imu.get('source'))
        plants.append({k: plant_value(k, values.get(k)) for k in PLANT_FIELDS})
    # One Pi run can reproduce one of the friction cases evaluated by S04. Keep that whole case together.
    cases = [p for p in plants if p['mu_hd'] == pi.get('mu_hd')] or plants
    defaults = {}
    if any(p[k] is None for p in cases for k in fallback_fields):
        defaults = recorded_plant_defaults(meta.get('script') or {}, 'GA')
    for k in PLANT_FIELDS:
        values = [(p[k], 'meta.yaml') if p[k] is not None else defaults.get(k, (None, '?')) for p in cases]
        vals = [v for v, source in values]
        ga_source = ', '.join(dict.fromkeys(source for v, source in values))
        pi_source = ', '.join(dict.fromkeys(pi_sources.get(k, ['?'])))
        known = vals and None not in vals and k in pi
        add(k, vals, pi.get(k), known and all(v == pi[k] for v in vals),
            f'GA {ga_source} / Pi {pi_source}', kq=None if known else 'thieu')


def check_ga(add, meta, ctrl, paths):
    add('ga_tool_check', meta.get('tool_check'), True, meta.get('tool_check') is True, 'GA meta.yaml')
    add('GA controller', list(meta.get('controllers', {})), ctrl,
        ctrl == 'PID' and set(meta.get('controllers', {})) == {'PID'}, 'GA meta.yaml')
    if not paths['lock'].is_file() or not paths['main'].is_file():
        add('locked main phase', None, None, False, 'lock.yaml / meta_PID.yaml', kq='thieu')
        return
    lock = read_mapping(paths['lock'])
    main = read_mapping(paths['main'])
    if 'PID' not in lock['controllers']:
        add('locked PID controller', list(lock['controllers']), ctrl, False, 'lock.yaml')
        return
    locked = lock['controllers']['PID']
    run = main['run']
    add('tool-check PID main', lock['common']['tool_check'], main['controller'],
        lock['common']['tool_check'] is True and locked['tool_check'] is True and main['tool_check'] is True
        and set(lock['controllers']) == {'PID'} and main['controller'] == 'PID' and run['phase'] == 'main',
        'lock.yaml / meta_PID.yaml')
    for k in ('seeds', 'pop', 'n_gen'):
        v = locked[k]
        valid = (isinstance(v, list) and len(v) == 1 and type(v[0]) is int if k == 'seeds'
                 else type(v) is int and v > 0)
        add(f'locked {k}', v, run[k], valid and run[k] == v, 'lock.yaml / meta_PID.yaml run')
    for level in run.get('selection', {}).get('levels', []):
        n = level['budget_level']
        # S04 increases population and generation budget on alternate levels of the locked campaign.
        expected = (locked['pop'] * 2 ** ((n + 1) // 2), locked['n_gen'] * 2 ** (n // 2))
        observed = (level['pop'], level['generations'])
        add(f'main level {n} budget', expected, observed, expected == observed, 'meta_PID.yaml run.selection.levels')
    if 'phases' in meta:
        records = meta['phases']
        mains = [i for i, r in enumerate(records) if r['phase'] == 'main']
        complete = (len(mains) == 1 and records[mains[0]]['controller'] == 'PID'
                    and records[mains[0]]['seeds'] == locked['seeds']
                    and any(r['phase'] == 'trial' and r['controller'] == 'PID' for r in records[:mains[0]]))
        add('PID trial then locked main seeds', locked['seeds'], [records[i] for i in mains], complete,
            'meta.yaml phases / lock.yaml')


def y12_rows(a):
    rows = []

    def add(muc, ga, hil, ok, nguon, kq=None):
        rows.append(dict(muc=muc, phia_ga='' if ga is None else str(ga), phia_hil='' if hil is None else str(hil),
                         ket_qua=kq or ('khop' if ok else 'lech'), nguon=nguon))

    paths = run_inputs(a.ga, a.gain_file, a.log)
    for k in ('ack', 'pi_log'):
        arg = getattr(a, k)
        if arg and (not Path(arg).is_file() or Path(arg).resolve() != paths[k]):
            raise InputError(f'--{k.replace("_", "-")} must be {paths[k]} for this run')
    meta = read_mapping(paths['meta'])
    check_ga(add, meta, a.ctrl, paths)
    if a.ctrl != 'PID' or 'PID' not in meta.get('controllers', {}):
        return rows, meta
    compare_plants(add, meta, a.ctrl, paths)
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
        'gain_line_check.check: ' + '; '.join(g.get('why') or []), kq='thieu' if 'line_id' not in g else None)
    fws = read_events_fw(events)
    fw = fws[0] if len(fws) == 1 else None
    add('#fw (one line content per run)', None, fws, fw is not None, 'events #fw', kq='thieu' if not fws else None)
    ack = glc.read_ack(paths['ack'])
    if ack is None:
        add('#gain_ack', None, None, False, f'{paths["ack"]}: no ok=1 ack with ma=0', kq='thieu')
    else:
        for k, field in [('boot', 'run_boot'), ('applied_n', 'applied_n')]:
            known = ack.get(k) is not None and g.get(field) is not None
            add(f'#gain_ack {k}', g.get(field), ack.get(k),
                known and str(ack[k]).lower() == str(g[field]).lower(), str(paths['ack']),
                kq=None if known else 'thieu')
        same = ack.get('ctrl') == want['ctrl'] and ack.get('id') == str(want['id']) and all(
            n in ack and _bits(ack[n]) == want['gains'][n] for n in glc.NAMES[want['ctrl']])
        add('#gain_ack = gain file (id, ctrl, bits)', want['id'], ack.get('id'), same, str(paths['ack']))
        if fw is not None:
            sha = ack.get('sha', '')
            n = min(len(sha), len(fw[0]))
            add('#gain_ack sha/env = #fw', None, f'{ack.get("sha")}/{ack.get("env")} vs {fw[0]}/{fw[2]}',
                n >= 7 and sha[:n] == fw[0][:n] and ack.get('env') == fw[2], 'ack / events #fw')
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
    dll_files = compiled_files(a.agv, ga_c, sources)
    hil_files = dll_files if ga_c == hil_c else compiled_files(a.agv, hil_c, sources)
    files = sorted(set(dll_files) | set(hil_files))
    diff = git(a.agv, 'diff', '--name-only', ga_c, hil_c, '--', *files).split()
    add('control source revisions', esp['commit'], fw[0], True,
        'changed compiled files: ' + (', '.join(diff) if diff else 'none'), kq='bao')
    ini = git(a.agv, 'show', f'{hil_c}:platformio.ini')
    macros = env_macros(ini, fw[2])
    if 'CTRL_MODE' in macros:
        add('CTRL_MODE (boot controller of the env)', None, macros['CTRL_MODE'], True, 'running mode: #gain', kq='bao')
    imu = meta.get('imu')
    ga_rate = imu.get('rate_hz') if isinstance(imu, dict) else None
    add('IMU in the GA (no IMU = fail)', imu, None, isinstance(ga_rate, (int, float)) and ga_rate > 0,
        'meta.yaml imu', kq='thieu' if 'imu' not in meta else None)
    fw_rate, src = firmware_imu_rate(a.agv, hil_c, macros)
    flags = macros.keys() - {'CTRL_MODE'}
    if diff or flags:
        texts = {p: git(a.agv, 'show', f'{hil_c}:{p}') for p in hil_files}
        dll_text = texts if ga_c == hil_c else {p: git(a.agv, 'show', f'{ga_c}:{p}') for p in dll_files}
        try:
            changed, unverified, used_flags = control_source_diff(diff, dll_text, texts, flags)
            if changed or used_flags:
                left, ga_asm = controller_values(dll_text, {}, a.out)
                right, hil_asm = controller_values(texts, macros, a.out)
                proven = bool(ga_asm) and ga_asm == hil_asm and not unverified and not used_flags
                add('compiled control logic', ga_c, hil_c, proven,
                    f'host shim assembly, changed C source: {changed}, unverified sources: {unverified}, '
                    f'HIL control flags: {used_flags}', kq=None if proven else 'thieu')
                if ga_rate and ga_rate > 0:
                    left['imu_fusion_params()->t_age_us'] = round(1e6 / ga_rate) * 5 // 2  # simulate() overrides this
                for key in sorted(left.keys() | right.keys()):
                    add(f'control parameter {key}', left.get(key), right.get(key), left.get(key) == right.get(key),
                        f'initialized DLL sources / HIL env {fw[2]}')
        except (InputError, OSError) as exc:
            add('compiled control logic', ga_c, hil_c, False, str(exc), kq='thieu')
    add('IMU rate Hz', ga_rate, fw_rate, ga_rate is not None and fw_rate is not None and abs(ga_rate - fw_rate) < 1e-9,
        f'meta.yaml imu.rate_hz / {src}', kq='thieu' if ga_rate is None or fw_rate is None else None)
    import s02_metrics as sm
    log = sm.load_log(a.log)
    ii = log['_all'].get('imu_init')
    gv = log['_all'].get('g_valid')
    imu_ok = ii is not None and gv is not None and len(ii) and all(x == 0 for x in ii) and any(x == 1 for x in gv)
    add('IMU in the HIL run (imu_init 0 every line, g_valid 1 seen)', None, imu_ok, bool(imu_ok), a.log)
    return rows, meta


def cmd_y12(a):
    _make_dir(a.out)
    rows, _ = y12_rows(a)
    with open(os.path.join(a.out, 'y12.csv'), 'x', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=['muc', 'phia_ga', 'phia_hil', 'ket_qua', 'nguon'])
        w.writeheader()
        w.writerows(rows)
    bad = [r['muc'] for r in rows if r['ket_qua'] in ('lech', 'thieu')]
    code = FAIL if any(r['ket_qua'] == 'lech' for r in rows) else MISSING if bad else PASS
    res = dict(ok=not bad, khong_dat=bad, n_rows=len(rows), ga=os.path.abspath(a.ga), log=os.path.abspath(a.log),
               gain_file=os.path.abspath(a.gain_file), ctrl=a.ctrl, code=code,
               inputs=input_record(run_inputs(a.ga, a.gain_file, a.log)))
    with open(os.path.join(a.out, 'y12.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    write_stage_meta(a.out, [v['path'] for v in res['inputs'].values() if v['sha256'] is not None])
    for r in rows:
        print(f"{r['ket_qua']:5s} {r['muc']}: GA {r['phia_ga']} | HIL {r['phia_hil']}")
    print(f'#y12,ok={int(res["ok"])},khong_dat={json.dumps(bad, ensure_ascii=True)}')
    return code


# ── the chain (bộ kiểm chuỗi T11) ───────────────────────────────────────────────────────────────────────────────

def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def recompute_sender_map(frames, log, test):
    """The sender map s02_plant_ticks.py writes for this frame log and ESP32 log (S6T11-3); tests replace it."""
    import s02_plant_ticks
    return s02_plant_ticks.map_run(str(frames), str(log), test)[0]


# STOPPING keeps SWA on for stop_s after RUN (rpi5/run_lifecycle.py LifecycleConfig.stop_s, run_hil.py without --o1;
# hil_node._swa_bit): the DUT motors stay on t_cmd + STOP_HOLD_S after the sender t0 (S6T11-R3-1)
STOP_HOLD_S = 1.0
DATA_GAP_US = 20_000                  # §4.3 điều 3: 2 control periods (as s06_esp32_check.DATA_GAP_US)


def csv_rows(path, required=(), required_if_ok=()):
    """Rows of an analysis CSV (metrics.csv, runs.csv). S6T11-12 (Sol vòng 3): a row shorter or longer than the
    header is a damaged file (mã 2, CB1), not a metric that could not be computed. S6T11-R3-2: s02_metrics writes
    a broken run without its metric columns, so `required_if_ok` is checked only when a row has status ok."""
    with open(path, newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    names = reader.fieldnames or []
    need = list(required) + (list(required_if_ok) if any(r.get('status') == 'ok' for r in rows) else [])
    missing = [k for k in need if k not in names]
    if missing:
        raise InputError(f'{path}: missing columns {", ".join(missing)}')
    for i, r in enumerate(rows, start=2):
        if None in r or any(v is None for v in r.values()):
            raise InputError(f'{path}: line {i} has {len(r) - (None in r)} of {len(names)} fields '
                             '(row cut or extra fields)')
    return rows


def score_log(item, data, events, t0, test):
    import s02_ref
    from s06_esp32_check import seq_stream
    marks = []
    for line in glc.read_events(events) or []:
        tag, *pairs = glc.split_event(line)[1].split(',')
        marks.append((tag, dict(pair.split('=', 1) for pair in pairs if '=' in pair)))
    starts = [v for tag, v in marks if tag == '#run_start' or (tag == '#us' and v.get('ev') == 'start')]
    ends = [v for tag, v in marks if tag == '#run_end']
    first = {int(s.get('first_data_seq', s.get('first_seq'))) for s in starts if 'first_data_seq' in s or 'first_seq' in s}
    last = {int(e['last_data_seq']) for e in ends if 'last_data_seq' in e}
    if len(first) != 1 or len(last) != 1:
        item('HIL', 'unique start and end seq', False, [sorted(first), sorted(last)], MISSING)
        return
    lo, hi = first.pop(), last.pop()
    inside = sorted((r for r in data if lo <= int(r['log_seq']) <= hi), key=lambda r: int(r['log_seq']))
    seqs = [int(r['log_seq']) for r in inside] + [int(v['seq']) for tag, v in marks if 'seq' in v]
    span = seq_stream(seqs, lo, hi)
    item('HIL', 'DATA and event seq range', hi >= lo and not span['gaps'] and not span['dups'], span)
    end = ends[0]                       # repeated footers are outside the range
    start = next((s for s in starts if 'first_data_seq' in s), starts[0])
    prev = next((r for r in data if int(r['log_seq']) == lo - 1), {})
    for k in ('log_qdrop', 'log_send_err'):
        counts = [int(r[k]) for r in inside]
        if k in end:
            counts.append(int(end[k]))
        baseline = start.get(k, prev.get(k))
        if baseline is not None:
            counts.insert(0, int(baseline))
        run_count = next((v[k + '_run'] for tag, v in marks if tag in ('#run_stats', '#run_end')
                          and k + '_run' in v), None)
        changed = len(set(counts)) > 1 or (run_count is not None and int(run_count) != 0)
        proven = run_count is not None or (k in end and (baseline is not None or int(end[k]) == 0))
        item('HIL', k + ' delta', proven and not changed, (counts[:1], counts[-1:], run_count),
             FAIL if changed else MISSING)
    stamps = [int(r['timestamp_us']) for r in inside]
    if not stamps:
        item('HIL', 'DATA coverage', False, 'no in-range DATA', MISSING)
        return
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    item('HIL', 'DATA spacing <= 20 ms', all(0 < g <= 20000 for g in gaps), max(gaps, default=0),
         MISSING, 'khong_du_dieu_kien')
    # f8bd538: #us start names the first motor-on DATA and #run_end names the last one.
    # Use exactly those two DATA records when the firmware omits a marker timestamp.
    first_row, last_row = inside[0], inside[-1]
    begin, finish = start.get('timestamp_us'), end.get('timestamp_us')
    if (begin is None or finish is None or 'duration_s' not in start) and any('first_seq' in s for s in starts):
        # push_run_end() snapshots last_data_seq for both #us_end and #run_end on motor-off.
        us_last = {int(v['last_data_seq']) for tag, v in marks if tag == '#us_end' and 'last_data_seq' in v}
        item('HIL', 'motor-on DATA within firmware seq bounds',
             all(r['motor_on'] == '1' for r in inside) and us_last <= {hi}, (lo, hi, sorted(us_last)), MISSING)
    if begin is None and int(first_row['log_seq']) == lo and first_row['motor_on'] == '1':
        begin = stamps[0]
    if finish is None and int(last_row['log_seq']) == hi and last_row['motor_on'] == '1':
        finish = stamps[-1]
    planned = start.get('duration_s')
    have_bounds = begin is not None and finish is not None
    timed = (have_bounds and 0 <= stamps[0] - int(begin) <= 20000 and 0 <= int(finish) - stamps[-1] <= 20000
             and (planned is None or abs(int(finish) - int(begin) - float(planned) * 1e6) <= 20000))
    item('HIL', 'start/end DATA coverage and recorded duration (20 ms)', timed, (begin, finish, planned), MISSING,
         'khong_du_dieu_kien' if have_bounds else 'thieu_bang_chung')
    covered = test in s02_ref.GROUP_A and math.isfinite(t0) and stamps[0] <= t0 and (
        stamps[-1] >= t0 + s02_ref.t_cmd(test) * 1e6)
    item('HIL', 'DATA covers Pi sender schedule', covered, (stamps[0], stamps[-1], t0, test), MISSING)
    if planned is None:
        # S6T11-5 / S6T11-R3-1 (Sol vòng 3): without duration_s the firmware gives no planned length; the bench run
        # keeps SWA on through STOPPING, so motor-on DATA must reach t0 + t_cmd + STOP_HOLD_S (one DATA gap)
        hold = test in s02_ref.GROUP_A and math.isfinite(t0) and (
            stamps[-1] >= t0 + (s02_ref.t_cmd(test) + STOP_HOLD_S) * 1e6 - DATA_GAP_US)
        item('HIL', 'motor-on DATA through STOPPING (t_cmd + 1 s, no duration_s)', hold,
             (stamps[-1], t0, test, STOP_HOLD_S), MISSING, 'khong_du_dieu_kien')


def number(row, key):
    value = row.get(key)
    return float(value) if value not in (None, '') else math.nan


def chain_items(a):
    import s02_ref
    ga, bench, metrics = Path(a.ga), Path(a.hil), Path(a.metrics)
    log = bench / 'pi' / (a.run + '.csv')
    p = run_inputs(ga, a.gain_file, log)
    items, trace = [], {}

    def item(stage, check, ok, detail='', code=FAIL, reason='thieu_bang_chung'):
        items.append(dict(khau=stage, muc=check, ok=bool(ok), chi_tiet=str(detail), code=PASS if ok else code,
                          ly_do=reason if code == MISSING and not ok else ''))

    def exists(stage, path):
        item(stage, 'file ' + path.name, path.is_file(), path, MISSING)
        return path.is_file()

    def stage(stage_name, inputs, outputs, commit):
        trace[stage_name] = dict(input_files=[str(x) for x in inputs], output_files=[str(x) for x in outputs],
                                 commit=commit)

    meta = read_mapping(p['meta']) if exists('GA', p['meta']) else {}
    script = meta.get('script') or {}
    fw = meta.get('fwsim_build') or {}
    esp = fw.get('esp32') or {}
    digest = fw.get('dll_sha256')
    valid_digest = isinstance(digest, str) and re.fullmatch('[0-9a-fA-F]{64}', digest) is not None
    stage('fwsim', fw.get('sources') or [], [f'fwsim.dll sha256={digest}' if valid_digest else 'fwsim.dll'],
          esp.get('commit'))
    item('fwsim', 'DLL SHA-256 from fwsim_build.json', valid_digest, digest, MISSING)
    # S6T11-13 (Sol vòng 3): a fwsim_build.json left from an earlier build still has 64 hex digits; the DLL the
    # GA hashed itself is firmware.dll_sha256 of meta_PID.yaml (s04_ga.py), the two must agree
    main_fw = ((read_mapping(p['main']) if p['main'].is_file() else {}).get('firmware') or {})
    used = main_fw.get('dll_sha256')
    item('fwsim', 'fwsim_build.json DLL = DLL the GA ran (meta_PID.yaml firmware.dll_sha256)',
         valid_digest and isinstance(used, str) and used.lower() == digest.lower(), (digest, used), MISSING)
    item('fwsim', 'DLL firmware commit and source inputs', esp.get('commit') and fw.get('sources'),
         esp, MISSING)
    item('fwsim', 'DLL clean', esp.get('dirty') is False, esp, FAIL if 'dirty' in esp else MISSING)
    stage('GA', [meta.get('s03_run', ''), p['meta'], p['lock']], [p['main'], p['selected'], ga / 'pareto.csv'],
          script.get('commit'))
    item('GA', 'meta.yaml script commit, clean', script.get('commit') and script.get('dirty') is False,
         script, FAIL if script.get('dirty') else MISSING)
    item('GA', 'meta.yaml inputs (s03_run, imu, plant_seed)',
         all(meta.get(k) is not None for k in ('s03_run', 'imu', 'plant_seed')), p['meta'], MISSING)
    for path in (p['lock'], p['main'], ga / 'pareto.csv'):
        exists('GA', path)
    if meta:
        def ga_item(check, left, right, ok, source, kq=None):
            item('GA', check, ok, (left, right, source), MISSING if kq == 'thieu' else FAIL)
        check_ga(ga_item, meta, a.ctrl, p)
    if exists('GA', p['selected']) and a.ctrl == 'PID' and 'PID' in meta.get('controllers', {}):
        selected = latest_send_row(p['selected'], a.ctrl)
        need = [n + suffix for n in SCHEMA['selected']['gains'][a.ctrl] for suffix in ('', '_f32')]
        item('GA', 'schema selected.csv (7 gains + _f32)', all(selected.get(n) for n in need), p['selected'])

    session = bench / 'session.json'
    run = {}
    if exists('HIL', session):
        matches = [r for r in read_mapping(session)['runs'] if r['name'] == a.run]
        if len(matches) != 1:
            raise InputError(f'{session}: expected one --run {a.run!r}')
        run = matches[0]
    args = shlex.split(run.get('args', ''))
    tests = [arg.partition('=')[2] if '=' in arg else args[i + 1] for i, arg in enumerate(args)
             if arg == '--test' or arg.startswith('--test=')]
    test = tests[0] if len(tests) == 1 else None
    item('HIL', 'session group A test', test in s02_ref.GROUP_A, tests, FAIL if tests else MISSING)
    hmeta_path = p['bench_meta']
    hmeta = read_mapping(hmeta_path) if exists('HIL', hmeta_path) else {}
    boards = hmeta.get('firmware') or {}
    commits = {}
    for board in ('rpi5', 'h7', 'esp32'):
        rec = boards.get(board) or {}
        commits[board] = rec.get('commit')
        item('HIL', f'meta.yaml firmware.{board} commit, dirty false',
             rec.get('commit') and rec.get('dirty') is False, rec, FAIL if rec.get('dirty') else MISSING)
    inputs = hmeta.get('inputs') or hmeta.get('input_files') or hmeta.get('dau_vao')
    item('HIL', 'meta.yaml inputs', bool(inputs), inputs, MISSING)
    stage('HIL', [session, hmeta_path, p['gain_file']], [p['frames'], p['pi_log'], log, bench / 'bench_summary.json'],
          json.dumps(commits))
    sender_commit = (hmeta.get('script') or {}).get('commit') or hmeta.get('commit')
    stage('gain', [p['selected'], p['gain_file']], [p['ack'], p['events']],
          json.dumps(dict(gain_send=sender_commit, esp32=commits['esp32'])))
    item('gain', 'meta.yaml bench script commit', sender_commit, hmeta_path, MISSING)
    if exists('gain', p['gain_file']):
        glc.load_gain_file(p['gain_file'])
        item('gain', 'schema gain file', True, p['gain_file'])
    if exists('gain', p['ack']):
        item('gain', '#gain_ack ok=1, ma=0', glc.read_ack(p['ack']) is not None, p['ack'])
    if run.get('gain_ack', {}).get('gain_sha256'):
        item('gain', 'session gain snapshot', run['gain_ack']['gain_sha256'] == sha256_file(p['gain_file']),
             run['gain_ack'])
    exists('HIL', bench / 'bench_summary.json')
    if exists('HIL', p['frames']):
        man = frame_manifest(p['frames'])
        item('HIL', 'schema frame log proto', man.get('proto') == SCHEMA['frames']['proto'], man.get('proto'))
    summary = Path(str(log) + '.summary.json')
    seg = Path(str(log) + '.segments.csv')
    stage('logger', [session, hmeta_path], [log, p['events'], summary, seg], commits['rpi5'])
    exists('logger', seg)
    have_events = exists('logger', p['events'])
    data = []
    if exists('logger', log):
        with log.open(newline='', encoding='utf-8-sig') as f:
            reader = csv.DictReader(f)
            valid_header = reader.fieldnames == LOGGER_COLUMNS
            item('logger', 'CSV columns and wheel order', valid_header, reader.fieldnames)
            if valid_header:
                data = list(reader)
    if exists('logger', summary):
        summ = read_mapping(summary)
        item('logger', 'strict, matched header, closed',
             all(summ.get(k) == SCHEMA['logger'][k] for k in ('mode', 'header', 'status')), summary)
        digest = summ.get('files', {}).get('csv', {}).get('sha256')
        item('logger', 'CSV matches logger sha256', digest and log.is_file() and digest == sha256_file(log),
             digest, FAIL if digest else MISSING)

    rc, mc, cj = (metrics / n for n in ('runs.csv', 'metrics.csv', 'metrics_columns.json'))
    mp = metrics / 'meta.yaml'
    analysis = read_mapping(mp) if exists('phan tich', mp) else {}
    commit = (analysis.get('script') or {}).get('commit') or analysis.get('commit')
    inputs = analysis.get('inputs') or analysis.get('input_files') or []
    if isinstance(inputs, dict):
        inputs = list(inputs.values())
    if isinstance(inputs, str):
        inputs = [inputs]
    recorded = {(metrics / name).resolve() for name in inputs}
    stage('phan tich', [rc, log], [mp, mc, cj], commit)
    item('phan tich', 'meta.yaml commit', bool(commit), commit, MISSING)
    have_runs = exists('phan tich', rc)
    have_metrics = exists('phan tich', mc)
    t0 = math.nan
    cols = SCHEMA['metrics']['columns']
    metrics_rows = csv_rows(mc, cols[:5], cols[5:]) if have_metrics else []
    if have_runs and have_metrics:
        runs = [r for r in csv_rows(rc) if r['run_id'] == a.run]
        scored = [r for r in metrics_rows if r['run_id'] == a.run]
        if len(runs) != 1 or len(scored) != 1:
            raise InputError(f'expected one --run {a.run!r} in {rc} and {mc}, found {len(runs)} and {len(scored)}')
        item('phan tich', 'unique run_id in runs.csv and metrics.csv', True, a.run)
        r, m = runs[0], scored[0]
        source = metrics / r['file']
        item('phan tich', 'meta.yaml inputs', {source.resolve(), rc.resolve()} <= recorded, inputs, MISSING)
        item('phan tich', 'metric input = HIL log byte for byte (sha256)',
             source.is_file() and log.is_file() and sha256_file(source) == sha256_file(log), source)
        item('phan tich', 'platform, controller and test of this run',
             all(row['platform'].lower() == 'hil' and row['controller'] == a.ctrl and row['test_id'] == test
                 for row in (r, m)), (a.run, test, a.ctrl), FAIL if test else MISSING)
        item('phan tich', 'metrics.csv row status ok', m['status'] == 'ok', m['status'])
        # s02_metrics derives its sender map name from plant_file (or the analyzed CSV's stem).
        plant_file = (r.get('plant_file') or '').strip()
        plant = metrics / plant_file if plant_file else source.with_name(source.stem + '_plant.csv')
        mp_sender = plant.with_name(plant.stem + '_map.json')
        trace['phan tich']['input_files'] = [str(f) for f in (rc, source, mp_sender)]
        sender = {}
        if mp_sender.is_file():
            sender = read_mapping(mp_sender)
            expected = dict(esp_log=log.name, frame_log=p['frames'].name, test=test or r['test_id'])
            for key, value in expected.items():
                if sender.get(key) != value:
                    raise InputError(f'{mp_sender}: {key}={sender.get(key)!r}, expected {value!r} for {a.run}')
            # S6T11-3 (Sol vòng 3): the map records file names only, and two sessions run by the same guide both
            # write T11.csv / T11_frames.npz; a map of another session passes the name check. Recompute the map
            # from this run's frame log and ESP32 log and require the same result (CB1: wrong file, mã 2).
            if p['frames'].is_file() and log.is_file():
                again = recompute_sender_map(p['frames'], log, test or r['test_id'])
                same = again.get('ok') is sender.get('ok') and (
                    sender.get('ok') is not True
                    or abs(number(again, 'sender_t0_us') - number(sender, 'sender_t0_us')) <= 0.5)
                if not same:
                    raise InputError(f'{mp_sender}: not computed from {p["frames"].name} and {log.name} of this '
                                     f'run (recomputed ok={again.get("ok")} sender_t0_us={again.get("sender_t0_us")}'
                                     f', file ok={sender.get("ok")} sender_t0_us={sender.get("sender_t0_us")})')
        t0 =number(sender, 'sender_t0_us') if sender.get('ok') is True else math.nan
        item('phan tich', 'sender t0', m.get('t0_metric_method') == 'sender' and math.isfinite(t0)
             and abs(number(m, 't0_metric_us') - t0) <= 0.5, (mp_sender, m.get('metric_reason')), MISSING)
        window, count = number(m, 'window_s'), number(m, 'window_rows')
        stop = s02_ref.t_cmd(test) if test in s02_ref.GROUP_A else 0
        stamps = sorted({int(r['timestamp_us']) for r in data if r['motor_on'] == '1'
                         and 1e6 - 0.001 <= int(r['timestamp_us']) - t0 <= stop * 1e6 + 0.001})
        valid = len(stamps) >= 2 and len(stamps) == count and math.isclose(
            window, (stamps[-1] - stamps[0]) / 1e6, rel_tol=REL_CSV)
        item('phan tich', 'valid metric window', valid and count.is_integer() and count >= 2,
             (window, count), MISSING)
        missing = [k for k in COMPARED[:8] if not math.isfinite(number(m, k))]
        item('phan tich', 'finite required metrics', not missing, missing, MISSING)
    if exists('phan tich', cj):
        wrong = metric_schema_errors(read_mapping(cj))
        item('phan tich', 'metrics schema version and units', not wrong, wrong)
    if data and have_events:
        score_log(item, data, p['events'], t0, test)
    else:
        item('HIL', 'DATA coverage', False, log, MISSING)

    for name, folder, result_file in (('dap an', Path(a.dap_an), 'result.json'), ('Y12', Path(a.y12), 'y12.json')):
        provenance = folder / 'meta.yaml'
        record = read_mapping(provenance) if exists(name, provenance) else {}
        result = folder / result_file
        stage(name, record.get('inputs') or [], [provenance, result], record.get('commit'))
        item(name, 'meta.yaml commit and inputs', record.get('inputs') and record.get('commit'), provenance, MISSING)
        if exists(name, result):
            report = read_mapping(result)
            if name == 'Y12':
                for k, expected in dict(ga=ga, log=log, gain_file=p['gain_file']).items():
                    if Path(report[k]).resolve() != expected.resolve():
                        raise InputError(f'{result}: wrong {k} for this run')
                if report['ctrl'] != a.ctrl or report['inputs'] != input_record(p):
                    raise InputError(f'{result}: inputs differ from GA, gain or bench records of {a.run}')
            item(name, result_file + ' ok', report['ok'] is True, report.get('khong_dat') or report.get('why'),
                 MISSING if report.get('code') == MISSING else FAIL)
    return items, trace


def cmd_chuoi(a):
    for name in ('ga', 'hil', 'metrics', 'dap_an', 'y12'):
        if not Path(getattr(a, name)).is_dir():
            raise InputError(f'--{name.replace("_", "-")}: directory does not exist: {getattr(a, name)}')
    if not Path(a.gain_file).is_file():
        raise InputError(f'--gain-file: file does not exist: {a.gain_file}')
    _make_dir(a.out)
    items, trace = chain_items(a)
    bad = [f"{x['khau']}: {x['muc']}" for x in items if not x['ok']]
    res = dict(ok=not bad, khong_dat=bad, items=items, schema=SCHEMA,
               gioi_han=['one functional run, not statistics (spec S06 T11)',
                         'When duration_s or a marker timestamp_us is absent, the firmware seq bounds, DATA '
                         'timestamps and sender schedule establish coverage. Independent marker time or total '
                         'planned duration is available only when recorded.',
                         'GA side read from what the GA recorded (meta.yaml, fwsim_build); a DLL rebuilt later is '
                         'not seen here'])
    with open(os.path.join(a.out, 't11.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1, default=str)
    with (Path(a.out) / 't11.csv').open('x', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=('stage', 'input_files', 'output_files', 'commit', 'check', 'ok'))
        writer.writeheader()
        for entry in items:
            name = entry['khau']
            info = trace[name]
            writer.writerow(dict(stage=name, input_files=json.dumps(info['input_files'], ensure_ascii=False),
                                 output_files=json.dumps(info['output_files'], ensure_ascii=False),
                                 commit=info['commit'], check=entry['muc'], ok=entry['ok']))
    for x in items:
        print(f"{'dat ' if x['ok'] else 'KHONG'} {x['khau']}: {x['muc']}")
    print(f'#t11,ok={int(res["ok"])},khong_dat={len(bad)}')
    a.reasons = [i['ly_do'] for i in items if i['code'] == MISSING]
    return FAIL if any(i['code'] == FAIL for i in items) else MISSING if bad else PASS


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
        code = {'dap-an': cmd_dap_an, 'y12': cmd_y12, 'chuoi': cmd_chuoi}[a.cmd](a)
        return report_result(code, getattr(a, 'reasons', ()))
    except (InputError, EOFError, OSError, ValueError, KeyError, IndexError, TypeError, AttributeError,
            OverflowError, yaml.YAMLError, configparser.Error, BadZipFile, csv.Error) as e:
        print(f'#loi,{type(e).__name__}: {e}', file=sys.stderr)
        return BAD


if __name__ == '__main__':
    sys.exit(main())
