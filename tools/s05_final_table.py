#!/usr/bin/env python3
"""
s05_final_table.py: tv_duty of a final-check run from the ESP32 log, and the fixed comparison table of
the final check (S05 v3.8 section 4.7, G-01; C9 and C10 of section 8.1). THESIS asked 11/11/2026
(session local_082bcf30, Liam approved S05 v3.8 there); Liam 11/11 CODE local_b905f2ba: "viec thesis
nho ban lam di". Design and the check on a real run: CLAUDE_THESIS
03_CODE/docs/2026-11-11_tv_duty_va_bang_so_S05.md.

tv_duty (S03 Y3, S05 4.7 (1)), from the cumulative firmware counters dpwm_fl..dpwm_rr of the ESP32 log
(AGV 54b7269: vel_ctrl_applied() adds |pwm_k - pwm_k-1| after motor_set(), only while the motor is on):
  t = 0     the first data line with run_active = 1 (motor on and a VALID trajectory: the command pose
            starts there, pos_ctrl.h); it must follow a line with run_active = 0 whose log_seq is the
            one before (on HIL, a gap within EDGE_MAX_MS is allowed). A supplied camera t0_log_us
            must equal the timestamp of that edge in the same logger segment.
  t_end     t = 0 + the scored duration (camera: t_end_union, HIL: t_end)
  a, b      the first and the last data line with t = 0 <= timestamp_us <= t_end, motor_on = 1
  tv_duty = sum over 4 wheels (dpwm(b) - dpwm(a)) / PWM_MAX / ((t_b - t_a) s)        [1/s]
  no number (tv_duty empty, reason given) when:
    - the end gap t_end - t_b is above EDGE_MAX_MS (lines lost at the end);
    - tick(b) - tick(a) != log_seq(b) - log_seq(a): log_seq counts every pushed line (data lines,
      motor-off lines, the three '#run_end' lines of an on -> off edge), tick counts the motor-on
      control ticks, so they differ iff the motor was off at some tick in the window;
    - tick or log_seq not strictly increasing over the window lines (counter reset by
      vel_ctrl_set_mode or a reboot);
    - a line with motor_on = 0 or run_active = 0 inside the window;
    - more than one run_active rising edge in the file (one file = one run, CG7);
    R134 package (Liam 14/11 CODE_R134 local_eb9f3b5c "duyet goi sua code fix/r134-answers"; S05 v3.13-v3.17
    4.7 (iv), RS-5, RS2-15, R3V-9; CLAUDE_THESIS 03_CODE/docs/2026-11-14_Tra_loi_THESIS_R134_R130_S06B_v1.md):
    - the tail (RS-5, R134C-4): the data line right after b in the normalized lines is missing, in
      another logger segment, has log_seq != log_seq(b) + 1, motor_on = 0, tick != tick(b) + 1, or a time
      below t_end (the motor may have stopped between b and t_end);
    - timestamp_us not strictly increasing over the window lines, or the window lines in more than one
      segment of agv_logger.py (<log>.segments.csv, when it is there): a DUT restart (RS2-15);
    - boot (S05 4.7 (iv), R3V-9, R134C-1): no '#gain_running' answer of gain_send.py --query just before
      AND just after the run (file ending with '#ket_qua,ma=0', one answer line), two different boot or
      MAC values, or a boot other than the one of the run's '#us,ev=start' line (first_seq = first
      motor-on data line; AGV 16702ff main.c 354): an old answer, another board, or a restart (the answer
      is paired with its question by the nonce tx, gain_send.py; req_id is 0 for a query, gain_rx.c 114);
    - no '#gain' line of the run: first_seq = the log_seq of the first motor-on data line, next to the
      run's '#us,ev=start', all copies agreeing except line_drop (S05 6.3, R134C-2, -5; events file
      <log>.events.txt of agv_logger.py; gain_line_check.run_start).
    - B8-1 B81-14 (S05 v3.20 4.7 (iv), C9 (d); CODE 14/11 to CODE_R134): the '#gain_ack' answer of the
      gain setting (saved gain_send.py output, --gain-ack / --gain-ack-name) missing, not ok, or with a boot
      or MAC other than the two query answers, or an id other than the run's '#gain' line
      (gain_line_check.ack_problem). Every final run has an ack, the initial gain too (R134C5-3; Liam 14/11
      CODE_R134 "Bat buoc ack moi luot (Recommended)": gain set from a file with --gain-file).
    Table (R134C4-2, R134C5-1, -2, -3): rows outside the campaigns set apart; the campaign rows go through the row
    checks of rq3_log summary; every judged final run must show its evidence at run level (run_evidence_problem:
    two answers that are two questions, of the row's boots, and a readable ack of the question's boot, MAC and
    running id), else the table stops (exit 2). tv_duty may still have no number for its own reasons.
    R134C6-1 (Codex round 6; Liam 15/11 CODE_R134 "Tham so cua lenh bang (Recommended)"): and the run's '#gain'
    line is the gain file of its set, bit for bit, the file id = the running id of the question before: A, B the
    file of S05_freeze.csv (sha256 checked), the initial gain the file of --init-gain <ctrl>=F; no file for the
    set stops the table too. R134C7-1, -2, -3 (round 7; Liam 15/11 "Kiem gain moi doan (Recommended)"): the '#gain'
    line of every motor-on stretch of the log, the running id of the question after = the file id; a frozen file
    that cannot be proved rejects the judged runs of that set (R134C7-2); a relative frozen name takes the first
    candidate (dataset folder, then working folder) whose sha256 matches. The files and their sha256 go to S05_final_gain_files.csv and S05_final_runs.csv.
    The data lines are read by gain_line_check.read_esp32_log (R134C-3, S05 6.3): lines marked
    'duplicate' in <log>.segments.csv dropped (counted, tv_rows_dropped), 'conflict' / 'ambiguous'
    refused; without the sidecar two lines with one log_seq are refused.
    The two last checks are skipped only by the 'tv' command with --no-boot / --no-gain-line (tool tests,
    old runs), never in 'table'.
  The timestamp of a line is t_now at the top of the control loop; the counter of that line already
  holds the step applied in the same loop (vel_ctrl_applied before push_log), so both ends carry the
  same in-loop delay and it cancels in the difference.

Comparison table (4.7 (2)): from m7_tuning_log.csv rows of stage 'final' (car, platform HW) and
'final_hil' (HIL); gain set from the prefix of gain_set_id (RQ2-INIT-<ctrl> = khoi_dau, A-<ctrl> = A,
B-<ctrl> = B); condition from 'trajectory' (O1-F02, O1-F05, O1-F08, O1-K1, O1-K2); valid = run_outcome
dat / khong_dat / chua_ket_luan (hong_he_do out). Per run, from <results_dir>/<--score-name> (the JSON of
hil_o1_score.py, or of the camera scorer with the same keys; a floor final run, whose primary number comes from the
fast path or the full chain (S05 v3.67), from the file under its results_dir with the row's gate_json_sha256,
rq3_log.h0_file) and the run's logged ESP32 CSV (older rows: <results_dir>/<--esp32-name>):
  e_perp_max                         e_perp_max
  e_theta_lane_max_deg               figure 8 only (K1, K2 compare the command heading only, O1 3.7)
  e_theta_cmd_max_deg                figure 8: e_theta_cmd_max_deg; K1, K2: e_theta_start_max_deg
                                     [CACH HIEU: the K-lane command heading is the start heading]
  e_s_absmax                         e_s_absmax
  e_trk_max                          e_trk_max
  tv_duty                            tv_duty_esp32() above (NOT the scorer's tv_duty_h7_1khz)
  flag                               HIL: track_err_frames > 0; camera: n_back_frames > 0
t_end on the ESP32 clock (S05 4.7 (i), RS-4; Liam 14/11 CODE_RS4 local_c3031475, Q4 "Giữ công thức, ghi sai
lệch (Recommended)"; design 03_CODE/docs/2026-11-14_Thiet_ke_RS4_so_phien_MOSI_v1.md section 10): the window
end stays t = 0 + t_end on the ESP32 log; each HIL run reports the estimated error of that end,
  t_end_err_ms = t_end x (|esp_pi_ppm| + ESP_PPM_NOISE + |pi_period_ppm|) x 1e-3
esp_pi_ppm: the ESP32 / Pi rate estimate of the run (score edge_map, from the logger WiFi packets);
pi_period_ppm: the Pi step period against the nominal 1 ms (score key if present, else PI_PERIOD_PPM_BOUND);
no esp_pi_ppm (or not finite): S05 v3.24 4.7 (i) (B81R2-1, B81R3-1, B81R3-2; Liam 14/11 THESIS_B8 "Duyệt, kiểm
ở B8-1b (Recommended)"), the multiplicative bound
  t_end_err_ms = t_end x [(1 + e_max) (1 + |pi_period_ppm| 1e-6) - 1] x 1e3,  e_max = (1 + rho) / (1 - rho) - 1
with rho = MAPPER_RHO_PPM 1e-6 (the mapper P1 assumes ESP32 / H7 and Pi / H7 both in [1 - rho, 1 + rho],
hil_edge_map.RHO_MAX_PPM; a test checks the two agree), e_max = 2002.002 ppm; about 24.17 ms at 12 s with
pi_period_ppm = -12; an assumed bound, not a measurement. pi_period_ppm missing there too: PI_PERIOD_PPM_BOUND, as in
the other branch (Liam 15/11 CODE_RS4 local_3b1a170b, "Cận 100 ppm (Recommended)"). Before 15/11 this branch was
2000 ppm added (2 x t_end ms, S05 v3.20). A pi_period_ppm that is not finite counts as missing. Report only; the
line choice is unchanged. Car runs:
the camera clock goes to the ESP32 through C7b, not here (column empty, 'xe: C7b').

Each cell (controller x condition x platform x gain set): n_valid, n_dat / n_khong_dat / n_chua_ket_luan,
n_flag, n_cat_t1 (runs khong_dat by the exception before t1, O1 3.5 R2V-4; R134C4-6), and per quantity median and max over the valid runs that have a number, n_m, and the reason of
every valid run without a number. The quantity list is fixed here (do not change after seeing numbers).

  python tools/s05_final_table.py tv --log <esp32 csv> --t-end <s> --query-before F --query-after F
      [--gain-ack A] [--no-boot] [--no-gain-line]   (F: stdout of gain_send.py --query, with its '#gain_running'
      line; A: stdout of gain_send.py setting the set, with its '# ack' line)
  python tools/s05_final_table.py table [--dataset 05_DATA/M7_dataset] --out <dir>
      [--score-name score.json] [--esp32-name esp32.csv] [--query-before-name F] [--query-after-name F]
      [--gain-ack-name gain_ack.txt] [--init-gain PID=F] [--init-gain LADRC=F]
  table reads both query replies from the paths and SHA-256 values in the tuning log.
  table writes <out>/S05_final_table.csv (one row per cell and quantity), S05_final_table.md (the
  three gain sets side by side), S05_final_runs.csv (the value of every valid run: appendix) and
  S05_final_gain_files.csv (gain file and sha256 of every set; R134C6-1).
Last line: #ket_qua,ma=0 done / 2 error.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import sys
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gain_line_check as glc      # noqa: E402  ('#gain' lines of the events file)
DEFAULT_DATASET = os.path.normpath(os.path.join(HERE, '..', '..', '..', '05_DATA', 'M7_dataset'))
PWM_MAX = 1000                     # AGV motor.h
EDGE_MAX_MS = 20.0                 # [DE XUAT, khoa o C10] two log periods at 100 Hz
WHEELS = ('dpwm_fl', 'dpwm_fr', 'dpwm_rl', 'dpwm_rr')
CONDITIONS = ('O1-F02', 'O1-F05', 'O1-F08', 'O1-K1', 'O1-K2')
PLATFORMS = (('HW', 'xe', 'final'), ('HIL', 'HIL', 'final_hil'))
GAIN_SETS = ('khoi_dau', 'A', 'B')
CONTROLLERS = ('PID', 'LADRC')
QUANTITIES = ('e_perp_max', 'e_theta_lane_max_deg', 'e_theta_cmd_max_deg', 'e_s_absmax', 'e_trk_max',
              'e_bao_max', 'e_bao_phys_max', 'tv_duty')
GATE_RUN_FIELDS = [f'g{i}_{k}' for i in range(1, 6) for k in ('q', 'lo', 'hi', 'state')]
GATE_COUNTS = [f'n_g{i}_dat' for i in range(1, 6)]
# Scalar outputs of evaluate_v7/evaluate_k, o1_gate_eval and hil_o1_score, beyond the table quantities.
APPENDIX_QUANTITIES = (
    'v', 'T', 'T_r', 'T_cmd', 'S', 't_deadline', 't_end', 't_progress', 't_first_track_err', 'log_end_t',
    'track_err_frames', 'n_upper_frames', 'n_back_frames', 'g4_tie_frames', 'e_perp_max_cens', 'e_perp_global_max',
    'e_meas_perp_max', 'e_theta_start_max_deg', 'ds_absmax', 'ds_max', 'ds_min', 'e_perp_rms', 'e_trk_rms',
    'e_do_max', 'stop_dist_end', 'stop_dist_origin', 'stop_heading_err_deg', 'stop_x', 'stop_y', 's_car_end',
    'sat_frac', 'sat_any_frac', 'tv_duty_h7_1khz', 'k0', 'k_run', 't0_step', 'frames_scored', 'pi_period_ppm',
    'pi_period_n', 'miso_crc_bad', 'miso_empty',
)
HIL_SCORE_BLOCKS = ('edge_map', 'start_pose', 'pi_period_steps', 'imu_noise', 'gate_v3')
VALID = ('dat', 'khong_dat', 'chua_ket_luan')
# t_end error (S05 4.7 (i), Liam 14/11 CODE_RS4 Q4)
# ESP_PPM_NOISE: noise of the per-run esp_pi_ppm estimate, an estimate of Claude (not a bound). Source (recomputed
# 15/11 with esp_clock_ppm at hil b907d98 on CLOSED_LOOP/2026-11-13_run*/pi/*.raw.jsonl; design RS-4 section 18.2):
# "12 runs of 13/11, -52..+31 ppm" (hil 4a5572d) is in the sign before B81-20 (f_Pi / f_ESP - 1); the 12 files of
# run06-run09 and those of run07-run10 both give -52.4..+30.9 (which 12 was not recorded); in the current sign
# (> 0 when the ESP32 runs fast) -30.9..+52.4 ppm; all 36 files of 13/11: -45.2..+52.4 ppm.
ESP_PPM_NOISE = 50.0
PI_PERIOD_PPM_BOUND = 100.0        # [DE XUAT] when the score has no pi_period_ppm (run14: -12 / -12 / -13 ppm)
MAPPER_RHO_PPM = 1000.0            # = hil_edge_map.RHO_MAX_PPM (L100); no esp_pi_ppm: e_max from it (S05 v3.24)
ESP_PI_EMAX_PPM = ((1.0 + MAPPER_RHO_PPM * 1e-6) / (1.0 - MAPPER_RHO_PPM * 1e-6) - 1.0) * 1e6   # 2002.002 ppm


def _finite(v):
    try:
        return v is not None and math.isfinite(float(v))
    except (TypeError, ValueError, OverflowError):               # OverflowError: an int too big for a float
        return False


def t_end_err_ms(t_end_s, esp_pi_ppm=None, pi_period_ppm=None):
    """Estimated error (ms) of t = 0 + t_end on the ESP32 log of a HIL run (module docstring), and its source.
    t_end not finite or < 0, or a result that is not finite: no number (Codex B8C-R1-6)."""
    if not _finite(t_end_s) or float(t_end_s) < 0:
        return None, 'khong co t_end'
    t = float(t_end_s)
    if not _finite(pi_period_ppm):
        pi_period_ppm = None
    pi = PI_PERIOD_PPM_BOUND if pi_period_ppm is None else abs(float(pi_period_ppm))
    pi_src = 'can Pi' if pi_period_ppm is None else 'pi_period_ppm'
    if not _finite(esp_pi_ppm):
        v = t * ((1.0 + ESP_PI_EMAX_PPM * 1e-6) * (1.0 + pi * 1e-6) - 1.0) * 1e3
        src = f'khong co esp_pi_ppm: can e_max {ESP_PI_EMAX_PPM:.3f} ppm (gia dinh) x {pi_src}'
    else:
        src = 'esp_pi_ppm + nhieu + ' + pi_src
        v = t * ((abs(float(esp_pi_ppm)) + ESP_PPM_NOISE + pi) * 1e-3)
    return (v, src) if math.isfinite(v) else (None, 'khong co so huu han')


# ---------------------------------------------------------------- tv_duty
def _int(v):
    try:
        return int(str(v))
    except (TypeError, ValueError):
        # Accept an integral decimal representation, while rejecting fractional counters.
        try:
            n = float(v)
        except (TypeError, ValueError, OverflowError):
            return None
        return int(n) if n.is_integer() else None


def read_esp32_log_info(path):
    """(data lines, lines dropped as marked duplicates): the one reader shared with gain_line_check.py
    (R134C-3; S05 6.3, L92): <path>.segments.csv when there, else two lines with one log_seq refused."""
    return glc.read_esp32_log_info(path)


def read_esp32_log(path):
    return glc.read_esp32_log(path)


def read_query(path):
    """'#gain_running' fields of a gain_send.py --query output file, or None (gain_line_check.read_query:
    exactly one answer line and the last line '#ket_qua,ma=0', R134C-1)."""
    return glc.read_query(path)


def read_boot(path):
    """boot of read_query(path), or None."""
    q = glc.read_query(path)
    return q['boot'] if q else None


def read_events(log_path):
    """'#' lines of <log>.events.txt (gain_line_check.read_events), or None without the file."""
    return glc.read_events(log_path + '.events.txt')


def tv_duty_esp32(rows, t_end_s, edge_max_ms=EDGE_MAX_MS, t0_us=None, queries=None, events=None,
                  check_boot=True, check_gain_line=True, ack=None):
    """tv_duty of one run from its ESP32 log lines (dicts of strings, read_esp32_log). Returns a dict with
    tv_duty (None when no number) and every check; 'reason' says why there is no number.
    queries: (before, after) read_query dicts of the gain_send --query answers around the run (None =
    missing); events: read_events of the run (None = no events file); ack: gain_line_check.read_ack of the
    gain setting (None = missing; B81-14, checked with the boot).
    check_boot / check_gain_line False skip those two checks (tool tests, old runs; never for the table)."""
    out = dict(tv_duty=None, reason='', edge_max_ms=edge_max_ms)
    need = ('timestamp_us', 'tick', 'log_seq', 'motor_on', 'run_active') + WHEELS
    if not rows or any(k not in rows[0] for k in need):
        out['reason'] = 'log thieu cot ' + ','.join(k for k in need if not rows or k not in rows[0])
        return out
    ts = [_int(r['timestamp_us']) for r in rows]
    if None in ts:
        out['reason'] = 'timestamp_us khong phai so nguyen'
        return out
    if any(r.get('run_active') not in ('0', '1') for r in rows):
        out['reason'] = 'run_active khong phai 0/1: khong xac minh duoc canh len duy nhat'
        return out
    ra = [r['run_active'] == '1' for r in rows]
    rises = [i for i in range(len(rows)) if ra[i] and (i == 0 or not ra[i - 1])]
    out['n_run_active_rises'] = len(rises)
    if len(rises) != 1:
        out['reason'] = f'{len(rises)} lan run_active len trong file (can dung 1)'
        return out
    i0 = rises[0]
    if i0 == 0:
        out['reason'] = 'dong dau file da run_active = 1: khong thay canh len'
        return out
    prev, first = rows[i0 - 1], rows[i0]
    if prev.get('_segment') != first.get('_segment'):
        out['reason'] = 'canh run_active qua hai doan logger'
        return out
    prev_seq, first_seq = _int(prev['log_seq']), _int(first['log_seq'])
    if None in (prev_seq, first_seq) or first_seq <= prev_seq or ts[i0] <= ts[i0 - 1]:
        out['reason'] = 'log_seq hay timestamp_us khong xac dinh duoc canh run_active'
        return out
    contiguous = first_seq == prev_seq + 1
    gap_ms = (ts[i0] - ts[i0 - 1]) / 1000
    out.update(t0_edge_contiguous=contiguous, t0_edge_gap_ms=gap_ms)
    # S05 §4.7(i): a car score supplies t0_log_us and needs the preceding line.
    # On HIL a short gap at the edge is permitted.
    if not contiguous and (t0_us is not None or gap_ms > edge_max_ms):
        out['reason'] = f'mat dong o canh t = 0 ({gap_ms:.1f} ms)'
        return out
    if t0_us is not None and t0_us != ts[i0]:
        out['reason'] = f't0_log_us {t0_us} khac timestamp_us {ts[i0]} o canh run_active'
        return out
    out['t0_src'] = 'run_active_edge' if t0_us is None else 'given'
    t0_us = ts[i0]
    t_end_us = t0_us + t_end_s * 1e6
    out.update(t0_us=t0_us, t_end_s=t_end_s)
    win = [i for i in range(len(rows)) if t0_us <= ts[i] <= t_end_us]
    if len(win) < 2:
        out['reason'] = 'cua so co duoi 2 dong log'
        return out
    off = [i for i in win if rows[i]['motor_on'] != '1' or rows[i]['run_active'] != '1']
    if off:
        out['reason'] = f'{len(off)} dong motor_on = 0 hay run_active = 0 trong cua so'
        return out
    a, b = win[0], win[-1]
    segs = {rows[i].get('_segment') for i in win}
    if len(segs) > 1:
        out['reason'] = f'cua so qua {len(segs)} doan logger (ESP32 khoi dong lai?)'
        return out
    if any(ts[j] <= ts[i] for i, j in zip(win, win[1:])):
        out['reason'] = 'timestamp_us khong tang ngat trong cua so (khoi dong lai hay dong lan)'
        return out
    start_gap = (ts[a] - t0_us) / 1000
    end_gap = (t_end_us - ts[b]) / 1000
    out.update(start_gap_ms=start_gap, end_gap_ms=end_gap, n_lines=len(win))
    if start_gap > edge_max_ms or end_gap > edge_max_ms:
        out['reason'] = f'khoang bien {max(start_gap, end_gap):.1f} ms > {edge_max_ms:g} ms'
        return out
    tk = [_int(rows[i]['tick']) for i in win]
    sq = [_int(rows[i]['log_seq']) for i in win]
    if None in tk or None in sq or any(y <= x for x, y in zip(tk, tk[1:])) or any(y <= x for x, y in zip(sq, sq[1:])):
        out['reason'] = 'tick hay log_seq khong tang deu (dat lai bo dem hay khoi dong lai)'
        return out
    # RS-5 tail (R134C-4): the line right after b in the normalized lines, same logger segment,
    # log_seq + 1 and tick + 1 (no line lost, no counter reset), motor on, time >= t_end
    seq_b, tick_b = _int(rows[b]['log_seq']), _int(rows[b]['tick'])
    if b + 1 >= len(rows):
        out['reason'] = f'duoi cua so: khong co dong log_seq {seq_b + 1} sau mau cuoi (RS-5)'
        return out
    nx = rows[b + 1]
    n_ts = _int(nx['timestamp_us'])
    out.update(tail_seq=_int(nx.get('log_seq')), tail_ms_after_t_end=(n_ts - t_end_us) / 1000)
    if nx.get('_segment') != rows[b].get('_segment'):
        why = 'dong ke sau mau cuoi o doan logger khac'
    elif _int(nx.get('log_seq')) != seq_b + 1:
        why = f'dong ke sau mau cuoi co log_seq {nx.get("log_seq")}, khong co dong log_seq {seq_b + 1}'
    elif nx.get('motor_on') != '1':
        why = 'dong ke sau mau cuoi co motor_on = 0'
    elif _int(nx.get('tick')) != tick_b + 1:
        why = f'dong ke sau mau cuoi co tick {nx.get("tick")}, can {tick_b + 1}'
    elif n_ts < t_end_us:
        why = 'dong ke sau mau cuoi truoc t_end'
    else:
        why = ''
    if why:
        out['reason'] = f'duoi cua so: {why} (RS-5)'
        return out
    d_tick, d_seq = tk[-1] - tk[0], sq[-1] - sq[0]
    out.update(d_tick=d_tick, d_seq=d_seq, lines_lost=d_seq - (len(win) - 1))
    if d_tick != d_seq:
        out['reason'] = f'tick tang {d_tick}, log_seq tang {d_seq}: motor tat o mot tick trong cua so'
        return out
    duty_steps = []
    for w in WHEELS:
        try:
            counts = [int(str(rows[i].get(w))) for i in win]
        except (ValueError, TypeError):
            counts = []
        if not counts or counts[0] < 0 or any(y < x for x, y in zip(counts, counts[1:])):
            out['reason'] = f'{w}: bo dem trong cua so phai la so nguyen khong am va khong giam'
            return out
        duty_steps.append(counts[-1] - counts[0])
    if check_gain_line or check_boot:
        # the run's start (R134C-1, -2): '#us,ev=start' with first_seq = first motor-on data line gives
        # the boot of the run; the '#gain' lines next to it give the set (gain_line_check.run_start)
        on = [x.get('motor_on') == '1' for x in rows]
        firsts = [_int(rows[i]['log_seq']) for i in range(len(rows)) if on[i] and (i == 0 or not on[i - 1])]
        out['run_first_seq'] = firsts[0] if len(firsts) == 1 else None
        if len(firsts) != 1 or on[0]:
            out['reason'] = 'khong xac dinh duoc dong du lieu dau luot (motor_on) de khop #gain, #us'
            return out
        if events is None:
            out['reason'] = 'thieu file events (#gain, #us,ev=start)'
            return out
        try:
            st = glc.run_start(events, firsts[0])
        except glc.InputError as e:
            out['reason'] = f'file events hong: {e}'
            return out
        out.update(run_boot=st['boot'], gain_line_drop_max=st['line_drop_max'])
        if check_gain_line and st['gain'] is None:
            out['reason'] = f'dong #gain cua luot: {"; ".join(st["why"])} (S05 6.3)'
            return out
    if check_boot:
        before, after = queries if queries else (None, None)
        out.update(boot_before=before and before['boot'], boot_after=after and after['boot'],
                   mac_before=before and before.get('mac'), mac_after=after and after.get('mac'))
        bad = glc.query_problem(before, after, st['boot']) or glc.ack_problem(ack, before, st.get('gain'))
        out.update(boot_ack=ack and ack.get('boot'))                                         # B81-14
        if bad:
            out['reason'] = bad
            return out
    num = sum(duty_steps) / PWM_MAX
    dt = (ts[b] - ts[a]) / 1e6
    out.update(tv_duty=num / dt, sum_abs_dduty=num, t_a_s=(ts[a] - t0_us) / 1e6, t_b_s=(ts[b] - t0_us) / 1e6)
    return out


# ---------------------------------------------------------------- table
def gain_set_of(gain_set_id, controller):
    g = (gain_set_id or '').split('/')[0]
    if g == f'RQ2-INIT-{controller}':
        return 'khoi_dau'
    if g == f'A-{controller}':
        return 'A'
    if g == f'B-{controller}':
        return 'B'
    return None


def _a_number(v):
    """B8-1 B81-16 (S05 v3.20 C9 (e)): a finite int or float (not bool); NaN, inf, text are no number."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return False
    return v == v and v not in (float('inf'), float('-inf'))


def run_values(score, task, tv):
    fig8 = task.startswith('O1-F')
    e_bao = score.get('e_bao_max')
    v = dict(e_perp_max=score.get('e_perp_max'),
             e_theta_lane_max_deg=score.get('e_theta_lane_max_deg') if fig8 else None,
             e_theta_cmd_max_deg=score.get('e_theta_cmd_max_deg') if fig8 else score.get('e_theta_start_max_deg'),
             e_s_absmax=score.get('e_s_absmax'), e_trk_max=score.get('e_trk_max'),
             e_bao_max=e_bao, e_bao_phys_max=max(0, e_bao) if _a_number(e_bao) else e_bao,
             tv_duty=tv.get('tv_duty'))
    miss = {}
    for q in QUANTITIES:
        if q == 'e_theta_lane_max_deg' and not fig8:
            miss[q] = 'khong ap dung (K1, K2: chi so huong lenh, O1 3.7)'
        elif v[q] is None:
            miss[q] = (tv.get('reason') or 'thieu') if q == 'tv_duty' else 'diem cham khong co so'
        elif not _a_number(v[q]):                                       # B81-16: NaN / inf is no number
            miss[q] = f'gia tri khong huu han hay khong phai so ({v[q]!r})'
            v[q] = None
    return v, miss


def gain_files(dataset, init_gain=None, frozen=None):
    """R134C6-1 (Codex round 6; Liam 15/11 CODE_R134 hop chon "Tham so cua lenh bang (Recommended)"): the gain file
    of every gain set the table may meet, {gain_set_id or 'RQ2-INIT-<ctrl>': dict(file, sha256, source, want)}.
    A, B: the validated freeze rows, with the first readable file matching each recorded SHA.
    Initial gain (RQ2-INIT-<ctrl>): init_gain {ctrl: file} of --init-gain, its sha256 written to the output; a bad
    --init-gain stops the table at once (the argument the operator gave).
    want = gain_line_check.load_gain_file of the file; its ctrl must be the controller of the set."""
    import rq3_log as rl
    if frozen is None:
        try:
            frozen = rl.freeze_rows(dataset, defer_gain_errors=True)
        except rl.LogError as exc:
            raise ValueError(str(exc)) from exc
    out = {r['gain_set_id']: dict(file=r['gain_file'], sha256=r['gain_sha256'], source=rl.FREEZE, want=r['want'])
           for r in frozen.values() if 'gain_error' not in r}
    for ctrl, f in (init_gain or {}).items():
        if ctrl not in CONTROLLERS:
            raise ValueError(f'--init-gain {ctrl}=...: controller one of {CONTROLLERS}')
        if not os.path.isfile(f):
            raise ValueError(f'--init-gain {ctrl}={f}: no such file')
        path, want, sha = rl.read_gain(f, ctrl)
        out[f'RQ2-INIT-{ctrl}'] = dict(file=path, sha256=sha, source='--init-gain', want=want)
    return out


def gain_file_of(gain_set_id, files):
    """The entry of gain_files() for one row: the frozen set by its id (A, B), the initial gain by its prefix."""
    from rq3_log import final_gain_key
    return files.get(final_gain_key(gain_set_id))


def read_run_score(row, dataset, score_name):
    """Read the score bound to the row. A C8b grid binds its representative camera score by SHA."""
    import rq3_log as rl
    d = rl._results_dir(row, dataset)
    uid = row.get('run_uid')
    if not d:
        raise ValueError(f'{uid}: results_dir missing')
    p = os.path.join(d, score_name)
    if not rl._inside(p, d):
        raise ValueError(f'{uid}: score file must be under results_dir')
    if (row.get('platform') == 'HIL' and row.get('run_outcome') == 'hong_he_do'
            and not rl._same_file(p, row.get('gate_json_sha256'))):
        p = rl.h0_file(row, dataset)
    # S05 v3.67 4.3 (1)-(5), 6.3: a floor final run takes its primary number from the fast path (nhanh/cham/mot_nut/
    # nut.json) or the full chain (another file), so one --score-name cannot name both. The file of a floor final run
    # is the one under its results_dir whose SHA-256 is gate_json_sha256 of the row (rq3_log.h0_file, C9D-1).
    if (row.get('platform') == 'HW' and row.get('stage') == 'final'
            and not rl._same_file(p, row.get('gate_json_sha256'))):
        try:
            p = rl.h0_file(row, dataset)
        except rl.LogError as exc:
            raise ValueError(f'{uid}: {p} SHA-256 differs from gate_json_sha256 and the search by SHA failed: {exc}')
    score, sha = rl.read_json_sha(p, f'{uid}: score')
    if sha != row.get('gate_json_sha256'):
        raise ValueError(f'{uid}: {p} SHA-256 differs from gate_json_sha256')
    if not isinstance(score, dict):
        raise ValueError(f'{uid}: score file must contain a JSON object')
    if row.get('platform') == 'HW' and 'trang_thai_luot' in score:
        if score['trang_thai_luot'] in (rl.KHONG_NUT, 'hong_he_do'):   # BK1-5: no node scored, no values
            return {}
        node = (score.get('gate_v3', {}).get('luoi') or {}).get('nut_tam')
        ref = next((s for s in score.get('nguon_nut', []) if s.get('nut') == node), None)
        if ref is None or not ref.get('duong_dan'):
            raise ValueError(f'{uid}: luoi score lacks the bound camera score for nut_tam')
        np = ref['duong_dan']
        if not os.path.isabs(np):                    # BK1-4: a relative path is relative to the grid file
            np = os.path.join(os.path.dirname(p), np)
        elif not os.path.isfile(np):                 # an absolute path of another machine: the file beside the grid
            np = os.path.join(os.path.dirname(p), os.path.basename(np))
        if not rl._inside(np, d):
            raise ValueError(f'{uid}: camera score of nut_tam must be under results_dir')
        score, sha = rl.read_json_sha(np, f'{uid}: nut_tam score')
        if sha != ref.get('sha256') or not isinstance(score, dict):
            raise ValueError(f'{uid}: {np} SHA-256 differs from nguon_nut or invalid score')
    return score


def score_window(score, platform):
    end_key = 't_end_union' if platform == 'HW' else 't_end'
    end = score.get(end_key)
    t0 = score.get('t0_log_us') if platform == 'HW' else None
    for key, v in [(end_key, end)] + ([('t0_log_us', t0)] if platform == 'HW' else []):
        if not _a_number(v) or v < 0:
            return None, None, f'diem cham thieu {key} hop le'
    return t0, end, ''


def load_runs(dataset, score_name, esp32_name, gain_ack_name='gain_ack.txt', init_gain=None, gate_file=None,
              gate_file_fake=False, query_before_name=None, query_after_name=None, plan_dir=None):
    import rq3_log as rl
    try:
        rl.require_scored(dataset)
    except rl.LogError as exc:
        raise ValueError(str(exc)) from exc
    path = os.path.join(dataset, 'm7_tuning_log.csv')
    with open(path, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    # R134C4-2 (Codex round 4): the rows go through the same row checks as rq3_log summary (gate columns
    # recomputed, the camera gate of a judged car run, both boots of a judged car / final_hil run, the HIL
    # mapping rules); any error stops the table. A final row outside the campaigns is not tabled (reported).
    # R134C5-2: rows outside the campaigns (historic) are set apart first, so they cannot stop the table.
    live = rl.live_rows(rows)
    rows = [r for r in live if r.get('campaign') in rl.CAMPAIGNS]
    problems = [f"run {r.get('run_uid')}: campaign {r.get('campaign')!r} ngoai cac chien dich, khong vao bang "
                '(R134C4-2)' for r in live if r.get('campaign') not in rl.CAMPAIGNS
                and any(r.get('platform') == p[0] and r.get('stage') == p[2] for p in PLATFORMS)]
    try:
        # O1 v11.33 (CODE_GATE): the rows checked against the C8 gate file (path, --gate-file): report-only conditions
        # recomputed from it, the gate file SHA of every run (rq3_log.check_gate_rows)
        gf_c8 = rl.read_gate_file(gate_file, gate_file_fake) if gate_file else None
        rl.check_gate_rows(rows, gf_c8)   # GC6-14
        rl.check_map_rows(rows)
        queries = rl.check_query_rows(rows, dataset, query_before_name, query_after_name)
        miss = rl.so_h_missing(rows, dataset, stages=('final',))
        if miss:          # C9D-2 (Liam 17/11 at CODE_C13 "Sửa cả 7 + vòng 2 (Recommended)"): no table before so-h
            raise rl.LogError('luot xe kiem cuoi da phan chua so clip H (lenh rq3_log so-h, ca luot duoi nguong): '
                              + ', '.join(r.get('run_uid', '') for r in miss) + ' (C9D-2)')
        rl.check_final_ack_files(rows, dataset, gain_ack_name)
        rows = rl.apply_after(rows, dataset)    # S05 v3.37 4.3 clip H comparison, then C8b v3 §5 (rq3_log.apply_moc)
        stopped = rl.check_finals(rows, rl.floor_pending(dataset))
        frozen = rl.freeze_rows(dataset, defer_gain_errors=True)
        for r in rows:
            if r.get('stage') in ('final', 'final_hil'):
                rl.check_task(r.get('trajectory', ''), r.get('speed_mps', ''))
    except rl.LogError as e:
        raise ValueError(f'm7_tuning_log.csv: {e}')
    floor = [r for r in rows if rl.floor_final(r)]
    if floor:
        import s05_kiem_cuoi_plan as kc
        if plan_dir is None and os.path.isfile(os.path.join(dataset, kc.PLAN_CSV)):
            plan_dir = dataset
        if plan_dir:
            info, plan = kc.load_plan(plan_dir)
            if info['platform'] != 'real':
                raise ValueError('--plan-dir needs the floor plan')
            tun, attempts, logged = kc.final_rows(dataset, info)
            _, errors, _, stopped_k, item_of = kc.replay_checked(plan, attempts, tun, info, logged, lenient=True)
            errors += kc.route_problems(plan, attempts, item_of, dataset, stopped_k)
            if errors:
                raise ValueError('\n'.join(errors))
        elif (os.path.exists(os.path.join(dataset, rl.FINAL_ROUTE))
              or any(r['trajectory'].startswith('O1-K') for r in floor)):
            raise ValueError('--plan-dir required: ke_hoach.csv of the floor final session')
    files = gain_files(dataset, init_gain, frozen)
    runs, bad = [], []
    for r in rows:
        plat = next((p for p in PLATFORMS if r.get('platform') == p[0] and r.get('stage') == p[2]), None)
        if plat is None:
            continue
        try:
            rl.check_final_freeze(r, frozen)
        except rl.LogError as exc:
            bad.append(str(exc))
            continue
        if r.get(rl.RETRO_FLAG):                             # S05 v3.38 4.3 (B8S2-2): not in the final table
            problems.append(f"run {r.get('run_uid')}: thu sau diem dung N = 3 lo ra khi so clip H "
                            f'({rl.RETRO_FLAG}), khong vao bang (S05 v3.38 4.3)')
            continue
        if r.get(rl.FLOOR_HISTORY):                          # S05 4.6 v3.59: after the sample of its item
            problems.append(f"run {r.get('run_uid')}: lich su (sau luot mau cua muc, S05 4.6 v3.59), khong vao bang")
            continue
        ctrl = r.get('controller', '')
        _, _, gain_key, _, task, speed = rl.final_key(r)
        gs = gain_set_of(gain_key, ctrl)
        if ctrl not in CONTROLLERS or task not in CONDITIONS or gs is None:
            problems.append(f"run {r.get('run_uid')}: controller {ctrl!r}, trajectory {task!r}, gain_set_id "
                            f"{r.get('gain_set_id')!r} khong vao bang")
            continue
        gf = files.get(gain_key)
        d = rl._results_dir(r, dataset, existing=False)
        try:
            ep = rl.esp32_path(r, d, esp32_name)
            ap = rl.gain_ack_path(r, d, gain_ack_name)
        except rl.LogError as exc:
            raise ValueError(f"{r.get('run_uid')}: {exc}") from exc
        qs = queries.get(r.get('run_uid'))
        if r.get('run_outcome') in VALID:           # R134C5-1, -3, R134C6-1: the run's evidence, whatever tv_duty
            freeze_error = frozen.get(gain_key.split('/')[0], {}).get('gain_error')
            if freeze_error:
                bad.append(f"run {r.get('run_uid')}: {freeze_error}")
                continue
            why = run_evidence_problem(r, qs, gain_ack_name, esp32_name, gf, d)
            if why:
                bad.append(f"run {r.get('run_uid')}: {why}")
                continue
        run = dict(run_uid=r.get('run_uid'), platform=plat[1], controller=ctrl, condition=task, gain_set=gs,
                   outcome=r.get('run_outcome'), results_dir=r.get('results_dir', ''),
                   speed_mps=speed, fail_cause=r.get('fail_cause', ''),
                   stop_reason='N=3 hong_he_do lien tiep' if rl.final_key(r) in stopped else '',
                   **{k: r.get(k, '') for k in (*rl.G1_COLS, *GATE_RUN_FIELDS)},
                   cat_t1=r.get('g1_cat_t1') == 'true',      # R134C4-6: O1 3.5 R2V-4, counted per cell
                   gain_set_id=r.get('gain_set_id') or gain_key, gain_file=(gf or {}).get('file', ''),
                   gain_sha256=(gf or {}).get('sha256', ''), gain_source=(gf or {}).get('source', ''),
                   so_h_flags=r.get('so_h_flags', ''),                 # S05 v3.37 4.3, O1 4 clip H
                   moc_flags=r.get('moc_flags', ''), U_moc_xy_m=r.get('U_moc_xy_m', ''),
                   U_moc_psi_deg=r.get('U_moc_psi_deg', ''))           # C8b v3 §5 (CODE_GATE design 6)
        if run['outcome'] in VALID or (plat[0] == 'HIL' and r.get('gate_json_sha256')):
            try:
                score = read_run_score(r, dataset, score_name)
            except rl.LogError as exc:
                raise ValueError(str(exc)) from exc
            run['values'] = {k: score[k] for k in APPENDIX_QUANTITIES if _a_number(score.get(k))}
            if plat[0] == 'HIL':
                run.update({k: json.dumps(score[k], ensure_ascii=False, separators=(',', ':'))
                            for k in HIL_SCORE_BLOCKS if score.get(k) is not None})
                # The G1 fields and per-gate counts in the appendix come from the checked row.
                # Verify that the scorer file bound by its SHA actually produced those columns.
                try:
                    gate = rl.gate_of(score, score_name, allow_null=run['outcome'] == 'hong_he_do')
                    if gate is not None:
                        rl.validate_gate(gate, 'HIL', rl.row_so_do(r, gf_c8))
                        cols = rl.gate_columns(gate, r['gate_json_sha256'])
                        different = [k for k in rl.GATE_COLS if cols.get(k, '') != r.get(k, '')]
                        if different:
                            raise ValueError(f"{r['run_uid']}: scorer and logged gate differ in {', '.join(different)}")
                    elif rl.has_gate(r):
                        raise ValueError(f"{r['run_uid']}: logged gate missing from scorer file")
                except rl.LogError as exc:
                    raise ValueError(f"{r['run_uid']}: {exc}") from exc
                run['values'].update({k: score[k] for k in QUANTITIES if k != 'tv_duty' and _a_number(score.get(k))})
        if run['outcome'] in VALID:
            t0, t_end, reason = score_window(score, plat[0])
            tv = dict(reason=reason)
            if not reason:
                rows_ep, n_drop = read_esp32_log_info(ep)
                tv = tv_duty_esp32(rows_ep, t_end, t0_us=t0, queries=qs,
                                   events=read_events(ep), ack=glc.read_ack(ap))
                tv['rows_dropped'] = n_drop
            values, run['missing'] = run_values(score, task, tv)
            run['values'].update(values)
            run['flag'] = (int(score.get('track_err_frames') or 0) > 0 if plat[1] == 'HIL'
                           else int(score.get('n_back_frames') or 0) > 0)
            run['tv_check'] = tv
            if plat[1] == 'HIL':
                em = score.get('edge_map') or {}
                run['t_end_err_ms'], run['t_end_err_src'] = t_end_err_ms(
                    score.get('t_end'), em.get('esp_pi_ppm'), score.get('pi_period_ppm'))
            else:
                run['t_end_err_ms'], run['t_end_err_src'] = None, 'xe: C7b'
        runs.append(run)
    if bad:
        raise ValueError('luot da phan ma thieu bang chung bat buoc (luot hong do thao tac, sua log hay chay lai): '
                         + '; '.join(bad))
    return runs, problems


# R134C10-1 (Codex R134 round 10, P3 DEFERRED; CODE 16/11 to CODE_C13, Liam 16/11 at CODE "Sửa demo + gộp R134(1)
# (Recommended)"): log_seq is uint32 (AGV 16702ff logger.c) and wraps to 0 after 4294967295 (about 497 days at 100 Hz
# without a restart). A '#gain' line with first_seq = 0 is taken for the line of a gain setting with the motor off
# (R134C9-1); after a wrap it may be the start of a stretch whose '#us,ev=start' and data lines were lost. A file that
# shows the wrap near (a data line, a '#run_end' seq / last_data_seq, or a '#gain' / '#us,ev=start' first_seq (C9D-7)
# within SEQ_WRAP_MARGIN of 2^32, or log_seq
# going down between data lines) and has such a line not anchored by a '#us,ev=start' with first_seq = 0 is refused.
SEQ_MAX = 2 ** 32 - 1
SEQ_WRAP_MARGIN = 2 ** 16          # [DE XUAT] 65536 lines, about 11 min at 100 Hz


def seq_wrap_evidence(data_seqs, end_seqs):
    """None, or why the log shows log_seq near its wrap (R134C10-1); None entries are skipped."""
    near = [s for s in list(data_seqs) + list(end_seqs) if s is not None and s > SEQ_MAX - SEQ_WRAP_MARGIN]
    if near:
        return f'log_seq {max(near)} gan {SEQ_MAX} (bo dem 32 bit sap quay vong)'
    d = [s for s in data_seqs if s is not None]
    down = next((i for i in range(1, len(d)) if d[i] < d[i - 1]), None)
    if down is not None:
        return f'log_seq giam tu {d[down - 1]} xuong {d[down]} giua hai dong du lieu (bo dem quay vong?)'
    return None


def run_gain_problem(esp32_path, want, expected_boot=None, exact_first_seq=False):
    """R134C6-1, R134C7-1 (Codex rounds 6, 7; Liam 15/11 CODE_R134 hop chon "Kiem gain moi doan (Recommended)"):
    None, or why the run does not show the set of the gain file `want` in EVERY motor-on stretch of its ESP32 log:
    each stretch (a data line with motor_on = 1 after one with 0) must have its own '#gain' line, next to its
    '#us,ev=start' (first_seq = the first data line of the stretch; gain_line_check.run_start), equal to the file
    bit for bit. A run whose motor stopped and started again with the same set still counts (tv_duty has no number
    then); a stretch with another set, or without its '#gain' line, refuses the run.
    R134C8-1 (Codex round 8; Liam 15/11 CODE_R134 "Sua 2 muc, goi vong 9 (Recommended)"): the firmware writes a
    motor-off data line only every 10 ticks, so a short stop leaves no 0 -> 1 edge in the CSV. Hence:
      (1) every start the events file shows ('#us,ev=start' or '#gain', by first_seq) must have its '#gain' line
          equal to the file (one file = one run, CG7: no start of another run belongs there); a '#gain' line
          with first_seq = 0 is the line the firmware writes when a set is applied with the motor off
          (logger_push_gain(0), no '#us' with it), not a start (S05 6.3; R134C9-1, Codex round 9);
      (2) every boundary of a stretch in the data must hold a start of (1) with lo < first_seq <= hi: a 0 -> 1 edge
          (lo = log_seq of the off line, hi = of the on line), or two motor-on lines one after the other with
          d log_seq != d tick (the motor was off at some tick between them: log_seq counts every pushed line, tick
          only the motor-on ticks; a lost data line moves both by one). A lost first data line of a stretch is
          therefore no problem when its start is shown. A boundary without a start refuses the run."""
    # end/summary of final_hil use the same start/boundary evidence to compare only the boot.
    if not os.path.isfile(esp32_path):
        return f'thieu {os.path.basename(esp32_path)}: khong so duoc dong #gain cua luot voi file gain'
    try:
        rows, _ = read_esp32_log_info(esp32_path)
        events = read_events(esp32_path)
        if events is None:
            return 'thieu file events (#gain, #us,ev=start): khong so duoc dong #gain cua luot voi file gain'
        on = [x.get('motor_on') == '1' for x in rows]
        if not any(on) or on[0]:
            return 'khong xac dinh duoc dong du lieu dau luot (motor_on) de khop #gain voi file gain'
        seqs, zero_gain, end_seqs = set(), False, []
        for line in events:
            _, text = glc.split_event(line)
            if text.startswith('#gain,'):
                fs = glc._int(glc.parse_gain_line(text)['first_seq'])
                if fs != 0:       # R134C9-1: first_seq = 0 is the line of a gain setting (S05 6.3: not counted)
                    seqs.add(fs)
                else:
                    zero_gain = True
                end_seqs.append(fs)       # C9D-7: a first_seq near 2^32 shows the wrap too
            elif text.startswith('#us,') and glc._fields(text).get('ev') == 'start':
                fs = glc._int(glc._fields(text).get('first_seq'))
                seqs.add(fs)
                end_seqs.append(fs)       # C9D-7
            elif text.startswith('#run_end,'):
                f = glc._fields(text)
                end_seqs += [glc._int(f.get('seq')), glc._int(f.get('last_data_seq'))]
        if None in seqs:
            return 'dong #gain hay #us,ev=start co first_seq khong phai so'
        if zero_gain and 0 not in seqs:                                                  # R134C10-1
            why = seq_wrap_evidence([_int(x.get('log_seq')) for x in rows], end_seqs)
            if why:
                return (f'{why}: dong #gain first_seq=0 khong tach duoc dong dat gain (motor tat) voi moc bat dau that '
                        'sau khi log_seq quay vong ve 0 (khong co #us,ev=start first_seq=0 gan moc; R134C10-1)')
        for seq in sorted(seqs):                                                         # (1)
            st = glc.run_start(events, seq)
            where = f'moc bat dau first_seq={seq} ({len(seqs)} moc trong events)'
            if st['gain'] is None:
                return f'dong #gain cua {where}: {"; ".join(st["why"])} (S05 6.3)'
            if expected_boot and st['boot'] != expected_boot.lower():
                return f'boot cua luot {st["boot"]} (#us,ev=start) khac boot cua hai lan hoi {expected_boot}'
            if want is not None:
                why = glc.gain_mismatch(st['gain'], want)
                if why:
                    return f'dong #gain cua {where} khac file gain: {"; ".join(why)}'
        seq_of = [_int(x.get('log_seq')) for x in rows]
        tick_of = [_int(x.get('tick')) for x in rows]
        if exact_first_seq and seq_of[on.index(True)] not in seqs:
            return '#gain first_seq khong khop log_seq cua dong du lieu dau luot'
        for i in range(1, len(rows)):                                                    # (2)
            if not on[i]:
                continue
            if on[i - 1]:
                if None in (seq_of[i], seq_of[i - 1], tick_of[i], tick_of[i - 1]):
                    return f'dong du lieu log_seq {seq_of[i]} thieu log_seq hay tick: khong tach duoc doan motor bat'
                if seq_of[i] - seq_of[i - 1] == tick_of[i] - tick_of[i - 1]:
                    continue
                kind = 'motor tat ngan giua hai dong motor bat (d log_seq != d tick)'
            else:
                kind = 'canh motor_on 0 -> 1'
            lo, hi = seq_of[i - 1], seq_of[i]
            if lo is None or hi is None:
                return f'dong du lieu quanh {kind} thieu log_seq: khong tach duoc doan motor bat'
            if not any(lo < s <= hi for s in seqs):
                return (f'{kind} giua log_seq {lo} va {hi}: khong co moc bat dau (#us,ev=start, #gain) trong '
                        'events de chung minh bo gain cua doan nay')
    except (OSError, glc.InputError) as e:
        return f'dong #gain cua luot: {e}'
    return None


def run_evidence_problem(row, queries, gain_ack_name, esp32_name, gain_file, results_dir, *, boot_only=False):
    """R134C5-1, R134C5-3 (Codex round 5; Liam 14/11 CODE_R134 hop chon "Bat buoc ack moi luot (Recommended)"):
    None, or why a judged final run (car or HIL) lacks the evidence S05 4.7 (iv) asks for, checked at the level of
    the run, apart from tv_duty: the two answers checked by rq3_log.check_query_rows, and the '#gain_ack' of
    the gain setting (every final run, the initial gain too, sets its gain from a file with --gain-file): present,
    readable, of the boot, MAC and running id of the question before the run.
    R134C6-1 (Codex round 6): and the set of the row's cell (gain_file: entry of gain_files(), None = no file for
    the gain_set_id): the run's '#gain' line equals that file bit for bit (run_gain_problem), and the id of the file
    is the running id of the question before (so of the ack too).
    R134C7-1, -2 (Codex round 7): the '#gain' line of every motor-on stretch; the running id of the question after
    equals the file id too. end and summary request only the boot evidence here."""
    if not results_dir or not os.path.isdir(results_dir):
        return 'thieu results_dir cua luot'
    d = results_dir
    qb, qa = queries
    import rq3_log as rl
    try:
        ap = rl.gain_ack_path(row, d, gain_ack_name)
        esp32_log = rl.esp32_path(row, d, esp32_name)
    except rl.LogError as exc:
        return str(exc)
    ack = glc.read_ack(ap)
    if ack is None:
        name = row.get('gain_ack_file') or gain_ack_name
        return (f'{name} hong (khong mot dong # ack ok=1, hay dong cuoi khong ma=0)' if os.path.exists(ap)
                else f'thieu {name}: moi luot kiem cuoi dat gain bang --gain-file (Liam 14/11)')
    why = glc.ack_problem(ack, qb, {'id': qb.get('id')})
    if why:
        return why
    if boot_only:
        return run_gain_problem(esp32_log, None, expected_boot=qb['boot'])
    if gain_file is None:
        g = (row.get('gain_set_id') or '').split('/')[0]
        return (f'khong co file gain cua {row.get("gain_set_id")!r}: '
                + (f'cho --init-gain {g.split("-")[-1]}=<file>' if g.startswith('RQ2-INIT-')
                   else 'bo gain khong co dong trong S05_freeze.csv'))
    want = gain_file['want']
    if int(qb['id']) != want['id']:
        return f'id dang chay {qb["id"]} cua lan hoi truoc khac id {want["id"]} cua file gain {gain_file["file"]}'
    if not glc._dec(qa.get('id')) or int(qa['id']) != want['id']:                    # R134C7-1
        return (f'id dang chay {qa.get("id")!r} cua lan hoi sau khac id {want["id"]} cua file gain '
                f'{gain_file["file"]}: bo gain doi trong luot')
    return run_gain_problem(esp32_log, want, expected_boot=qb['boot'])


def build_table(runs):
    from rq3_log import FINAL_N

    cells = defaultdict(list)
    for r in runs:
        cells[(r['controller'], r['condition'], r['platform'], r['gain_set'])].append(r)
    out = []
    for ctrl in CONTROLLERS:
        for cond in CONDITIONS:
            for plat in ('xe', 'HIL'):
                for gs in GAIN_SETS:
                    rs = cells.get((ctrl, cond, plat, gs), [])
                    val = [r for r in rs if r['outcome'] in VALID]
                    if len(val) > FINAL_N:
                        raise ValueError(f'{ctrl} {cond} {plat} {gs}: more than {FINAL_N} valid runs (§4.7)')
                    base = dict(controller=ctrl, condition=cond, platform=plat, gain_set=gs, n_planned=FINAL_N,
                                n_valid=len(val), stop_reason=next((r['stop_reason'] for r in rs
                                                                  if r.get('stop_reason')), ''),
                                **{f'n_g{i}_dat': sum(r.get(f'g{i}_state') == 'dat' for r in val)
                                   for i in range(1, 6)},
                                n_dat=sum(r['outcome'] == 'dat' for r in val),
                                n_khong_dat=sum(r['outcome'] == 'khong_dat' for r in val),
                                n_chua_ket_luan=sum(r['outcome'] == 'chua_ket_luan' for r in val),
                                n_hong_he_do=sum(r['outcome'] == 'hong_he_do' for r in rs),
                                n_flag=sum(bool(r.get('flag')) for r in val),
                                n_cat_t1=sum(bool(r.get('cat_t1')) for r in val))      # R134C4-6
                    for q in QUANTITIES:
                        xs = [r['values'][q] for r in val if _a_number(r['values'].get(q))]   # B81-16
                        why = '; '.join(f"{r['run_uid']}: {r['missing'][q]}" for r in val if q in r['missing'])
                        if not val:
                            why = 'khong co luot hop le'
                        out.append(dict(base, quantity=q, n_m=len(xs),
                                        median=statistics.median(xs) if xs else None,
                                        max=max(xs) if xs else None, missing=why))
    return out


def markdown(table):
    by = {(t['controller'], t['condition'], t['platform'], t['gain_set'], t['quantity']): t for t in table}
    L = ['| controller | condition | platform | quantity | ' + ' | '.join(GAIN_SETS) + ' |',
         '|---|---|---|---|' + '---|' * len(GAIN_SETS)]
    for ctrl in CONTROLLERS:
        for cond in CONDITIONS:
            for plat in ('xe', 'HIL'):
                head = []
                for g in GAIN_SETS:
                    t = by[(ctrl, cond, plat, g, QUANTITIES[0])]
                    counts = '/'.join(str(t[k]) for k in GATE_COUNTS)
                    cell = (f"n {t['n_valid']}/{t['n_planned']}: {t['n_dat']}/{t['n_khong_dat']}/{t['n_chua_ket_luan']}, "
                            f"hong {t['n_hong_he_do']}, co {t['n_flag']}, cat_t1 {t['n_cat_t1']}, G1–G5 {counts}")
                    head.append(f"{cell}; {t['stop_reason']}" if t['stop_reason'] else cell)
                head = ' | '.join(head)
                L.append(f'| {ctrl} | {cond} | {plat} | n_valid: dat/khong/chua, co | {head} |')
                for q in QUANTITIES:
                    cells = []
                    for g in GAIN_SETS:
                        t = by[(ctrl, cond, plat, g, q)]
                        cell = '–' if t['n_m'] == 0 else f"{t['median']:.4g} / {t['max']:.4g} (n_m {t['n_m']})"
                        why = t['missing'].replace('|', r'\|').replace('\n', ' ')
                        cells.append(f'{cell} ({why})' if why else cell)
                    L.append(f'| | | | {q} (trung vi / lon nhat) | ' + ' | '.join(cells) + ' |')
    return '\n'.join(L) + '\n'


def write_table(runs, out_dir):
    from rq3_log import G1_COLS
    gate_fields = (*GATE_RUN_FIELDS, *G1_COLS)
    os.makedirs(out_dir, exist_ok=True)
    table = build_table(runs)
    cols = ['controller', 'condition', 'platform', 'gain_set', 'n_planned', 'n_valid', 'n_dat', 'n_khong_dat',
            'n_chua_ket_luan', 'n_hong_he_do', 'n_flag', 'n_cat_t1', 'stop_reason', *GATE_COUNTS,
            'quantity', 'n_m', 'median', 'max', 'missing']
    with open(os.path.join(out_dir, 'S05_final_table.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows({k: ('' if t[k] is None else t[k]) for k in cols} for t in table)
    with open(os.path.join(out_dir, 'S05_final_table.md'), 'w', encoding='utf-8') as f:
        f.write(markdown(table))
    rcols = ['run_uid', 'platform', 'controller', 'condition', 'speed_mps', 'gain_set', 'outcome', 'flag',
             'fail_cause', 'stop_reason', *gate_fields, *QUANTITIES, *APPENDIX_QUANTITIES, *HIL_SCORE_BLOCKS, 'missing'] + \
            ['tv_reason', 'tv_d_tick', 'tv_d_seq', 'tv_end_gap_ms', 'tv_rows_dropped', 't_end_err_ms', 't_end_err_src',
             'results_dir', 'gain_set_id', 'gain_file', 'gain_sha256', 'so_h_flags', 'moc_flags', 'U_moc_xy_m',
             'U_moc_psi_deg']
    with open(os.path.join(out_dir, 'S05_final_runs.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=rcols)
        w.writeheader()
        for r in runs:
            v = r.get('values', {})
            tv = r.get('tv_check', {})
            w.writerow(dict(run_uid=r['run_uid'], platform=r['platform'], controller=r['controller'],
                            condition=r['condition'], gain_set=r['gain_set'], outcome=r['outcome'],
                            **{k: r.get(k, '') for k in ('speed_mps', 'fail_cause', 'stop_reason', *gate_fields)},
                            flag=r.get('flag', ''), **{k: r.get(k, '') for k in HIL_SCORE_BLOCKS},
                            **{q: v.get(q) for q in (*QUANTITIES, *APPENDIX_QUANTITIES)},
                            missing='; '.join(f'{q}: {why}' for q, why in r.get('missing', {}).items()),
                            tv_reason=tv.get('reason', ''), tv_d_tick=tv.get('d_tick', ''), tv_d_seq=tv.get('d_seq', ''),
                            tv_end_gap_ms=tv.get('end_gap_ms', ''), tv_rows_dropped=tv.get('rows_dropped', ''),
                            t_end_err_ms='' if r.get('t_end_err_ms') is None else r['t_end_err_ms'],
                            t_end_err_src=r.get('t_end_err_src', ''),
                            results_dir=r['results_dir'], gain_set_id=r.get('gain_set_id', ''),
                            gain_file=r.get('gain_file', ''), gain_sha256=r.get('gain_sha256', ''),
                            so_h_flags=r.get('so_h_flags', ''), moc_flags=r.get('moc_flags', ''),
                            U_moc_xy_m=r.get('U_moc_xy_m', ''), U_moc_psi_deg=r.get('U_moc_psi_deg', '')))
    used = sorted({(r.get('gain_set_id', '').split('/')[0] if r.get('gain_source') == '--init-gain'
                    else r.get('gain_set_id', ''), r.get('gain_file', ''), r.get('gain_sha256', ''),
                    r.get('gain_source', '')) for r in runs if r.get('gain_file')})
    with open(os.path.join(out_dir, 'S05_final_gain_files.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)                        # R134C6-1: the gain file of every set in the table, with sha256
        w.writerow(['gain_set', 'gain_file', 'gain_sha256', 'source'])
        w.writerows(used)
    return table


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    a1 = sub.add_parser('tv')
    a1.add_argument('--log', required=True)
    a1.add_argument('--t-end', type=float, required=True, help='t_end of the run, s after t = 0')
    a1.add_argument('--edge-max-ms', type=float, default=EDGE_MAX_MS)
    a1.add_argument('--query-before', default=None, help='gain_send.py --query output just before the run')
    a1.add_argument('--query-after', default=None, help='gain_send.py --query output just after the run')
    a1.add_argument('--gain-ack', default=None, help='gain_send.py output of the gain setting (#gain_ack; B81-14)')
    a1.add_argument('--no-boot', action='store_true', help='skip the boot check (tool test, old run)')
    a1.add_argument('--no-gain-line', action='store_true', help="skip the '#gain' first_seq check")
    a2 = sub.add_parser('table')
    a2.add_argument('--dataset', default=DEFAULT_DATASET)
    a2.add_argument('--out', required=True)
    a2.add_argument('--plan-dir', help='folder containing ke_hoach.csv of the floor final session')
    a2.add_argument('--score-name', default='score.json')
    a2.add_argument('--esp32-name', default='esp32.csv')
    for when in ('before', 'after'):
        a2.add_argument(f'--query-{when}-name', help=f'expected logged query {when} the run, relative to results_dir')
    a2.add_argument('--gain-ack-name', default='gain_ack.txt')
    a2.add_argument('--init-gain', action='append', default=[], metavar='CTRL=FILE',
                    help='gain file of the initial gain RQ2-INIT-<CTRL> (PID, LADRC; R134C6-1)')
    a2.add_argument('--gate-file', default='', help='the locked C8 gate file (gate_c8_v1, O1 v11.33)')
    a2.add_argument('--gate-file-fake', action='store_true', help='accept a FAKE gate file (tests, demo only; GC6-14)')
    a = ap.parse_args(argv)
    try:
        if a.cmd == 'tv':
            rows, n_drop = read_esp32_log_info(a.log)
            r = tv_duty_esp32(rows, a.t_end, a.edge_max_ms,
                              queries=(read_query(a.query_before), read_query(a.query_after)),
                              events=read_events(a.log), check_boot=not a.no_boot,
                              check_gain_line=not a.no_gain_line, ack=glc.read_ack(a.gain_ack))
            r['rows_dropped'] = n_drop
            print(json.dumps(r, ensure_ascii=False, indent=1))
        else:
            init = {}
            for x in a.init_gain:
                c, sep, f = x.partition('=')
                if not sep or not f or c in init:
                    raise ValueError(f'--init-gain {x!r}: write CTRL=FILE, once per controller')
                init[c] = f
            runs, problems = load_runs(a.dataset, a.score_name, a.esp32_name, a.gain_ack_name, init, a.gate_file or None,
                                       a.gate_file_fake, a.query_before_name, a.query_after_name, a.plan_dir)
            for p in problems:
                print('CANH BAO:', p)
            write_table(runs, a.out)
            print(f'{len(runs)} luot kiem cuoi -> {a.out}')
    except (OSError, ValueError, KeyError) as e:
        print('loi:', e)
        print('#ket_qua,ma=2')
        return 2
    print('#ket_qua,ma=0')
    return 0


if __name__ == '__main__':
    sys.exit(main())
