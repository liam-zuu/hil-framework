#!/usr/bin/env python3
"""
s06_t8_check.py — chấm T8 loại I của spec S06 (H8, bơm lỗi: Z14, Y14, L7-5, L7-16, L7-17, V4-3,
T8-F 4/5/6/7, TS-6/7/9, RB-8..11, §4, §4.3, §5; thiết kế 03_CODE/docs/2026-11-14_Thiet_ke_bom_loi_dot1_v1.md
mục 6.2, 8.1, 8.2). Lượt mở vòng: encoder `--fixed-omega 5,10,15,20`, IMU `--imu-profile t8`, report 20 Hz
(T8-F 5: T_report = 50 ms, T_age = 2,5 chu kỳ = 125 ms, RB-11), nhiễu IMU tắt (L7-17).

Lệnh (subcommand):
  enc      mất encoder (Z14): cửa sổ trên mỗi bánh; trước bơm bánh quay, trong bơm count đứng,
           phục hồi trong hp + p, ba bánh kia đúng theo T3b trên cùng đoạn
  imu_loss mất IMU (Y14): ba mốc (1) frame bơm, (2) PKT_READ cuối trước OFF (chỉ báo), (3) callback
           cuối ở ESP32 ≤ (1) + 5 chu kỳ; HOLD_ON/OFF (0x31/0x32) và chuỗi report (TS-7, TS-9)
  delay    trễ IMU d ms (L7-16): frame gửi = expected_sent; d_i ∈ [d_nền ± u_căn] trên đoạn mở rộng
  gyro     bất nhất IMU-encoder s (L7-17): luật delay, không kiểm T8-F 7
  base     trễ nền L7-5 trên lượt không bơm -> T8_base.json (d_nền, u_nền) cho delay/gyro
  doc      kiểm đường đọc (không chấm): đọc được hết -> mã 0
  tong     tổng hợp các T8_<lenh>_summary.json -> T8_tong.csv/.json
  plan     in 4 lịch + lệnh hil_bench_session/scp/check_t8 (không chạy gì)

Đầu vào chung: --frames F.npz --esp32-events E.txt --clock-json C.json [--esp32-data D.txt] [--run N]
[--logger-first] [--faults SCHED.csv] [--step-log STEPS.csv] [--h7-serial h7_COM3.txt] [--base T8_base.json]
[--l-us L] --out DIR, cùng các tham số quy giờ H7 (dec.add_cal_args). Lịch lấy từ manifest `faults`
(sha256/rows đối chiếu --faults nếu cho; sự kiện đối chiếu fault_check.expected_events); t0/stop từ
`phases_t0_stop` phải bằng manifest t0_step/stop_step. Cửa sổ có sự kiện `cut` hay `not_run` -> ca
`khong_tinh` (spec dòng 126: "không tính ca đó").

Sửa theo Sol vòng 1/2 (07/12, S6T8-1..20; Liam 07/12 ở CODE_S06 "Cho sửa hết"):
  * S6T8-1: HOLD ghép theo nf ≥ nf(frame bơm/hết bơm) (cửa sổ có nf lớn nhất không vượt), chấm theo ΔCYC
    (TS-9); epoch REPORT lấy theo HOLD của chính cửa sổ.
  * S6T8-2: phục hồi encoder đòi count đổi SAU frame hết bơm (gốc = lần đọc đầu trọn sau B).
  * S6T8-3: ba bánh không bơm chấm T3b đủ (`verdict`: e, bước ngược, lần gọi) trên cùng đoạn
    [frame bơm; frame hết bơm]; u_t > ¼ là khong_du_dieu_kien (yêu cầu công cụ T3b, §4.1).
  * S6T8-4: trước bơm xét MỌI cửa sổ 20 ms (trượt); MOSI đã lệnh mà count đứng là không đạt (W5/Z19).
  * S6T8-5: tập chấm (iii), tập lập dung sai theo giờ gửi frame nguồn, đoạn đóng [bơm − 1 s; hết bơm + 1 s].
  * S6T8-6, -7: thông lượng trong cửa sổ chấm đếm theo frame nguồn, hở gyro trên chuỗi liên tục, mọi lát
    (lát cuối căn mép phải), chạy cả khi chưa có u_căn; report trong tập chấm phải có callback; base cần đủ ba loại.
  * S6T8-8: V4-3 theo thời lượng frame nguồn có độ phủ; u_ngoài chỉ tính khi đủ phủ.
  * S6T8-9: q = bước report Q9 (TS-6 D2); thêm r·u_căn ≤ q.
  * S6T8-10: luồng DATA (--esp32-data), `#uart_fail`, s_ev_send_err, log_qdrop_run, log_send_err_run;
    bộ đếm miss của H7 (--h7-serial) cho L7-21 (a).
  * S6T8-11: thiếu đồng hồ ESP32 → Pi hay δ là thiếu bằng chứng (mã 3), không phải lỗi sản phẩm.
  * S6T8-12: lịch phải đúng lịch khóa TS-6; mosi == expected_sent mọi frame mọi lệnh; events so expected_events;
    step log (§8.1 bước 4).
  * S6T8-13: `cut` sau frame cuối không đòi HOLD_OFF; vùng mở rộng của ca `cut` vẫn vào tập kiểm (iii); t0 = None.
  * S6T8-14: biên mất IMU/phục hồi theo frame nguồn (danh tính), δ ở biên thời gian.
  * S6T8-16 .. 20: shift x256 theo giờ Pi khi có clock (bộ giải), mốc (2) đủ khoảng, `--run` tới bộ giải,
    mã 2 không in `#ket_qua` (CB1), lệnh plan, cột idx mọi CSV.

Mã thoát (bảng mã kết quả): 0 mọi ca đếm được `dat` và có >= 1 ca; 1 có `khong_dat` (ca hay cấp lượt)
hoặc mất dữ liệu đo (Z19); 3 còn lại (lý do trong s06_stream.REASONS); 2 lỗi đầu vào (CB1: không in `#ket_qua`).

Chạy:
  python tools/s06_t8_check.py enc --frames frames/T8_enc/frames.npz --esp32-events pi/T8_enc_esp/esp32_events.txt \
      --esp32-data pi/T8_enc_esp/esp32_data.txt --clock-json cham/T8_enc/clock.json --faults .t8/plan/T8_enc.csv \
      --step-log pi/T8_enc_steps.csv --out .t8/real/enc
"""
from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import re
import sys
from collections import defaultdict
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_frames_decode as dec          # noqa: E402
import s06_stream as stm                 # noqa: E402
import s06_t4_values as t4v              # noqa: E402
import s06_esp32_check as esp            # noqa: E402  WIN_TOL, T_AGE_PERIODS (hằng T4), đọc DATA
import s06_z8_check as z8                # noqa: E402  run_cfg: dòng #cfg của lượt
import t3b_score as t3b                  # noqa: E402
import t3b_schedule as ts                # noqa: E402  DEADBAND, K_COUNT
import fault_check as fc                 # noqa: E402
import fault_schedule as fsch            # noqa: E402
import t8_schedule as t8s                # noqa: E402
import t8_imu_profile as t8p             # noqa: E402  WZ_RATE
from protocol import decode_state        # noqa: E402

TOOL = 's06_t8_check'
KINDS3 = ('accel', 'gyro', 'game_rv')
T_REPORT_US = t8s.PERIOD_MS * 1000.0                        # 50 ms (T8-F 5)
F_LO, F_HI = t8s.REPORT_HZ - esp.WIN_TOL, t8s.REPORT_HZ + esp.WIN_TOL   # [19; 21] mỗi cửa sổ 1 s
T_AGE_US = esp.T_AGE_PERIODS * T_REPORT_US                  # 125 ms (RB-11: T_age theo f = 20 Hz)
T5_US = 5 * T_REPORT_US                                     # Y14: (3) <= (1) + 5 chu kỳ report
P_US = 1000.0                                               # p = 1 ms (Z14, chu kỳ đọc encoder)
ENC_WIN_US = 20_000.0                                       # Z14: mọi cửa sổ 20 ms của 0,5 s trước bơm
PRE_ENC_US = t8s.PRE_ENC_MS * 1000.0                        # 0,5 s
WIDEN_US = t8s.WIDEN_MS * 1000.0                            # L7-16 (iii): [bơm − 1 s; hết bơm + 1 s]
Q_REPORT_GZ = 2.0 ** -9      # S6T8-9: q = bước report Q9 của gyro (hồ sơ khóa TS-6 D2), rad/s
DAT, KDAT, CKL, KDDK, TBC, KTINH = ('dat', 'khong_dat', 'chua_ket_luan', 'khong_du_dieu_kien',
                                    'thieu_bang_chung', 'khong_tinh')
RANK = {DAT: 0, CKL: 1, TBC: 2, KDDK: 3, KDAT: 4}           # gộp ca: khong_dat > kddk > thiếu bằng chứng > chua > dat
HOLD_D_US = 1100.0           # Y14/TS-7: hiệu CYCCNT bản ghi HOLD − callback SPI1 ∈ [0; 1 ms + 1 nhịp TIM6 100 µs]
NO_TIME = ('không quy được giờ ESP32 → Pi (thiếu --clock-json/--clock-affine) hoặc thiếu δ_sync: không chấm '
           'các luật thời gian (S6T8-11)')


class InputError(ValueError):
    """Lỗi đầu vào -> mã 2 (thiếu file, nhầm file, lịch sai loại, manifest thiếu)."""


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def j_lines(path, off, rate):
    """Dòng J (cổng SPI ESP32) -> [(t_pi_us, kind)] theo affine t_pi = off + rate·t_esp; thông lượng T4
    đếm ở cổng SPI, không phải callback (T1/T4 (2), RB-11)."""
    out = []
    with open(path, encoding='utf-8', errors='replace') as fh:
        for raw in fh:
            t_rx, sep, line = raw.rstrip('\n').partition('\t')
            if not sep:
                continue
            p = line.split(',')
            if p[0] != 'J' or len(p) != 7:
                continue
            try:
                out.append((off + rate * int(p[2]), dec.ESP32_KIND.get(int(p[3]), p[3])))
            except ValueError:
                continue
    out.sort(key=lambda x: x[0])
    return out


def throughput_t4(j_pi, t0, t1, kinds=KINDS3):
    """Thông lượng T4 trên [t0; t1) giờ Pi: mỗi loại report ở cổng SPI (dòng J) có số lần trong
    [f−1; f+1] (f = 20 Hz, T8-F 5), hở lớn nhất giữa hai J gyro liên tiếp <= T_age = 125 ms, tính cả
    khoảng từ J gyro liền trước cửa sổ (chuỗi liên tục, T4 (2)). `kinds`: các loại xét (gyro thì có hở)."""
    det = {}
    ok = True
    for kind in kinds:
        cnt = sum(1 for t, k in j_pi if k == kind and t0 <= t < t1)
        det[kind] = cnt
        ok = ok and F_LO <= cnt <= F_HI
    if 'gyro' in kinds:
        g = [t for t, k in j_pi if k == 'gyro']
        prev = max((t for t in g if t < t0), default=None)
        chain = ([prev] if prev is not None else []) + [t for t in g if t0 <= t < t1]
        det['gyro_gap_max_us'] = max((b - a for a, b in zip(chain, chain[1:])), default=None)
        ok = ok and (det['gyro_gap_max_us'] is None or det['gyro_gap_max_us'] <= T_AGE_US)
    return ok, det


MISS_RE = re.compile(r'BNO:.*\bmiss=(\d+)')


def h7_miss_rise(path):
    """S6T8-10, L7-21 (a): số lần H7 lỡ cạnh CS SPI4 tăng trong log serial H7 (dòng `BNO: … miss=N`, bộ đếm
    từ khi khởi động; giảm = H7 khởi động lại, đếm lại từ 0). None khi không có file hay < 2 dòng."""
    if not path:
        return None
    vals = []
    with open(path, encoding='utf-8', errors='replace') as fh:
        for raw in fh:
            m = MISS_RE.search(raw)
            if m:
                vals.append(int(m.group(1)))
    if len(vals) < 2:
        return None
    return sum((b - a) if b >= a else b for a, b in zip(vals, vals[1:]))


def load_ctx(a):
    """Đọc chung của mọi lệnh chấm: clock.json (affine + delta_sync, chống nhầm file), frames.npz +
    manifest, mốc lượt, decode, ghép callback -> frame nguồn (t4v.score_callbacks), dòng E và các
    luồng. InputError -> mã 2; RunProblem -> đường riêng của stm."""
    err = stm.apply_clock_json(a, a.frames, a.esp32_events)
    if err:
        raise InputError(err)
    ctx = dict(args=a)
    try:
        ctx['frames_sha'] = sha256_file(a.frames)
        ctx['events_sha'] = sha256_file(a.esp32_events)
        z = np.load(a.frames)
        ctx['z'] = z
        ctx['man'] = dec.load_manifest(z)
        ctx['t_send'] = np.asarray(z['t_send_ns'], dtype=np.float64) / 1000.0
        ctx['mosi'], ctx['miso'] = z['mosi'], z['miso']
        ctx['marks'] = stm.run_marks(a.esp32_events, getattr(a, 'run', None))
        stm.require_run(ctx['marks'])
        # S6T8-18: --run tới bộ giải; S6T8-16: shift x256 theo giờ Pi qua chân đánh dấu khi có đồng hồ
        ctx['res'] = dec.decode(z['t_send_ns'], ctx['mosi'], ctx['miso'], a.esp32_events,
                                cal=dec.load_cal(z, a), logger_first=getattr(a, 'logger_first', False),
                                clock_affine=a.clock_affine, run=getattr(a, 'run', None), shift_on_clock=True)
        ctx['clock'] = None
        if a.clock_json:
            with open(a.clock_json, encoding='utf-8') as fh:
                ctx['clock'] = json.load(fh)
        ctx['clock_sha'] = sha256_file(a.clock_json) if a.clock_json else None
        ctx['faults_sha'] = None
    except stm.RunProblem:
        raise
    except (OSError, KeyError, ValueError) as ex:
        raise InputError(str(ex)) from None
    ctx['has_clock'] = a.clock_affine is not None
    off, rate = a.clock_affine or (0.0, 1.0)
    ctx['off'], ctx['rate'] = off, rate
    tb, ta, c, eseq, tb_esp = t3b.load_esp32_reads(a.esp32_events, off, rate, marks=ctx['marks'])
    ctx.update(tb=tb, ta=ta, counts=c, eseq=eseq, tb_esp=tb_esp)
    m = ctx['marks']
    s0 = stm._mark_int(m, 'run_start', 'timestamp_us')
    s1 = stm._mark_int(m, 'run_end', 'timestamp_us')
    ctx['e_stream'] = stm.enc_stream(eseq, tb_esp, s0 if s0 is not None else 0.0,
                                     s1 if s1 is not None else float('inf'), m)
    ctx['q_stream'] = stm.qseq_stream(a.esp32_events, m)
    ctx['rhythm'] = stm.read_rhythm(tb_esp, m)
    ctx['j_pi'] = j_lines(a.esp32_events, off, rate) if ctx['has_clock'] else []
    esp_span = ctx['res'].get('esp32_run_esp_us')
    ctx['cb_rows'], ctx['cb_stats'], _ = t4v.score_callbacks(ctx['res'], ctx['mosi'], esp_span)
    for r in ctx['cb_rows']:                    # L7-5: d_i = t_pi(callback) - t_send[frame nguồn]
        if r.get('t_pi_us') is not None and r.get('src_frame') is not None:
            r['d_us'] = r['t_pi_us'] - ctx['t_send'][r['src_frame']]
        else:
            r['d_us'] = None
    ctx['delta'] = None
    c = ctx['clock']
    if c is not None and c.get('ma') == 3:       # TS-1, TS-2: đồng bộ chưa kết luận
        isr = c.get('delta_sync_isr_us')
        ctx['clock_m3'] = 'chua_ket_luan' if isr is not None and float(isr) > 250.0 else 'thieu_bang_chung'
    else:
        ctx['clock_m3'] = None
    if a.delta_sync_us is not None:
        ctx['delta'] = float(a.delta_sync_us)
    elif ctx['clock_m3'] is None and not ctx['has_clock']:
        ctx['clock_m3'] = 'thieu_bang_chung'     # không đồng hồ nào: không quy giờ, không có δ
    # S6T8-11: luật thời gian chỉ chấm khi có cả phép quy giờ ESP32 -> Pi và cận δ
    ctx['timed'] = ctx['has_clock'] and ctx['delta'] is not None
    ctx['reasons'] = []
    return ctx


def cases_from_faults(ctx, want_fault):
    """Cửa sổ lỗi của lượt từ manifest `faults` (+ đối chiếu file --faults nếu cho: sha256 và rows,
    chống nhầm file -> mã 2). t0/stop từ `phases_t0_stop` phải bằng manifest t0_step/stop_step.
    Ca `khong_tinh` cho cửa sổ `cut`/`not_run` (spec dòng 126). S6T8-12: sự kiện của manifest so với
    `fault_check.expected_events` (thiết kế §8.1 bước 3); lệch = lỗi cấp lượt. S6T8-13: lượt chưa tới RUN
    (t0 = None) thì mọi cửa sổ là `not_run`."""
    a, man, z = ctx['args'], ctx['man'], ctx['z']
    if man is None or man.get('faults') is None or 'mosi_true' not in z.files:
        raise InputError('lượt không có --faults: manifest faults = null / không có mosi_true')
    fm = man['faults']
    ctx['true'] = z['mosi_true']
    if a.faults:
        try:
            raw = open(a.faults, 'rb').read()
            rows = fsch.parse(raw.decode('utf-8'))
        except (OSError, UnicodeDecodeError, fsch.ScheduleError) as ex:
            raise InputError(f'--faults {a.faults}: {ex}') from None
        sha = fsch.file_sha256(raw)
        if sha != fm.get('sha256') or fsch.rows_as_json(rows) != fm.get('rows'):
            raise InputError(f'--faults {a.faults}: sha256/rows khác manifest faults (nhầm file lịch)')
        ctx['faults_sha'] = sha
    else:
        ctx['faults_sha'] = fm.get('sha256')
        try:
            rows = [fsch.Row(d['id'], d['fault'], d['target'], d['start_ms'], d['end_ms'],
                             tuple(sorted(d['params'].items()))) for d in fm.get('rows') or []]
        except (KeyError, TypeError) as ex:
            raise InputError(f'manifest faults.rows sai dạng: {ex}') from None
    bad = [r.id for r in rows if r.fault != want_fault]
    if bad:
        raise InputError(f'lịch có lỗi {bad} không phải {want_fault} (lệnh {a.lenh} chỉ chấm một loại)')
    n = len(ctx['mosi'])
    t0, stop, prob = fc.phases_t0_stop(man, n)
    if prob:
        raise InputError(prob)
    if fm.get('t0_step') != t0 or fm.get('stop_step') != stop:
        raise InputError(f't0/stop từ pha lượt ({t0}, {stop}) khác manifest t0_step/stop_step '
                         f'({fm.get("t0_step")}, {fm.get("stop_step")})')
    evs = fm.get('events')
    if not fc.events_typed(evs):
        raise InputError('manifest faults.events sai dạng')
    exp_ev, exp_nr = fc.expected_events(rows, t0, stop, n)
    ctx['event_problem'] = []
    if sorted(evs, key=lambda e: (e[0], fc.WHY_RANK[e[3]], e[1])) != exp_ev:
        ctx['event_problem'].append('sự kiện đã thi hành (manifest faults.events) khác sự kiện kỳ vọng từ lịch, '
                                    't0, bước dừng (thiết kế §8.1 bước 3, S6T8-12)')
    if sorted(fm.get('not_run') or []) != sorted(exp_nr):
        ctx['event_problem'].append(f'not_run {fm.get("not_run")} ≠ kỳ vọng {exp_nr} (S6T8-12)')
    on_ids = {e[1] for e in evs if e[2] == 1}
    cut_step = {e[1]: e[0] for e in evs if e[3] == 'cut'}
    off_ids = {e[1] for e in evs if e[3] == 'off'}
    not_run = set(fm.get('not_run') or [])
    cases = []
    rep = defaultdict(int)
    for r in rows:
        key = (r.fault, r.target)
        rep[key] += 1
        why = 'not_run' if (t0 is None or r.id in not_run) else ('cut' if r.id in cut_step else None)
        k_on = None if t0 is None else t0 + r.start_ms
        k_off = None if t0 is None else t0 + r.end_ms
        cases.append(dict(id=r.id, fault=r.fault, target=r.target, wheel=r.target if r.fault == 'enc_loss' else '',
                          rep=rep[key], row=r, k_on=k_on, k_off=k_off,
                          k_eff_off=t0 + cut_step[r.id] if r.id in cut_step and t0 is not None else k_off,
                          frame_start=k_on, frame_end=k_off,
                          ket_qua=KTINH if why else None, ly_do=why or '',
                          observed_start_us=None, observed_end_us=None))
    ctx.update(rows=rows, rows_json=fm.get('rows'), t0=t0, stop=stop, on_ids=on_ids, off_ids=off_ids,
               cases=cases)
    return cases


def locked_problem(rows_json, kind):
    """S6T8-12 (TS-6 (b), hồ sơ khóa D2): lịch của lượt phải là đúng lịch khóa `t8_schedule.make_rows(kind)`
    (d 100 ms, s 0,3, cửa sổ, bánh, thứ tự); `check_t8` chỉ kiểm cấu trúc (nhận cả d = 50 ms). None = đúng."""
    want, _ = t8s.make_rows(kind)
    if fsch.rows_as_json(want) != rows_json:
        return (f'lịch của lượt khác lịch khóa TS-6 (rpi5/t8_schedule.make_rows({kind!r}): số khóa cùng hồ sơ '
                'kích thích, S6T8-12)')
    return None


def span_of(ctx, case, margin_us):
    """S6T8-5: đoạn [giờ gửi frame bơm − margin; giờ gửi frame hết bơm (hay bước cắt) + margin], đoạn ĐÓNG,
    theo giờ gửi của frame nguồn (L7-16 (iii), L7-5), không theo chỉ số frame. None cho ca not_run."""
    if case.get('k_on') is None or case['ly_do'] == 'not_run':
        return None
    t = ctx['t_send']
    n = len(t)
    k1 = min(case['k_eff_off'], n - 1)
    return float(t[min(max(case['k_on'], 0), n - 1)]) - margin_us, float(t[k1]) + margin_us


def in_span(ctx, src, span):
    return span is not None and src is not None and span[0] <= ctx['t_send'][src] <= span[1]


def enc_run(ctx):
    """Đối tượng t3b_score.Run của lượt: ω gửi từ MOSI gửi (decode_state(mosi)), count mở vòng,
    lần gọi H7 (bản ghi 0x35/0x36, chỉ lần gọi có giờ Pi), δ của chân đánh dấu."""
    w_d = np.array([decode_state(bytes(m))[:4] for m in ctx['mosi']])
    sign = tuple(int(x) for x in getattr(ctx['args'], 'count_sign', '1,1,1,1').split(','))
    calls = {w: [c for c in v if c[1] is not None] for w, v in ctx['res']['_calls'].items()}
    return t3b.Run(ctx['t_send'], w_d, ctx['tb'], ctx['ta'], ctx['counts'], calls=calls,
                   count_sign=sign, delta_sync_us=ctx['delta'] or 0.0, frame_lag=0)


def score_wheel(ctx, run, w, k0, k1, name):
    """Run.score trên cửa sổ frame [k0; k1]: lịch dựng tại chỗ (id, wheel, kind, w_from, w_to,
    win_start_ms, win_end_ms = chỉ số frame, frame_lag = 0)."""
    if k0 < 0 or k1 >= len(ctx['t_send']):
        return None
    try:
        return run.score(SimpleNamespace(id=name, wheel=w, kind='t8_window', w_from=None, w_to=None,
                                         win_start_ms=k0, win_end_ms=k1))
    except t3b.WindowNotScored:
        return None


def wheel_sub(ctx, run, case, wheels, k0, k1):
    """Z14/L7-16: các bánh không bơm đúng theo T3b trên [k0; k1]: S6T8-3 dùng kết luận T3b đủ (`verdict`:
    |e| ≤ N_tol theo §4, 0 bước đếm ngược, số lần gọi _stop/_start_wheel = số sự kiện theo lịch) và yêu cầu
    công cụ u_t ≤ ¼·(N_tol − số hạng cố định) (T3b, §4.1): vượt -> khong_du_dieu_kien."""
    subs, nums = [], {}
    for w in wheels:
        s = score_wheel(ctx, run, w, k0, k1, f"{case['id']}-w{w}")
        if s is None:
            subs.append((KDDK, f'bánh {w}: cửa sổ frame [{k0}; {k1}] ra ngoài log frame hay lần đọc'))
            nums[f'e_other_{w}'] = None
            continue
        nums[f'e_other_{w}'] = s['err_counts']
        nums[f'n_tol_other_{w}'] = s['n_tol']
        nums[f'u_t_{w}'] = s['uncertainty']
        nums[f'u_t_ok_{w}'] = s['u_t_ok']
        nums[f'back_other_{w}'] = s['backward_steps']
        if not s['u_t_ok']:
            subs.append((KDDK, f'bánh {w}: u_t {s["uncertainty"]:.3f} > ¼·(N_tol − cố định) {s["u_t_limit"]:.3f} '
                         '(yêu cầu công cụ T3b, §4.1)'))
        if s['verdict'] == 'fail':
            subs.append((KDAT, f'bánh {w}: T3b không đạt (e {s["err_counts"]:.1f}, N_tol {s["n_tol"]:.1f}, '
                         f'bước ngược {s["backward_steps"]}, lần gọi {s["n_calls_actual"]}/{s["n_calls_expected"]})'))
        elif s['verdict'] == 'inconclusive':
            subs.append((CKL, f'bánh {w}: T3b chưa kết luận (|e| ± u_t chứa N_tol, hay lần gọi sát biên, §4)'))
    return subs, nums


def stall_verdict(tb, ta, c, lo, hi, d, win=ENC_WIN_US):
    """S6T8-4, Z14 "|Δcount| ≥ 1 trong MỌI cửa sổ 20 ms" của [lo; hi] (cửa sổ trượt). Một lần count đổi
    giữa hai lần đọc liền nhau i, i+1 nằm trong (t_before_i − δ; t_after_(i+1) + δ). Đạt chắc khi khoảng
    LỚN NHẤT có thể giữa hai lần đổi liền nhau (tính cả hai mép lo, hi, chỉ dùng lần đổi nằm trọn trong
    [lo; hi]) ≤ 20 ms; không đạt chắc khi khoảng NHỎ NHẤT có thể > 20 ms (có cửa sổ 20 ms chắc chắn không
    đổi); còn lại chưa kết luận (§4). None khi lần đọc không phủ [lo; hi]."""
    i0 = max(0, bisect.bisect_left(tb, lo - win) - 1)
    i1 = min(len(tb), bisect.bisect_right(tb, hi + win) + 1)
    if i1 - i0 < 2 or tb[i0] - d > lo or ta[i1 - 1] + d < hi:
        return None
    ch = [(tb[i] - d, ta[i + 1] + d) for i in range(i0, i1 - 1) if int(c[i + 1]) != int(c[i])]
    inner = [x for x in ch if x[0] >= lo and x[1] <= hi]
    if inner:
        g_max = max([inner[0][1] - lo, hi - inner[-1][0]]
                    + [b[1] - a[0] for a, b in zip(inner, inner[1:])])
        if g_max <= win:
            return DAT
    meet = [x for x in ch if x[1] >= lo and x[0] <= hi]
    if not meet:
        return KDAT
    g_min = max([meet[0][0] - lo, hi - meet[-1][1]] + [b[0] - a[1] for a, b in zip(meet, meet[1:])])
    return KDAT if g_min > win else CKL


def enc_case(case, ctx, run):
    """Z14 mất encoder: (1) trước bơm bánh quay đều, (2) trong bơm count đứng, (3) phục hồi ≤ hp + p,
    (4) ba bánh kia đúng T3b trên cùng đoạn, (5) số lần gọi _stop/_start_wheel của bánh bơm chỉ báo."""
    w = fc.WHEEL_IDX[case['row'].target]
    t_send, d = ctx['t_send'], ctx['delta']
    k_on, k_off = case['k_on'], case['k_off']
    t1, t2 = t_send[k_on], t_send[k_off]
    tb, ta, c = ctx['tb'], ctx['ta'], run.c
    subs = []
    case['wheel'] = case['row'].target
    # 1. trước bơm [t1 − 0,5 s; t1): mọi frame |ω_eff,w| >= 2 rad/s (MOSI gửi); mọi cửa sổ 20 ms có count đổi
    k0 = k_on - t8s.PRE_ENC_MS
    w_ok = k0 >= 0 and all(abs(run.w_eff[k, w]) >= 2.0 for k in range(k0, k_on))
    st = stall_verdict(tb, ta, c[:, w], t1 - PRE_ENC_US, t1, d) if len(tb) else None
    case['pre_ok'] = bool(w_ok and st == DAT)
    case['pre_stall'] = st
    if not w_ok:
        subs.append((KDDK, 'trước bơm: MOSI không lệnh |ω_eff| ≥ 2 rad/s suốt 0,5 s trước bơm (Z14)'))
    elif st is None:
        subs.append((KDDK, 'trước bơm: không có lần đọc count phủ 0,5 s trước bơm'))
    elif st == KDAT:
        # S6T8-4 (W5/Z19): MOSI đã lệnh quay, luồng E chấm riêng, count đứng ≥ 20 ms là lỗi quan sát được
        subs.append((KDAT, 'trước bơm: có cửa sổ 20 ms count đứng dù MOSI lệnh |ω_eff| ≥ 2 rad/s (Z14, W5)'))
    elif st == CKL:
        subs.append((CKL, 'trước bơm: δ chứa ngưỡng 20 ms của một khoảng count đứng (§4)'))
    # 2. trong bơm: A = (1) + 1 ms + p, B = frame hết bơm; hẹp ±δ trong, rộng ±δ ngoài
    A, B = t1 + 1000.0 + P_US, t2
    narrow = [i for i in range(len(tb)) if tb[i] >= A + d and ta[i] <= B - d]
    wide = [i for i in range(len(tb)) if tb[i] >= A - d and ta[i] <= B + d]
    if not narrow:
        subs.append((KDDK, 'trong bơm: không lần đọc nào chắc chắn trong [A; B] (δ)'))
        case['during_ok'] = None
    else:
        v0 = int(c[narrow[0], w])
        same = all(int(c[i, w]) == v0 for i in narrow)
        case['during_ok'] = same
        if not same:
            subs.append((KDAT, 'count của bánh bơm đổi trong khoảng bơm (tập hẹp)'))
        elif not all(int(c[i, w]) == v0 for i in wide):
            subs.append((CKL, 'count đổi trong tập rộng (±δ), đứng trong tập hẹp (§4: bất định chứa ngưỡng)'))
        prev = [i for i in wide if int(c[i, w]) != v0]
        case['observed_start_us'] = float(ta[prev[-1]]) if prev else float(ta[wide[0]])
    # 3. phục hồi: hp = nửa chu kỳ encoder ở ω_d(k_off); T = hết bơm + 1 ms + hp + p. S6T8-2: count phải
    #    đổi SAU B: gốc = lần đọc đầu nằm trọn sau B (t_before − δ ≥ B), không phải lần đọc cuối trước B
    wd = float(run.w_d[k_off, w])
    if abs(wd) <= ts.DEADBAND:
        subs.append((KDDK, f'|ω_d(k_off)| = {abs(wd):.4g} rad/s trong deadband: hp không xác định'))
    else:
        hp_us = math.pi / (330.0 * abs(wd)) * 1e6
        T = t2 + 1000.0 + hp_us + P_US
        case['deadline_us'] = float(T - t2)
        i_ref = bisect.bisect_left(tb, B + d)
        if i_ref >= len(tb):
            subs.append((KDDK, 'phục hồi: không lần đọc nào nằm trọn sau frame hết bơm'))
        else:
            goc = int(c[i_ref, w])
            i1 = next((i for i in range(i_ref + 1, len(ta)) if int(c[i, w]) != goc), None)
            if i1 is None:
                subs.append((KDAT, 'phục hồi: không lần đọc nào sau hết bơm có count đổi so với lần đọc đầu '
                             'sau hết bơm (S6T8-2)'))
            else:
                case['recovery_us'] = float(ta[i1] - t2)
                case['observed_end_us'] = float(ta[i1])
                if ta[i1] + d <= T:
                    pass
                elif tb[i1 - 1] - d > T and ta[i_ref] + d <= T:
                    subs.append((KDAT, f'phục hồi trễ: count chưa đổi sau hết bơm tới lần đọc bắt đầu sau T '
                                 f'({tb[i1 - 1] - d - T:.0f} µs quá hạn)'))
                else:
                    subs.append((CKL, 'phục hồi: bất định δ chứa hạn T (§4)'))
    # 4. ba bánh không bơm đúng theo T3b trên CÙNG đoạn [frame bơm; frame hết bơm] (Z14, S6T8-3)
    s4, nums = wheel_sub(ctx, run, case, [x for x in range(4) if x != w], k_on, k_off)
    subs += s4
    case.update(nums)
    # 5. lần gọi _stop/_start_wheel của bánh w quanh cửa sổ: chỉ báo (không chấm)
    calls = ctx['res']['_calls'].get(w, [])
    case['n_stop_calls'] = sum(1 for k, t, *_ in calls if k == 'P' and t is not None
                               and t1 - 5000 <= t <= t2 + 5000)
    case['n_start_calls'] = sum(1 for k, t, *_ in calls if k == 'S' and t is not None
                                and t1 - 5000 <= t <= t2 + 5000)
    return subs


def nf_maps(ctx):
    """nf (frame H7 đầy đủ) <-> frame Pi: nf->i của `_fmap`, i->nf ngược, carrier_j -> nf. Bản đồ
    carrier lấy `_carrier_nf` của decode (mọi hàng mang bản ghi); chỉ fmap thì bỏ sót bản ghi mang
    trên hàng không phải hàng đầu của nf."""
    fmap = ctx['res'].get('_fmap') or {}
    i_of = {nf: v['i'] for nf, v in fmap.items()}
    nf_of = {v['i']: nf for nf, v in fmap.items()}
    carrier = ctx['res'].get('_carrier_nf') or {v['carrier']: nf for nf, v in fmap.items()}
    return fmap, i_of, nf_of, carrier


def rec_nf(rec, carrier):
    """nf đầy đủ của một bản ghi log (nf16 + ref nf của frame mang); None khi không có."""
    ref = carrier.get(rec['carrier_j'])
    if ref is None or rec['f'].get('nf16') is None:
        return None
    return dec.nf_full(rec['f']['nf16'], ref)


def seg_b(segs, cyc):
    """µs/cycle (hệ số b của đoạn khớp `fit_clock`) chứa cyc: TIM6 ~483 MHz -> 100 µs ≈ 48 000 cyc."""
    s = min(segs, key=lambda s: 0.0 if s['cyc_lo'] <= cyc <= s['cyc_hi']
            else min(abs(cyc - s['cyc_lo']), abs(cyc - s['cyc_hi'])))
    return s['b'], s


def assign_holds(ctx):
    """S6T8-1 (TS-9 "`nf` ≥ frame đó, chỉ dùng để ghép"): mỗi bản ghi HOLD_ON (HOLD_OFF) ghép vào cửa sổ có
    nf(frame bơm) (nf(frame hết bơm / bước cắt)) lớn nhất không vượt nf của bản ghi; chấm theo ΔCYC ở ca.
    S6T8-13: cửa sổ `not_run` không có ON; cửa sổ `cut` ở bước sau frame cuối không có frame tháo bit, không
    đòi OFF. TS-7 tổng số: số bản ghi = số cửa sổ phải có; bản ghi không ghép được hay cửa sổ `cut` khác 1
    bản ghi -> lỗi cấp lượt."""
    fmap, _, nf_of, carrier = nf_maps(ctx)
    recs = ctx['res']['_records']
    n = len(ctx['t_send'])
    fails = []
    for typ, tag, key in ((dec.REC_HOLD_ON, 'hold_on', 'k_on'), (dec.REC_HOLD_OFF, 'hold_off', 'k_eff_off')):
        wins, want = [], 0
        for c in ctx['cases']:
            c['_' + tag + '_recs'] = []
            k = c.get(key)
            if k is None or c['ly_do'] == 'not_run' or k >= n:
                continue
            want += 1
            if nf_of.get(k) is not None:
                wins.append((nf_of[k], c))
        wins.sort(key=lambda x: x[0])
        los = [x[0] for x in wins]
        mine = [r for r in recs if r['type'] == typ and rec_nf(r, carrier) is not None]
        extra = 0
        for r in mine:
            j = bisect.bisect_right(los, rec_nf(r, carrier)) - 1
            if j < 0:
                extra += 1
            else:
                wins[j][1]['_' + tag + '_recs'].append(r)
        if len(mine) != want or extra:
            fails.append(f'{tag}: {len(mine)} bản ghi ≠ {want} cửa sổ phải có ({extra} bản ghi trước mọi cửa sổ) '
                         '(TS-7)')
        for c in ctx['cases']:
            if c['ly_do'] == 'cut' and c.get(key) is not None and c[key] < n and len(c['_' + tag + '_recs']) != 1:
                fails.append(f'ca cut {c["id"]}: {len(c["_" + tag + "_recs"])} bản ghi {tag} (TS-7)')
    return fails


def imu_loss_case(case, ctx, run):
    """Mất IMU (Y14, L7-2, T8-F 6, TS-6/7/9). S6T8-14: luật theo danh tính frame nguồn (src ≤ k_on: dữ liệu
    trước bơm; k_on < src < k_off: dựng trong lúc bơm; src ≥ k_off: phục hồi), δ ở các biên thời gian."""
    t_send, d = ctx['t_send'], ctx['delta'] or 0.0
    res = ctx['res']
    k_on, k_off = case['k_on'], case['k_off']
    t1, t_off = t_send[k_on], t_send[k_off]
    cb = [r for r in ctx['cb_rows'] if r.get('t_pi_us') is not None and r.get('src_frame') is not None]
    subs = []
    fmap, i_of, nf_of, carrier = nf_maps(ctx)
    nf_on, nf_off = nf_of.get(k_on), nf_of.get(k_off)
    if nf_on is None or nf_off is None:
        subs.append((KDAT, 'H7 không có nf của frame bơm/hết bơm trong _fmap (H7 không ghi callback, '
                     'L7-21 (a))'))
        return subs
    # 3a. luật danh tính (không cần giờ): không callback nào có frame nguồn sau frame bơm mà trước hết bơm
    bad_src = [r for r in ctx['cb_rows'] if r.get('src_frame') is not None and k_on < r['src_frame'] < k_off]
    if bad_src:
        r0 = bad_src[0]
        subs.append((KDAT, f'{len(bad_src)} callback ESP32 có frame nguồn trong (k_on; k_off) (dựng trong lúc '
                     f'bơm; đầu: {r0["kind"]} src={r0["src_frame"]})'))
    miss = ctx.get('h7_miss')
    if not ctx['timed']:
        subs.append((TBC, NO_TIME))
    else:
        # 1. trước bơm: thông lượng T4 trên hai cửa sổ 1 s, hở gyro qua ranh giới hai lát (spec Z14)
        pre = [throughput_t4(ctx['j_pi'], t1 - 2_000_000.0, t1 - 1_000_000.0),
               throughput_t4(ctx['j_pi'], t1 - 1_000_000.0, t1)]
        case['pre_ok'] = all(o for o, _ in pre)
        case['pre_detail'] = {f'{i}': det for i, (_, det) in enumerate(pre)}
        if not case['pre_ok']:
            subs.append((KDDK, f'trước bơm: thông lượng T4 không đạt {case["pre_detail"]} (spec)'))
        # 2. mốc (3)_loại: callback cuối của dữ liệu trước bơm (src ≤ k_on) tới trước hết bơm
        for kind in KINDS3:
            old = [r['t_pi_us'] for r in cb if r['kind'] == kind and r['src_frame'] <= k_on
                   and r['t_pi_us'] < t_off]
            m3 = max(old) if old else None
            case[f'last_cb_{kind}_us'] = m3
            if m3 is None:
                if miss:     # L7-21 (a): mốc thiếu khi H7 lỡ cạnh là lỗi sản phẩm
                    subs.append((KDAT, f'(3)_{kind}: không có callback trước hết bơm, H7 lỡ cạnh {miss} lần '
                                 '(L7-21 (a))'))
                else:
                    subs.append((KDDK, f'(3)_{kind}: không có callback nào trước hết bơm'))
            elif m3 + d <= t1 + T5_US:
                pass
            elif m3 - d > t1 + T5_US:
                subs.append((KDAT, f'(3)_{kind} − (1) = {m3 - t1:.0f} µs > 5 chu kỳ ({T5_US:.0f} µs)'))
            else:
                subs.append((CKL, f'(3)_{kind}: δ chứa hạn t1 + 5 chu kỳ'))
        case['observed_start_us'] = max((case[f'last_cb_{k}_us'] for k in KINDS3
                                         if case[f'last_cb_{k}_us'] is not None), default=None)
        # 3b. luật thời gian cho dữ liệu trước bơm: không callback nào tới trong [t1 + T5; t_off] (δ như §4)
        bad_in, edge_in = [], []
        for r in cb:
            if r['src_frame'] > k_on:
                continue
            t = r['t_pi_us']
            if t - d >= t1 + T5_US and t + d <= t_off:
                bad_in.append(r)
            elif t + d >= t1 + T5_US and t - d <= t_off:
                edge_in.append(r)
        if bad_in:
            r0 = bad_in[0]
            subs.append((KDAT, f'{len(bad_in)} callback trong [t1 + T5; hết bơm] '
                         f'(đầu: {r0["kind"]} t_pi−t1 = {r0["t_pi_us"] - t1:.0f} µs)'))
        if edge_in:
            r0 = edge_in[0]
            subs.append((CKL, f'{len(edge_in)} callback sát biên [t1 + T5; hết bơm] (δ) '
                         f'(đầu: {r0["kind"]} t_pi−t1 = {r0["t_pi_us"] - t1:.0f} µs)'))
        # 4. phục hồi: callback đầu có frame nguồn ≥ k_off của mỗi loại ≤ t_off + T5; rồi thông lượng T4 1 s
        #    của loại đó từ callback đầu của chính nó (CẦN QUYẾT #5: cách đặt cửa sổ 1 s phục hồi)
        firsts, tput = {}, {}
        for kind in KINDS3:
            aft = [r['t_pi_us'] for r in cb if r['kind'] == kind and r['src_frame'] >= k_off]
            firsts[kind] = min(aft) if aft else None
            case[f'first_cb_{kind}_us'] = firsts[kind]
            if firsts[kind] is None:
                subs.append((KDAT, f'phục hồi: không có callback {kind} nào có frame nguồn ≥ frame hết bơm'))
                continue
            if firsts[kind] + d <= t_off + T5_US:
                pass
            elif firsts[kind] - d > t_off + T5_US:
                subs.append((KDAT, f'phục hồi trễ: callback {kind} đầu (nguồn ≥ hết bơm) − t_off = '
                             f'{firsts[kind] - t_off:.0f} µs > {T5_US:.0f} µs'))
            else:
                subs.append((CKL, f'phục hồi {kind}: δ chứa hạn t_off + T5'))
            ok_t, det_t = throughput_t4(ctx['j_pi'], firsts[kind], firsts[kind] + 1_000_000.0, (kind,))
            tput[kind] = det_t
            if not ok_t:
                subs.append((KDAT, f'phục hồi: thông lượng T4 {kind} trong 1 s từ callback đầu không đạt {det_t}'))
        case['recovery_tput'] = tput
        case['observed_end_us'] = min((t for t in firsts.values() if t is not None), default=None)
    # 5. HOLD_ON/OFF (bản ghi 0x31/0x32) đã ghép theo nf (assign_holds); đúng 1 mỗi đầu cửa sổ;
    #    ΔCYC = cyc_full(ghi) − cyc callback SPI1 của frame k ∈ [0; 1100/b] (TS-7, TS-9; TIM6 100 µs)
    segs = res['clock']['segments']
    one = {}
    for tag, k in (('hold_on', k_on), ('hold_off', k_off)):
        mine = case.get('_' + tag + '_recs') or []
        case[f'{tag}_recs'] = len(mine)
        if len(mine) != 1:
            subs.append((KDAT, f'{tag}: {len(mine)} bản ghi ghép vào cửa sổ (nf ≥ nf(k)), cần đúng 1'))
            continue
        rec = one[tag] = mine[0]
        if rec.get('cyc_full') is None or not segs:
            subs.append((KDDK, f'{tag}: không quy được CYCCNT (thiếu khớp đồng hồ H7)'))
            continue
        b, _ = seg_b(segs, rec['cyc_full'])
        dcyc = rec['cyc_full'] - fmap[nf_of[k]]['cyc']
        case[f'{tag}_dcyc'] = dcyc
        case[f'{tag}_nf_minus_nf_k'] = rec_nf(rec, carrier) - nf_of[k]
        case[f'{tag}_t_pi_us'] = rec.get('t_pi_us')
        if not (0 <= dcyc <= HOLD_D_US / b):
            subs.append((KDAT, f'{tag}: ΔCYC = {dcyc} ngoài [0; {HOLD_D_US / b:.0f}] '
                         f'(1100 µs tại {1 / b:.0f} MHz)'))
    c_on = one['hold_on'].get('cyc_full') if 'hold_on' in one else None
    c_off = one['hold_off'].get('cyc_full') if 'hold_off' in one else None
    # 6. REPORT: không report có src ∈ [k_on; k_off); cùng epoch với HOLD của CHÍNH cửa sổ (S6T8-1): không
    #    report có cyc giữa cyc ON và cyc OFF (TS-7); mỗi loại rpt_seq(sau OFF) − rpt_seq(trước ON) ≡ 1 (TS-9)
    recs = res['_records']
    reps = res['_reports']
    epoch = next((one[t]['f']['epoch'] for t in ('hold_on', 'hold_off') if t in one), None)
    case['epoch'] = epoch
    same = [r for r in reps if epoch is None or r['epoch'] == epoch]
    cyc_of = {r['idx']: r.get('cyc_full') for r in recs}
    in_src = [r for r in reps if r['src_frame'] is not None and k_on <= r['src_frame'] < k_off]
    if in_src:
        subs.append((KDAT, f'{len(in_src)} REPORT có src_frame trong [k_on; k_off)'))
    if c_on is not None and c_off is not None:
        between = [r for r in same if cyc_of.get(r['log_idx']) is not None
                   and c_on < cyc_of[r['log_idx']] < c_off]
        if between:
            subs.append((KDAT, f'{len(between)} REPORT có CYCCNT giữa HOLD_ON/OFF (TS-7)'))
        for kind in KINDS3:
            kk = [r for r in same if r['kind'] == kind and cyc_of.get(r['log_idx']) is not None]
            before = [r for r in kk if cyc_of[r['log_idx']] < c_on]
            after = [r for r in kk if cyc_of[r['log_idx']] > c_off]
            if not before or not after:
                subs.append((KDAT, f'rpt_seq {kind}: thiếu REPORT trước ON hoặc sau OFF (TS-9)'))
                continue
            first_after = min(after, key=lambda r: cyc_of[r['log_idx']])
            last_before = max(before, key=lambda r: cyc_of[r['log_idx']])
            dseq = (first_after['rpt_seq'] - last_before['rpt_seq']) % 256
            case[f'rpt_seq_{kind}'] = dseq
            if dseq != 1:
                subs.append((KDAT, f'rpt_seq {kind}: sau OFF − trước ON ≡ {dseq} (mod 256) ≠ 1 '
                             f'(rpt_seq nhảy trong lúc bơm, TS-9)'))
    else:
        subs.append((KDAT, 'thiếu HOLD_ON hoặc HOLD_OFF của cửa sổ: không so CYCCNT report (TS-7)'))
    # 7. mốc (2) chỉ báo (TS-6, TS-7; S6T8-17): (2) = t_cạnh(k) + d_1w + ΔCYC/f_H7 − τ_EXTI, d_1w ∈ (0;
    #    t_gửi(k+2) − t_cạnh(k)) khi frame k+2 trả lời đúng k, τ_EXTI ∈ [0; L]; báo (2) − (1) và (3) − (2)
    #    thành khoảng (cận (2) + δ của (3)). Không có cạnh chân đánh dấu ở frame bơm: không có t_cạnh.
    z = ctx['z']
    t_edge = None
    if 't_pulse0_ns' in z.files and ('marker' not in z.files or int(z['marker'][k_on])):
        t_edge = float(z['t_pulse0_ns'][k_on]) / 1000.0
    fr = res['_frames_rows']
    answered = k_on + 2 < len(fr) and fr[k_on + 2].get('answered') == k_on
    l_us = ctx['args'].l_us
    pkts = [r for r in recs if r['type'] == dec.REC_PKT_READ and r.get('cyc_full') is not None]
    for ki, kind in enumerate(KINDS3):
        for x in ('m2', 'm3_m2'):
            case[f'{x}_{kind}_lo_us'] = case[f'{x}_{kind}_hi_us'] = None
        mine = [r for r in pkts if (r['f']['mask'] >> ki) & 1 and (c_off is None or r['cyc_full'] < c_off)]
        if not mine or not segs:
            continue
        pkt = max(mine, key=lambda r: r['cyc_full'])
        b, _ = seg_b(segs, pkt['cyc_full'])
        dt = (pkt['cyc_full'] - fmap[nf_on]['cyc']) * b
        lo_abs = t_edge + dt - l_us if (t_edge is not None and l_us is not None) else None
        hi_abs = t_send[k_on + 2] + dt if (t_edge is not None and answered) else None
        case[f'm2_{kind}_lo_us'] = lo_abs - t1 if lo_abs is not None else None
        case[f'm2_{kind}_hi_us'] = hi_abs - t1 if hi_abs is not None else None
        m3 = case.get(f'last_cb_{kind}_us')
        if m3 is not None:
            case[f'm3_m2_{kind}_lo_us'] = (m3 - d) - hi_abs if hi_abs is not None else None
            case[f'm3_m2_{kind}_hi_us'] = (m3 + d) - lo_abs if lo_abs is not None else None
    case['m2_note'] = ('; '.join(x for x in ('' if t_edge is not None else 'frame bơm không có cạnh chân đánh dấu',
                                             '' if l_us is not None else 'thiếu --l-us',
                                             '' if answered else 'frame k+2 không trả lời k') if x))
    # Z14 "encoder ở mọi ca … theo T3b": cả 4 bánh trên [k_on − 1000; k_off + 1000] (CẦN QUYẾT #3: đoạn của ca IMU)
    if ctx['timed']:
        s4, nums = wheel_sub(ctx, run, case, [0, 1, 2, 3], k_on - t8s.WIDEN_MS, k_off + t8s.WIDEN_MS)
        subs += s4
        case.update(nums)
    return subs


def coverage_ms(srcs, period_ms=t8s.PERIOD_MS, gap_ms=T_AGE_US / 1000.0):
    """S6T8-8, V4-3 "ít nhất 2 s frame nguồn (tổng)": thời lượng frame nguồn có độ phủ của một loại report =
    tổng các chuỗi frame nguồn (1 frame = 1 ms) có report liền nhau cách ≤ T_age, mỗi chuỗi dài
    (cuối − đầu) + 1 chu kỳ report."""
    s = sorted(set(srcs))
    if not s:
        return 0
    tot, a = 0, s[0]
    for x, y in zip(s, s[1:]):
        if y - x > gap_ms:
            tot += x - a + period_ms
            a = y
    return tot + s[-1] - a + period_ms


def delay_gyro_case(case, ctx, run, u_can, lo_d, hi_d):
    """(ii), (iii) của delay/gyro (L7-16, L7-17) trên đoạn mở rộng đóng theo giờ gửi frame nguồn (S6T8-5):
    d_i ∈ [d_nền − u_căn; d_nền + u_căn]; mọi report H7 trong đoạn tới cổng SPI phải có callback (S6T8-7);
    thông lượng T4 từng lát 1 s theo frame nguồn, hở gyro trên chuỗi liên tục (TS-9, S6T8-6), chấm cả khi
    chưa có u_căn; Z14 encoder cả 4 bánh (CẦN QUYẾT #3: đoạn của ca IMU)."""
    t_send = ctx['t_send']
    k_on, k_off = case['k_on'], case['k_off']
    span = span_of(ctx, case, WIDEN_US)
    subs = []
    test = [r for r in ctx['cb_rows'] if in_span(ctx, r.get('src_frame'), span)]
    case['n_test'] = len(test)
    if not ctx['timed']:
        subs.append((TBC, NO_TIME))
    elif u_can is None:
        subs.append((KDDK, 'không lập được u_căn (độ phủ V4-3 hay lượt nền thiếu)'))
    else:
        ds = [r['d_us'] for r in test if r.get('d_us') is not None]
        case['d_min_us'] = min(ds) if ds else None
        case['d_max_us'] = max(ds) if ds else None
        case['u_can_us'] = u_can
        if any(x < lo_d or x > hi_d for x in ds):
            subs.append((KDAT, f'd_i trong đoạn mở rộng ra ngoài [d_nền ± u_căn] = [{lo_d:.0f}; {hi_d:.0f}] µs '
                         f'(min {case["d_min_us"]:.0f}, max {case["d_max_us"]:.0f})'))
    firsts = sorted((r for r in ctx['cb_rows']
                     if r.get('src_frame') is not None and r.get('t_pi_us') is not None),
                    key=lambda r: r['t_pi_us'])
    on = next((r for r in firsts if r['src_frame'] >= k_on), None)
    off = next((r for r in firsts if r['src_frame'] >= k_off), None)
    case['observed_start_us'] = on['t_pi_us'] if on else None
    case['observed_end_us'] = off['t_pi_us'] if off else None
    # S6T8-7: report H7 tới cổng SPI có frame nguồn trong đoạn phải có callback (bằng chứng (ii), (iii));
    # không có: C1-5 quy về DUT khi bộ đếm bỏ ở callback của DUT tăng, không thì W5 (CẦN QUYẾT #17)
    reps = [r for r in ctx['res']['_reports'] if r.get('esp32_spi') and r['src_frame'] is not None]
    have = {id(r['src']) for r in ctx['cb_rows'] if r.get('src') is not None}
    no_cb = [r for r in reps if in_span(ctx, r['src_frame'], span) and id(r) not in have]
    case['n_no_callback'] = len(no_cb)
    if no_cb:
        txt = (f'{len(no_cb)} report có frame nguồn trong đoạn tới cổng SPI mà không có callback '
               f'(đầu: {no_cb[0]["kind"]} src={no_cb[0]["src_frame"]})')
        if ctx.get('dut_drop'):
            subs.append((TBC, txt + '; bộ đếm bỏ report ở callback của DUT tăng (C1-5) — CẦN QUYẾT #17'))
        else:
            subs.append((KDAT, txt + ' (L7-16 (ii)–(iii), W5) — CẦN QUYẾT #17'))
    # thông lượng: lát 1 s theo giờ gửi frame nguồn phủ đoạn; lát cuối căn mép phải (TS-9, S6T8-6)
    rate_a = ctx['rate']
    lo_t, hi_t = span
    starts = [lo_t + i * 1e6 for i in range(int((hi_t - lo_t) // 1e6))]
    if not starts or starts[-1] + 1e6 < hi_t:
        starts.append(hi_t - 1e6)
    bad = []
    for s in starts:
        per = {k: 0 for k in KINDS3}
        for r in reps:
            if s <= t_send[r['src_frame']] < s + 1e6 or (s == starts[-1] and t_send[r['src_frame']] == hi_t):
                per[r['kind']] = per.get(r['kind'], 0) + 1
        if any(not (F_LO <= c <= F_HI) for c in per.values()):
            bad.append((round(s - lo_t), per))
    g = sorted((r for r in reps if r['kind'] == 'gyro' and r.get('esp32_t_us') is not None),
               key=lambda r: r['esp32_t_us'])
    gaps = [rate_a * (b['esp32_t_us'] - a['esp32_t_us']) for a, b in zip(g, g[1:])
            if in_span(ctx, a['src_frame'], span) or in_span(ctx, b['src_frame'], span)]
    case['gyro_gap_max_us'] = max(gaps, default=None)
    if gaps and max(gaps) > T_AGE_US:
        bad.append(('gyro_gap', max(gaps)))
    case['tput_bad'] = bad
    if bad:
        subs.append((KDAT, f'thông lượng trong đoạn mở rộng không đạt: {bad[:3]} '
                     '(spec: một loại thiếu report trong cửa sổ thì ca không đạt, TS-9)'))
    if ctx['timed']:
        s4, nums = wheel_sub(ctx, run, case, [0, 1, 2, 3], k_on - t8s.WIDEN_MS, k_off + t8s.WIDEN_MS)
        subs += s4
        case.update(nums)
    return subs


def case_verdict(case, subs):
    """Kết luận ca: khong_dat > khong_du_dieu_kien > thieu_bang_chung > chua_ket_luan > dat."""
    if not subs:
        return DAT, ''
    best = max((s[0] for s in subs), key=lambda v: RANK[v])
    why = '; '.join(sorted({s[1] for s in subs if s[0] == best}))
    return best, why


def case_of(ctx, src_or_k, margin_us):
    """Ca đếm được có đoạn [bơm − margin; hết bơm + margin] (giờ gửi, đóng) chứa frame; None khi không."""
    return next((c for c in ctx['cases'] if c['ket_qua'] != KTINH
                 and in_span(ctx, src_or_k, span_of(ctx, c, margin_us))), None)


def value_assign(ctx, margin_us):
    """Phần chung mọi lệnh (Z14, L7-3): callback không ghép được, NaN hay lệch quá TOL T4 (4) ->
    khong_dat; gán vào ca khi frame nguồn thuộc đoạn mở rộng của ca, không thì lỗi cấp lượt."""
    run_bad = 0
    for r in ctx['cb_rows']:
        if r['ok']:
            continue
        tgt = case_of(ctx, r.get('src_frame'), margin_us)
        if tgt is not None:
            tgt['_value_bad'] = tgt.get('_value_bad', 0) + 1
        else:
            run_bad += 1
    return run_bad


def run_conditions(ctx, kind, rows):
    """Điều kiện lượt (không đạt -> mã 3): report 20 Hz từ #cfg, imu_source t8 + nhiễu tắt,
    t8_schedule.check_t8 và lịch khóa TS-6 (S6T8-12), conditions() của decode rỗng, nhịp đọc E ok,
    clock.json ma = 0."""
    conds = list(dec.conditions(ctx['res']))
    man, a = ctx['man'], ctx['args']
    cfg = z8.run_cfg(a.esp32_events, ctx['marks'])
    ctx['cfg'] = cfg
    f_rep = None
    if cfg and cfg.get('imu_period_us'):
        try:
            f_rep = 1e6 / float(cfg['imu_period_us'])
        except (TypeError, ValueError):
            pass
    ctx['f_report'] = f_rep
    if f_rep != t8s.REPORT_HZ:
        conds.append(f'report {f_rep} Hz (từ #cfg imu_period_us): mọi lượt T8 cần {t8s.REPORT_HZ} Hz '
                     '(T8-F 5, C4)')
    if man is None:
        conds.append('frames.npz không có manifest lượt')
    else:
        if man.get('imu_source') != 't8':
            conds.append(f"imu_source={man.get('imu_source')!r}: lượt T8 cần 't8' (L7-16 kích thích dốc)")
        if man.get('imu_noise') is not None:
            conds.append(f"imu_noise={man.get('imu_noise')!r}: nhiễu IMU phải tắt (L7-17)")
        if rows is not None and kind is not None:
            try:
                t8s.check_t8(rows, kind, man.get('steps'))
            except t8s.T8Error as ex:
                conds.append(f'lỗi lịch (V4-3): {ex}')
            lp = locked_problem(ctx.get('rows_json'), kind)
            if lp:
                conds.append(lp)
    if ctx['rhythm']['ok'] is not True:
        conds.append('nhịp đọc encoder 1 ms: ' + ('lệch (C1-13)' if ctx['rhythm']['ok'] is False
                                                  else 'không kiểm được (thiếu timestamp mốc)'))
    ev = []                                   # điều kiện "thiếu bằng chứng/đồng hồ": lý do riêng, không phải kddk
    if ctx['clock_m3']:
        ev.append(f'clock.json mã 3 (TS-1/TS-2): {ctx["clock_m3"]}')
    if not ctx['has_clock']:
        ev.append('không có --clock-json/--clock-affine: không quy giờ ESP32 -> Pi (thiếu bằng chứng)')
    if ctx['delta'] is None:
        ev.append('không có delta_sync_us (δ): mọi hạn thời gian chưa kết luận (TS-1)')
    ctx['conds_evid'] = ev
    conds += ev
    return conds


def add_evid(ctx, text):
    ctx['conds'].append(text)
    ctx['conds_evid'].append(text)


def uart_data_losses(ctx):
    """S6T8-10 (TS-9 "lượt có dòng `#uart_fail`, `s_ev_send_err` > 0 hay thiếu dòng D là lượt mất dữ liệu
    đo (Z19)", §4.3 điều 2, 4): `#uart_fail` trong lượt (cả hai file), cột ev_send_err của dòng S trong lượt,
    log_qdrop_run của #run_end, log_send_err_run của #run_stats, luồng log_seq DATA + dòng sự kiện logger
    trong [first_data_seq; last_data_seq] (đọc như s06_esp32_check). Thiếu --esp32-data: thiếu bằng chứng.
    Kèm `dut_drop` (C1-5): bộ đếm bỏ report ở DUT (imu_rx, imu_cbq, imu_mutex của dòng S) tăng trong lượt."""
    a, m = ctx['args'], ctx['marks']
    out = []
    t_lo = (m.get('run_start') or {}).get('t_rx')
    t_hi = (m.get('run_end') or {}).get('t_rx')
    s0, s1 = stm._mark_int(m, 'run_start', 'timestamp_us'), stm._mark_int(m, 'run_end', 'timestamp_us')
    data = getattr(a, 'esp32_data', None)
    n_uf = 0
    for path in [a.esp32_events] + ([data] if data else []):
        for t_rx, line in esp.read_raw(path):
            if line.startswith('#uart_fail') and (t_lo is None or t_rx >= t_lo) and (t_hi is None or t_rx <= t_hi):
                n_uf += 1
    if n_uf:
        out.append(f'{n_uf} dòng #uart_fail trong lượt (TS-9, Z19)')
    send_err, dut = [], []
    for _, line in esp.read_raw(a.esp32_events):
        f = line.split(',')
        if f[0] != 'S' or len(f) not in (15, 16):
            continue
        try:
            t = int(f[2])
            if (s0 is None or t >= s0) and (s1 is None or t <= s1):
                send_err.append(int(f[14]))
                dut.append(int(f[6]) + int(f[7]) + int(f[8]))
        except ValueError:
            continue
    if any(x > 0 for x in send_err):
        out.append(f's_ev_send_err = {max(send_err)} > 0 ở dòng S trong lượt (TS-9, Z19)')
    ctx['dut_drop'] = len(dut) >= 2 and dut[-1] > dut[0]
    for name, key in (('run_end', 'log_qdrop_run'), ('run_stats', 'log_send_err_run')):
        v = stm._mark_int(m, name, key)
        if v:
            out.append(f'#{name} {key} = {v} (§4.3 điều 4, Z19)')
    ctx['data_stream'] = None
    if not data:
        add_evid(ctx, 'không có --esp32-data: không kiểm được luồng DATA của lượt (§4.3 điều 2, TS-9)')
        return out
    rows, lt, bad, _ = esp.parse_data(esp.read_raw(data))
    lo, hi = stm._mark_int(m, 'run_start', 'first_data_seq'), stm._mark_int(m, 'run_end', 'last_data_seq')
    if lo is None or hi is None:
        add_evid(ctx, 'thiếu first_data_seq (#run_start) / last_data_seq (#run_end): không kiểm được luồng DATA')
        return out
    ds = esp.seq_stream([r['seq'] for r in rows] + [int(t['kv']['seq']) for t in lt if 'seq' in t['kv']], lo, hi)
    ds.update(bad_lines=bad)
    ctx['data_stream'] = ds
    if ds['gaps'] or ds['dups'] or bad:
        out.append(f"luồng DATA [{lo}; {hi}]: thiếu {ds['gaps']}, trùng {ds['dups']}, dòng hỏng {bad} "
                   '(§4.3 điều 2, 4; TS-9, Z19)')
    return out


def data_losses(ctx):
    """Z19 -> mã 1: problems() của decode, manifest_check, luồng E (enc_stream), luồng qseq, UART/DATA
    (S6T8-10). Luồng `known` False (thiếu mốc chứng minh: #run_start/#run_end/#run_stats) là
    thieu_bang_chung (mã 3, điều kiện), không phải mất dữ liệu. Đọc kèm bộ đếm miss của H7 (L7-21 (a))."""
    out = list(dec.problems(ctx['res']))
    out += dec.manifest_check(ctx['man'], ctx['z']['t_send_ns'], ctx['mosi'], ctx['miso'])
    es, qs = ctx['e_stream'], ctx['q_stream']
    if not es['ok']:
        notes = stm.stream_notes(es)
        out += notes or ['luồng đọc encoder E mất dữ liệu (Z19)']
    elif not es['known']:
        add_evid(ctx, 'thiếu mốc lượt (#run_start timestamp_us, #run_end enc_ovf_run/'
                      'ev_qdrop_run, #run_stats enc_reads_run): không chứng minh được luồng E '
                      'đủ cả lượt (Z19)')
        ctx['reasons'].append('thieu_bang_chung')
    if not qs['ok'] or qs['malformed']:
        out.append(f"luồng qseq: thiếu {qs['missing']}, trùng {qs['dups']}, hỏng {qs['malformed']}, "
                   f"ev_qdrop_run {qs['ev_qdrop_run']} (Z19)")
    elif not qs['known']:
        add_evid(ctx, 'luồng qseq thiếu mốc chứng minh (#run_start/#run_end qseq, '
                      'ev_qdrop_run): không chứng minh được đủ cả lượt (Z19)')
        ctx['reasons'].append('thieu_bang_chung')
    out += uart_data_losses(ctx)
    ctx['h7_miss'] = h7_miss_rise(getattr(ctx['args'], 'h7_serial', None))
    return out


def streams_rows(ctx):
    es, qs, lg = ctx['e_stream'], ctx['q_stream'], ctx['res']['log']
    dropped = lg.get('h7_dropped')
    out = [dict(stream='E', expected=es['run_reads_expected'], received=es['run_reads_received'],
                gaps=es['eseq_gaps'], dups=es['eseq_dups'], overflow=es['enc_ovf_run'], ok=es['ok']),
           dict(stream='qseq', expected=qs['expected'], received=qs['received'], gaps=qs['missing'],
                dups=qs['dups'], overflow=qs['ev_qdrop_run'],
                ok=qs['ok'] and not qs['malformed']),
           # S6T8-20: chưa đủ TICK (h7_dropped None) thì chưa xác nhận được luồng: ok để trống
           dict(stream='log_h7', expected=None, received=lg.get('records'), gaps=lg.get('gaps'),
                dups=lg.get('repeated_frames'), overflow=dropped,
                ok=(not lg.get('gaps') and dropped == 0) if dropped is not None else None)]
    ds = ctx.get('data_stream')
    if ds is not None:
        out.append(dict(stream='DATA', expected=ds['expected'], received=ds['received'], gaps=ds['gaps'],
                        dups=ds['dups'], overflow=stm._mark_int(ctx['marks'], 'run_end', 'log_qdrop_run'),
                        ok=not (ds['gaps'] or ds['dups'] or ds['bad_lines'])))
    return out


STREAM_COLS = ['idx', 'stream', 'expected', 'received', 'gaps', 'dups', 'overflow', 'ok']
CASE_COLS = ['idx', 'id', 'fault', 'rep', 'wheel', 'frame_start', 'frame_end', 'observed_start_us',
             'observed_end_us', 'ok', 'ket_qua', 'ly_do', 'pre_ok', 'pre_stall', 'during_ok', 'recovery_us',
             'deadline_us', 'n_stop_calls', 'n_start_calls', 'pre_detail', 'last_cb_accel_us',
             'last_cb_gyro_us', 'last_cb_game_rv_us', 'first_cb_accel_us', 'first_cb_gyro_us',
             'first_cb_game_rv_us', 'recovery_tput', 'hold_on_recs', 'hold_off_recs', 'hold_on_dcyc',
             'hold_off_dcyc', 'hold_on_nf_minus_nf_k', 'hold_off_nf_minus_nf_k', 'hold_on_t_pi_us',
             'hold_off_t_pi_us', 'epoch', 'rpt_seq_accel', 'rpt_seq_gyro', 'rpt_seq_game_rv',
             'm2_accel_lo_us', 'm2_accel_hi_us', 'm2_gyro_lo_us', 'm2_gyro_hi_us', 'm2_game_rv_lo_us',
             'm2_game_rv_hi_us', 'm3_m2_accel_lo_us', 'm3_m2_accel_hi_us', 'm3_m2_gyro_lo_us', 'm3_m2_gyro_hi_us',
             'm3_m2_game_rv_lo_us', 'm3_m2_game_rv_hi_us', 'm2_note', 'n_test', 'n_no_callback', 'd_min_us',
             'd_max_us', 'u_can_us', 'gyro_gap_max_us', 'tput_bad',
             'e_other_0', 'e_other_1', 'e_other_2', 'e_other_3',
             'n_tol_other_0', 'n_tol_other_1', 'n_tol_other_2', 'n_tol_other_3',
             'back_other_0', 'back_other_1', 'back_other_2', 'back_other_3',
             'u_t_0', 'u_t_1', 'u_t_2', 'u_t_3', 'u_t_ok_0', 'u_t_ok_1', 'u_t_ok_2', 'u_t_ok_3']
REPORT_COLS = ['idx', 'report_type', 'sequence', 't_us', 'value_1', 'value_2', 'value_3', 'src_frame',
               'value_src', 'err', 'ok', 'd_us', 'case']


def report_rows(ctx, margin_us):
    """T8_reports.csv: mọi callback của lượt (lệnh có callback), kèm d_i và ca gán được."""
    out = []
    for i, r in enumerate(ctx['cb_rows']):
        tgt = case_of(ctx, r.get('src_frame'), margin_us) if ctx.get('cases') else None
        out.append(dict(idx=i, report_type=r['kind'], sequence=r.get('n'), t_us=r['t_us'],
                        value_1=r['v1'], value_2=r['v2'], value_3=r['v3'],
                        src_frame=r.get('src_frame'),
                        value_src=';'.join(f'{x:.9g}' for x in (r.get('exp1'), r.get('exp2'), r.get('exp3'))
                                           if x is not None),
                        err=';'.join(f'{x:.4g}' for x in (r.get('err1'), r.get('err2'), r.get('err3'))
                                     if x is not None),
                        ok=r['ok'], d_us=r.get('d_us'), case=tgt['id'] if tgt else ''))
    return out


def write_csv(path, cols, rows):
    """S6T8-20 (§5 [Z5]: mọi CSV có cột idx): cột 'idx' đầu, đánh số hàng khi hàng chưa có."""
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        for i, x in enumerate(rows):
            w.writerow({'idx': i, **{k: v for k, v in x.items()}})


def finish(ctx, lenh):
    """Ghi đầu ra + mã thoát: 0 mọi ca đếm được dat và >= 1; 1 có khong_dat/mất dữ liệu; 3 còn lại."""
    cases = ctx['cases']
    for c in cases:
        c['ok'] = 1 if c['ket_qua'] == DAT else (0 if c['ket_qua'] != KTINH else '')
        for k in list(c):
            if k.startswith('_') or k == 'row':
                c.pop(k)
    a = ctx['args']
    os.makedirs(a.out, exist_ok=True)
    write_csv(os.path.join(a.out, f'T8_{lenh}.csv'), CASE_COLS, cases)
    write_csv(os.path.join(a.out, 'streams_check.csv'), STREAM_COLS, streams_rows(ctx))
    if lenh in ('enc', 'imu_loss', 'delay', 'gyro', 'base'):
        write_csv(os.path.join(a.out, 'T8_reports.csv'), REPORT_COLS,
                  report_rows(ctx, 500_000.0 if lenh == 'enc' else WIDEN_US))
    counted = [c for c in cases if c['ket_qua'] != KTINH]
    losses = ctx['losses']
    other_conds = [x for x in ctx['conds'] if x not in set(ctx.get('conds_evid') or ())]
    reasons = []                                  # bảng lý do mã 3 (stm.REASONS), theo thứ tự nguồn
    if other_conds or any(c['ket_qua'] == KDDK for c in counted) or not counted:
        reasons.append('khong_du_dieu_kien')
    if ctx['clock_m3']:
        reasons.append(ctx['clock_m3'])
    reasons += ctx['reasons']
    if any(c['ket_qua'] == TBC for c in counted):
        reasons.append('thieu_bang_chung')
    if any(c['ket_qua'] == CKL for c in counted):
        reasons.append('chua_ket_luan')
    if losses or ctx['run_level_fails'] or any(c['ket_qua'] == KDAT for c in counted):
        ma, ly_do = 1, ''
    elif ctx['conds'] or ctx['reasons'] or not counted or any(
            c['ket_qua'] in (KDDK, CKL, TBC) for c in counted):
        ma = 3
        ly_do = next((r for r in stm.REASONS if r in reasons), 'thieu_bang_chung')
    else:
        ma, ly_do = 0, ''
    summary = dict(tool=TOOL, lenh=lenh,
                   frames=dict(path=os.path.abspath(a.frames), sha256=ctx['frames_sha']),
                   esp32_events=dict(path=os.path.abspath(a.esp32_events), sha256=ctx['events_sha']),
                   clock_json=dict(path=os.path.abspath(a.clock_json), sha256=ctx['clock_sha'])
                   if a.clock_json else None,
                   faults=dict(path=os.path.abspath(a.faults), sha256=ctx['faults_sha'])
                   if a.faults else dict(sha256=ctx['faults_sha']),
                   cases=[{k: v for k, v in c.items() if k != 'row'} for c in cases],
                   run_level_fails=ctx['run_level_fails'], conditions=ctx['conds'],
                   streams={'E': ctx['e_stream'], 'qseq': ctx['q_stream'], 'rhythm': ctx['rhythm'],
                            'DATA': ctx.get('data_stream')},
                   step_log=ctx.get('step_log'), h7_miss_rise=ctx.get('h7_miss'), dut_drop=ctx.get('dut_drop'),
                   f_report_hz=ctx.get('f_report'), u_ngoai_us=ctx.get('u_ngoai_us'),
                   u_can_us=ctx.get('u_can_us'), coverage_src_ms=ctx.get('coverage_src_ms'),
                   f7=ctx.get('f7'), base_path=getattr(a, 'base', None),
                   data_loss=losses, delta_sync_us=ctx['delta'], ma=ma, ly_do=ly_do)
    with open(os.path.join(a.out, f'T8_{lenh}_summary.json'), 'w', encoding='utf-8') as fh:
        json.dump(summary, fh, indent=1, ensure_ascii=False, default=str)
    print(json.dumps({k: summary[k] for k in ('tool', 'lenh', 'ma', 'ly_do')}, ensure_ascii=False))
    for c in cases:
        print(f"  ca {c['id']}: {c['ket_qua']}" + (f' — {c["ly_do"]}' if c['ly_do'] else ''))
    for x in ctx['run_level_fails']:
        print(f'  KHÔNG ĐẠT cấp lượt: {x}')
    for x in losses:
        print(f'  MẤT DỮ LIỆU: {x}')
    for x in ctx['conds']:
        print(f'  ! điều kiện: {x}')
    return stm.report_result(ma, reasons if ma == 3 else [])


def cmd_score(a, lenh):
    """Đường chung của enc, imu_loss, delay, gyro."""
    ctx = load_ctx(a)
    kind = {'enc': 'enc', 'imu_loss': 'imu_loss', 'delay': 'imu_delay', 'gyro': 'gyro_scale'}[lenh]
    ctx['cases'] = cases_from_faults(ctx, {'enc': 'enc_loss', 'imu_loss': 'imu_loss',
                                         'delay': 'imu_delay', 'gyro': 'gyro_scale'}[lenh])
    ctx['conds'] = run_conditions(ctx, kind, ctx['rows'])
    ctx['losses'] = data_losses(ctx)
    ctx['run_level_fails'] = list(ctx.get('event_problem') or [])
    n_frames = len(ctx['mosi'])
    # S6T8-12 (thiết kế §8.1 bước 4): mọi lượt có --faults chứng minh không bước nào lỡ hạn bằng step log
    if a.step_log:
        try:
            ctx['step_log'] = fc.step_log_check(a.step_log, n_frames)
        except (OSError, ValueError) as ex:
            raise InputError(f'--step-log {a.step_log}: {ex}') from None
        if ctx['step_log']['problems']:
            ctx['run_level_fails'].append('step log: ' + '; '.join(ctx['step_log']['problems']))
    else:
        add_evid(ctx, 'không có --step-log: không chứng minh được không bước nào lỡ hạn (thiết kế §8.1 bước 4)')
    run = enc_run(ctx)
    margin_us = 500_000.0 if lenh == 'enc' else WIDEN_US
    # (i) mọi lệnh (S6T8-12; L7-16 (i) T8-F 1, Z16): mọi frame của lượt bằng expected_sent từng byte
    for k in range(n_frames):
        if bytes(ctx['mosi'][k]) == fc.expected_sent(ctx['rows'], k, ctx['t0'], ctx['stop'], ctx['true']):
            continue
        tgt = case_of(ctx, k, margin_us)
        if tgt is not None:
            tgt.setdefault('_frame_bad', []).append(k)
        else:
            ctx['run_level_fails'].append(f'frame {k} khác expected_sent (mosi != khung mong đợi, T8-F 1)')
    # phần chung: giá trị callback (Z14, L7-3)
    n_run_bad = value_assign(ctx, margin_us)
    if n_run_bad:
        ctx['run_level_fails'].append(f'{n_run_bad} callback sai giá trị/không ghép được ngoài mọi ca')
    if lenh == 'imu_loss':
        ctx['run_level_fails'] += assign_holds(ctx)
    # (ii)/(iii) theo lệnh
    if lenh in ('delay', 'gyro'):
        base = load_base(a, ctx['frames_sha'])
        ctx['base'] = base
        base_ok = base.get('ma') == 0
        if not base_ok:
            # L7-5: base mã 0 mới dùng được; khác -> mã 3 thieu_bang_chung
            ctx['conds'].append(f"lượt nền {a.base} ma={base.get('ma')} (cần mã 0)")
            ctx['reasons'].append('thieu_bang_chung')
        d_nen = float(base['d_nen_us']) if base['d_nen_us'] is not None else 0.0
        # tập lập dung sai: report có frame nguồn ngoài mọi đoạn [bơm − 1 s; hết bơm + 1 s] (giờ gửi, đóng;
        # chia hết, V4-3, S6T8-5). Đoạn của ca `cut` vẫn là đoạn bơm (tập kiểm); ca `not_run` không bơm (S6T8-13)
        spans = [s for s in (span_of(ctx, c, WIDEN_US) for c in ctx['cases']) if s is not None]
        out_set = [r for r in ctx['cb_rows'] if r.get('d_us') is not None
                   and not any(in_span(ctx, r['src_frame'], s) for s in spans)]
        # độ phủ V4-3 (S6T8-8): thời lượng frame nguồn có độ phủ mỗi loại ≥ 2 s; thiếu -> mã 3, không tính max
        cov = {k: coverage_ms([r['src_frame'] for r in out_set if r['kind'] == k]) for k in KINDS3}
        ctx['coverage_src_ms'] = cov
        u_ngoai = None
        if any(v < t8s.FREE_MS for v in cov.values()):
            ctx['conds'].append(f'độ phủ V4-3: thời lượng frame nguồn có độ phủ ngoài mọi đoạn mở rộng {cov} ms '
                                f'< {t8s.FREE_MS} ms (lỗi lịch)')
        else:
            u_ngoai = max(abs(r['d_us'] - d_nen) for r in out_set)
        ctx['u_ngoai_us'] = u_ngoai
        if u_ngoai is None or not base_ok:
            u_can = None
        else:
            u_can = max(float(base['u_nen_us']), u_ngoai) + 2.0 * max(float(base['delta_sync_us'] or 0.0),
                                                                    ctx['delta'] or 0.0)  # CẦN QUYẾT #6
        ctx['u_can_us'] = u_can
        if lenh == 'delay' and u_can is not None:
            # T8-F 7 (S6T8-9): a_min = min (t_send[k] − t_send[k−d]) trên frame của các cửa sổ; q = bước report
            # Q9 (TS-6 D2); B = q + r·u_căn, cần a > 2B/r và r·u_căn ≤ q (spec dòng 132)
            q, r_wz = Q_REPORT_GZ, t8p.WZ_RATE
            B = q + r_wz * u_can * 1e-6
            a_min = min((ctx['t_send'][k] - ctx['t_send'][k - int(c['row'].p('d_ms'))]
                         for c in ctx['cases'] if c['ket_qua'] != KTINH
                         for k in range(c['k_on'], min(c['k_off'], n_frames))), default=None)
            ru_ok = r_wz * u_can * 1e-6 <= q
            ctx['f7'] = dict(q=q, r=r_wz, a_min_s=(a_min * 1e-6 if a_min is not None else None),
                             bound_s=2 * B / r_wz, ru_s=r_wz * u_can * 1e-6, ru_le_q=bool(ru_ok))
            if a_min is None or a_min * 1e-6 <= 2 * B / r_wz:
                ctx['conds'].append(f'T8-F 7: a_min {a_min * 1e-6 if a_min is not None else None} s <= '
                                    f'2B/r = {2 * B / r_wz:.4f} s (lỗi độ lớn d, không phải lỗi sản phẩm)')
            if not ru_ok:
                ctx['conds'].append(f'r·u_căn = {r_wz * u_can * 1e-6:.3g} rad/s > q = {q:.3g} rad/s (spec dòng 132: '
                                    'chọn r sao cho r·u_căn ≤ q; S6T8-9)')
        # S6T8-13: report của đoạn ca `cut` thuộc tập kiểm; lệch [d_nền ± u_căn] là lỗi đã quan sát (Z19 ưu tiên)
        if u_can is not None and ctx['timed']:
            for c in ctx['cases']:
                if c['ly_do'] != 'cut':
                    continue
                sp = span_of(ctx, c, WIDEN_US)
                bad = [r for r in ctx['cb_rows'] if r.get('d_us') is not None and in_span(ctx, r['src_frame'], sp)
                       and abs(r['d_us'] - d_nen) > u_can]
                if bad:
                    ctx['run_level_fails'].append(f'ca cut {c["id"]}: {len(bad)} d_i ngoài [d_nền ± u_căn] '
                                                  '(không tính ca, lỗi đã quan sát)')
    for c in ctx['cases']:
        if c['ket_qua'] == KTINH:
            continue
        subs = []
        if c.get('_frame_bad'):
            subs.append((KDAT, f'{len(c["_frame_bad"])} frame trong đoạn của ca khác expected_sent '
                         f'(đầu {c["_frame_bad"][0]})'))
        if c.get('_value_bad'):
            subs.append((KDAT, f'{c["_value_bad"]} callback sai giá trị/không ghép được (Z14, L7-3)'))
        if c['k_on'] < 0 or c['k_off'] >= n_frames:
            subs.append((KDDK, f'cửa sổ [k_on; k_off] = [{c["k_on"]}; {c["k_off"]}] vượt '
                         f'log {n_frames} frame (thiếu bằng chứng)'))
        elif lenh == 'enc':
            subs += enc_case(c, ctx, run) if ctx['timed'] else [(TBC, NO_TIME)]
        elif lenh == 'imu_loss':
            subs += imu_loss_case(c, ctx, run)
        else:
            u_can = ctx['u_can_us']
            d_nen = float(ctx['base']['d_nen_us']) if ctx['base'].get('d_nen_us') is not None else 0.0
            subs += delay_gyro_case(c, ctx, run, u_can,
                                    d_nen - (u_can or 0.0), d_nen + (u_can or 0.0))
        c['ket_qua'], c['ly_do'] = case_verdict(c, subs)
    return finish(ctx, lenh)


def load_base(a, frames_sha):
    """--base T8_base.json của lượt nền (L7-5): mã 0 mới dùng được; cùng SHA-256 frames với lượt đang
    chấm là nhầm file (mã 2); base mã khác 0 -> mã 3 thieu_bang_chung."""
    if not a.base:
        raise InputError(f'lệnh {a.lenh} cần --base T8_base.json của lượt nền (L7-5)')
    try:
        b = json.load(open(a.base, encoding='utf-8'))
    except (OSError, ValueError) as ex:
        raise InputError(f'--base {a.base}: {ex}') from None
    if not isinstance(b, dict) or 'd_nen_us' not in b:
        raise InputError(f'--base {a.base}: không phải T8_base.json của {TOOL}')
    if b.get('frames_sha256') == frames_sha:
        raise InputError('--base: frames_sha256 trùng frames đang chấm (lượt nền phải là lượt khác, '
                         'nhầm file)')
    return b


def cmd_base(a):
    """L7-5 trễ nền: d_nền = trung vị d_i (gộp ba loại theo spec; báo thêm từng loại),
    u_nền = max|d_i − d_nền|. S6T8-7: cần d_i của cả ba loại. Ghi T8_base.json."""
    ctx = load_ctx(a)
    man = ctx['man']
    if man is None:
        raise InputError('frames.npz không có manifest lượt')
    if man.get('faults') is not None:
        raise InputError('lệnh base trên lượt có --faults (manifest faults != null): lượt nền không bơm')
    ctx['cases'] = []
    ctx['conds'] = run_conditions(ctx, None, None)
    ctx['losses'] = data_losses(ctx)
    ctx['run_level_fails'] = []
    n_bad = sum(1 for r in ctx['cb_rows'] if not r['ok'])
    if n_bad:
        ctx['run_level_fails'].append(f'{n_bad} callback sai giá trị/không ghép được (Z14, L7-3)')
    ds = [r['d_us'] for r in ctx['cb_rows'] if r.get('d_us') is not None]
    per_kind = {}
    for k in KINDS3:
        dk = [r['d_us'] for r in ctx['cb_rows'] if r['kind'] == k and r.get('d_us') is not None]
        per_kind[k] = dict(n=len(dk), d_us=(float(np.median(dk)) if dk else None),
                           u_us=(float(max(abs(x - np.median(dk)) for x in dk)) if dk else None))
    out = dict(tool=TOOL, lenh='base',
               frames=os.path.abspath(a.frames), frames_sha256=ctx['frames_sha'],
               esp32_events=os.path.abspath(a.esp32_events), events_sha256=ctx['events_sha'],
               imu_source=(man or {}).get('imu_source'), delta_sync_us=ctx['delta'])
    other_conds = [x for x in ctx['conds'] if x not in set(ctx.get('conds_evid') or ())]
    reasons = []                                  # lý do mã 3: kddk (điều kiện thường) / clock / thieu / no ds
    if other_conds:
        reasons.append('khong_du_dieu_kien')
    if ctx['clock_m3']:
        reasons.append(ctx['clock_m3'])
    reasons += ctx['reasons']
    missing_kind = [k for k in KINDS3 if not per_kind[k]['n']]
    if missing_kind:
        reasons.append('thieu_bang_chung')        # S6T8-7: thiếu d_i của một loại = thiếu bằng chứng
    if ds:
        d_nen = float(np.median(ds))
        out.update(d_nen_us=d_nen, u_nen_us=float(max(abs(x - d_nen) for x in ds)),
                   n=len(ds), per_kind=per_kind)
    else:
        out.update(d_nen_us=None, u_nen_us=None, n=0, per_kind=per_kind)
    out['missing_kinds'] = missing_kind
    if ctx['losses'] or ctx['run_level_fails']:
        ma = 1
    elif ctx['conds'] or ctx['reasons'] or missing_kind:
        ma = 3
    else:
        ma = 0
    ly_do = next((r for r in stm.REASONS if r in reasons), 'thieu_bang_chung') if ma == 3 else ''
    out['ma'], out['ket_qua'] = ma, {0: 'dat', 1: 'khong_dat', 3: ly_do}[ma]
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'T8_base.json'), 'w', encoding='utf-8') as fh:
        json.dump(out, fh, indent=1, ensure_ascii=False)
    write_csv(os.path.join(a.out, 'T8_reports.csv'), REPORT_COLS, report_rows(ctx, WIDEN_US))
    write_csv(os.path.join(a.out, 'streams_check.csv'), STREAM_COLS, streams_rows(ctx))
    print(json.dumps(out, indent=1, ensure_ascii=False))
    return stm.report_result(ma, reasons if ma == 3 else [])


def cmd_doc(a):
    """Kiểm đường đọc (không chấm): đọc frames + events + clock + decode + ghép report + dòng E,
    in và ghi T8_doc.json. Mã 0 khi đọc được hết (in rõ không phải kết quả chấm)."""
    ctx = load_ctx(a)
    ds = [r['d_us'] for r in ctx['cb_rows'] if r.get('d_us') is not None]
    per_kind = {k: [r['d_us'] for r in ctx['cb_rows'] if r['kind'] == k and r.get('d_us') is not None]
                for k in KINDS3}
    cfg = z8.run_cfg(a.esp32_events, ctx['marks'])
    doc = dict(tool=TOOL, lenh='doc', ghi_chu='kiểm đường đọc, KHÔNG phải kết quả chấm',
               frames=os.path.abspath(a.frames), frames_sha256=ctx['frames_sha'],
               esp32_events=os.path.abspath(a.esp32_events), n_frames=len(ctx['mosi']),
               manifest=ctx['man'], imu_source=(ctx['man'] or {}).get('imu_source'),
               n_callbacks=len(ctx['cb_rows']),
               n_matched=sum(1 for r in ctx['cb_rows'] if r.get('src_frame') is not None),
               n_value_fail=sum(1 for r in ctx['cb_rows'] if not r['ok']),
               d_median_us=(float(np.median(ds)) if ds else None),
               d_max_dev_us=(float(max(abs(x - np.median(ds)) for x in ds)) if ds else None),
               d_per_kind={k: dict(n=len(v), median=(float(np.median(v)) if v else None))
                           for k, v in per_kind.items()},
               n_e_reads=len(ctx['tb']), streams={'E': ctx['e_stream'], 'qseq': ctx['q_stream']},
               problems=dec.problems(ctx['res']), conditions=dec.conditions(ctx['res']),
               f_report_cfg_hz=(1e6 / float(cfg['imu_period_us'])
                                if cfg and cfg.get('imu_period_us') else None),
               clock=dict(ma=(ctx['clock'] or {}).get('ma'), delta_sync_us=ctx['delta'],
                          affine=ctx['args'].clock_affine))
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'T8_doc.json'), 'w', encoding='utf-8') as fh:
        json.dump(doc, fh, indent=1, ensure_ascii=False, default=str)
    print(json.dumps(doc, indent=1, ensure_ascii=False, default=str))
    print('LƯU Ý: doc là kiểm đường đọc, không phải kết quả chấm')
    return stm.report_result(0)


TONG_KEYS = (DAT, KDAT, CKL, KDDK, TBC, KTINH)
TONG_COLS = ['idx', 'loai', 'banh', 'n_dat', 'n_khong_dat', 'n_chua', 'n_kddk', 'n_thieu_bang_chung', 'n_khong_tinh']


def cmd_tong(a):
    """Tổng hợp T8_*_summary.json (L7-21 (d), T8-F 4: 5 ca mỗi loại, enc 5 mỗi bánh)."""
    groups = {}
    seen_sha = set()                            # mọi frames_sha256 đã thấy, kể cả summary không ca nào
    run_bad, missing = 0, False
    run_reasons = set()
    for path in a.summaries:
        try:
            with open(path, encoding='utf-8') as fh:
                s = json.load(fh)
        except (OSError, ValueError) as ex:
            raise InputError(f'{path}: {ex}') from None
        if not isinstance(s, dict) or s.get('tool') != TOOL or 'lenh' not in s:
            raise InputError(f'{path}: không phải T8_<lenh>_summary.json của {TOOL}')
        sha = s.get('frames', {}).get('sha256')
        if sha in seen_sha:
            raise InputError(f'{path}: frames_sha256 trùng một summary khác (hai lượt một file?)')
        seen_sha.add(sha)
        for c in s.get('cases', []):
            key = (s['lenh'], c.get('wheel') or '')
            g = groups.setdefault(key, [0] * len(TONG_KEYS))
            for i, v in enumerate(TONG_KEYS):
                g[i] += int(c.get('ket_qua') == v)
        run_bad += len(s.get('run_level_fails') or []) + len(s.get('data_loss') or [])
        if s.get('ma') == 3:
            run_reasons.add(s.get('ly_do') if s.get('ly_do') in stm.REASONS else 'khong_du_dieu_kien')
    rows = []
    for (lenh, wheel), cnt in sorted(groups.items()):
        n_dat, n_kdat, n_chua, n_kddk, n_tbc, n_ktinh = cnt
        rows.append(dict(loai=lenh, banh=wheel, n_dat=n_dat, n_khong_dat=n_kdat, n_chua=n_chua,
                         n_kddk=n_kddk, n_thieu_bang_chung=n_tbc, n_khong_tinh=n_ktinh))
        n_cnt = n_dat + n_kdat + n_chua + n_kddk + n_tbc
        if n_cnt > t8s.N_PER_KIND:
            raise InputError(f'{lenh}/{wheel or "imu"}: {n_cnt} ca đếm được > {t8s.N_PER_KIND} (N định trước, T8-F 4)')
        missing = missing or n_cnt < t8s.N_PER_KIND
    want = {('enc', w) for w in fsch.WHEELS} | {(k, '') for k in ('imu_loss', 'delay', 'gyro')}
    for key in want - set(groups):
        lenh, wheel = key
        rows.append(dict(loai=lenh, banh=wheel, n_dat=0, n_khong_dat=0, n_chua=0, n_kddk=0,
                         n_thieu_bang_chung=0, n_khong_tinh=0))
        missing = True
    reasons = set(run_reasons)
    if missing or any(r['n_kddk'] for r in rows):
        reasons.add('khong_du_dieu_kien')
    if any(r['n_thieu_bang_chung'] for r in rows):
        reasons.add('thieu_bang_chung')
    if any(r['n_chua'] for r in rows):
        reasons.add('chua_ket_luan')
    if run_bad or any(r['n_khong_dat'] for r in rows):
        ma, ly_do = 1, ''
    elif reasons:
        ma, ly_do = 3, next(r for r in stm.REASONS if r in reasons)
    else:
        ma, ly_do = 0, ''
    out = dict(tool=TOOL, lenh='tong', files=[os.path.abspath(p) for p in a.summaries],
               tong=rows, ma=ma, ly_do=ly_do)
    os.makedirs(a.out, exist_ok=True)
    write_csv(os.path.join(a.out, 'T8_tong.csv'), TONG_COLS, rows)
    with open(os.path.join(a.out, 'T8_tong.json'), 'w', encoding='utf-8') as fh:
        json.dump(out, fh, indent=1, ensure_ascii=False)
    print(json.dumps(out, indent=1, ensure_ascii=False))
    return stm.report_result(ma, [ly_do])


PI_HOST = 'liam-zuu@192.168.1.76'
PLAN_PROFILES = ('zero', 'heavy', 't6')     # S6T8-19: hồ sơ --s06 mà lệnh plan dựng được (t3 cần --omega-schedule)


def cmd_plan(a):
    """In 4 lịch khóa + SHA-256, lệnh hil_bench_session (5 lượt), mkdir + scp hai chiều, check_t8 từng lịch.
    Không chạy gì. ESP32 rời nạp s06_load_20; hồ sơ --s06 mặc định heavy (CẦN QUYẾT #12)."""
    kinds = ('enc', 'imu_loss', 'imu_delay', 'gyro_scale')
    files = {}
    try:
        for k in kinds:
            rows, run_ms = t8s.make_rows(k)
            t8s.check_t8(rows, k, run_ms)
            text = t8s.to_csv(rows, k, run_ms)
            path = os.path.join(a.out, f'T8_{k}.csv')
            with open(path, 'w', encoding='utf-8', newline='\n') as fh:
                fh.write(text)
            files[k] = (path, fsch.file_sha256(text.encode('utf-8')), run_ms)
    except (t8s.T8Error, fsch.ScheduleError) as ex:
        print(f'lỗi lịch: {ex}', file=sys.stderr)
        return 2                                  # CB1: mã 2 không in #ket_qua
    pi = a.pi_dir
    prof = a.profile                       # CẦN QUYẾT #12: hồ sơ --s06 mặc định heavy (tool mới, s06_load_20)
    run_of = dict(files, base=(None, None, files['imu_delay'][2]))
    names = (('T8_base', 'base'), ('T8_enc', 'enc'), ('T8_imu_loss', 'imu_loss'),
             ('T8_imu_delay', 'imu_delay'), ('T8_gyro_scale', 'gyro_scale'))
    print('== 4 lịch (ghi vào %s) ==' % a.out)
    for k, (path, sha, run_ms) in files.items():
        print(f'{path}  sha256={sha}  run_ms={run_ms}')
        print(f'  kiểm: python rpi5/t8_schedule.py --check {path} --kind {k} --run-ms {run_ms}')
    # S6T8-19: thư mục Pi phải có trước scp (hil_bench_session chỉ tạo khi bắt đầu lượt)
    print('\n== đưa lịch lên Pi (trước phiên) ==')
    print(f'ssh {PI_HOST} "mkdir -p {pi}"')
    for k, (path, sha, run_ms) in files.items():
        print(f'scp {path} {PI_HOST}:{pi}/')
    # §5 "mỗi phép thử, mỗi lượt một thư mục": một lệnh hil_bench_session cho MỖI lượt, dạng argv của
    # session.json thật (2026-12-06_run02); các chỗ phải điền khi chạy để nguyên trong <>
    print('\n== lệnh hil_bench_session (5 lệnh, mỗi lượt một thư mục) ==')
    for name, k in names:
        run_ms = run_of[k][2]
        giay = math.ceil(run_ms / 1000) + 6          # plant chạy 4 s sau logger (logger-first) + 2 s dư
        n = (giay + 10) * 1000                        # plan_s06: --steps >= (GIÂY + 10)·1000
        faults = f' --faults {pi}/{name}.csv' if k != 'base' else ''
        # S6T8-15: lượt mất IMU: tag imu-loss, thông lượng IMU liên tục của s06_esp32_check chỉ báo
        tag = ',imu-loss' if k == 'imu_loss' else ''
        print(f'python tools/hil_bench_session.py --out <THU_MUC_LUOT_{name}> --pi-dir {pi} '
              f'--esp-port none --esp32-ip <IP_ESP32> --expect-h7 <SHA_H7> '
              f'--expect-esp32 <SHA_ESP32> --s06-serial <CONG_SERIAL_PI> '
              f'--run "{name}=--fixed-omega {",".join(map(str, t8s.FIXED_OMEGA))} --imu-profile t8'
              f'{faults} --step-log {pi}/{name}_steps.csv --swa on --enc-ripple off --steps {n}" '
              f'--s06 {name}={prof},{giay},logger-first{tag}')
    print('\n== lấy step log về thư mục của từng lượt (sau lượt) ==')
    for name, _ in names:
        print(f'scp "{PI_HOST}:{pi}/{name}_steps.csv*" <THU_MUC_LUOT_{name}>/pi/   # CẦN QUYẾT #11: '
              'hil_bench_session không tự lấy step log của lượt --s06')
    print('\nGhi chú: ESP32 rời nạp env s06_load_20 (report 20 Hz); hil_bench_session tự thêm '
          '--frame-log và --marker 10hz cho lượt --s06; hồ sơ --s06 mặc định heavy (CẦN QUYẾT #12).')
    return stm.report_result(0)


def add_common(p, faults=False, base=False):
    p.add_argument('--frames', required=True, help='frames.npz của run_hil.py --frame-log')
    p.add_argument('--esp32-events', required=True, help='esp32_events.txt của s06_logger.py')
    p.add_argument('--esp32-data', default=None, help='esp32_data.txt của s06_logger.py (luồng DATA, §4.3, TS-9; '
                   'thiếu -> mã 3 thieu_bang_chung)')
    p.add_argument('--clock-json', default=None, help=stm.CLOCK_JSON_HELP + '; cả delta_sync_us (δ)')
    p.add_argument('--clock-affine', nargs=2, type=float, default=None, metavar=('OFFSET_US', 'RATE'),
                   help='t_pi = OFFSET + RATE·t_esp (chân đánh dấu); khi không dùng --clock-json')
    p.add_argument('--delta-sync-us', type=float, default=None, help='bất định đồng bộ ESP32→RPi5, µs '
                   '(δ của mọi hạn; mặc định từ clock.json)')
    p.add_argument('--run', type=int, default=None,
                   help='số lượt (run= của #run_start) khi file có nhiều lượt (S58)')
    p.add_argument('--logger-first', action='store_true', help='lượt logger trước, plant sau 4 s')
    p.add_argument('--h7-serial', default=None, help='log serial H7 của lượt (h7_COM3.txt): bộ đếm miss '
                   '(lỡ cạnh CS SPI4) cho L7-21 (a)')
    p.add_argument('--out', required=True)
    if faults:
        p.add_argument('--faults', default=None, help='file lịch lỗi .csv của lượt (đối chiếu manifest; '
                       'không cho thì lấy manifest faults)')
        p.add_argument('--step-log', default=None, help='--step-log CSV của lượt (kèm .json): 0 bước lỡ hạn '
                       '(thiết kế §8.1 bước 4); thiếu -> mã 3 thieu_bang_chung')
    if base:
        p.add_argument('--base', default=None, help='T8_base.json của lượt nền (L7-5), bắt buộc')
    dec.add_cal_args(p)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='lenh', required=True)
    p = sub.add_parser('enc', help='mất encoder (Z14)')
    add_common(p, faults=True)
    p.add_argument('--count-sign', default='1,1,1,1', help='dấu count ESP32 theo bánh (mặc định 1,1,1,1)')
    p = sub.add_parser('imu_loss', help='mất IMU (Y14)')
    add_common(p, faults=True)
    p.add_argument('--l-us', type=float, default=None,
                   help='L của τ_EXTI ∈ [0; L], µs = thời gian độc quyền lớn nhất của các ISR khác đo ở T10 cùng '
                        'lượt + một lần TIM6 + thời gian độc quyền lớn nhất của EXTI4 + vùng tắt ngắt lớn nhất '
                        'ước theo code (spec dòng 133, TS-7); thiếu -> đầu dưới của mốc (2) bỏ trống')
    p = sub.add_parser('delay', help='trễ IMU (L7-16)')
    add_common(p, faults=True, base=True)
    p = sub.add_parser('gyro', help='bất nhất gyro (L7-17)')
    add_common(p, faults=True, base=True)
    p = sub.add_parser('base', help='lượt nền trễ IMU (L7-5)')
    add_common(p)
    p = sub.add_parser('doc', help='kiểm đường đọc, không chấm')
    add_common(p)
    p = sub.add_parser('tong', help='tổng hợp các summary JSON')
    p.add_argument('summaries', nargs='+', help='các T8_<lenh>_summary.json')
    p.add_argument('--out', required=True)
    p = sub.add_parser('plan', help='in lịch + lệnh chạy (không chạy)')
    p.add_argument('--out', required=True, help='thư mục ghi 4 file lịch T8_*.csv')
    p.add_argument('--pi-dir', default='~/s06_T8', help='thư mục lượt trên Pi')
    p.add_argument('--profile', default='heavy', choices=PLAN_PROFILES,
                   help='hồ sơ --s06 (CẦN QUYẾT #12: mặc định heavy; t3 không dùng được cho T8)')
    a = ap.parse_args(argv)
    try:
        if a.lenh == 'doc':
            return cmd_doc(a)
        if a.lenh == 'base':
            return cmd_base(a)
        if a.lenh == 'tong':
            return cmd_tong(a)
        if a.lenh == 'plan':
            os.makedirs(a.out, exist_ok=True)
            return cmd_plan(a)
        return cmd_score(a, a.lenh)
    except stm.RunProblem as ex:
        return stm.report_run_problem(ex)
    except (InputError, OSError, KeyError, ValueError) as ex:
        # CB1 (S6T8-18): mã 2 = công cụ không chấm được; không in dòng #ket_qua
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
