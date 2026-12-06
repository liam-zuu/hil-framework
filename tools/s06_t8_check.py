#!/usr/bin/env python3
"""
s06_t8_check.py — chấm T8 loại I của spec S06 (H8, bơm lỗi: Z14, Y14, L7-5, L7-16, L7-17, V4-3,
T8-F 4/5/6/7, TS-6/7/9, RB-8..11, §4, §4.3, §5; thiết kế 03_CODE/docs/2026-11-14_Thiet_ke_bom_loi_dot1_v1.md
mục 6.2, 8.2). Lượt mở vòng: encoder `--fixed-omega 5,10,15,20`, IMU `--imu-profile t8`, report 20 Hz
(T8-F 5: T_report = 50 ms, T_age = 2,5 chu kỳ = 125 ms, RB-11), nhiễu IMU tắt (L7-17).

Lệnh (subcommand):
  enc      mất encoder (Z14): cửa sổ trên mỗi bánh; trước bơm bánh quay, trong bơm count đứng,
           phục hồi trong hp + p, ba bánh kia đúng theo T3b
  imu_loss mất IMU (Y14): ba mốc (1) frame bơm, (2) PKT_READ cuối trước OFF (chỉ báo), (3) callback
           cuối ở ESP32 ≤ (1) + 5 chu kỳ; HOLD_ON/OFF (0x31/0x32) và chuỗi report (TS-7, TS-9)
  delay    trễ IMU d ms (L7-16): frame gửi = expected_sent; d_i ∈ [d_nền ± u_căn] trên đoạn mở rộng
  gyro     bất nhất IMU-encoder s (L7-17): luật delay, không kiểm T8-F 7
  base     trễ nền L7-5 trên lượt không bơm -> T8_base.json (d_nền, u_nền) cho delay/gyro
  doc      kiểm đường đọc (không chấm): đọc được hết -> mã 0
  tong     tổng hợp các T8_<lenh>_summary.json -> T8_tong.csv/.json
  plan     in 4 lịch + lệnh hil_bench_session/scp/check_t8 (không chạy gì)

Đầu vào chung: --frames F.npz --esp32-events E.txt --clock-json C.json [--run N] [--logger-first]
[--faults SCHED.csv] [--base T8_base.json] [--l-us L] --out DIR, cùng các tham số quy giờ H7
(dec.add_cal_args). Lịch lấy từ manifest `faults` (sha256/rows đối chiếu --faults nếu cho); t0/stop từ
`phases_t0_stop` phải bằng manifest t0_step/stop_step. Cửa sổ có sự kiện `cut` hay `not_run` -> ca
`khong_tinh` (spec dòng 126: "không tính ca đó").

Mã thoát (bảng mã kết quả): 0 mọi ca đếm được `dat` và có >= 1 ca; 1 có `khong_dat` (ca hay cấp lượt)
hoặc mất dữ liệu đo (Z19); 3 còn lại (lý do trong s06_stream.REASONS); 2 lỗi đầu vào.

Chạy:
  python tools/s06_t8_check.py enc --frames frames/T8_enc/frames.npz --esp32-events pi/T8_enc_esp/esp32_events.txt \
      --clock-json cham/T8_enc/clock.json --faults .t8/plan/T8_enc.csv --out .t8/real/enc
"""
from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import sys
from collections import defaultdict
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'rpi5')]
import s06_frames_decode as dec          # noqa: E402
import s06_stream as stm                 # noqa: E402
import s06_t4_values as t4v              # noqa: E402
import s06_esp32_check as esp            # noqa: E402  WIN_TOL, T_AGE_PERIODS (hằng T4)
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
DAT, KDAT, CKL, KDDK, KTINH = 'dat', 'khong_dat', 'chua_ket_luan', 'khong_du_dieu_kien', 'khong_tinh'
RANK = {DAT: 0, CKL: 1, KDDK: 2, KDAT: 3}                   # gộp ca: khong_dat > kddk > chua > dat
HOLD_D_US = 1100.0           # Y14/TS-7: |t(HOLD) - t(callback SPI1)| <= 1000 µs + 1 nhịp TIM6 100 µs (CẦN QUYẾT #14)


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


def throughput_t4(j_pi, t0, t1):
    """Thông lượng T4 trên [t0; t1) giờ Pi: mỗi loại report ở cổng SPI (dòng J) có số lần trong
    [f−1; f+1] (f = 20 Hz, T8-F 5), hở lớn nhất giữa hai J gyro liên tiếp <= T_age = 125 ms, tính cả
    khoảng từ J gyro liền trước cửa sổ (chuỗi liên tục, T4 (2))."""
    det = {}
    ok = True
    for kind in KINDS3:
        cnt = sum(1 for t, k in j_pi if k == kind and t0 <= t < t1)
        det[kind] = cnt
        ok = ok and F_LO <= cnt <= F_HI
    g = [t for t, k in j_pi if k == 'gyro']
    prev = max((t for t in g if t < t0), default=None)
    chain = ([prev] if prev is not None else []) + [t for t in g if t0 <= t < t1]
    det['gyro_gap_max_us'] = max((b - a for a, b in zip(chain, chain[1:])), default=None)
    ok = ok and (det['gyro_gap_max_us'] is None or det['gyro_gap_max_us'] <= T_AGE_US)
    return ok, det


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
        ctx['res'] = dec.decode(z['t_send_ns'], ctx['mosi'], ctx['miso'], a.esp32_events,
                                cal=dec.load_cal(z, a), logger_first=getattr(a, 'logger_first', False),
                                clock_affine=a.clock_affine)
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
    ctx['reasons'] = []
    return ctx


def cases_from_faults(ctx, want_fault):
    """Cửa sổ lỗi của lượt từ manifest `faults` (+ đối chiếu file --faults nếu cho: sha256 và rows,
    chống nhầm file -> mã 2). t0/stop từ `phases_t0_stop` phải bằng manifest t0_step/stop_step.
    Ca `khong_tinh` cho cửa sổ `cut`/`not_run` (spec dòng 126)."""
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
    on_ids = {e[1] for e in evs if e[2] == 1}
    off_ids = {e[1] for e in evs if e[2] == 0}
    cut_ids = {e[1] for e in evs if e[3] == 'cut'}
    cut_step = {e[1]: e[0] for e in evs if e[3] == 'cut'}
    not_run = set(fm.get('not_run') or [])
    cases = []
    rep = defaultdict(int)
    for r in rows:
        key = (r.fault, r.target)
        rep[key] += 1
        why = 'not_run' if r.id in not_run else ('cut' if r.id in cut_ids else None)
        cases.append(dict(id=r.id, fault=r.fault, target=r.target, wheel=r.target if r.fault == 'enc_loss' else '',
                          rep=rep[key], row=r, k_on=t0 + r.start_ms, k_off=t0 + r.end_ms,
                          k_eff_off=t0 + cut_step[r.id] if r.id in cut_step else t0 + r.end_ms,
                          frame_start=t0 + r.start_ms, frame_end=t0 + r.end_ms,
                          ket_qua=KTINH if why else None, ly_do=why or '',
                          observed_start_us=None, observed_end_us=None))
    ctx.update(rows=rows, t0=t0, stop=stop, on_ids=on_ids, off_ids=off_ids, cases=cases)
    return cases


def enc_run(ctx):
    """Đối tượng t3b_score.Run của lượt: ω gửi từ MOSI gửi (decode_state(mosi)), count mở vòng,
    lần gọi H7 (bản ghi 0x35/0x36), δ của chân đánh dấu."""
    w_d = np.array([decode_state(bytes(m))[:4] for m in ctx['mosi']])
    sign = tuple(int(x) for x in getattr(ctx['args'], 'count_sign', '1,1,1,1').split(','))
    return t3b.Run(ctx['t_send'], w_d, ctx['tb'], ctx['ta'], ctx['counts'], calls=ctx['res']['_calls'],
                   count_sign=sign, delta_sync_us=ctx['delta'] or 0.0, frame_lag=0)


def score_wheel(ctx, run, w, k0, k1, name):
    """Run.score trên cửa sổ frame [k0; k1] (CẦN QUYẾT #3): lịch dựng tại chỗ (id, wheel, kind,
    w_from, w_to, win_start_ms, win_end_ms = chỉ số frame, frame_lag = 0)."""
    if k0 < 0 or k1 >= len(ctx['t_send']):
        return None
    try:
        return run.score(SimpleNamespace(id=name, wheel=w, kind='t8_window', w_from=None, w_to=None,
                                         win_start_ms=k0, win_end_ms=k1))
    except t3b.WindowNotScored:
        return None


def wheel_sub(ctx, run, case, wheels, margin):
    """Z14/L7-16: các bánh không bơm đúng theo T3b (verdict_b); số lần gọi _stop/_start_wheel chỉ báo."""
    subs, nums = [], {}
    for w in wheels:
        s = score_wheel(ctx, run, w, case['k_on'] - margin, case['k_off'] + margin, f"{case['id']}-w{w}")
        if s is None:
            subs.append((KDDK, f'bánh {w}: cửa sổ [k_on−{margin}; k_off+{margin}] ra ngoài log frame'))
            nums[f'e_other_{w}'] = None
            continue
        nums[f'e_other_{w}'] = s['err_counts']
        nums[f'n_tol_other_{w}'] = s['n_tol']
        nums[f'u_t_{w}'] = s['uncertainty']
        nums[f'u_t_ok_{w}'] = s['u_t_ok']             # CẦN QUYẾT #13: u_t, u_t_ok (¼) chỉ báo, không chặn
        if s['verdict_b'] == 'fail':
            subs.append((KDAT, f'bánh {w}: T3b err_counts {s["err_counts"]:.1f} > N_tol {s["n_tol"]:.1f}'))
        elif s['verdict_b'] == 'inconclusive':
            subs.append((CKL, f'bánh {w}: |e| ± u_t chứa N_tol (§4)'))
    return subs, nums


def enc_case(case, ctx, run):
    """Z14 mất encoder: (1) trước bơm bánh quay đều, (2) trong bơm count đứng, (3) phục hồi ≤ hp + p,
    (4) ba bánh kia đúng T3b, (5) số lần gọi _stop/_start_wheel chỉ báo."""
    w = fc.WHEEL_IDX[case['row'].target]
    t_send, d = ctx['t_send'], ctx['delta'] or 0.0
    k_on, k_off = case['k_on'], case['k_off']
    t1, t2 = t_send[k_on], t_send[k_off]
    tb, ta, c = ctx['tb'], ctx['ta'], run.c
    subs = []
    case['wheel'] = case['row'].target
    # 1. trước bơm [t1 − 0,5 s; t1): mọi frame |ω_eff,w| >= 2 rad/s; 25 cửa sổ 20 ms, |Δcount| >= 1
    ok = k_on - 500 >= 0 and all(abs(run.w_eff[k, w]) >= 2.0 for k in range(k_on - 500, k_on))
    for j in range(25):
        a0, b0 = t1 - 500_000.0 + j * 20_000.0, t1 - 500_000.0 + (j + 1) * 20_000.0
        ia, ib = bisect.bisect_left(tb, a0), bisect.bisect_left(tb, b0)
        if ia >= len(tb) or ib >= len(tb) or abs(int(c[ib, w]) - int(c[ia, w])) < 1:
            ok = False
    case['pre_ok'] = bool(ok)
    if not ok:
        subs.append((KDDK, 'trước bơm: bánh không quay đủ (|ω_eff| < 2 rad/s hay |Δcount| < 1 '
                     'trong một cửa sổ 20 ms của 0,5 s trước) — CẦN QUYẾT #4'))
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
    # 3. phục hồi: hp = nửa chu kỳ encoder ở ω_d(k_off); T = hết bơm + 1 ms + hp + p
    wd = float(run.w_d[k_off, w])
    if abs(wd) <= ts.DEADBAND:
        subs.append((KDDK, f'|ω_d(k_off)| = {abs(wd):.4g} rad/s trong deadband: hp không xác định'))
    else:
        hp_us = math.pi / (330.0 * abs(wd)) * 1e6
        T = t2 + 1000.0 + hp_us + P_US
        case['deadline_us'] = float(T - t2)
        g = [i for i in range(len(ta)) if ta[i] <= t2]
        if not g:
            subs.append((KDDK, 'phục hồi: không lần đọc nào có t_after <= frame hết bơm'))
        else:
            i0 = g[-1]
            goc = int(c[i0, w])
            i1 = next((i for i in range(i0 + 1, len(ta)) if int(c[i, w]) != goc), None)
            if i1 is None:
                subs.append((KDAT, 'phục hồi: không lần đọc nào sau hết bơm có count khác gốc'))
            else:
                case['recovery_us'] = float(ta[i1] - t2)
                case['observed_end_us'] = float(ta[i1])
                if ta[i1] + d <= T:
                    pass
                elif tb[i1 - 1] - d > T:
                    subs.append((KDAT, f'phục hồi trễ: lần đọc còn đứng có t_before−δ > T '
                                 f'({tb[i1 - 1] - d - T:.0f} µs quá hạn)'))
                else:
                    subs.append((CKL, 'phục hồi: bất định δ chứa hạn T (§4)'))
    # 4. ba bánh không bơm đúng theo T3b (CẦN QUYẾT #3: [k_on − 500; k_off + 500])
    s4, nums = wheel_sub(ctx, run, case, [x for x in range(4) if x != w], 500)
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


def nf_window(fmap, nf_of, k):
    """(nf(k), nf(k+1)) — nf của frame Pi k và của frame mapped đầu sau nó; thiếu nf(k) -> None."""
    lo = nf_of.get(k)
    if lo is None:
        return None, None
    hi = min((nf for nf, v in fmap.items() if v['i'] > k), default=lo + 1)
    return lo, hi


def seg_b(segs, cyc):
    """µs/cycle (hệ số b của đoạn khớp `fit_clock`) chứa cyc: TIM6 ~483 MHz -> 100 µs ≈ 48 000 cyc."""
    s = min(segs, key=lambda s: 0.0 if s['cyc_lo'] <= cyc <= s['cyc_hi']
            else min(abs(cyc - s['cyc_lo']), abs(cyc - s['cyc_hi'])))
    return s['b'], s


def imu_loss_case(case, ctx, run):
    """Mất IMU (Y14, L7-2, T8-F 6, TS-6/7/9). sub-verdicts."""
    t_send, d = ctx['t_send'], ctx['delta'] or 0.0
    res = ctx['res']
    k_on, k_off = case['k_on'], case['k_off']
    t1, t_off = t_send[k_on], t_send[k_off]
    cb = [r for r in ctx['cb_rows'] if r.get('t_pi_us') is not None]
    subs = []
    fmap, i_of, nf_of, carrier = nf_maps(ctx)
    nf_on, hi_on = nf_window(fmap, nf_of, k_on)
    nf_off, hi_off = nf_window(fmap, nf_of, k_off)
    if nf_on is None or nf_off is None:
        subs.append((KDAT, 'H7 không có nf của frame bơm/hết bơm trong _fmap (H7 không ghi callback, '
                     'L7-21 (a))'))
        return subs
    # 1. trước bơm: thông lượng T4 trên hai cửa sổ 1 s (CẦN QUYẾT #16)
    pre = [throughput_t4(ctx['j_pi'], t1 - 2_000_000.0, t1 - 1_000_000.0),
           throughput_t4(ctx['j_pi'], t1 - 1_000_000.0, t1)]
    case['pre_ok'] = all(o for o, _ in pre)
    case['pre_detail'] = {f'{i}': det for i, (_, det) in enumerate(pre)}
    if not case['pre_ok']:
        subs.append((KDDK, f'trước bơm: thông lượng T4 không đạt {case["pre_detail"]} (spec)'))
    # 2. mốc (3)_loại: callback cuối của loại có t_pi ∈ [t1; t_off); không có -> cuối trước t1 (tự thỏa)
    for kind in KINDS3:
        inside = [r['t_pi_us'] for r in cb if r['kind'] == kind and t1 <= r['t_pi_us'] < t_off]
        if inside:
            m3 = max(inside)
        else:
            bef = [r['t_pi_us'] for r in cb if r['kind'] == kind and r['t_pi_us'] < t1]
            m3 = max(bef) if bef else None
        case[f'last_cb_{kind}_us'] = m3
        if m3 is None:
            subs.append((KDDK, f'(3)_{kind}: không có callback nào trước hết bơm'))
        elif m3 + d <= t1 + T5_US:
            pass
        elif m3 - d > t1 + T5_US:
            subs.append((KDAT, f'(3)_{kind} − (1) = {m3 - t1:.0f} µs > 5 chu kỳ ({T5_US:.0f} µs)'))
        else:
            subs.append((CKL, f'(3)_{kind}: δ chứa hạn t1 + 5 chu kỳ'))
    case['observed_start_us'] = max((case[f'last_cb_{k}_us'] for k in KINDS3 if case[f'last_cb_{k}_us'] is not None),
                                  default=None)
    # 3. trong cửa sổ: không callback có src ∈ (k_on; k_off) — report dựng trong lúc bơm, phát sau
    #    hết bơm cũng là lỗi; và không callback đến trước t_off có src > k_on. Luật thời gian
    #    [t1 + T5; t_off] bỏ qua callback src ≥ k_off (report phục hồi theo danh tính); δ như §4.
    bad_src = [r for r in cb if (r.get('src_frame') or 0) > k_on
               and (r['t_pi_us'] < t_off or r['src_frame'] < k_off)]
    if bad_src:
        r0 = bad_src[0]
        subs.append((KDAT, f'{len(bad_src)} callback ESP32 có frame nguồn sau k_on trong lúc bơm '
                     f'(đầu: {r0["kind"]} src={r0["src_frame"]}, '
                     f't_pi−t1 = {r0["t_pi_us"] - t1:.0f} µs)'))
    bad_in, edge_in = [], []
    for r in cb:
        if r.get('src_frame') is not None and r['src_frame'] >= k_off:
            continue                    # report phục hồi: không áp luật thời gian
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
    # 4. phục hồi: callback đầu mỗi loại sau hết bơm <= t_off + T5; rồi thông lượng T4 1 s từ t_r
    firsts = {}
    for kind in KINDS3:
        aft = [r['t_pi_us'] for r in cb if r['kind'] == kind and r['t_pi_us'] >= t_off]
        firsts[kind] = min(aft) if aft else None
        case[f'first_cb_{kind}_us'] = firsts[kind]
        if firsts[kind] is None:
            subs.append((KDAT, f'phục hồi: không có callback {kind} nào sau hết bơm'))
        elif firsts[kind] + d <= t_off + T5_US:
            pass
        elif firsts[kind] - d > t_off + T5_US:
            subs.append((KDAT, f'phục hồi trễ: callback {kind} đầu sau hết bơm − t_off = '
                         f'{firsts[kind] - t_off:.0f} µs > {T5_US:.0f} µs'))
        else:
            subs.append((CKL, f'phục hồi {kind}: δ chứa hạn t_off + T5'))
    case['observed_end_us'] = min((t for t in firsts.values() if t is not None), default=None)
    if all(t is not None for t in firsts.values()):
        t_r = max(firsts.values())            # CẦN QUYẾT #5: thông lượng 1 s từ callback đầu muộn nhất
        ok_t, det_t = throughput_t4(ctx['j_pi'], t_r, t_r + 1_000_000.0)
        case['recovery_tput'] = det_t
        if not ok_t:
            subs.append((KDAT, f'phục hồi: thông lượng T4 1 s sau t_r không đạt {det_t}'))
    # 5. HOLD_ON/OFF (bản ghi 0x31/0x32): nf của bản ghi ∈ [nf(k); nf(k+1)); đúng 1 ON, 1 OFF mỗi cửa sổ;
    #    ΔCYC = cyc_full(ghi) − cyc callback SPI1 của frame k ∈ [0; 1100/b] (CẦN QUYẾT #14)
    recs = res['_records']
    segs = res['clock']['segments']
    for typ, k, lo_nf, hi_nf, tag in ((dec.REC_HOLD_ON, k_on, nf_on, hi_on, 'hold_on'),
                                    (dec.REC_HOLD_OFF, k_off, nf_off, hi_off, 'hold_off')):
        mine = [r for r in recs if r['type'] == typ and (nf := rec_nf(r, carrier)) is not None
                and lo_nf <= nf < hi_nf]
        case[f'{tag}_recs'] = len(mine)
        case[f'_{tag}_idx'] = [r['idx'] for r in mine]
        if len(mine) != 1:
            subs.append((KDAT, f'{tag}: {len(mine)} bản ghi nf ∈ [nf(k); nf(k+1)), cần đúng 1'))
            continue
        rec = mine[0]
        if rec.get('cyc_full') is None or not segs:
            subs.append((KDDK, f'{tag}: không quy được CYCCNT (thiếu khớp đồng hồ H7)'))
            continue
        b, _ = seg_b(segs, rec['cyc_full'])
        dcyc = rec['cyc_full'] - fmap[nf_of[k]]['cyc']
        case[f'{tag}_dcyc'] = dcyc
        case[f'{tag}_t_pi_us'] = rec.get('t_pi_us')
        if not (0 <= dcyc <= HOLD_D_US / b):
            subs.append((KDAT, f'{tag}: ΔCYC = {dcyc} ngoài [0; {HOLD_D_US / b:.0f}] '
                         f'(1100 µs tại {1 / b:.0f} MHz)'))
    ctx.setdefault('hold_on_all', []).extend(
        r for r in recs if r['type'] == dec.REC_HOLD_ON and rec_nf(r, carrier) is not None)
    ctx.setdefault('hold_off_all', []).extend(
        r for r in recs if r['type'] == dec.REC_HOLD_OFF and rec_nf(r, carrier) is not None)
    case['_cyc_on'] = next((r['cyc_full'] for r in recs if r['type'] == dec.REC_HOLD_ON
                            and (nf := rec_nf(r, carrier)) is not None and nf_on <= nf < hi_on), None)
    case['_cyc_off'] = next((r['cyc_full'] for r in recs if r['type'] == dec.REC_HOLD_OFF
                             and (nf := rec_nf(r, carrier)) is not None and nf_off <= nf < hi_off), None)
    # 6. REPORT (cùng epoch với HOLD): không report có src ∈ [k_on; k_off); không report có cyc giữa
    #    cyc ON và cyc OFF (TS-7); mỗi loại rpt_seq(sau OFF) − rpt_seq(trước ON) ≡ 1 mod 256 (TS-9)
    reps = res['_reports']
    epoch = next((r['f']['epoch'] for r in recs if r['type'] == dec.REC_HOLD_ON), None)
    same = [r for r in reps if epoch is None or r['epoch'] == epoch]
    cyc_of = {r['idx']: r.get('cyc_full') for r in recs}
    in_src = [r for r in same if r['src_frame'] is not None and k_on <= r['src_frame'] < k_off]
    if in_src:
        subs.append((KDAT, f'{len(in_src)} REPORT có src_frame trong [k_on; k_off)'))
    c_on, c_off = case['_cyc_on'], case['_cyc_off']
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
    # 7. mốc (2) chỉ báo (TS-6, TS-7): PKT_READ cuối mỗi loại trước OFF; (2)−(1) ∈ [Δ−L; Δ+d1w_max]
    pkts = [r for r in recs if r['type'] == dec.REC_PKT_READ and r.get('cyc_full') is not None]
    for ki, kind in enumerate(KINDS3):
        mine = [r for r in pkts if (r['f']['mask'] >> ki) & 1 and (c_off is None or r['cyc_full'] < c_off)]
        if not mine:
            case[f'm2_{kind}_lo_us'] = case[f'm2_{kind}_hi_us'] = None
            continue
        pkt = max(mine, key=lambda r: r['cyc_full'])
        b, _ = seg_b(segs, pkt['cyc_full'])
        dt = (pkt['cyc_full'] - fmap[nf_on]['cyc']) * b
        # d1w_max = t_send[k_on+2] − t_cạnh(k_on), chỉ khi frame k_on+2 trả lời đúng k_on
        d1w_max, lo_b = None, None
        fr = res['_frames_rows']
        if k_on + 2 < len(fr) and fr[k_on + 2].get('answered') == k_on:
            z = ctx['z']
            t_edge = (float(z['t_pulse0_ns'][k_on]) / 1000.0 if 't_pulse0_ns' in z.files
                      else t_send[k_on])
            d1w_max = float(t_send[k_on + 2] - t_edge)
        l_us = ctx['args'].l_us
        if l_us is not None:
            lo_b = dt - l_us                     # CẦN QUYẾT #10: thiếu --l-us -> đầu dưới None
        case[f'm2_{kind}_lo_us'] = lo_b
        case[f'm2_{kind}_hi_us'] = (dt + d1w_max) if d1w_max is not None else None
        case[f'm3_m2_{kind}_us'] = (case[f'last_cb_{kind}_us'] - pkt['t_pi_us']
                                   if case.get(f'last_cb_{kind}_us') is not None
                                   and pkt.get('t_pi_us') is not None else None)
    # Z14 "encoder ở mọi ca … theo T3b": cả 4 bánh trên [k_on − 1000; k_off + 1000] (CẦN QUYẾT #3)
    s4, nums = wheel_sub(ctx, run, case, [0, 1, 2, 3], 1000)
    subs += s4
    case.update(nums)
    return subs


def delay_gyro_case(case, ctx, run, u_can, lo_d, hi_d):
    """(iii) của delay/gyro (L7-16, L7-17): callback có src trong đoạn mở rộng E_w = [k_on − 1000;
    k_off + 1000) phải có d_i ∈ [d_nền − u_căn; d_nền + u_căn]; thông lượng từng lát 1 s của E_w
    (TS-9); Z14 encoder cả 4 bánh (CẦN QUYẾT #3)."""
    t_send = ctx['t_send']
    k_on, k_off = case['k_on'], case['k_off']
    lo, hi = k_on - t8s.WIDEN_MS, k_off + t8s.WIDEN_MS
    subs = []
    test = [r for r in ctx['cb_rows'] if r.get('d_us') is not None and lo <= r['src_frame'] < hi]
    ds = [r['d_us'] for r in test]
    case['d_min_us'] = min(ds) if ds else None
    case['d_max_us'] = max(ds) if ds else None
    case['u_can_us'] = u_can
    if any(d < lo_d or d > hi_d for d in ds):
        subs.append((KDAT, f'd_i trong E_w ra ngoài [d_nền ± u_căn] = [{lo_d:.0f}; {hi_d:.0f}] µs '
                     f'(min {case["d_min_us"]:.0f}, max {case["d_max_us"]:.0f})'))
    firsts = sorted((r for r in ctx['cb_rows']
                     if r.get('src_frame') is not None and r.get('t_pi_us') is not None),
                    key=lambda r: r['t_pi_us'])
    on = next((r for r in firsts if r['src_frame'] >= k_on), None)
    off = next((r for r in firsts if r['src_frame'] >= k_off), None)
    case['observed_start_us'] = on['t_pi_us'] if on else None
    case['observed_end_us'] = off['t_pi_us'] if off else None
    # thông lượng mỗi lát 1 s của E_w: report H7 có esp32_spi với src trong lát, [19;21] mỗi loại,
    # hở gyro theo giờ J (t_pi = off + rate·esp32_t_us) <= 125 ms
    off_a, rate_a = ctx['off'], ctx['rate']
    reps = [r for r in ctx['res']['_reports'] if r.get('esp32_spi') and r['src_frame'] is not None
            and r['esp32_t_us'] is not None]
    slices = [s for s in range(lo, hi, 1000) if s + 1000 <= hi]
    bad = []
    for s in slices:
        per = {k: 0 for k in KINDS3}
        g_ts = []
        for r in reps:
            if s <= r['src_frame'] < s + 1000:
                per[r['kind']] = per.get(r['kind'], 0) + 1
                if r['kind'] == 'gyro':
                    g_ts.append(off_a + rate_a * r['esp32_t_us'])
        if any(not (F_LO <= c <= F_HI) for c in per.values()):
            bad.append((s, per))
        g_ts.sort()
        gap = max((b - a for a, b in zip(g_ts, g_ts[1:])), default=None)
        if gap is not None and gap > T_AGE_US:
            bad.append((s, 'gyro_gap', gap))
    case['tput_bad'] = bad
    if bad:
        subs.append((KDAT, f'thông lượng trong {len(bad)} lát 1 s của E_w không đạt: {bad[:3]} '
                     '(spec: một loại thiếu report trong cửa sổ thì ca không đạt) — CẦN QUYẾT #1'))
    s4, nums = wheel_sub(ctx, run, case, [0, 1, 2, 3], 1000)
    subs += s4
    case.update(nums)
    return subs


def case_verdict(case, subs):
    """Kết luận ca: khong_dat > khong_du_dieu_kien > chua_ket_luan > dat; lý do ghép các luật."""
    if not subs:
        return DAT, ''
    best = max((s[0] for s in subs), key=lambda v: RANK[v])
    why = '; '.join(sorted({s[1] for s in subs if s[0] == best}))
    return best, why


def value_assign(ctx, margin):
    """Phần chung mọi lệnh (Z14, L7-3): callback không ghép được, NaN hay lệch quá TOL T4 (4) ->
    khong_dat; gán vào ca khi frame nguồn thuộc đoạn mở rộng của ca, không thì lỗi cấp lượt."""
    run_bad = 0
    for r in ctx['cb_rows']:
        if r['ok']:
            continue
        tgt = next((c for c in ctx['cases'] if c['ket_qua'] not in (KTINH,) and
                    r.get('src_frame') is not None and
                    c['k_on'] - margin <= r['src_frame'] < c['k_off'] + margin), None)
        if tgt is not None:
            tgt.setdefault('_value_bad', 0)
            tgt['_value_bad'] += 1
        else:
            run_bad += 1
    return run_bad


def run_conditions(ctx, kind, rows):
    """Điều kiện lượt (không đạt -> mã 3): report 20 Hz từ #cfg, imu_source t8 + nhiễu tắt,
    t8_schedule.check_t8, conditions() của decode rỗng, nhịp đọc E ok, clock.json ma = 0."""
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


def data_losses(ctx):
    """Z19 -> mã 1: problems() của decode, manifest_check, luồng E (enc_stream), luồng qseq. Luồng
    `known` False (thiếu mốc chứng minh: #run_start/#run_end/#run_stats) là thieu_bang_chung (mã 3,
    điều kiện), không phải mất dữ liệu."""
    out = list(dec.problems(ctx['res']))
    out += dec.manifest_check(ctx['man'], ctx['z']['t_send_ns'], ctx['mosi'], ctx['miso'])
    es, qs = ctx['e_stream'], ctx['q_stream']
    if not es['ok']:
        notes = stm.stream_notes(es)
        out += notes or ['luồng đọc encoder E mất dữ liệu (Z19)']
    elif not es['known']:
        ctx['conds'].append('thiếu mốc lượt (#run_start timestamp_us, #run_end enc_ovf_run/'
                            'ev_qdrop_run, #run_stats enc_reads_run): không chứng minh được luồng E '
                            'đủ cả lượt (Z19)')
        ctx['conds_evid'].append(ctx['conds'][-1])
        ctx['reasons'].append('thieu_bang_chung')
    if not qs['ok'] or qs['malformed']:
        out.append(f"luồng qseq: thiếu {qs['missing']}, trùng {qs['dups']}, hỏng {qs['malformed']}, "
                   f"ev_qdrop_run {qs['ev_qdrop_run']} (Z19)")
    elif not qs['known']:
        ctx['conds'].append('luồng qseq thiếu mốc chứng minh (#run_start/#run_end qseq, '
                            'ev_qdrop_run): không chứng minh được đủ cả lượt (Z19)')
        ctx['conds_evid'].append(ctx['conds'][-1])
        ctx['reasons'].append('thieu_bang_chung')
    return out


def streams_rows(ctx):
    es, qs, lg = ctx['e_stream'], ctx['q_stream'], ctx['res']['log']
    return [dict(stream='E', expected=es['run_reads_expected'], received=es['run_reads_received'],
                 gaps=es['eseq_gaps'], dups=es['eseq_dups'], overflow=es['enc_ovf_run'], ok=es['ok']),
            dict(stream='qseq', expected=qs['expected'], received=qs['received'], gaps=qs['missing'],
                 dups=qs['dups'], overflow=qs['ev_qdrop_run'],
                 ok=qs['ok'] and not qs['malformed']),
            dict(stream='log_h7', expected=None, received=lg.get('records'), gaps=lg.get('gaps'),
                 dups=lg.get('repeated_frames'), overflow=lg.get('h7_dropped'),
                 ok=not lg.get('gaps') and not lg.get('h7_dropped'))]


CASE_COLS = ['id', 'fault', 'rep', 'wheel', 'frame_start', 'frame_end', 'observed_start_us',
             'observed_end_us', 'ok', 'ket_qua', 'ly_do', 'pre_ok', 'during_ok', 'recovery_us',
             'deadline_us', 'n_stop_calls', 'n_start_calls', 'pre_detail', 'last_cb_accel_us',
             'last_cb_gyro_us', 'last_cb_game_rv_us', 'first_cb_accel_us', 'first_cb_gyro_us',
             'first_cb_game_rv_us', 'recovery_tput', 'hold_on_recs', 'hold_off_recs', 'hold_on_dcyc',
             'hold_off_dcyc', 'hold_on_t_pi_us', 'hold_off_t_pi_us', 'rpt_seq_accel', 'rpt_seq_gyro',
             'rpt_seq_game_rv', 'm2_accel_lo_us', 'm2_accel_hi_us', 'm2_gyro_lo_us', 'm2_gyro_hi_us',
             'm2_game_rv_lo_us', 'm2_game_rv_hi_us', 'm3_m2_accel_us', 'm3_m2_gyro_us',
             'm3_m2_game_rv_us', 'd_min_us', 'd_max_us', 'u_can_us', 'tput_bad',
             'e_other_0', 'e_other_1', 'e_other_2', 'e_other_3',
             'n_tol_other_0', 'n_tol_other_1', 'n_tol_other_2', 'n_tol_other_3',
             'u_t_0', 'u_t_1', 'u_t_2', 'u_t_3', 'u_t_ok_0', 'u_t_ok_1', 'u_t_ok_2', 'u_t_ok_3']
REPORT_COLS = ['idx', 'report_type', 'sequence', 't_us', 'value_1', 'value_2', 'value_3', 'src_frame',
               'value_src', 'err', 'ok', 'd_us', 'case']


def report_rows(ctx, margin):
    """T8_reports.csv: mọi callback của lượt (lệnh có callback), kèm d_i và ca gán được."""
    out = []
    for i, r in enumerate(ctx['cb_rows']):
        tgt = next((c['id'] for c in ctx.get('cases', [])
                    if c['ket_qua'] != KTINH and r.get('src_frame') is not None
                    and c['k_on'] - margin <= r['src_frame'] < c['k_off'] + margin), '')
        out.append(dict(idx=i, report_type=r['kind'], sequence=r.get('n'), t_us=r['t_us'],
                        value_1=r['v1'], value_2=r['v2'], value_3=r['v3'],
                        src_frame=r.get('src_frame'),
                        value_src=';'.join(f'{x:.9g}' for x in (r.get('exp1'), r.get('exp2'), r.get('exp3'))
                                           if x is not None),
                        err=';'.join(f'{x:.4g}' for x in (r.get('err1'), r.get('err2'), r.get('err3'))
                                     if x is not None),
                        ok=r['ok'], d_us=r.get('d_us'), case=tgt))
    return out


def write_csv(path, cols, rows):
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        for x in rows:
            w.writerow({k: v for k, v in x.items()})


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
    write_csv(os.path.join(a.out, 'streams_check.csv'),
              ['stream', 'expected', 'received', 'gaps', 'dups', 'overflow', 'ok'], streams_rows(ctx))
    if lenh in ('enc', 'imu_loss', 'delay', 'gyro', 'base'):
        write_csv(os.path.join(a.out, 'T8_reports.csv'), REPORT_COLS,
                  report_rows(ctx, 500 if lenh == 'enc' else 1000))
    counted = [c for c in cases if c['ket_qua'] != KTINH]
    losses = ctx['losses']
    other_conds = [x for x in ctx['conds'] if x not in set(ctx.get('conds_evid') or ())]
    reasons = []                                  # bảng lý do mã 3 (stm.REASONS), theo thứ tự nguồn
    if other_conds or any(c['ket_qua'] == KDDK for c in counted) or not counted:
        reasons.append('khong_du_dieu_kien')
    if ctx['clock_m3']:
        reasons.append(ctx['clock_m3'])
    reasons += ctx['reasons']
    if any(c['ket_qua'] == CKL for c in counted):
        reasons.append('chua_ket_luan')
    if losses or ctx['run_level_fails'] or any(c['ket_qua'] == KDAT for c in counted):
        ma, ly_do = 1, ''
    elif ctx['conds'] or ctx['reasons'] or not counted or any(
            c['ket_qua'] in (KDDK, CKL) for c in counted):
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
                   streams={'E': ctx['e_stream'], 'qseq': ctx['q_stream'], 'rhythm': ctx['rhythm']},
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
    ctx['run_level_fails'] = []
    run = enc_run(ctx)
    margin = 500 if lenh == 'enc' else t8s.WIDEN_MS
    # (i) delay/gyro: mọi frame phải bằng expected_sent (Z16, L7-16/17)
    if lenh in ('delay', 'gyro'):
        bad_k = [k for k in range(len(ctx['mosi']))
                 if bytes(ctx['mosi'][k]) != fc.expected_sent(ctx['rows'], k, ctx['t0'], ctx['stop'],
                                                              ctx['true'])]
        for k in bad_k:
            tgt = next((c for c in ctx['cases'] if c['ket_qua'] != KTINH
                        and c['k_on'] - t8s.WIDEN_MS <= k < c['k_off'] + t8s.WIDEN_MS), None)
            if tgt is not None:
                tgt.setdefault('_frame_bad', []).append(k)
            else:
                ctx['run_level_fails'].append(f'frame {k} khác expected_sent (mosi != khung mong đợi, '
                                              'Z16)')
    # phần chung: giá trị callback (Z14, L7-3)
    n_run_bad = value_assign(ctx, margin)
    if n_run_bad:
        ctx['run_level_fails'].append(f'{n_run_bad} callback sai giá trị/không ghép được ngoài mọi ca')
    # (ii)/(iii) theo lệnh
    base = None
    if lenh in ('delay', 'gyro'):
        base = load_base(a, ctx['frames_sha'])
        ctx['base'] = base
        base_ok = base.get('ma') == 0
        if not base_ok:
            # L7-5: base mã 0 mới dùng được; khác -> mã 3 thieu_bang_chung
            ctx['conds'].append(f"lượt nền {a.base} ma={base.get('ma')} (cần mã 0)")
            ctx['reasons'].append('thieu_bang_chung')
        d_nen = float(base['d_nen_us']) if base['d_nen_us'] is not None else 0.0
        n_out = len(ctx['mosi'])
        # tập lập dung sai: src ngoài mọi E_w (chia hết, V4-3) — loại trừ theo MỌI cửa sổ của lịch,
        # kể cả ca khong_tinh (cut/not_run): frame của cửa sổ bị cắt không vào tập dung sai
        ew = [(c['k_on'] - t8s.WIDEN_MS, c['k_off'] + t8s.WIDEN_MS) for c in ctx['cases']]
        out_set = [r for r in ctx['cb_rows'] if r.get('d_us') is not None
                   and not any(lo <= r['src_frame'] < hi for lo, hi in ew)]
        u_ngoai = max((abs(r['d_us'] - d_nen) for r in out_set), default=None)
        ctx['u_ngoai_us'] = u_ngoai
        # độ phủ V4-3: mỗi loại >= 2000 ms nguồn (CẦN QUYẾT #2); thiếu -> mã 3, không tính max
        cov = {k: len({r['src_frame'] for r in out_set if r['kind'] == k}) for k in KINDS3}
        ctx['coverage_src_ms'] = {k: v * t8s.PERIOD_MS for k, v in cov.items()}
        if u_ngoai is None or any(v * t8s.PERIOD_MS < t8s.FREE_MS for v in cov.values()):
            ctx['conds'].append(f'độ phủ V4-3: src ngoài E_w theo loại {cov} x {t8s.PERIOD_MS} ms '
                                f'< {t8s.FREE_MS} ms (CẦN QUYẾT #2)')
            u_can = None
        elif not base_ok:
            u_can = None
        else:
            u_can = max(float(base['u_nen_us']), u_ngoai) + 2.0 * max(float(base['delta_sync_us'] or 0.0),
                                                                    ctx['delta'] or 0.0)  # CẦN QUYẾT #6
        ctx['u_can_us'] = u_can
        ctx['u_can_ok'] = u_can is not None
        if lenh == 'delay' and u_can is not None:
            # T8-F 7: a_min = min (t_send[k] − t_send[k−d]) trên frame của các cửa sổ; B = q + r·u_căn
            q, r_wz = t8s.Q_GZ, t8p.WZ_RATE
            B = q + r_wz * u_can * 1e-6
            B_tol = t4v.TOL['gyro'] + r_wz * u_can * 1e-6      # biến thể q = TOL['gyro'], báo thêm
            a_min = min((ctx['t_send'][k] - ctx['t_send'][k - int(c['row'].p('d_ms'))]
                         for c in ctx['cases'] if c['ket_qua'] != KTINH
                         for k in range(c['k_on'], min(c['k_off'], n_out))), default=None)
            ctx['f7'] = dict(a_min_s=(a_min * 1e-6 if a_min is not None else None),
                             bound_s=2 * B / r_wz, bound_tol_s=2 * B_tol / r_wz,
                             ru_le_q=bool(r_wz * u_can * 1e-6 <= q))
            if a_min is None or a_min * 1e-6 <= 2 * B / r_wz:
                ctx['conds'].append(f'T8-F 7: a_min {a_min * 1e-6 if a_min is not None else None} s <= '
                                    f'2B/r = {2 * B / r_wz:.4f} s (lỗi độ lớn d, không phải lỗi sản phẩm)')
    n_frames = len(ctx['mosi'])
    for c in ctx['cases']:
        if c['ket_qua'] == KTINH:
            if lenh == 'imu_loss':
                # ca cut/not_run không chấm nhưng bản ghi HOLD của nó vẫn thuộc lịch (TS-7 tổng số)
                fmap, _, nf_of, carrier = nf_maps(ctx)
                recs = ctx['res']['_records']
                for typ, kk, tag in ((dec.REC_HOLD_ON, c['k_on'], '_hold_on_idx'),
                                     (dec.REC_HOLD_OFF, c['k_eff_off'], '_hold_off_idx')):
                    lo_nf, hi_nf = nf_window(fmap, nf_of, kk)
                    c[tag] = [] if lo_nf is None else [
                        r['idx'] for r in recs if r['type'] == typ
                        and (nf := rec_nf(r, carrier)) is not None and lo_nf <= nf < hi_nf]
            continue
        subs = []
        if c.get('_frame_bad'):
            subs.append((KDAT, f'{len(c["_frame_bad"])} frame trong E_w khác expected_sent '
                         f'(đầu {c["_frame_bad"][0]})'))
        if c.get('_value_bad'):
            subs.append((KDAT, f'{c["_value_bad"]} callback sai giá trị/không ghép được (Z14, L7-3)'))
        if c['k_on'] < 0 or c['k_off'] >= n_frames:
            subs.append((KDDK, f'cửa sổ [k_on; k_off] = [{c["k_on"]}; {c["k_off"]}] vượt '
                         f'log {n_frames} frame (thiếu bằng chứng)'))
        elif lenh == 'enc':
            subs += enc_case(c, ctx, run)
        elif lenh == 'imu_loss':
            subs += imu_loss_case(c, ctx, run)
        else:
            u_can = ctx['u_can_us']
            if u_can is None:
                subs.append((KDDK, 'không lập được u_căn (độ phủ V4-3 hay lượt nền thiếu)'))
            else:
                d_nen = float(ctx['base']['d_nen_us'])
                subs += delay_gyro_case(c, ctx, run, u_can, d_nen - u_can, d_nen + u_can)
        if subs:
            c['ket_qua'], c['ly_do'] = case_verdict(c, subs)
        else:
            c['ket_qua'], c['ly_do'] = DAT, ''
    if lenh == 'imu_loss':
        # TS-7 tổng số: mọi HOLD_ON/OFF có nf = số cửa sổ đã bật/tắt của lịch; thừa -> cấp lượt
        recs = ctx['res']['_records']
        _, _, _, carrier = nf_maps(ctx)
        for typ, want_n, tag in ((dec.REC_HOLD_ON, len(ctx['on_ids']), 'hold_on'),
                                 (dec.REC_HOLD_OFF, len(ctx['off_ids']), 'hold_off')):
            all_idx = [r['idx'] for r in recs if r['type'] == typ and rec_nf(r, carrier) is not None]
            used = {i for c in ctx['cases'] for i in c.get('_' + tag + '_idx', [])}
            if len(all_idx) != want_n or len(used) < len(all_idx):
                ctx['run_level_fails'].append(
                    f'{tag}: {len(all_idx)} bản ghi ≠ {want_n} cửa sổ của lịch '
                    f'({len(all_idx) - len(used)} bản ghi không thuộc cửa sổ nào)')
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
    """L7-5 trễ nền: d_nền = trung vị d_i (gộp ba loại, CẦN QUYẾT #8 báo thêm từng loại),
    u_nền = max|d_i − d_nền|. Ghi T8_base.json."""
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
    if not ds:
        reasons.append('thieu_bang_chung')        # không có callback nào đo được = thiếu bằng chứng
    if ds:
        d_nen = float(np.median(ds))
        out.update(d_nen_us=d_nen, u_nen_us=float(max(abs(x - d_nen) for x in ds)),
                   n=len(ds), per_kind=per_kind)
    else:
        out.update(d_nen_us=None, u_nen_us=None, n=0, per_kind=per_kind)
    if ctx['losses'] or ctx['run_level_fails']:
        ma = 1
    elif ctx['conds'] or ctx['reasons'] or not ds:
        ma = 3
    else:
        ma = 0
    ly_do = next((r for r in stm.REASONS if r in reasons), 'thieu_bang_chung') if ma == 3 else ''
    out['ma'], out['ket_qua'] = ma, {0: 'dat', 1: 'khong_dat', 3: ly_do}[ma]
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'T8_base.json'), 'w', encoding='utf-8') as fh:
        json.dump(out, fh, indent=1, ensure_ascii=False)
    write_csv(os.path.join(a.out, 'T8_reports.csv'), REPORT_COLS, report_rows(ctx, 10 ** 9))
    write_csv(os.path.join(a.out, 'streams_check.csv'),
              ['stream', 'expected', 'received', 'gaps', 'dups', 'overflow', 'ok'], streams_rows(ctx))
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


def cmd_tong(a):
    """Tổng hợp T8_*_summary.json (L7-21 (d), T8-F 4: 5 ca mỗi loại, enc 5 mỗi bánh)."""
    groups = {}
    seen_sha = set()                            # mọi frames_sha256 đã thấy, kể cả summary không ca nào
    run_bad, missing = 0, False
    chua, kddk = False, False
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
            g = groups.setdefault(key, [sha, [0, 0, 0, 0, 0]])
            for i, v in enumerate((DAT, KDAT, CKL, KDDK, KTINH)):
                g[1][i] += int(c.get('ket_qua') == v)
        run_bad += len(s.get('run_level_fails') or []) + len(s.get('data_loss') or [])
        if s.get('ma') == 3:
            if s.get('ly_do') == 'chua_ket_luan':
                chua = True                     # lượt chưa kết luận không phải khong_du_dieu_kien
            else:
                kddk = True
    rows = []
    for (lenh, wheel), (sha, cnt) in sorted(groups.items()):
        n_dat, n_kdat, n_chua, n_kddk, n_ktinh = cnt
        rows.append(dict(loai=lenh, banh=wheel, n_dat=n_dat, n_khong_dat=n_kdat, n_chua=n_chua,
                         n_kddk=n_kddk, n_khong_tinh=n_ktinh))
        if n_dat + n_kdat + n_chua + n_kddk > t8s.N_PER_KIND:
            raise InputError(f'{lenh}/{wheel or "imu"}: {n_dat + n_kdat + n_chua + n_kddk} ca đếm được '
                             f'> {t8s.N_PER_KIND} (N định trước, T8-F 4)')
        missing = missing or n_dat + n_kdat + n_chua + n_kddk < t8s.N_PER_KIND
    want = {('enc', w) for w in fsch.WHEELS} | {(k, '') for k in ('imu_loss', 'delay', 'gyro')}
    for key in want - set(groups):
        lenh, wheel = key
        rows.append(dict(loai=lenh, banh=wheel, n_dat=0, n_khong_dat=0, n_chua=0, n_kddk=0,
                         n_khong_tinh=0))
        missing = True
    if run_bad or any(r['n_khong_dat'] for r in rows):
        ma, ly_do = 1, ''
    elif missing or any(r['n_kddk'] for r in rows) or kddk:
        ma, ly_do = 3, 'khong_du_dieu_kien'
    elif any(r['n_chua'] for r in rows) or chua:
        ma, ly_do = 3, 'chua_ket_luan'
    else:
        ma, ly_do = 0, ''
    out = dict(tool=TOOL, lenh='tong', files=[os.path.abspath(p) for p in a.summaries],
               tong=rows, ma=ma, ly_do=ly_do)
    os.makedirs(a.out, exist_ok=True)
    write_csv(os.path.join(a.out, 'T8_tong.csv'),
              ['loai', 'banh', 'n_dat', 'n_khong_dat', 'n_chua', 'n_kddk', 'n_khong_tinh'], rows)
    with open(os.path.join(a.out, 'T8_tong.json'), 'w', encoding='utf-8') as fh:
        json.dump(out, fh, indent=1, ensure_ascii=False)
    print(json.dumps(out, indent=1, ensure_ascii=False))
    return stm.report_result(ma, [ly_do])


def cmd_plan(a):
    """In 4 lịch khóa + SHA-256, lệnh hil_bench_session (5 lượt), scp hai chiều, check_t8 từng lịch.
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
        return stm.report_result(2)
    pi = a.pi_dir
    prof = a.profile                       # CẦN QUYẾT #12: hồ sơ --s06 mặc định heavy (tool mới, s06_load_20)
    run_of = dict(files, base=(None, None, files['imu_delay'][2]))
    print('== 4 lịch (ghi vào %s) ==' % a.out)
    for k, (path, sha, run_ms) in files.items():
        print(f'{path}  sha256={sha}  run_ms={run_ms}')
        print(f'  kiểm: python rpi5/t8_schedule.py --check {path} --kind {k} --run-ms {run_ms}')
    # §5 "mỗi phép thử, mỗi lượt một thư mục": một lệnh hil_bench_session cho MỖI lượt, dạng argv của
    # session.json thật (2026-12-06_run02); các chỗ phải điền khi chạy để nguyên trong <>
    print('\n== lệnh hil_bench_session (5 lệnh, mỗi lượt một thư mục) ==')
    for name, k in (('T8_base', 'base'), ('T8_enc', 'enc'), ('T8_imu_loss', 'imu_loss'),
                    ('T8_imu_delay', 'imu_delay'), ('T8_gyro_scale', 'gyro_scale')):
        run_ms = run_of[k][2]
        giay = math.ceil(run_ms / 1000) + 6          # plant chạy 4 s sau logger (logger-first) + 2 s dư
        n = (giay + 10) * 1000                        # plan_s06: --steps >= (GIÂY + 10)·1000
        faults = f' --faults {pi}/{name}.csv' if k != 'base' else ''
        print(f'python tools/hil_bench_session.py --out <THU_MUC_LUOT_{name}> --pi-dir {pi} '
              f'--esp-port none --esp32-ip <IP_ESP32> --expect-h7 <SHA_H7> '
              f'--expect-esp32 <SHA_ESP32> --s06-serial <CONG_SERIAL_PI> '
              f'--run "{name}=--fixed-omega {",".join(map(str, t8s.FIXED_OMEGA))} --imu-profile t8'
              f'{faults} --step-log {pi}/{name}_steps.csv --swa on --enc-ripple off --steps {n}" '
              f'--s06 {name}={prof},{giay},logger-first')
    print('\n== đưa lịch lên Pi, lấy step log về ==')
    for k, (path, sha, run_ms) in files.items():
        print(f'scp {path} liam-zuu@192.168.1.76:{pi}/')
    print(f'scp "liam-zuu@192.168.1.76:{pi}/T8_*_steps.csv*" pi/   # CẦN QUYẾT #11: hil_bench_session '
          'không tự lấy step log của lượt --s06')
    print('\nGhi chú: ESP32 rời nạp env s06_load_20 (report 20 Hz); hil_bench_session tự thêm '
          '--frame-log và --marker 10hz cho lượt --s06; hồ sơ --s06 mặc định heavy (CẦN QUYẾT #12).')
    return stm.report_result(0)


def add_common(p, faults=False, base=False):
    p.add_argument('--frames', required=True, help='frames.npz của run_hil.py --frame-log')
    p.add_argument('--esp32-events', required=True, help='esp32_events.txt của s06_logger.py')
    p.add_argument('--clock-json', default=None, help=stm.CLOCK_JSON_HELP + '; cả delta_sync_us (δ)')
    p.add_argument('--clock-affine', nargs=2, type=float, default=None, metavar=('OFFSET_US', 'RATE'),
                   help='t_pi = OFFSET + RATE·t_esp (chân đánh dấu); khi không dùng --clock-json')
    p.add_argument('--delta-sync-us', type=float, default=None, help='bất định đồng bộ ESP32→RPi5, µs '
                   '(δ của mọi hạn; mặc định từ clock.json)')
    p.add_argument('--run', type=int, default=None,
                   help='số lượt (run= của #run_start) khi file có nhiều lượt (S58)')
    p.add_argument('--logger-first', action='store_true', help='lượt logger trước, plant sau 4 s')
    p.add_argument('--out', required=True)
    if faults:
        p.add_argument('--faults', default=None, help='file lịch lỗi .csv của lượt (đối chiếu manifest; '
                       'không cho thì lấy manifest faults)')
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
                   help='L = vùng tắt ngắt của kênh SPI, µs (mốc (2), CẦN QUYẾT #10; thiếu -> đầu dưới None)')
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
    p.add_argument('--profile', default='heavy', help='hồ sơ --s06 (CẦN QUYẾT #12: mặc định heavy)')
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
    except InputError as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return stm.report_result(2)
    except (OSError, KeyError, ValueError) as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return stm.report_result(2)


if __name__ == '__main__':
    sys.exit(main())
