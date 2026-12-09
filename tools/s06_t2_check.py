#!/usr/bin/env python3
"""
s06_t2_check.py — chấm T2 của spec S06 v3.4 (H2: mỗi bước plant hoàn tất trước hạn) từ CSV của
`run_hil.py --step-log` (cột `step, t_sched_us, t_start_us, t_done_us, t_end_us, miss`) và file
`<CSV>.json` cùng tên (bộ đếm của bộ đệm vòng).

Luật (spec T2: V1, W7, Z9, V10; mục 4 Z19):
  * Mất dữ liệu đo: tràn bộ đệm > 0, bản ghi mất/đọc dở > 0, hay `step` không liên tục → lượt
    THẤT BẠI (Z19: không thay lượt; W7 cũ ghi "không đủ điều kiện đo", Z19 viết sau và nói rõ
    bộ đệm đo tràn là thất bại).
  * Bỏ 10 s đầu (theo `t_sched` so với bước đầu tiên); phần còn lại là phần chấm, phải ≥ 600 s
    (`--min-scored-s`), không đủ thì lượt "không đủ thời lượng".
  * (a) lỡ hạn = `t_done > t_sched + 1 ms`; (b) `t_done − t_sched` lớn nhất, p99, p99,9;
    (c) trễ bắt đầu `t_start − t_sched` (chỉ báo); Z9: `t_end` của bước k > `t_sched` của bước k+1
    cũng là không đạt.
  * Đạt khi 0 lỡ hạn và 0 bước `t_end` muộn ở mọi lượt (và không mất dữ liệu).
  * V10: cận trên 95 % của tỉ lệ lỡ hạn theo quy tắc "ba" = 3 / số bước chấm (chỉ dấu, giả định
    các bước độc lập); báo số cụm lỡ hạn (các lần lỡ cách nhau ≤ `--cluster-gap-steps` bước,
    mặc định 100 = 100 ms [ĐỀ XUẤT CODE]) và khoảng cách giữa các cụm.
  * Kiểm thêm: `t_sched` tăng đúng 1 chu kỳ mỗi bước (lịch không bị đặt lại giữa lượt), cột `miss`
    khớp giá trị tính lại.

Sửa theo Codex Sol vòng 1/2 (Liam duyệt 30/10 "Duyệt, sửa hết"):
  * S4: `rows`, `first_step`, `steps_written` của `.json` phải khớp CSV (CSV bị cắt hay thiếu dòng là
    mất dữ liệu, thất bại); `.json` thiếu các trường đó cũng tính là không kiểm được = thất bại.
  * S13: `t_end` của bước cuối so với hạn kế = hạn của nó + 1 chu kỳ; độ phân giải đồng hồ của `.json`
    (`monotonic_resolution_s`) là bất định: lỡ chắc chắn khi vượt hạn quá độ phân giải, nằm trong độ phân
    giải quanh hạn → `inconclusive` (mã 3). Giới hạn còn lại (diễn giải (4)): `t_end` lấy trước lệnh ghi dấu
    hoàn tất (một lệnh ghi số nguyên) nên phần sau dấu đó không đo; `last_wake_ns` cập nhật trước khi
    `wait_next_tick()` trả về (`timing.py`), nằm trước `t_done`.
  * S14: cận quy tắc ba chỉ in khi tổng số lỡ hạn = 0; có lỡ thì in số và tỉ lệ quan sát.

Khớp spec 3.1 (Liam 30/10, "Duyệt, làm tiếp"):
  * C1-10: giá trị không hữu hạn (NaN, Inf) trong CSV hay ở `monotonic_resolution_s` là mất dữ liệu đo, thất bại
    (so sánh với NaN luôn sai nên trước đây lọt như "không lỡ hạn").
  * X8: `uname` trong `.json` của lượt được chép vào kết quả; thiếu thì ghi chú.

Sửa theo Codex Sol vòng 2/2 (Liam duyệt 30/10 "Duyệt, sửa hết"): C2-5 mọi dòng không hữu hạn cũng là mất dữ liệu
đo (`fail_data_loss`), không còn là lỗi đầu vào, nên các lượt khác trong cùng lệnh không mất kết quả.

Lượt cấu hình S02 của T2 (Z9; THESIS 29/11 `3899e4853`, bản khóa v3.7; bốn điều kiện ở
`06_SPECS/2026-11-29_Ra_S06_dieu_kien_khoa_v1.md` cuối mục 6), `--min-total-s 600` cùng `--min-scored-s 0`: chuỗi bài
khối 1 S02 P2-HIL, mỗi bài một steps.csv (bỏ 10 s đầu từng bài, bộ đếm bước, tràn xét trong từng bài). Sửa sau Codex Sol
vòng 2/2 (S6G-15):
  * Tổng thời lượng chấm cộng theo **số bước nguyên** (`steps_scored`, chu kỳ 1 ms): đủ khi tổng ≥ ⌈min_total_s / chu
    kỳ⌉ bước (600 000), không cộng giây kiểu float.
  * Mỗi tệp là một bài riêng: cùng tệp hai lần (cùng đường dẫn thật hay cùng SHA-256 của CSV) hoặc hai tệp cùng
    `--step-log` trong `argv` của `.json` → lỗi lệnh, mã 2 (CB1).
  * Danh tính bài (điều kiện (1) "đúng cấu hình S02"): `.json` có `argv` của `run_hil.py` với `--test <bài nhóm A>`,
    `--s02-prep`, đủ các cặp của `s02_plan.HIL_ARGS` (`--ground traction --mu 0.436 --imu-noise 20`, S02 P2-2),
    `--seed 1` (seed nhiễu của lần lặp 1, THESIS mục 6), so theo giá trị số (sửa hẹp sau Sol vòng 3, Liam 29/11), và
    không có cờ plant giả, lịch ω hay IMU tĩnh (`--mock`, `--fixed-omega`, `--omega-steps`, `--omega-schedule`,
    `--load-schedule`, `--traj-loop`, `--imu-static`). Bài không đạt danh tính không
    được cộng và lượt là mã 3 `khong_du_dieu_kien` (trừ khi đã có mã 1). Controller, gain, hash binary không có trong
    `.json`: `meta.yaml` ghi (THESIS mục 6), công cụ không kiểm.
  Không có `--min-total-s`: nhánh quyết định mã như cũ.

Sau Sol vòng 4 spec S06 (Liam 02/12 ở CODE: "Duyệt, sửa"; v3.7 K21):
  * S6K-03 `--score-s S`: đoạn chấm là đúng ⌈S / chu kỳ⌉ bước đầu sau 10 s bỏ đi (lượt T2 chính: lịch 625 s,
    `--score-s 600` → bước 10 000…609 999), để log ESP32 (logger dài 615 s, bắt đầu sau Pi ~2 s) bao trọn đoạn chấm.
    Bước sau đoạn chấm không chấm lỡ hạn; kiểm mất dữ liệu vẫn xét cả tệp. Không đủ số bước → `too_short`.
  * S6K-17: `.json` thiếu khóa `overflow` hay `lost_or_torn` là không kiểm được tràn = mất dữ liệu (như `rows`);
    S6K5-16: giá trị không phải số nguyên ≥ 0 (vd. null) cũng vậy.

Usage:
  python tools/s06_t2_check.py <steps.csv> [<steps.csv> ...] [--out summary.json]
  python tools/s06_t2_check.py <T2 chính steps.csv> --score-s 600      (lịch 625 s, S6K-03)
  python tools/s06_t2_check.py <bài 1 steps.csv> … <bài n steps.csv> --min-scored-s 0 --min-total-s 600
Mã thoát (spec 3.1, bảng mã kết quả): 0 mọi lượt đạt; 1 có lượt không đạt hoặc thất bại; 3 không có lượt không
đạt nhưng có lượt không đủ thời lượng (`khong_du_dieu_kien`) hoặc chưa kết luận (`chua_ket_luan`), in lý do;
2 lỗi đầu vào.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s02_plan  # noqa: E402
import s06_stream as stm  # noqa: E402

PERIOD_US = 1000.0
DISCARD_S = 10.0
MIN_SCORED_S = 600.0
CLUSTER_GAP_STEPS = 100
S02_T2_SEED = '1'                 # THESIS 29/11 (Ra_S06_dieu_kien_khoa mục 6): seed nhiễu của lần lặp 1
NOT_S02 = ('--mock', '--fixed-omega', '--omega-steps', '--omega-schedule', '--load-schedule', '--traj-loop',
           '--imu-static')                                    # [v3] IMU held static: not the S02 plant


def _opt(argv, flag):
    """Values of `flag` in argv (`--flag v` or `--flag=v`)."""
    out = []
    for i, x in enumerate(argv):
        if x == flag and i + 1 < len(argv):
            out.append(argv[i + 1])
        elif x.startswith(flag + '='):
            out.append(x.split('=', 1)[1])
    return out


def _same(a, b):
    try:
        return float(a) == float(b)
    except ValueError:
        return a == b


def s02_identity(argv):
    """[S6G-15] problems of a run's argv as one S02 P2-HIL block-1 run (empty = it is one)."""
    if not argv:
        return ['.json không có argv: không biết bài nào, cấu hình nào']
    bad = []
    if not os.path.basename(str(argv[0])).startswith('run_hil'):
        bad.append(f'argv[0] = {argv[0]!r}, không phải run_hil.py')
    tests = _opt(argv, '--test')
    if len(tests) != 1 or tests[0] not in s02_plan.GROUP_A:
        bad.append(f'--test {tests}: không phải đúng một bài nhóm A của S02')
    if not _opt(argv, '--s02-prep'):
        bad.append('thiếu --s02-prep (bài S02 P2-HIL)')
    want = s02_plan.HIL_ARGS.split()
    for flag, val in zip(want[::2], want[1::2]):
        got = _opt(argv, flag)
        if len(got) != 1 or not _same(got[0], val):          # [v3] by value: 0.4360 == 0.436
            bad.append(f'{flag} {got}, cấu hình S02 P2-2 cần {val}')
    if _opt(argv, '--seed') != [S02_T2_SEED]:
        bad.append(f"--seed {_opt(argv, '--seed')}, lượt cấu hình S02 của T2 cần {S02_T2_SEED}")
    bad += [f'có {f}: plant giả hay lịch ω, không phải bài S02' for f in NOT_S02
            if any(x == f or x.startswith(f + '=') for x in argv)]
    return bad


def file_sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def load(path):
    with open(path, encoding='utf-8') as f:
        names = f.readline().strip().split(',')
    m = np.atleast_2d(np.loadtxt(path, delimiter=',', skiprows=1, dtype=np.float64))
    if m.size == 0:
        raise ValueError(f'{path}: no rows')
    a = {n: m[:, i] for i, n in enumerate(names)}
    meta_path = path + '.json'
    meta = json.load(open(meta_path)) if os.path.exists(meta_path) else None
    return a, meta


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else None


def clusters(miss_steps, gap):
    out = []
    for s in miss_steps:
        if out and s - out[-1][1] <= gap:
            out[-1][1] = s
            out[-1][2] += 1
        else:
            out.append([s, s, 1])
    return out


def check_run(path, min_scored_s=MIN_SCORED_S, cluster_gap=CLUSTER_GAP_STEPS, period_us=PERIOD_US, score_s=None,
              *, window_us=None):
    a, meta = load(path)
    # C1-10: a row with NaN/Inf is lost data (every comparison with NaN is False, it would pass as "no miss")
    fin = np.all([np.isfinite(v) for v in a.values()], axis=0)
    non_finite = int(np.sum(~fin))
    if not fin.any():                  # C2-5: every row lost is lost data too, not an input fault
        return dict(file=path, rows=0, notes=[f'{non_finite} dòng, không dòng nào hữu hạn: mất dữ liệu đo'],
                    non_finite_rows=non_finite, status='fail_data_loss', steps_scored=0, scored_s=0.0, misses=0,
                    miss_clusters=0, t_end_late=0, step_gaps=0, overflow=(meta or {}).get('overflow'),
                    lost_or_torn=(meta or {}).get('lost_or_torn'), done_max_us=None, done_p99_us=None,
                    done_p999_us=None, start_max_us=None)
    a = {k: v[fin] for k, v in a.items()}
    step = a['step'].astype(np.int64)
    ts, t0, td, te = (a[c].astype(float) for c in ('t_sched_us', 't_start_us', 't_done_us', 't_end_us'))
    res = dict(file=path, rows=int(len(step)), notes=[], non_finite_rows=non_finite)
    # data loss (Z19)
    gaps = int((step[-1] - step[0] + 1) - len(np.unique(step)))
    dup = int(len(step) - len(np.unique(step)))
    order_bad = int(np.sum(np.diff(step) <= 0))
    res.update(step_gaps=gaps, step_dups=dup, step_order_bad=order_bad)
    if meta is None:
        res['notes'].append('thiếu file .json của bộ đệm vòng: không kiểm được tràn')
        res.update(overflow=None, lost_or_torn=None)
    else:
        argv = meta.get('argv')
        res.update(overflow=meta.get('overflow'), lost_or_torn=meta.get('lost_or_torn'),
                   monotonic_resolution_s=meta.get('monotonic_resolution_s'), run_argv=argv, uname=meta.get('uname'),
                   frame_log=None if argv is None else any(x == '--frame-log' or x.startswith('--frame-log=')
                                                           for x in argv))
        if argv is None:
            res['notes'].append('file .json không có dòng lệnh (bản run_hil cũ): không biết lượt có --frame-log')
        if meta.get('uname') is None:
            res['notes'].append('file .json không có uname (X8): không biết kernel của lượt')
    # S4: the CSV must be the whole drained log of the ring: rows, first step and steps written of the
    # .json (rpi5/step_log.py StepLogReader.counters) must match the CSV, else rows were cut or lost
    meta_bad = []
    if meta is not None:
        for k, want in (('rows', len(step)), ('first_step', int(step[0])), ('steps_written', int(step[-1]) + 1)):
            if k not in meta:
                meta_bad.append(f'.json thiếu {k}')
            elif meta[k] != want:
                meta_bad.append(f'.json {k} = {meta[k]}, CSV cho {want}')
        for k in ('overflow', 'lost_or_torn'):              # S6K-17: a missing counter is not a zero counter
            if k not in meta:
                meta_bad.append(f'.json thiếu {k}')
            elif not isinstance(meta[k], int) or isinstance(meta[k], bool) or meta[k] < 0:
                meta_bad.append(f'.json {k} = {meta[k]!r}, không phải bộ đếm')   # S6K5-16: null is missing too
        r_s = meta.get('monotonic_resolution_s') or 0.0
        if not (np.isfinite(r_s) and r_s >= 0):
            meta_bad.append(f'.json monotonic_resolution_s = {r_s}')      # C1-10
            meta['monotonic_resolution_s'] = 0.0
    if non_finite:
        res['notes'].append(f'{non_finite} dòng có giá trị không hữu hạn (NaN/Inf): mất dữ liệu đo')
        res['notes'] += meta_bad
    res['meta_mismatch'] = meta_bad
    data_loss = bool(gaps or dup or order_bad or non_finite or (meta is None) or meta.get('overflow')
                     or meta.get('lost_or_torn') or meta_bad)
    # schedule continuity
    dts = np.diff(ts)
    res['t_sched_step_bad'] = int(np.sum(np.abs(dts - period_us) > 1e-3))
    # T9 anchors both edges on the Pi logger clock. The data-loss checks still cover the whole file.
    window_short = False
    if window_us is None:
        keep = ts >= ts[0] + DISCARD_S * 1e6
    else:
        lo, hi = window_us
        keep = (ts >= lo) & (ts <= hi)
        window_short = ts[0] > lo or ts[-1] + period_us <= hi
        if window_short:
            res['notes'].append('step log does not cover the requested Pi time window')
    res['steps_discarded'] = int(np.sum(~keep))
    sc = np.nonzero(keep)[0]
    if score_s is not None:                                 # S6K-03: the first ceil(S / period) steps after 10 s
        want = int(math.ceil(round(score_s * 1e6 / period_us, 6)))
        window_short = len(sc) < want
        res.update(score_steps_wanted=want, steps_after_window=max(len(sc) - want, 0))
        if window_short:
            res['notes'].append(f'chỉ có {len(sc)} bước sau 10 s, ít hơn đoạn chấm {want} bước (--score-s)')
        sc = sc[:want]
    n = len(sc)
    res['steps_scored'] = n
    res['scored_s'] = float((ts[sc[-1]] - ts[sc[0]]) / 1e6 + period_us / 1e6) if n else 0.0
    res['scored_span_us'] = [float(ts[sc[0]]), float(ts[sc[-1]] + period_us)] if n else None   # S6K5-11, Pi clock
    lat = td[sc] - ts[sc]
    st = t0[sc] - ts[sc]
    # S13: clock resolution of the timestamps (the .json) as the measurement uncertainty: definitely late
    # beyond it, not concluded within it (mục 4)
    res_us = float(meta.get('monotonic_resolution_s') or 0.0) * 1e6 if meta else 0.0
    miss = lat > period_us + res_us
    near = (np.abs(lat - period_us) <= res_us) & ~miss
    res['miss_col_mismatch'] = int(np.sum(a['miss'][sc].astype(int) != (lat > period_us).astype(int)))
    # S13: the deadline after the LAST step is its own deadline + one period (no next row to read it from)
    nxt_deadline = np.empty(n)
    nxt = sc + 1
    ok_next = nxt < len(ts)
    nxt_deadline[ok_next] = ts[nxt[ok_next]]
    nxt_deadline[~ok_next] = ts[sc[~ok_next]] + period_us
    late_end = te[sc] > nxt_deadline + res_us
    near_end = (np.abs(te[sc] - nxt_deadline) <= res_us) & ~late_end
    res.update(clock_resolution_us=res_us, near_deadline=int(near.sum() + near_end.sum()))
    res.update(misses=int(miss.sum()), t_end_late=int(late_end.sum()),
               done_max_us=float(lat.max()) if n else None, done_p99_us=pct(lat, 99), done_p999_us=pct(lat, 99.9),
               start_max_us=float(st.max()) if n else None, start_p99_us=pct(st, 99), start_p999_us=pct(st, 99.9),
               end_margin_min_us=float(np.min(nxt_deadline - te[sc])) if n else None)
    cl = clusters(step[sc][miss].tolist(), cluster_gap)
    res['miss_clusters'] = len(cl)
    res['miss_cluster_list'] = [dict(first_step=c[0], last_step=c[1], misses=c[2]) for c in cl[:50]]
    res['cluster_spacing_steps'] = [cl[i + 1][0] - cl[i][1] for i in range(len(cl) - 1)][:50]
    if data_loss:
        res['status'] = 'fail_data_loss'
    elif res['misses'] or res['t_end_late'] or res['t_sched_step_bad']:
        res['status'] = 'fail'
    elif window_short or (res['scored_s'] < min_scored_s if score_s is None     # window: compare whole steps
                          else n < int(math.ceil(round(min_scored_s * 1e6 / period_us, 6)))):
        res['status'] = 'too_short'
    elif res['near_deadline']:
        res['status'] = 'inconclusive'
    else:
        res['status'] = 'pass'
    if res['t_sched_step_bad']:
        res['notes'].append('t_sched không tăng đúng 1 chu kỳ: lịch bị đặt lại hoặc nhảy giữa lượt')
    if res['miss_col_mismatch']:
        res['notes'].append('cột miss khác giá trị tính lại từ thời điểm')
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Chấm T2 (S06 v3.4)')
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--min-scored-s', type=float, default=MIN_SCORED_S)
    # Lượt cấu hình S02 của T2 (Z9; THESIS 29/11 3899e4853, bản khóa v3.7): chuỗi bài khối 1 S02 P2-HIL lặp, mỗi bài
    # một steps.csv (bỏ 10 s đầu từng bài, bộ đếm bước/tràn xét trong từng bài); chấm với --min-scored-s 0 và tổng
    # thời lượng chấm của các bài được chấm ≥ --min-total-s (600). Thiếu → mã 3 khong_du_dieu_kien. Claude CODE_S06.
    ap.add_argument('--min-total-s', type=float, default=None)
    # S6K-03 (v3.7 K21): fixed scoring window, the first ceil(S / 1 ms) steps after the 10 s discarded
    ap.add_argument('--score-s', type=float, default=None)
    ap.add_argument('--cluster-gap-steps', type=int, default=CLUSTER_GAP_STEPS)
    ap.add_argument('--out', default=None)
    # S6K5-11 (Sol vòng 5 S06): the scored steps of a s06_load run must lie inside the ESP32 run (#run_start ..
    # #run_end of s06_logger, put on the Pi clock by the marker clock of the same run); one steps.csv only
    ap.add_argument('--esp32-events', default=None, help='esp32_events.txt của chính lượt (S6K5-11)')
    ap.add_argument('--clock-json', default=None, help='clock.json của s06_clock_sync.py cho chính lượt (S6K5-11)')
    a = ap.parse_args(argv)
    try:
        esp_win = None
        if (a.esp32_events is None) != (a.clock_json is None):
            raise ValueError('--esp32-events và --clock-json đi cùng nhau')
        if a.clock_json:
            if len(a.csv) != 1:
                raise ValueError('--clock-json chỉ cho một steps.csv (một lượt s06_load)')
            a.clock_affine = None
            err = stm.apply_clock_json(a, None, a.esp32_events)
            if err:
                raise ValueError(err)
            mk = stm.run_marks(a.esp32_events)
            stm.require_run(mk)
            off, rate = a.clock_affine
            esp_win = [off + rate * float(mk[k]['kv']['timestamp_us']) for k in ('run_start', 'run_end')]
        if a.min_total_s is not None:
            # [S6G-15] one file per run: the same file twice is a command error (CB1)
            seen = {}
            for p in a.csv:
                for key in (('path', os.path.normcase(os.path.realpath(p))), ('sha256', file_sha256(p))):
                    if key in seen:
                        raise ValueError(f'{p}: cùng {key[0]} với {seen[key]} (một bài tính hai lần)')
                    seen[key] = p
        if a.score_s is not None and not (math.isfinite(a.score_s) and a.score_s > 0):
            raise ValueError(f'--score-s {a.score_s} phải là số dương')
        runs = [check_run(p, a.min_scored_s, a.cluster_gap_steps, score_s=a.score_s) for p in a.csv]
        if a.min_total_s is not None:
            logs = {}
            for r in runs:
                r['s02_identity'] = s02_identity(r.get('run_argv'))
                for v in _opt(r.get('run_argv') or [], '--step-log'):
                    if v in logs:
                        raise ValueError(f"{r['file']}: --step-log {v} giống {logs[v]} (một bài tính hai lần)")
                    logs[v] = r['file']
    except stm.RunProblem as ex:
        return stm.report_run_problem(ex)
    except (OSError, ValueError, KeyError) as ex:
        print(f'lỗi đầu vào: {ex}', file=sys.stderr)
        return 2
    esp_cover = None
    if esp_win is not None:
        sp = runs[0].get('scored_span_us')
        esp_cover = dict(esp32_run_pi_us=esp_win, scored_span_us=sp,
                         ok=bool(sp and esp_win[0] <= sp[0] and sp[1] <= esp_win[1]))
        if not esp_cover['ok']:
            runs[0]['notes'].append('đoạn chấm không nằm trọn trong lượt ESP32 (#run_start..#run_end đã căn theo '
                                    'chân đánh dấu): không đủ điều kiện (S6K5-11)')
    counted = [r for r in runs if r['status'] in ('pass', 'fail', 'inconclusive')
               and (a.min_total_s is None or not r['s02_identity'])]
    n_sc = sum(r['steps_scored'] for r in counted)
    s_sc = sum(r['scored_s'] for r in counted)
    n_miss = sum(r['misses'] for r in runs if r['status'] in ('pass', 'fail', 'inconclusive'))
    # [S6G-15] the total in whole steps, not a float sum of seconds
    need_steps = None if a.min_total_s is None else int(math.ceil(round(a.min_total_s * 1e6 / PERIOD_US, 6)))
    not_s02 = [] if a.min_total_s is None else [r['file'] for r in runs if r['s02_identity']]
    # S14: the rule of three is an upper bound only when NO miss was seen; with misses report the rate
    total = dict(runs=len(runs), steps_scored=n_sc, misses=n_miss,
                 miss_rate_observed=(n_miss / n_sc) if n_sc else None,
                 rule_of_three_upper_95=(3.0 / n_sc) if (n_sc and n_miss == 0) else None,
                 status={s: sum(1 for r in runs if r['status'] == s)
                         for s in ('pass', 'fail', 'fail_data_loss', 'too_short', 'inconclusive')},
                 scored_s=s_sc, min_total_s=a.min_total_s, total_steps_scored=n_sc, min_total_steps=need_steps,
                 not_s02_runs=not_s02,
                 total_too_short=a.min_total_s is not None and n_sc < need_steps,
                 esp32_cover=esp_cover)
    if total['total_too_short']:
        print(f"Tổng chấm {n_sc} bước < {need_steps} bước (--min-total-s {a.min_total_s:g} s)")
    for r in runs:
        for x in r.get('s02_identity') or []:
            print(f"{r['file']}: không đúng bài S02 của T2: {x}")
    for r in runs:
        print(f"{r['file']}: {r['status']}  chấm {r['steps_scored']} bước ({r['scored_s']:.1f} s), "
              f"lỡ hạn {r['misses']} ({r['miss_clusters']} cụm), t_end muộn {r['t_end_late']}, "
              f"t_done−t_sched max {r['done_max_us']} p99 {r['done_p99_us']} p99.9 {r['done_p999_us']} µs, "
              f"trễ bắt đầu max {r['start_max_us']} µs, tràn {r['overflow']}, mất {r['lost_or_torn']}, "
              f"hở step {r['step_gaps']}" + ''.join(f"\n  ! {x}" for x in r['notes']))
    if total['rule_of_three_upper_95'] is not None:
        print(f"Tổng: {total['status']}; 0 lần lỡ hạn trên {n_sc} bước: cận trên 95 % tỉ lệ lỡ hạn (quy tắc ba, "
              f"chỉ dấu) {total['rule_of_three_upper_95']}")
    else:
        print(f"Tổng: {total['status']}; {n_miss} lần lỡ hạn trên {n_sc} bước (tỉ lệ quan sát "
              f"{total['miss_rate_observed']}); quy tắc ba không áp dụng khi đã có lần lỡ")
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            json.dump(dict(total=total, runs=runs), f, indent=1, ensure_ascii=False)
    st = total['status']
    if st['fail'] or st['fail_data_loss']:
        print('#ket_qua,ma=1')
        return 1
    cover_bad = esp_cover is not None and not esp_cover['ok']
    if st['too_short'] or st['inconclusive'] or total['total_too_short'] or not_s02 or cover_bad:
        print('#ket_qua,ma=3,ly_do=' + ('khong_du_dieu_kien' if (st['too_short'] or total['total_too_short']
                                                                 or not_s02 or cover_bad) else 'chua_ket_luan'))
        return 3
    print('#ket_qua,ma=0')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
