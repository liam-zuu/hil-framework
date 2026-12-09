"""Plan and score S07 v4 P1 offline. All event and condition times are milliseconds
from RUN on the firmware clock. The edge detail also retains the original timestamp
and firmware tick. c7_t_* alone use the retrospective C7 nominal clock in seconds.

AGV f8bd538, src/imu/imu.h:10 and src/controller/imu_fusion.h:45-54:
t_age = 5/2 * 50 ms, n_back = 3, r_th = 4 * sqrt(0**2 + .0196**2),
t_slip = 200 ms. imu_fusion.c:133-170,223,239-240: reclassify only on a new
gyro report; hysteresis (half threshold), hold and reset on the firmware clock.
src/controller/wheel_slip.h:40-41 and wheel_slip.c:51-85: 20-tick window,
act_min = 84 counts, t_hold = 200 ms. src/main.c:290-330 logs the inputs,
625-640 refuses setting gain while motors run. fwsim/fw_sim.c:109-118 stamps
and increments gyro_n on delivery. fault_run.py:189-194,243-254 records even
dropped reports; use the last delivered report by tick (omit mask M_LOSS).

The plan is the denominator. Supply multiple --session directories for separate
boots, controllers and retries. HIL prints individual run arguments and a complete
session command per controller. hil_bench_session --boot resets once per session.
Exit 0 = complete cells (including disagreements), 2 = input error, 3 = short
cells. Legacy is a descriptive one-repeat C7 experiment with built-in gains.
If RS-4 reaches its O1 bracket cap, repeat the fit without that cap, including the PWM
checks. A successful fit supplies the error band. Other refusals keep the tick replay and mark window
coverage undetermined unless separate evidence proves a short log or a measurement failure.
"""
import argparse
import csv
import itertools
import json
import re
import shlex
import sys
from collections import defaultdict
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path
from zipfile import BadZipFile

import numpy as np

import fault_c7_table as c7
import fault_schedule
import gain_line_check
import hil_edge_map
import rq3_log
from imu_model import firmware_view
from s05_final_table import run_gain_problem


CASES = ('base', 'enc_FL', 'imu_loss', 'imu_delay100', 'gyro_s005', 'gyro_s03')
CONTROLLERS = ('PID', 'LADRC')
CAMPAIGN_ENVS = dict(PID='esp32-s3-devkitc-1', LADRC='ladrc')
# FAULT_C7/2026-11-14_run01/meta.yaml, config.cases (canonical LF digests).
C7_SCHEDULE_SHA = {
    'enc_FL.csv': '9176a69b25a4cdadbb2249ae189fb39f8f806ccc6b8cc62297850dd2e150ec1b',
    'imu_loss.csv': 'd5f0f4cac741d9a102aa9e68c94848c2398e2d9542215abb07ac8f19b8597fd3',
    'imu_delay100.csv': 'aaca2ebdea76e23470124a84c669f13f33f94a455de69a833f47cbd85be77f0c',
    'gyro_s005.csv': '669799f667a1a45a36bfec11f2678ae8f3a06ec43fe7669929485feab2150f4e',
    'gyro_s03.csv': 'c0675fcc28206d7c1f6949f9b0c471fa966f4b42b7bf8559feece8d3b26b0fc0',
}
MECHANISMS = ('src', 'slip', 'ws')
FLAGS = dict(src='wz_src', slip='slip_flag', ws='ws_flag')
AGE_MS, HOLD_MS, R_TH = 125, 200, 0.0784
WIN_TICKS, ACT_MIN = 20, 84
MATCH, MISMATCH, UNKNOWN, UNAVAILABLE = 'khớp', 'không khớp', 'chưa xác định', 'không kiểm được'
YES, LATE, AFTER, NO, INCONCLUSIVE = 'có phát hiện', 'phát hiện muộn', 'sau bơm', 'không phát hiện', 'chưa kết luận'
ARRIVED, ABSENT, AMBIGUOUS = 'tới', 'không tới', 'không phân biệt được'
SCHEDULE_CONTENT = dict(enc_FL=('enc_loss', 'FL', {}), imu_loss=('imu_loss', 'imu', {}),
                        imu_delay100=('imu_delay', 'imu', {'d_ms': 100}),
                        gyro_s005=('gyro_scale', 'gz', {'s': .05}), gyro_s03=('gyro_scale', 'gz', {'s': .3}))
SEED = 'j = 0..4; plant, IMU noise and encoder ripple share seed j for baseline and all five cases'


def read_csv(path):
    with Path(path).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def write_csv(path, rows, fields=()):
    keys = dict.fromkeys(itertools.chain(fields, *(r.keys() for r in rows)))
    with path.open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: json.dumps(v, ensure_ascii=False, allow_nan=False) if isinstance(v, (dict, list)) else v
                        for k, v in r.items()})


def schedule_info(path, case):
    s = fault_schedule.load(str(path.resolve()), 8000, 'plant')
    if path.name != case + '.csv' or s.sha256 != C7_SCHEDULE_SHA.get(path.name):
        raise ValueError(f'{path}: tên hoặc SHA-256 khác lịch gốc FAULT_C7/run01 ({case})')
    rows = fault_schedule.rows_as_json(s.rows)
    expected = SCHEDULE_CONTENT[case]
    if len(rows) != 1 or (rows[0]['fault'], rows[0]['target'], rows[0]['params']) != expected or (
            rows[0]['start_ms'], rows[0]['end_ms']) != (3000, 5000):
        raise ValueError(f'{path}: nội dung lịch khác ca {case}')
    return dict(schedule_file=str(path.resolve()), schedule_sha256=s.sha256)


def gain_sets(freeze):
    rows = read_csv(freeze)
    by_name = {r['campaign']: r for r in rows}
    if len(by_name) != len(rows):
        raise ValueError(f'{freeze}: trùng campaign')
    prefix = 'B' if all('B-' + c in by_name for c in CONTROLLERS) else 'A'
    result = {}
    for ctrl in CONTROLLERS:
        label = f'{prefix}-{ctrl}'
        r = by_name[label]
        if r['gain_set_id'].split('/')[0] != label:
            raise ValueError(f"{label}: gain_set_id {r['gain_set_id']}")
        path = Path(r['gain_file'])
        if not path.is_absolute():
            path = next((p / path for p in freeze.resolve().parents if (p / path).is_file()), path)
        path, _, sha = rq3_log.read_gain(str(path), ctrl, expected_sha=r['gain_sha256'])
        result[ctrl] = dict(gain_set_id=r['gain_set_id'], gain_file=str(Path(path).resolve()), gain_sha256=sha)
    return result


def planned_rows(m):
    rows = []
    for ctrl, j, case in itertools.product(CONTROLLERS, range(5), CASES):
        gain = m['gains'][ctrl]
        label = gain['gain_set_id'].split('/')[0]
        key = f"P1-{m['platform']}-CD-{label}-A-W1-{case}-{j}"
        rows.append(dict(order=len(rows) + 1, id=key, platform=m['platform'], controller=ctrl, **gain,
                         case=case, j=j, seed=j, **m['schedules'][case]))
    return rows


def git_sha(value):
    if not re.fullmatch('[0-9a-fA-F]{7,40}', value):
        raise ValueError(f'SHA Git không hợp lệ: {value!r}')
    return value.lower()


def check_campaign(m):
    for ctrl, env in CAMPAIGN_ENVS.items():
        fw = m['esp32'][ctrl]
        if not git_sha(fw['sha']).startswith('f8bd538') or fw['env'] != env or fw['dirty'] != 0:
            raise ValueError(f'{ctrl}: cần ESP32 f8bd538, env {env}, dirty=0')
    if m['h7_dirty'] != 0:
        raise ValueError('manifest cần H7 dirty=0')


def hil_commands(a, m, rows):
    import hil_bench_session as bench
    lines = []
    for ctrl in CONTROLLERS:
        gain = m['gains'][ctrl]
        label = gain['gain_set_id']
        source = f"S05_freeze.csv campaign={label.split('/')[0]} gain_set_id={label} sha256={gain['gain_sha256']}"
        options = ['--boot', '--esp-port', 'none', '--esp32-ip', '192.168.1.181',
                   '--expect-esp32', m['esp32'][ctrl]['sha'], '--expect-h7', m['h7_sha'],
                   '--gain-query', '--gain-file', gain['gain_file'], '--gain-nguon-tay', source, '--pi-dir', a.pi_dir]
        runs = []
        for r in (row for row in rows if row['controller'] == ctrl):
            name = r['id']
            fault = '' if r['case'] == 'base' else f" --faults {a.pi_schedules}/{r['case']}.csv"
            run = (f"{name}=--test A-W1 --seed {r['seed']} --imu-noise 20 --ground traction --mu 0.436 --swa arm"
                   f"{fault} --step-log {a.pi_dir}/{name}_steps.csv")
            runs.append(run)
            lines.append(shlex.join([*options, '--run', run]))
        checked = bench.plan_runs(runs)
        gains = bench.plan_run_gains([], checked, gain_query=True)
        bench.plan_gain_sources(argparse.Namespace(gain_file=gain['gain_file'], gain_nguon_tay=source), checked, gains)
        cmd = ['python', 'tools/hil_bench_session.py', '--out', str(a.out / ctrl), *options]
        for run in runs:
            cmd.extend(['--run', run])
        lines.append(shlex.join(cmd))
    return lines


def plan(a):
    m = dict(platform=a.platform, esp32={c: dict(sha=git_sha(a.esp32_sha), dirty=0, env=env)
                                         for c, env in zip(CONTROLLERS, (a.env_pid, a.env_ladrc))},
             h7_sha=git_sha(a.h7_sha), h7_dirty=0, pi_sha=git_sha(a.pi_sha), mu=.436, seed_convention=SEED,
             gains=gain_sets(a.freeze), schedules={'base': dict(schedule_file='', schedule_sha256='')})
    check_campaign(m)
    for case in CASES[1:]:
        m['schedules'][case] = schedule_info(a.schedules / f'{case}.csv', case)
    rows = planned_rows(m)
    commands = hil_commands(a, m, rows) if a.platform == 'HIL' else []
    a.out.mkdir(parents=True, exist_ok=True)
    write_csv(a.out / 'p1_plan.csv', rows)
    write_json(a.out / 'p1_manifest.json', m)
    for line in commands:
        print(line)
    return 0


def transitions(values, previous):
    return np.flatnonzero(values & ~np.r_[previous, values[:-1]]).tolist()


# f8bd538 logger.c:210-253: r %.4f, age %.1f, ws_res %.0f, ws_th %.1f.
# fwsim.write_run writes all four with %.6g. wheel_slip.c computes ws_res
# from signed integer counts using only addition/subtraction: %.0f is exact.
def half_unit(value, decimals, fws):
    if fws:
        return .5 * 10. ** (np.floor(np.log10(abs(value))) - 5) if value else 0.
    return .5 * 10. ** -decimals


def possible_classes(residual, threshold, error, th_error):
    low, high = max(0., residual - error), residual + error
    tlo, thi = threshold - th_error, threshold + th_error
    classes = []
    if high >= tlo:
        classes.append('above')
    if low <= thi and high >= tlo / 2:
        classes.append('band')
    if low <= thi / 2:
        classes.append('below')
    return classes


def hold_step(cls, above, below, flag, now):
    rise = False
    if cls == 'above':
        below = None
        if above is None:
            above = now
        if not flag and now - above >= HOLD_MS * 1000:
            flag = rise = True
    elif cls == 'invalid':
        above = None
        if flag:
            below = now if below is None else below
            if now - below >= HOLD_MS * 1000:
                flag, below = False, None
        else:
            below = None
        cls = 'none'
    elif cls == 'below':
        above = None
        below = now if below is None else below
        if flag and now - below >= HOLD_MS * 1000:
            flag = False
    elif cls == 'band':
        above = below = None
    # CLS_NONE when evaluable with no new report preserves both timers.
    return (cls, above, below, flag), rise


def flag_replay(d, mechanism, pre, fws=False):
    slip = mechanism == 'slip'
    key = 'slip_eval' if slip else 'ws_eval'
    residual_key = 'r' if slip else 'ws_res'
    times = d['us']
    first = int(times[0])
    flag = bool(pre.get(FLAGS[mechanism], d[FLAGS[mechanism]][0]))
    updates = np.diff(d['gyro_n'], prepend=pre.get('gyro_n', 0)) != 0 if slip else np.ones(len(times), bool)
    states = {('none', None, None, flag)}
    prev_th = R_TH if slip else pre.get('ws_th', 0)
    prev_res = abs(pre.get(residual_key, 0))
    prev_classes = possible_classes(prev_res, prev_th, half_unit(prev_res, 4, fws) if slip else 0.,
                                    0. if slip else half_unit(prev_th, 1, fws))
    open_hold = key not in pre or (pre[key] and 'above' in prev_classes)
    sparse = pre.get('motor_on') == 0 and d['tick'][0] - pre.get('tick', d['tick'][0]) > 1
    if (open_hold or sparse) and not pre.get('boot_reset'):
        # Enumerate distinct possible first rise ticks for a hold already in
        # progress. A start between two such times has the same replay edges.
        earliest = first - HOLD_MS * 1000
        if not open_hold:
            earliest = max(earliest, pre.get('timestamp_us', pre.get('us', earliest)) + 1)
        possible = {earliest, first - 1}
        for t in times[times - first < HOLD_MS * 1000]:
            onset = int(t) - HOLD_MS * 1000
            if onset >= earliest:
                possible.add(onset)
        states.update(('above', onset, None, flag) for onset in possible if onset < first)
    predicted, starts, uncertain = {}, {}, set()
    for i, time in enumerate(times):
        now = int(time)
        classes = None
        if not d[key][i]:
            classes = ('invalid',)
        elif updates[i]:
            res = abs(d[residual_key][i])
            th = R_TH if slip else d['ws_th'][i]
            classes = possible_classes(res, th, half_unit(res, 4, fws) if slip or fws else 0.,
                                       0. if slip else half_unit(th, 1, fws))
        next_states, outcomes, origins = set(), set(), set()
        observed_rise = bool(d[FLAGS[mechanism]][i]) and not (
            d[FLAGS[mechanism]][i-1] if i else flag)
        possible_prefix_rise = False
        for cls, above, below, enabled in states:
            for choice in classes or (cls,):
                state, rise = hold_step(choice, above, below, enabled, now)
                if rise and state[1] < first:
                    # Its unobserved start is compatible only with a rise in
                    # this row. Do not let that hypothetical flag persist.
                    if not observed_rise:
                        continue
                    possible_prefix_rise = True
                outcomes.add(rise)
                if state[0] == 'above':
                    origins.add(state[1])
                next_states.add(state)
        states = next_states
        if len(origins) == 1:
            onset = next(iter(origins))
            if onset >= first:
                starts[i] = float(onset)
        if possible_prefix_rise:
            uncertain.add(i)
            states = {s for s in states if s[3]}
        elif outcomes == {True} and i in starts:
            predicted[i] = starts[i]
        elif True in outcomes:
            uncertain.add(i)
    return predicted, starts, uncertain


def source_replay(d, pre, fws=False):
    predicted, starts, uncertain = {}, {}, set()
    imu = bool(pre.get('wz_src', d['wz_src'][0]))
    for i, (age, valid) in enumerate(zip(d['age_g_ms'], d['g_valid'])):
        if not valid:
            error = half_unit(age, 1, fws)
            if age + error >= AGE_MS:
                starts[i] = float(d['us'][i] - age * 1000)
                if age - error <= AGE_MS:
                    if imu or (i and d['wz_src'][i-1]):
                        uncertain.add(i)
                elif imu:
                    predicted[i] = starts[i]
            imu = False
        elif d['wz_src'][i]:
            # Recovery is an observation. Only the subsequent age-out is scored.
            imu = True
    return predicted, starts, uncertain


def paired_edges(predicted, observed, tick, lost):
    """Exact matches first. A one-tick displacement needs a local missing data row."""
    matches = {i: i for i in observed if i in predicted}
    missing = set(predicted) - set(matches)
    for i in observed:
        if i in matches:
            continue
        for j in sorted(missing):
            lo, hi = sorted((i, j))
            if abs(tick[i] - tick[j]) == 1 and hi - lo == 1 and lost[lo:hi + 2].any():
                matches[i] = j
                missing.remove(j)
                break
    return matches, sorted(missing), [i for i in observed if i not in matches]


def in_window(t, lo, hi, u):
    if t + u < lo or t - u >= hi:
        return False
    if t - u >= lo and t + u < hi:
        return True
    return None


WINDOW = (2000, 3000, 5000, 5300, 6000)


def log_coverage(ms, left, right, u, tick_period_us):
    if tick_period_us:
        right = (np.ceil(right * 1000 / tick_period_us) - 1) * tick_period_us / 1000
    # Both endpoints move by the same clock offset.
    if ms[0] + u <= left and ms[-1] - u >= right:
        return True
    if max(-u, right - ms[-1]) > min(u, left - ms[0]):
        return False
    return None


def event_range(ms, first, last, u):
    return [float(ms[first] - u), float(ms[last] + u)] if np.isfinite(ms[last]) else None


def detect_interval(interval, onset, u, window):
    if interval is None:
        return INCONCLUSIVE
    lo, hi = interval
    _, begin, end, tail, _ = window
    if hi < begin or lo >= tail:
        return NO
    if lo < begin or hi >= tail or lo < end <= hi:
        return INCONCLUSIVE
    if hi < end:
        return YES
    if onset is None:
        return INCONCLUSIVE
    if in_window(onset, begin, end, u) is True:
        return LATE
    return AFTER if onset - u >= end else INCONCLUSIVE


def hidden_rises(d, mech, on, gaps):
    key = {'src': 'src_switch_count', 'slip': 'slip_on_count', 'ws': 'ws_on_count'}[mech]
    result = {}
    if key in d:
        for i in np.flatnonzero(gaps):
            delta = int(d[key][i]) - int(d[key][i - 1])
            visible = int(on[i]) - int(on[i - 1])
            # src_switch_count includes BOTH directions. Flags count only rises.
            rises = (delta + visible) // 2 if mech == 'src' else delta
            hidden = rises - max(0, visible)
            if hidden > 0:
                result[i] = hidden
    return result


def evaluate(d, origin_us, pre=None, uncertainty_ms=0, window=WINDOW, tick_period_us=None):
    """Replay from first active firmware row through the last row, without window resets."""
    pre = pre or {}
    us, ticks = d['us'], d['tick']
    if not len(us) or np.any(np.diff(us) <= 0):
        raise ValueError('đồng hồ log rỗng hoặc không tăng')
    flags = ('wz_src', 'g_valid', 'slip_eval', 'slip_flag', 'ws_flag', 'ws_eval', 'motor_on', 'run_active')
    for k in ('us', 'tick', 'age_g_ms', 'gyro_n', 'r', 'ws_res', 'ws_th', *flags):
        if k in d and not np.isfinite(d[k]).all():
            raise ValueError(f'log: {k} có giá trị không hữu hạn')
    for k in flags:
        if k in d and not np.isin(d[k], (0, 1)).all():
            raise ValueError(f'log: {k} khác 0/1')
    ms = (us - origin_us) / 1000 if origin_us is not None else np.full(len(us), np.nan)
    left, begin, end, tail, right = window
    watch = (ms >= begin) & (ms < tail)
    initial = (ms - uncertainty_ms >= left) & (ms + uncertainty_ms < begin)
    possible_initial = (ms + uncertainty_ms >= left) & (ms - uncertainty_ms < begin)
    delta = np.diff(us[watch])
    dt = float(delta.max()) / 1000 if len(delta) else None
    covered = log_coverage(ms, left, right, uncertainty_ms, tick_period_us)
    if origin_us is None:
        covered = False if us[-1] - us[0] < (right - left) * 1000 else None
    out = dict(covered=covered, delta_tick_ms=dt, delta_tick_window_ms=[begin, tail], initial_state=UNAVAILABLE,
               clock_origin_us=origin_us, clock_error_ms=uncertainty_ms if origin_us is not None else None)
    if possible_initial.any():
        wanted = {'wz_src': 1, 'g_valid': 1, 'slip_flag': 0, 'ws_flag': 0}
        different = [k for k, v in wanted.items() if k in d and np.any(d[k][initial] != v)]
        possible = {k: [event_range(ms, i, i, uncertainty_ms)
                        for i in np.flatnonzero(possible_initial & ~initial & (d[k] != v))]
                    for k, v in wanted.items() if k in d}
        out['initial_boundary_ranges_ms'] = {k: bands for k, bands in possible.items() if bands}
        out['initial_different_fields'] = different
        if different:
            out['initial_state'] = 'trạng thái đầu khác'
        elif any(possible.values()) or not initial.any():
            out['initial_state'] = INCONCLUSIVE
        elif wanted.keys() <= d.keys():
            out['initial_state'] = 'đúng dự kiến'
    gaps = np.diff(ticks, prepend=ticks[0]) > 1
    holes = np.diff(ticks, prepend=ticks[0]) > 2
    lost = gaps.copy()
    if 'motor_on' in d:
        lost &= (d['motor_on'] == 1) & (np.r_[0, d['motor_on'][:-1]] == 1)
    for mech in MECHANISMS:
        flag = FLAGS[mech]
        limit = (AGE_MS if mech == 'src' else HOLD_MS) + dt if dt is not None else None
        res = dict(rule=UNAVAILABLE, detection=UNAVAILABLE, tc_ms=None, event_ms=None, L_ms=None, L_max_ms=limit,
                   bound=None, events=[], recovery_ms=[], missing_ticks=[], unexpected_ticks=[], unknown_ticks=[],
                   n_on=None)
        if flag in d:
            on = d[flag] == (0 if mech == 'src' else 1)
            previous = pre.get(flag, d[flag][0]) == (0 if mech == 'src' else 1)
            rises = transitions(on, previous)
            falls = transitions(~on, not previous)
            hidden = hidden_rises(d, mech, on, gaps)
            res['n_on'] = len(rises) + sum(hidden.values())
            res['off_ticks'] = [int(ticks[i]) for i in falls]
            res['off_timestamps_us'] = [int(us[i]) for i in falls]
            res['recovery'] = []
            for i in falls:
                band = event_range(ms, i - int(gaps[i]), i, uncertainty_ms)
                if band is None or (band[1] >= end and band[0] < right):
                    definite = band is not None and band[0] >= end and band[1] < right
                    res['recovery'].append(dict(tick=int(ticks[i]), event_range_ms=band,
                                                status='phục hồi' if definite else INCONCLUSIVE))
                    if definite and not gaps[i]:
                        res['recovery_ms'].append(float(ms[i]))
            needs = {'src': ('age_g_ms', 'g_valid'), 'slip': ('r', 'gyro_n', 'slip_eval'),
                     'ws': ('ws_res', 'ws_th', 'ws_eval')}[mech]
            starts, matched, unknown, guessed = {}, {}, set(), set()
            if all(k in d for k in needs):
                fws = tick_period_us is not None
                pred, starts, unknown = source_replay(d, pre, fws) if mech == 'src' else flag_replay(d, mech, pre, fws)
                # S7C1-R2-1: an edge right after a hole of two or more missing
                # rows may have happened inside it. A flag replay carries its
                # hold timers and flag across the hole by guess, so every flag
                # edge from the first hole on is unknown. The source rule reads
                # the logged gyro age of each row. One missing row stays the
                # one-tick displacement case of paired_edges.
                first_hole = us[holes][0] if holes.any() and mech != 'src' else None

                def in_hole(i):
                    return bool(holes[i]) or (first_hole is not None and us[i] >= first_hole)
                for i in [i for i in pred if in_hole(i)]:
                    del pred[i]
                    unknown.add(i)
                # S7C1-R3-3: such an edge has no start t_c either (it was
                # replayed across the hole): no latency, no detection by t_c.
                guessed = {i for i in rises if in_hole(i)}
                unknown.update(guessed)
                scored = [i for i in rises if i not in unknown and (mech != 'src' or i in starts)]
                matched, missing, extra = paired_edges(pred, scored, ticks, lost)
                res.update(missing_ticks=[int(ticks[i]) for i in missing], unexpected_ticks=[int(ticks[i]) for i in extra],
                           unknown_ticks=[int(ticks[i]) for i in rises if i in unknown])
                res['possible_rise_ticks'] = [int(ticks[i]) for i in sorted(unknown)]
                res['rule'] = MISMATCH if missing or extra else UNKNOWN if unknown or hidden else MATCH
                res['predicted'] = [dict(tick=int(ticks[i]), timestamp_us=int(us[i]), tc_us=tc) for i, tc in pred.items()]
            for i in rises:
                tc = None if i in guessed else starts.get(matched.get(i, i))
                latency = (float(us[i]) - tc) / 1000 if tc is not None else None
                start = (tc - origin_us) / 1000 if tc is not None and origin_us is not None else None
                t = float(ms[i]) if origin_us is not None else None
                band = event_range(ms, i - int(gaps[i]), i, uncertainty_ms)
                det = detect_interval(band, start, uncertainty_ms, window)
                bound = None
                if latency is not None and limit is not None:
                    if uncertainty_ms and abs(latency - limit) <= uncertainty_ms:
                        bound = INCONCLUSIVE
                    else:
                        bound = 'trong cận' if latency <= limit else 'vượt cận'
                res['events'].append(dict(tick=int(ticks[i]), timestamp_us=int(us[i]), tc_us=tc,
                                          event_range_ms=band, tc_range_ms=None if start is None else
                                          [start - uncertainty_ms, start + uncertainty_ms],
                                          event_ms=t, tc_ms=start, L_ms=latency, bound=bound, detection=det))
            for i, count in hidden.items():
                band = event_range(ms, i - 1, i, uncertainty_ms)
                # With both endpoint states known, each additional rise in
                # the gap also implies one additional fall, in either order.
                if band and band[1] >= end and band[0] < right:
                    definite = end <= band[0] and band[1] < right
                    res['recovery'].append(dict(tick=None, count=count, event_range_ms=band,
                                                status='phục hồi' if definite else INCONCLUSIVE))
                if band and band[1] >= left and band[0] < begin:
                    if left <= band[0] and band[1] < begin:
                        out['initial_state'] = 'trạng thái đầu khác'
                        fields = out.setdefault('initial_different_fields', [])
                        if flag not in fields:
                            fields.append(flag)
                    else:
                        out.setdefault('initial_boundary_ranges_ms', {}).setdefault(flag, []).append(band)
                        if out['initial_state'] != 'trạng thái đầu khác':
                            out['initial_state'] = INCONCLUSIVE
                res['events'].append(dict(tick=None, timestamp_us=None, tc_us=None, event_ms=None, tc_ms=None,
                                          event_range_ms=band, tc_range_ms=None, count=count,
                                          L_ms=None, bound=None, detection=detect_interval(band, None, uncertainty_ms, window)))
            res['events'].sort(key=lambda e: (e['event_range_ms'] or [0])[0])
            priority = (YES, LATE, INCONCLUSIVE, AFTER)
            selected = next((e for label in priority for e in res['events'] if e['detection'] == label), None)
            res['detection'] = NO if origin_us is not None else INCONCLUSIVE
            if selected:
                res.update({k: selected[k] for k in ('detection', 'tc_ms', 'event_ms', 'L_ms', 'bound')})
            elif origin_us is not None and res['missing_ticks']:
                tc = next((e['tc_us'] for e in res['predicted'] if e['tick'] in res['missing_ticks']
                           and begin <= (e['timestamp_us'] - origin_us) / 1000 < tail), None)
                if tc is not None:
                    res['tc_ms'] = (tc - origin_us) / 1000
        out.update({f'{mech}_{k}': v for k, v in res.items()})
    return out


def c7_edges(log, nominal):
    """First on/off on the old table's clock and with its already-on convention."""
    result = {}
    for flag, a, b in (('wz_src', 'src_enc', 'src_imu'), ('slip_flag', 'slip_on', 'slip_off'),
                        ('ws_flag', 'ws_on', 'ws_off')):
        values = log.get(flag)
        pair = (None, None) if values is None else c7.edges(nominal, 1 - values if flag == 'wz_src' else values, 3.)
        result['c7_t_' + a], result['c7_t_' + b] = pair
    return result


def sha_matches(actual, expected):
    actual = str(actual or '').lower()
    return bool(re.fullmatch('[0-9a-f]{7,40}', actual) and
                (actual.startswith(expected) or expected.startswith(actual)))


def check_values(problems, source, got, expected):
    for k, v in expected.items():
        if got.get(k) != v:
            problems.append(f'{source}.{k}={got.get(k)!r}, cần {v!r}')


def check_schedule(problems, r, evidence, legacy):
    rows = evidence.get('rows') or []
    case = r['case']
    if case == 'base':
        if rows or evidence.get('sha256'):
            problems.append('lượt nền có lịch lỗi')
        return
    want = SCHEDULE_CONTENT[case]
    if len(rows) != 1 or (rows[0]['fault'], rows[0]['target'], rows[0]['params']) != want or (
            rows[0]['start_ms'], rows[0]['end_ms']) != (3000, 5000):
        problems.append('lịch ghi trong lượt khác ca')
    if not legacy and r['schedule_sha256'] != evidence.get('sha256'):
        problems.append('SHA-256 lịch khác kế hoạch')
    if evidence.get('complete') is not True:
        problems.append('lịch lỗi chưa hoàn thành')


def required_files(*paths):
    for path in paths:
        if not path.is_file():
            raise FileNotFoundError(f'thiếu file {path}')


def encoder_arrival(d, counts, in_fault):
    """Count differences over the firmware's own 20 ticks, entirely inside injection."""
    by_tick = {}
    still = []
    for i, tick in enumerate(d['tick']):
        j = by_tick.get(tick - WIN_TICKS)
        by_tick[tick] = i
        if j is None or i - j != WIN_TICKS or not in_fault[j] or not in_fault[i]:
            continue
        block = counts[j:i + 1]
        if np.any(block == hil_edge_map.LOG_CNT_INVALID):
            continue
        if np.all(np.abs(counts[i, 1:] - counts[j, 1:]) >= ACT_MIN):
            still.append(bool(np.all(block[:, 0] == block[0, 0])))
    if not still or (any(still) and not all(still)):
        return AMBIGUOUS
    return ARRIVED if all(still) else ABSENT


def sequence_result(pairs):
    """Compare whole report sequences. Equal or incompatible alternatives are undecidable."""
    if pairs:
        sent, true = map(all, zip(*pairs))
        if sent != true:
            return ARRIVED if sent else ABSENT
    return AMBIGUOUS


@lru_cache(maxsize=4096)
def view_gz(gz):
    return firmware_view((gz, 0, 0, 0, 0))[0]


def fws_arrival(case, d, reports, counts):
    if case == 'base':
        return 'không áp dụng'
    if case == 'enc_FL':
        if not np.array_equal(np.rint(counts['t'] * 1e6), d['us']):
            raise ValueError('faults_tick.csv và log.csv khác lưới thời gian')
        return encoder_arrival(d, np.column_stack([counts['count_sent_' + w] for w in c7.WHEELS]),
                               (d['us'] >= 3000000) & (d['us'] < 5000000))
    if case == 'imu_loss':
        # age is written by the DLL, independently of the injector's report mask.
        age = d.get('age_g_ms')
        if age is None:
            return AMBIGUOUS
        rx = d['us'] - age * 1000
        if not np.any((d['us'] <= 3000000) & (age >= 0)) or d['us'][-1] < 5000000:
            return AMBIGUOUS
        return ABSENT if np.any((age >= 0) & (rx >= 3000000) & (rx < 5000000)) else ARRIVED
    if 'gz' not in d or 'bias_gz' not in d:
        return AMBIGUOUS
    times = np.rint(reports['t'] * 1e6).astype('int64')
    by_time = {t: i for i, t in enumerate(times)}
    pairs = []
    for j in np.flatnonzero((times >= 3000000) & (times < 5000000)):
        i = int(np.searchsorted(d['us'], times[j]))
        if i == len(d['us']) or d['gyro_n'][i] != j + 1:
            return AMBIGUOUS
        original = view_gz(reports['gz_true'][j])
        sent = view_gz(reports['gz_sent'][j])
        if case == 'imu_delay100':
            k = by_time.get(times[j] - 100000)
            if k is None or sent != view_gz(reports['gz_true'][k]):
                return AMBIGUOUS
        # fwsim.write_run prints fused gz as %.6g, after subtracting bias.
        def logged(v):
            return float(format(float(np.float32(v) - np.float32(d['bias_gz'][i])), '.6g'))
        pairs.append((d['gz'][i] == logged(sent), d['gz'][i] == logged(original)))
    return sequence_result(pairs)


def fws_manifest(folder, r, m, meta, problems):
    fw, cfg = meta['esp32'], meta['config']
    ctrl = 'ADRC' if r['controller'] == 'LADRC' else 'PID'
    if not sha_matches(fw.get('commit'), m['esp32'][r['controller']]['sha']) or fw.get('dirty') is not False:
        problems.append('bản build ESP32 của DLL khác manifest')
    check_values(problems, 'config', cfg, dict(task='A-W1', mode=ctrl, seed_chung=r['seed'], seed=r['seed'],
                                              imu_noise_seed=r['seed'], enc_ripple_seed=r['seed'],
                                              ground='traction', mu=m['mu'],
                                              imu_rate=20, imu_noise='replay', baseline=r['case'] == 'base'))
    ripple = meta['plant'].get('enc_ripple') or {}
    if ripple.get('seed') not in (r['seed'], 'run seed (simulate seed=)'):
        problems.append('plant.enc_ripple không dùng seed j')
    check_values(problems, 'plant', meta['plant'], dict(mu_hd=[m['mu']] * 4, ground_model='traction'))
    # The DLL uses one host build and selects its controller at reset. H7 and
    # PlatformIO env are bench evidence. ctrl_mode is the actual mode in write_run.
    lines = (folder / 'meta.yaml').read_text(encoding='utf-8').splitlines()
    mode = next((s.split(':', 1)[1].strip() for s in lines if s.startswith('  ctrl_mode:')), '')
    if mode != ctrl:
        problems.append(f'DLL ctrl_mode={mode!r}, cần {ctrl}')
    gain = next((json.loads(s.partition(':')[2]) for s in lines if s.startswith('gain:')), {})
    if not gain.get('path') or Path(gain['path']) != Path(r['gain_file']):
        problems.append('gain.path khác file gain đóng băng')
    _, want, _ = rq3_log.read_gain(r['gain_file'], r['controller'], expected_sha=r['gain_sha256'])
    check_values(problems, 'gain', gain, dict(sha256=r['gain_sha256'], id=want['id'], ctrl=want['ctrl']))
    read = gain.get('readback') or {}
    if {k: gain_line_check.f32_bits(v) for k, v in read.items()} != want['gains']:
        problems.append('gain.readback trước tick đầu khác file gain')


def require_campaign_columns(log):
    required = {'wz_src', 'g_valid', 'age_g_ms', 'gyro_n', 'slip_eval', 'r', 'slip_flag',
                'ws_eval', 'ws_res', 'ws_th', 'ws_flag', 'slip_on_count', 'ws_on_count', 'src_switch_count'}
    missing = required.difference(log)
    if missing:
        raise ValueError(f"log chiến dịch thiếu cột {', '.join(sorted(missing))}")


@contextmanager
def read_evidence(notes):
    """A broken attempt can still have independent evidence in another file."""
    try:
        yield
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError, EOFError, OverflowError,
            csv.Error, BadZipFile, c7.TableError) as exc:
        notes.append(str(exc) or type(exc).__name__)


def fws_run(folder, r, manifest, problems, notes):
    meta = {}
    with read_evidence(notes):
        meta = c7.read_meta(folder / 'meta.yaml')
        if manifest:
            fws_manifest(folder, r, manifest, meta, problems)
    with read_evidence(notes):
        faults = read_json(folder / 'faults.json')
        check_schedule(problems, r, faults, not manifest)
        if manifest and meta and meta.get('faults') != faults:
            problems.append('faults.json khác meta.yaml')
    d = c7.read_log(folder / 'log.csv')
    d['us'] = np.rint(d['t'] * 1e6).astype('int64')
    d['tick'] = np.rint(d['us'] / 10000).astype('int64')
    # S7C1-R2-2: a broken side CSV must not hide the coverage evidence of
    # log.csv. Its reason is noted and only what needs it is left out.
    reports = counts = None
    with read_evidence(notes):
        reports = c7.read_log(folder / 'faults_imu.csv')
        rt = np.rint(reports['t'] * 1e6).astype('int64')
        if np.any(np.diff(rt) <= 0):
            raise ValueError(f'{folder}/faults_imu.csv: thời gian report không tăng')
        d['gyro_n'] = np.searchsorted(rt[(reports['mask'].astype(int) & c7.M_LOSS) == 0], d['us'], side='right')
    if 'gyro_n' not in d:
        reports = None
    with read_evidence(notes):
        counts = c7.read_log(folder / 'faults_tick.csv')
    if manifest:
        require_campaign_columns(set(d) | ({'gyro_n'} if reports is None else set()))
    first = 0
    if 'run_active' in d:
        active = np.flatnonzero(d['run_active'] == 1)
        if not len(active):
            raise ValueError('log.csv: không có dòng run_active')
        first = active[0]
    pre = {k: v[first - 1] for k, v in d.items()} if first else {}
    if not first and d['us'][0] <= 10000:
        pre.update(wz_src=0, gyro_n=0, slip_flag=0, ws_flag=0, boot_reset=True)
    result = evaluate({k: v[first:] for k, v in d.items()}, 0, pre, tick_period_us=10000)
    result.update(dll_esp32_sha=meta.get('esp32', {}).get('commit'),
                  dll_hil_framework_sha=meta.get('hil_framework', {}).get('commit'),
                  arrival=AMBIGUOUS, motor_disabled_inside=None)
    # S7C1-R3-1: what is read after evaluate (side CSV contents, en column)
    # is a note on its own and never drops the coverage result above.
    with read_evidence(notes):
        if not manifest:
            result.update(c7_edges(d, d['t']))
    with read_evidence(notes):
        if not ((counts is None and r['case'] == 'enc_FL') or (
                reports is None and r['case'] not in ('base', 'enc_FL', 'imu_loss'))):
            result['arrival'] = fws_arrival(r['case'], d, reports, counts)
    with read_evidence(notes):
        result['motor_disabled_inside'] = len(transitions(d['en'] == 0, False))
    return result


@contextmanager
def without_bracket_cap():
    cap = hil_edge_map.BRACKET_MAX_STEPS
    try:
        hil_edge_map.BRACKET_MAX_STEPS = float('inf')
        yield
    finally:
        hil_edge_map.BRACKET_MAX_STEPS = cap


def s07_map_run(frame, esp):
    mapping = hil_edge_map.map_run(frame, esp)
    early, late = mapping.get('early_step'), mapping.get('late_step')
    width = late - early if early is not None and late is not None else None
    cap = hil_edge_map.BRACKET_MAX_STEPS
    over = width is not None and width > cap
    if over and not mapping['ok'] and mapping['reason'] == f'bracket {width:.2f} steps > {cap}':
        with without_bracket_cap():
            mapping = hil_edge_map.map_run(frame, esp)
    return dict(mapping, rs4_bracket_steps=width, rs4_over_cap=over)


def hil_clock(mapping, ts, k0):
    """RS-4 edge interval projected onto actual Pi send times. Use local differences in ns."""
    if not mapping['ok']:
        return None, 0., WINDOW
    if mapping['k_run'] != k0 or k0 + WINDOW[-1] >= len(ts):
        raise ValueError('RS-4/lifecycle hoặc cửa sổ không nằm trong frame log')
    rel = (ts - ts[k0]) / 1e3
    early, late = np.interp([mapping['early_step'], mapping['late_step']], np.arange(len(ts)), rel)
    origin = float(mapping['edge_timestamp_us'] - (early + late) / 2)
    return origin, float(late - early) / 2000, tuple(float(rel[k0 + k] / 1000) for k in WINDOW)


def gyro_frame_ranges(d, new, ms, u, pi_ms):
    """Bound the send time of each observed sample using FIFO order and the log.

    5ccbd4a: spi1_handler.c SPI1_GetImu and bno_emu_port.c:221-240 take the
    latest MOSI on TIM6. bno_emu.c:487-525 tests age < 3 report periods at
    packet construction (150 ms). The INT timeout retries a queued packet:
    it sets no delivery deadline (540-554, 598-612).

    At a cut in time there are finitely many DISTINCT older raw gz values
    left to deliver. Allow one each in the synchronous Pi transfer, SPI1 DMA,
    SPI1 latest, TIM6 copy, emulator sample, input packet and SH2 service.
    f8bd538 BNO08x.cpp:32-33,148-163,265-285,360-373: RX FIFO 10, callback
    FIFO 16 (both campaign sdkconfigs), one processing item, latest gyro and
    running callback. Allow also the control loop's snapshot. Callback items
    are IDs: rereading latest can repeat a value, but cannot reorder samples.
    Once the log shows more distinct values than these slots, a subsequent
    observation cannot still come from before the cut. Use observed time to
    turn this capacity bound into a per-report delay band, even after a stall.
    """
    older_slots = 7 + 10 + 16 + 4
    last_seen = {}
    for i in new:
        # timestamp_us precedes imu_get in this tick (main.c:404,600).
        # The next tick is a safe upper bound even if the callback was
        # preempted between its timestamp and get(meta) (imu.cpp:143-155).
        last_seen[d['gz'][i]] = i
        if len(last_seen) <= older_slots or i + 1 == len(ms):
            yield i, None
            continue
        cut = sorted(last_seen.values())[-older_slots - 1]
        lo = int(np.searchsorted(pi_ms, ms[cut] - u, side='left'))
        hi = int(np.searchsorted(pi_ms, ms[i+1] + u, side='right'))
        if ms[cut] - u < pi_ms[0] or ms[i+1] + u > pi_ms[-1]:
            yield i, None
        else:
            yield i, (lo, hi)


def logged_frame_gz(matrix):
    words = matrix[:, c7.P.OFS_IMU_GZ:c7.P.OFS_IMU_GZ+2].copy().view('<u2').ravel()
    _, first, inverse = np.unique(words, return_index=True, return_inverse=True)
    values = [float(format(view_gz(c7.P.decode_imu(bytes(matrix[j]))[0]), '.3f')) for j in first]
    return np.asarray(values)[inverse]


def hil_arrival(case, d, pre, frames, true, send, k0, clock):
    if case == 'base':
        return 'không áp dụng'
    origin, u, window = clock
    if origin is None:
        return AMBIGUOUS
    _, begin, end, _, _ = window
    ms = (d['us'] - origin) / 1000
    if case == 'enc_FL':
        if not all(w + '_count' in d for w in c7.WHEELS):
            return AMBIGUOUS
        counts = np.column_stack([d[w + '_count'] for w in c7.WHEELS])
        return encoder_arrival(d, counts, (ms >= begin + u) & (ms < end - u))
    if not {'age_g_ms', 'gyro_n'} <= d.keys() or (case != 'imu_loss' and 'gz' not in d):
        return AMBIGUOUS
    rx = ms - d['age_g_ms']
    new = np.flatnonzero(np.diff(d['gyro_n'], prepend=pre['gyro_n']) > 0)
    if case == 'imu_loss':
        # Counter unchanged between rows bracketing both window boundaries proves no delivery.
        if np.any((rx[new] >= begin + u) & (rx[new] < end - u)):
            return ABSENT
        left, right = np.flatnonzero(ms <= begin - u), np.flatnonzero(ms >= end + u)
        if not len(left) or not len(right):
            return AMBIGUOUS
        in_span = new[(new > left[-1]) & (new <= right[0])]
        advance = d['gyro_n'][right[0]] - d['gyro_n'][left[-1]]
        if advance != len(in_span) or np.any((rx[in_span] >= begin - u) & (rx[in_span] < end + u)):
            return AMBIGUOUS
        return ARRIVED
    pi_ms = (send - send[k0]) / 1e6
    sent_gz, true_gz = logged_frame_gz(frames), logged_frame_gz(true)
    if case == 'imu_delay100':
        # The injection shifts only RUN steps [3000,5000); earlier candidate
        # frames retain their unshifted values.
        start, stop = k0 + 3000, k0 + 5000
        if stop > len(true) or not np.array_equal(sent_gz[start:stop], true_gz[start-100:stop-100]):
            return AMBIGUOUS
    pairs = []
    for i, indices in gyro_frame_ranges(d, new, ms, u, pi_ms):
        if not begin + u + .05 <= rx[i] < end - u - .05:
            continue
        if indices is None:
            pairs.append((True, True))
            continue
        lo, hi = indices
        pairs.append((d['gz'][i] in sent_gz[lo:hi], d['gz'][i] in true_gz[lo:hi]))
    return sequence_result(pairs)


def check_esp_build(source, records, expected, problems):
    if not records or any(not sha_matches(f.get('sha'), expected['sha']) or str(f.get('dirty')) != '0'
                          or f.get('env') != expected['env'] for f in records):
        problems.append(f'{source} khác manifest')


def hil_session_manifest(session, srun, r, m, problems):
    check_esp_build('session ESP32', srun.get('esp32_fw'), m['esp32'][r['controller']], problems)
    h7 = srun.get('h7_fw')
    if not h7 or any(not sha_matches(f.get('sha'), m['h7_sha']) or str(f.get('dirty')) != '0' for f in h7):
        problems.append('H7 khác manifest')
    if not any(sha_matches(line, m['pi_sha']) for line in session.get('pi_git', [])):
        problems.append('Pi khác manifest')
    opts = c7.run_options(srun['args'])
    check_values(problems, 'run_hil', opts, dict(test='A-W1', mu=m['mu'], seed=r['seed'], ground='traction',
                                                swa='arm', imu_noise='20'))


def hil_frame_manifest(frame, r, problems):
    check_values(problems, 'frames', frame, dict(swa_mode='arm', imu_source='plant'))
    check_values(problems, 'frames.imu_noise', frame.get('imu_noise') or {},
                 dict(rate_hz=20, seed=r['seed'], model='replay'))
    check_values(problems, 'frames.enc_ripple', frame.get('enc_ripple') or {}, dict(seed=r['seed']))


def check_logged_gain(log, r, first_active_seq, problems):
    _, want, _ = rq3_log.read_gain(r['gain_file'], r['controller'], expected_sha=r['gain_sha256'])
    why = run_gain_problem(str(log), want)
    if why:
        problems.append(why)
    elif not any(0 < int(g['first_seq']) <= first_active_seq and int(g['applied_n']) > 0
                 for g in c7._event_kv(str(log) + '.events.txt', '#gain')):
        problems.append('thiếu #gain đã áp trước cạnh run_active')


def hil_run(folder, session, srun, summary, inventory_notes, r, manifest, problems, notes):
    import fault_check
    name = srun['name']
    notes.extend(inventory_notes)
    path = folder / 'frames' / f'{name}_frames.npz'
    log = folder / 'pi' / (name + '.csv')
    for section, key in (('frames', 'empty_in_run'), ('frames', 'miso_crc_bad'), ('h7', 'stuck_rise')):
        value = summary.get(section, {}).get(key)
        if value is None:
            notes.append(f'{name}: thiếu bằng chứng {key}')
        elif value > 0:
            problems.append(f'{key}={value}')
    if manifest and 'args' in srun:
        with read_evidence(notes):
            hil_session_manifest(session, srun, r, manifest, problems)
    with read_evidence(notes):
        required_files(Path(str(log) + '.events.txt'))
        if manifest:
            check_esp_build('#fw', hil_edge_map.read_fw(str(log) + '.events.txt'), manifest['esp32'][r['controller']], problems)
    can_recheck = False
    if r['case'] != 'base':
        with read_evidence(notes):
            report = read_json(folder / f'fault_check_{name}.json')
            if report.get('ok') is False:
                problems.append('fault_check lưu trong buổi không ok')
            elif report.get('ok') is not True:
                notes.append('fault_check thiếu kết quả ok')
            required_files(folder / 'steps' / f'{name}_steps.csv', Path(c7._thesis_path(str(folder), report['schedule'])))
            can_recheck = True
    d = None
    with read_evidence(notes):
        required_files(log)
        esp, duplicates = c7.read_esp(str(log), required_cols=('timestamp_us', 'log_seq', 'tick', 'motor_on', 'run_active'))
        rising = hil_edge_map.rising_edges(esp['run_active'])
        if not len(rising):
            raise ValueError(f'{log}: thiếu cạnh run_active để xác định dòng bắt đầu')
        first = rising[0]
        if manifest:
            if Path(str(log) + '.events.txt').is_file():
                check_logged_gain(log, r, int(esp['log_seq'][first]), problems)
            require_campaign_columns(esp)
        pre = {k: v[first - 1] for k, v in esp.items()}
        d = {k: v[first:] for k, v in esp.items()}
        d['us'] = d['timestamp_us'].astype('int64')
    with np.load(path, allow_pickle=False) as z:
        frame, phases, faults, frames, true = c7.bench_frame_inputs(name, z)
        faults = faults or {}
        send = z['t_send_ns']
        miso = z['miso']
        if miso.shape != frames.shape or miso.dtype != frames.dtype:
            raise ValueError(f'{name}: MISO không cùng định dạng với MOSI')
        if send.shape != (len(frames),) or np.any(np.diff(send) <= 0):
            raise ValueError(f'{name}: t_send_ns không khớp frame')
        k0 = phases['RUN']
        _, crc_bad, _ = fault_check.miso_counts(miso)
        if crc_bad:
            problems.append(f'MISO raw CRC sai: {crc_bad}')
        if np.any(~miso[k0:phases['STOPPING']].any(axis=1)):
            problems.append('frame MISO rỗng giữa RUN')
        if manifest:
            hil_frame_manifest(frame, r, problems)
        check_schedule(problems, r, faults, not manifest)
        if can_recheck:
            try:
                c7.check_fault_check(str(folder), dict(name=name, npz=str(path), faults=faults))
            except c7.TableError as exc:
                problems.append(str(exc))
        if d is None:
            return {}
        mapping = s07_map_run(str(path), str(log))
        clock = hil_clock(mapping, send, k0)
        result = evaluate(d, clock[0], pre, clock[1], clock[2])
        result.update(rs4_ok=mapping['ok'], rs4_wide_used=mapping['ok'] and mapping['rs4_over_cap'],
                      rs4_bracket_steps=mapping['rs4_bracket_steps'], rs4_over_cap=mapping['rs4_over_cap'],
                      rs4_reason=mapping['reason'], rs4_u_t_s=mapping.get('u_t_s'),
                      rs4_early_step=mapping.get('early_step'),
                      rs4_late_step=mapping.get('late_step'), pi_run_step=k0, window_ms=list(clock[2]),
                      duplicate_rows=len(duplicates))
        with read_evidence(notes):
            result['arrival'] = hil_arrival(r['case'], d, pre, frames, true, send, k0, clock)
    if not manifest:
        # C7 uses only [0, duration) active ticks. P1 replay above still includes the tail.
        _, duration = c7.task_duration(srun['args'])
        try:
            _, first_seq, _ = c7.read_gain(str(log) + '.events.txt')
            old, _, nominal, _ = c7.esp_run_rows(name, esp, c7.bench_ticks(duration), first_seq)
            result.update(c7_edges(old, nominal))
        except (c7.TableError, KeyError) as exc:
            result['c7_reference_note'] = str(exc)
    return dict(result, motor_disabled_inside=summary.get('esp32', {}).get('motor_disabled_inside'))


def load_plan(a, platform):
    if not a.plan or not a.manifest:
        raise ValueError('score cần --plan và --manifest')
    m = read_json(a.manifest)
    check_campaign(m)
    if m['platform'] != platform or m['mu'] != .436 or m['seed_convention'] != SEED:
        raise ValueError('manifest sai nền tảng, μ hoặc seed')
    for sha in [m['pi_sha'], m['h7_sha'], *(m['esp32'][c]['sha'] for c in CONTROLLERS)]:
        git_sha(sha)
    for case in CASES[1:]:
        info = m['schedules'][case]
        if schedule_info(Path(info['schedule_file']), case) != info:
            raise ValueError(f'{case}: file lịch khác manifest')
    if m['schedules']['base'] != dict(schedule_file='', schedule_sha256=''):
        raise ValueError('lượt nền có lịch trong manifest')
    labels = set()
    for ctrl in CONTROLLERS:
        g = m['gains'][ctrl]
        label = g['gain_set_id'].split('/')[0]
        if label not in ('A-' + ctrl, 'B-' + ctrl):
            raise ValueError(f'{ctrl}: nhãn gain {label}')
        labels.add(label[0])
        rq3_log.read_gain(g['gain_file'], ctrl, expected_sha=g['gain_sha256'])
    if len(labels) != 1:
        raise ValueError('hai controller dùng khác chiến dịch gain')
    rows = planned_rows(m)
    if read_csv(a.plan) != [{k: str(v) for k, v in r.items()} for r in rows]:
        raise ValueError('p1_plan.csv và p1_manifest.json không khớp (ID/thứ tự/seed/file/SHA)')
    return m, rows


def inventory(a):
    """Join by recorded name; independent session folders may be supplied in any order."""
    found = {}
    if a.session:
        for folder in a.session:
            if not folder.is_dir():
                raise ValueError(f'không có thư mục phiên {folder}')
            notes, session, runs, by_name = [], {}, {}, {}
            with read_evidence(notes):
                session = read_json(folder / 'session.json')
                runs = {s['name']: s for s in session['runs']}
            with read_evidence(notes):
                summaries = read_json(folder / 'bench_summary.json')
                by_name = {s['name']: s for s in summaries}
            names = dict.fromkeys([*runs, *by_name])
            if notes:
                names.update(dict.fromkeys(p.name.removesuffix('_frames.npz') for p in (folder / 'frames').glob('*_frames.npz')))
                names.update(dict.fromkeys(p.stem for p in (folder / 'pi').glob('*.csv')))
            for name in names:
                if name in found:
                    raise ValueError(f'trùng tên lần thử {name}')
                missing = [f'{name}: thiếu dòng {which}' for which, src in
                           (('session', runs), ('bench_summary', by_name)) if name not in src]
                found[name] = folder, session, runs.get(name, dict(name=name)), by_name.get(name, {}), notes + missing
    else:
        for folder in a.fwsim_root.iterdir():
            if folder.is_dir() and (folder.name.startswith(('P1-', 'PID_', 'ADRC_', 'LADRC_'))
                                    or (folder / 'log.csv').exists() or (folder / 'faults.json').exists()):
                found[folder.name] = (folder,)
    if not found and a.legacy_c7:
        raise ValueError('thư mục không có lượt')
    return found


def legacy_plan(found, platform):
    rows = []
    modes = {}
    for name in found:
        mode, _, case = name.partition('_')
        if mode not in ('PID', 'ADRC', 'LADRC') or case not in CASES:
            raise ValueError(f'legacy C7: tên lượt {name!r}')
        ctrl = 'LADRC' if mode == 'ADRC' else mode
        if ctrl in modes and modes[ctrl] != mode:
            raise ValueError(f'{ctrl}: hai cách đặt tên trong cùng dữ liệu')
        modes[ctrl] = mode
    for ctrl, mode in modes.items():
        for case in CASES:
            rows.append(dict(id=mode + '_' + case, platform=platform, controller=ctrl, case=case,
                             gain_set_id='firmware default', j=0, seed=0))
    return rows


def summarize(plan_rows, records, legacy=False):
    by_id = defaultdict(list)
    for r in records:
        by_id[r['id']].append(r)
    groups = defaultdict(list)
    for r in plan_rows:
        groups[r['platform'], r['controller'], r['case']].append(r['id'])
    cells, code = [], 0
    for (platform, ctrl, case), ids in groups.items():
        valid = [r for key in ids for r in by_id[key] if r['valid'] and r.get('eligible', True)]
        complete = len(valid) == len(ids)
        if not complete:
            code = 3
        for cohort in ('mọi lượt hợp lệ', ARRIVED):
            sample = valid if cohort != ARRIVED else [r for r in valid if r['arrival'] == ARRIVED]
            for mech in MECHANISMS:
                column = mech + '_detection'
                events = [r for r in sample if r[column] in (YES, LATE)]
                different = [r for r in sample if r['initial_state'] == 'trạng thái đầu khác']
                latencies = [r[mech + '_L_ms'] for r in events if r[mech + '_L_ms'] is not None]
                matches = sum(r[mech + '_rule'] == MATCH for r in sample)
                result = (f'{len(events)}/{len(sample)} phát hiện, {matches}/{len(sample)} khớp luật'
                          if sample else 'tập rỗng')
                cells.append(dict(platform=platform, controller=ctrl, case=case, mechanism=mech, cohort=cohort,
                                  legacy_c7=legacy, verdict=result if complete else 'không thu đủ lượt',
                                  n_planned=len(ids), n_valid=len(valid), n=len(sample), n_detected=len(events),
                                  n_coverage_unknown=sum(any(x['valid'] is None for x in by_id[key]) for key in ids),
                                  n_late=sum(r[column] == LATE for r in sample),
                                  n_after=sum(r[column] == AFTER for r in sample),
                                  n_undecided=sum(r[column] in (INCONCLUSIVE, UNAVAILABLE) for r in sample),
                                  n_rule_match=matches,
                                  n_rule_mismatch=sum(r[mech + '_rule'] == MISMATCH for r in sample),
                                  n_rule_unknown=sum(r[mech + '_rule'] == UNKNOWN for r in sample),
                                  n_rule_unavailable=sum(r[mech + '_rule'] == UNAVAILABLE for r in sample),
                                  L_min_ms=min(latencies, default=None), L_max_observed_ms=max(latencies, default=None),
                                  n_initial_different=len(different),
                                  n_detected_initial_different=sum(r[column] in (YES, LATE) for r in different),
                                  n_initial_expected=sum(r['initial_state'] == 'đúng dự kiến' for r in sample),
                                  n_detected_initial_expected=sum(r['initial_state'] == 'đúng dự kiến' for r in events)))
    return cells, code


def cell_conclusions(plan_rows, records):
    by_id = {r['id']: r for r in records if r['valid'] and r.get('eligible', True)}
    groups = defaultdict(list)
    for r in plan_rows:
        if r['case'] != 'base':
            groups[(r['platform'], r['controller'], r['case'])].append(r['id'])
    output = []
    for (platform, ctrl, case), ids in groups.items():
        row = dict(platform=platform, controller=ctrl, case=case)
        if not all(key in by_id for key in ids):
            row['result'] = 'không thu đủ lượt'
        else:
            sample = [by_id[key] for key in ids]
            inputs = [[r[m + '_detection'] for m in MECHANISMS] for r in sample]
            detected = [any(v in (YES, LATE) for v in values) for values in inputs]
            undecided = sum(not yes and any(v in (INCONCLUSIVE, UNAVAILABLE) for v in values)
                            for yes, values in zip(detected, inputs))
            row.update(n=len(ids), n_detected=sum(detected), n_undecided=undecided,
                       n_no_detection=len(sample) - sum(detected) - undecided,
                       n_detected_flags_without_switch_or_motor_stop=sum(
                           yes and r['src_detection'] in (NO, AFTER) and r['motor_disabled_inside'] == 0
                           for yes, r in zip(detected, sample)))
            row['result'] = (f"{row['n_detected']}/{row['n']} phát hiện, {row['n_no_detection']} không phát hiện, "
                             f"{undecided} chưa kết luận. {row['n_detected_flags_without_switch_or_motor_stop']} "
                             "lượt chỉ bật cờ, không quan sát đổi nguồn hoặc tắt motor giữa lượt.")
        output.append(row)
    return output


def score(a):
    platform = 'HIL' if a.session else 'FWS'
    found = inventory(a)
    if a.legacy_c7:
        if a.plan or a.manifest:
            raise ValueError('--legacy-c7 không dùng plan/manifest')
        manifest, rows = None, legacy_plan(found, platform)
    else:
        manifest, rows = load_plan(a, platform)
    index = {r['id']: r for r in rows}
    attempts = defaultdict(dict)
    for name, data in found.items():
        key, _, retry = name.rpartition('_r')
        key, attempt = (key, int(retry)) if retry in ('2', '3') else (name, 1)
        if key not in index:
            raise ValueError(f'{name}: thư mục và kế hoạch không khớp')
        attempts[key][attempt] = (name, data)
    records = []
    for r in rows:
        group = attempts[r['id']]
        if sorted(group) != list(range(1, len(group) + 1)):
            raise ValueError(f"{r['id']}: thiếu lần thử trước")
        eligible = True
        for attempt, (name, data) in sorted(group.items()):
            problems, notes, out = [], [], {}
            with read_evidence(notes):
                out = (hil_run if platform == 'HIL' else fws_run)(*data, r, manifest, problems, notes)
            if out.get('covered') is False:
                problems.append('log không phủ [2000, 6000) ms')
            elif out.get('rs4_ok') is False:
                notes.append('RS-4 chưa xác định độ phủ: ' + out['rs4_reason'])
            elif out.get('covered') is None and not notes:
                notes.append('dải sai số chưa xác định độ phủ [2000, 6000) ms')
            valid = False if problems else None if notes else True
            if not eligible:
                problems.append('giữ lần thử ngoài kế hoạch: lần trước không có bằng chứng hệ đo hỏng')
            status = {True: 'hợp lệ', False: 'hỏng do hệ đo', None: 'chưa xác định'}[valid]
            records.append(dict(r, attempt=attempt, name=name, directory=str(data[0]), valid=valid, eligible=eligible,
                                validity=status, reason=' | '.join(problems + notes), legacy_c7=a.legacy_c7,
                                manifest_check='bỏ qua (C7, gain mặc định)' if a.legacy_c7 else
                                'chưa đối chiếu đủ' if notes else 'đã đối chiếu', **out))
            eligible = eligible and valid is False
    cells, code = summarize(rows, records, a.legacy_c7)
    base = [{k: r.get(k) for k in ('id', 'name', 'attempt', 'platform', 'controller', 'j', 'gain_set_id', 'legacy_c7',
                                 'valid', 'eligible', 'slip_n_on', 'ws_n_on', 'src_n_on')} for r in records if r['case'] == 'base']
    summary = dict(code=code, platform=platform, legacy_c7=a.legacy_c7, n_planned=len(rows), n_attempts=len(records),
                   n_valid=sum(r['eligible'] and r['valid'] is True for r in records),
                   n_invalid=sum(r['valid'] is False for r in records),
                   n_validity_unknown=sum(r['valid'] is None for r in records),
                   missing_ids=[r['id'] for r in rows if not attempts[r['id']]],
                   manifest='bỏ qua (C7, gain mặc định)' if a.legacy_c7 else str(a.manifest),
                   repetition='C7 j=0' if a.legacy_c7 else 'S07 j=0..4', conclusions=cell_conclusions(rows, records))
    a.out.mkdir(parents=True, exist_ok=True)
    write_csv(a.out / 'p1_runs.csv', records)
    write_csv(a.out / 'p1_cells.csv', cells)
    write_csv(a.out / 'p1_base.csv', base, ('id', 'attempt', 'slip_n_on', 'ws_n_on', 'src_n_on'))
    write_json(a.out / 'p1_summary.json', summary)
    return code


class ArgumentParser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)


def main(argv=None):
    parser = ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    p = commands.add_parser('plan')
    p.add_argument('--platform', required=True, choices=('HIL', 'FWS'))
    for field in ('freeze', 'schedules', 'out'):
        p.add_argument('--' + field, type=Path, required=True)
    for field in ('esp32-sha', 'h7-sha', 'pi-sha', 'env-pid', 'env-ladrc'):
        p.add_argument('--' + field, required=True)
    p.add_argument('--pi-dir', default='~/bench')
    p.add_argument('--pi-schedules', default='~/fault_c7')
    s = commands.add_parser('score')
    s.add_argument('--plan', type=Path)
    s.add_argument('--manifest', type=Path)
    source = s.add_mutually_exclusive_group(required=True)
    source.add_argument('--session', action='append', type=Path)
    source.add_argument('--fwsim-root', type=Path)
    s.add_argument('--legacy-c7', action='store_true')
    s.add_argument('--out', required=True, type=Path)
    try:
        a = parser.parse_args(argv)
        code = (plan if a.command == 'plan' else score)(a)
    except (OSError, ValueError, KeyError, TypeError, csv.Error, c7.TableError) as exc:
        print(f'#ket_qua,ma=2,ly_do={exc}')
        return 2
    print(f'#ket_qua,ma={code}' + (',ly_do=không thu đủ lượt' if code == 3 else ''))
    return code


if __name__ == '__main__':
    if sys.stdout.encoding and sys.stdout.encoding.lower() not in ('utf-8', 'utf8'):
        sys.stdout.reconfigure(encoding='utf-8')
    sys.exit(main())
