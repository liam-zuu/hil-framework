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
boots, controllers and retries. Each HIL argument line is for one invocation.
Exit 0 = complete cells (including disagreements), 2 = input error, 3 = short
cells. Legacy is a descriptive one-repeat C7 experiment with built-in gains.
If RS-4 refuses the clock fit only for a bracket wider than its O1 cap, the interval is still the
error band (rs4_wide_used, rs4_usable); any other refusal keeps the tick replay and marks window
coverage undetermined unless separate evidence proves a short log or a measurement failure.
"""
import argparse
import csv
import itertools
import json
import re
import sys
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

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


def plan(a):
    m = dict(platform=a.platform, esp32={c: dict(sha=git_sha(a.esp32_sha), dirty=0, env=env)
                                         for c, env in zip(CONTROLLERS, (a.env_pid, a.env_ladrc))},
             h7_sha=git_sha(a.h7_sha), pi_sha=git_sha(a.pi_sha), mu=.436, seed_convention=SEED,
             gains=gain_sets(a.freeze), schedules={'base': dict(schedule_file='', schedule_sha256='')})
    for case in CASES[1:]:
        m['schedules'][case] = schedule_info(a.schedules / f'{case}.csv', case)
    rows = planned_rows(m)
    a.out.mkdir(parents=True, exist_ok=True)
    write_csv(a.out / 'p1_plan.csv', rows)
    write_json(a.out / 'p1_manifest.json', m)
    if a.platform == 'HIL':
        for r in rows:
            name = r['id']
            fault = '' if r['case'] == 'base' else f" --faults {a.pi_schedules}/{r['case']}.csv"
            args = (f"--test A-W1 --seed {r['seed']} --imu-noise 20 --ground traction --mu 0.436 --swa arm"
                    f"{fault} --step-log {a.pi_dir}/{name}_steps.csv")
            print(f"--boot --gain-query --gain-file '{r['gain_file']}' --pi-dir '{a.pi_dir}' --run '{name}={args}'")
    return 0


def transitions(values, previous):
    return np.flatnonzero(values & ~np.r_[previous, values[:-1]]).tolist()


def flag_replay(d, mechanism, pre):
    """Independent predicted rises, start of the current upper hold, left-censored rises."""
    slip = mechanism == 'slip'
    evals = d['slip_eval' if slip else 'ws_eval']
    residual = np.abs(d['r' if slip else 'ws_res'])
    th = np.full(len(evals), R_TH) if slip else d['ws_th']
    updates = np.diff(d['gyro_n'], prepend=pre.get('gyro_n', 0)) > 0 if slip else np.ones(len(evals), bool)
    cls = 0
    above = below = None
    flag = bool(pre.get(FLAGS[mechanism], d[FLAGS[mechanism]][0]))
    # The preceding row may be a 10 Hz motor-off row. It can prove that this
    # episode already existed, but cannot time its beginning on the replay grid.
    eval_key = 'slip_eval' if slip else 'ws_eval'
    prev_r = abs(pre.get('r' if slip else 'ws_res', 0))
    prefix = eval_key not in pre or (pre[eval_key] and prev_r > (R_TH if slip else pre.get('ws_th', 0)))
    if pre.get('boot_reset'):
        prefix = False
    censored = set()
    predicted, starts = {}, {}
    for i, now in enumerate(d['us']):
        if not evals[i]:
            cls = 0
        elif updates[i]:
            cls = 1 if residual[i] > th[i] else -1 if residual[i] < th[i] / 2 else 0
        if cls == 1:
            below = None
            if above is None:
                above = i
            starts[i] = float(d['us'][above]) if not prefix else None
            if prefix and now - d['us'][0] <= HOLD_MS * 1000:
                censored.add(i)
            if not flag and now - d['us'][above] >= HOLD_MS * 1000:
                predicted[i] = starts[i]
                flag = True
        else:
            above = None
            if not (slip and prefix and evals[i] and not updates[i] and cls == 0):
                prefix = False
            if prefix:
                censored.add(i)
            if cls < 0 or not evals[i]:
                if below is None:
                    below = now
                if now - below >= HOLD_MS * 1000:
                    flag = False
            else:
                below = None
    return predicted, starts, censored


def source_replay(d, pre):
    predicted, starts = {}, {}
    imu = bool(pre.get('wz_src', d['wz_src'][0]))
    for i, (age, valid) in enumerate(zip(d['age_g_ms'], d['g_valid'])):
        if not valid:
            if age > AGE_MS:
                starts[i] = float(d['us'][i] - age * 1000)
                if imu:
                    predicted[i] = starts[i]
            imu = False
        elif d['wz_src'][i]:
            # Recovery is an observation. Only the subsequent age-out is scored.
            imu = True
    return predicted, starts, set()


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


def detection(t, start, u, window):
    _, begin, end, tail, _ = window
    inside = in_window(t, begin, tail, u)
    if inside is False:
        return NO
    if inside is None or in_window(t, begin, end, u) is None:
        return INCONCLUSIVE
    if t < end:
        return YES
    if start is None:
        return INCONCLUSIVE
    during = in_window(start, begin, end, u)
    if during is True:
        return LATE
    return AFTER if start - u >= end else INCONCLUSIVE


WINDOW = (2000, 3000, 5000, 5300, 6000)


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
    initial = (ms >= left) & (ms < begin)
    delta = np.diff(us[watch])
    dt = float(delta.max()) / 1000 if len(delta) else None
    right_witness = right + uncertainty_ms
    if tick_period_us:
        # On the deterministic FWS grid, 5990 ms is the final tick of [2000, 6000).
        right_witness = (np.ceil(right_witness * 1000 / tick_period_us) - 1) * tick_period_us / 1000
    covered = bool(ms[0] <= left - uncertainty_ms and ms[-1] >= right_witness
                   and all(np.any((ms >= a) & (ms < b)) for a, b in zip(window, window[1:])))
    if origin_us is None:
        covered = False if us[-1] - us[0] < (right - left) * 1000 else None
    out = dict(covered=covered, delta_tick_ms=dt, delta_tick_window_ms=[begin, tail], initial_state=UNAVAILABLE,
               clock_origin_us=origin_us, clock_error_ms=uncertainty_ms if origin_us is not None else None)
    if initial.any():
        wanted = {'wz_src': 1, 'g_valid': 1, 'slip_flag': 0, 'ws_flag': 0}
        different = [k for k, v in wanted.items() if k in d and np.any(d[k][initial] != v)]
        out['initial_different_fields'] = different
        if different:
            out['initial_state'] = 'trạng thái đầu khác'
        elif wanted.keys() <= d.keys():
            out['initial_state'] = 'đúng dự kiến'
    lost = np.diff(ticks, prepend=ticks[0]) > 1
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
            res['n_on'] = len(rises)
            res['off_ticks'] = [int(ticks[i]) for i in falls]
            res['off_timestamps_us'] = [int(us[i]) for i in falls]
            res['recovery_ms'] = [float(ms[i]) for i in falls if end <= ms[i] < right]
            needs = {'src': ('age_g_ms', 'g_valid'), 'slip': ('r', 'gyro_n', 'slip_eval'),
                     'ws': ('ws_res', 'ws_th', 'ws_eval')}[mech]
            starts, matched, unknown = {}, {}, set()
            if all(k in d for k in needs):
                pred, starts, unknown = source_replay(d, pre) if mech == 'src' else flag_replay(d, mech, pre)
                for i in list(pred):
                    if pred[i] is None and any(k in unknown and k <= i for k in rises):
                        del pred[i]  # a left-censored rise already explains this upper hold
                scored = [i for i in rises if i not in unknown and (mech != 'src' or i in starts)]
                matched, missing, extra = paired_edges(pred, scored, ticks, lost)
                res.update(missing_ticks=[int(ticks[i]) for i in missing], unexpected_ticks=[int(ticks[i]) for i in extra],
                           unknown_ticks=[int(ticks[i]) for i in rises if i in unknown])
                res['rule'] = MISMATCH if missing or extra else UNKNOWN if res['unknown_ticks'] else MATCH
                res['predicted'] = [dict(tick=int(ticks[i]), timestamp_us=int(us[i]), tc_us=tc) for i, tc in pred.items()]
            for i in rises:
                tc = starts.get(matched.get(i, i))
                latency = (float(us[i]) - tc) / 1000 if tc is not None else None
                start = (tc - origin_us) / 1000 if tc is not None and origin_us is not None else None
                t = float(ms[i]) if origin_us is not None else None
                det = detection(t, start, uncertainty_ms, window) if t is not None else INCONCLUSIVE
                bound = None
                if latency is not None and limit is not None:
                    if uncertainty_ms and abs(latency - limit) <= uncertainty_ms:
                        bound = INCONCLUSIVE
                    else:
                        bound = 'trong cận' if latency <= limit else 'vượt cận'
                res['events'].append(dict(tick=int(ticks[i]), timestamp_us=int(us[i]), tc_us=tc,
                                          event_ms=t, tc_ms=start, L_ms=latency, bound=bound, detection=det))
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
    check_values(problems, 'config', cfg, dict(task='A-W1', mode=ctrl, seed=r['seed'], imu_noise_seed=r['seed'],
                                              ground='traction', mu=m['mu'],
                                              imu_rate=20, imu_noise='replay', baseline=r['case'] == 'base'))
    # simulate() uses the plant seed when the per-ripple override is absent.
    if cfg.get('enc_ripple_seed') not in (None, r['seed']):
        problems.append('config.enc_ripple_seed khác seed j')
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
    _, want, _ = rq3_log.read_gain(r['gain_file'], r['controller'], expected_sha=r['gain_sha256'])
    check_values(problems, 'gain', gain, dict(sha256=r['gain_sha256'], id=want['id'], ctrl=want['ctrl']))
    read = gain.get('readback') or {}
    if {k: gain_line_check.f32_bits(v) for k, v in read.items()} != want['gains']:
        problems.append('gain.readback trước tick đầu khác file gain')


def require_campaign_columns(log):
    required = {'wz_src', 'g_valid', 'age_g_ms', 'gyro_n', 'slip_eval', 'r', 'slip_flag',
                'ws_eval', 'ws_res', 'ws_th', 'ws_flag'}
    missing = required.difference(log)
    if missing:
        raise ValueError(f"log chiến dịch thiếu cột {', '.join(sorted(missing))}")


def fws_run(folder, r, manifest):
    required_files(*(folder / name for name in ('meta.yaml', 'faults.json', 'faults_imu.csv', 'faults_tick.csv', 'log.csv')))
    case = c7.load_case(str(folder))
    d = case['log']
    reports = c7.read_log(folder / 'faults_imu.csv')
    counts = c7.read_log(folder / 'faults_tick.csv')
    d['us'] = np.rint(d['t'] * 1e6).astype('int64')
    d['tick'] = np.rint(d['us'] / 10000).astype('int64')
    rt = np.rint(reports['t'] * 1e6).astype('int64')
    if np.any(np.diff(rt) <= 0):
        raise ValueError(f'{folder}/faults_imu.csv: thời gian report không tăng')
    d['gyro_n'] = np.searchsorted(rt[(reports['mask'].astype(int) & c7.M_LOSS) == 0], d['us'], side='right')
    problems = []
    if manifest:
        require_campaign_columns(d)
        fws_manifest(folder, r, manifest, case['meta'], problems)
    check_schedule(problems, r, case['faults'], not manifest)
    if manifest and case['meta'].get('faults') != case['faults']:
        problems.append('faults.json khác meta.yaml')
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
    if not manifest:
        result.update(c7_edges(d, d['t']))
    return dict(result, dll_esp32_sha=case['meta']['esp32'].get('commit'),
                dll_hil_framework_sha=case['meta']['hil_framework'].get('commit'),
                arrival=fws_arrival(r['case'], d, reports, counts),
                motor_disabled_inside=len(transitions(d['en'] == 0, False)), problems=problems)


def rs4_usable(mapping):
    """S07 luật chung 8: the RS-4 interval is the clock error band. A refusal only because the bracket is wider
    than hil_edge_map.BRACKET_MAX_STEPS (an O1 validity cap, Liam 13/11) keeps the interval: the wider band only
    turns more times near a bound into "chưa kết luận" (CODE_S07 06/12; A-W1 starts with 2 s of wz 0, so the
    PWM side brackets the edge less tightly). Any other refusal leaves the clock unknown."""
    if mapping['ok']:
        return True
    return (str(mapping.get('reason') or '').startswith('bracket ')
            and mapping.get('early_step') is not None and mapping.get('late_step') is not None)


def hil_clock(mapping, ts, k0):
    """RS-4 edge interval projected onto actual Pi send times. Use local differences in ns."""
    if not rs4_usable(mapping):
        return None, 0., WINDOW
    if mapping['k_run'] != k0 or k0 + WINDOW[-1] >= len(ts):
        raise ValueError('RS-4/lifecycle hoặc cửa sổ không nằm trong frame log')
    rel = (ts - ts[k0]) / 1e3
    early, late = np.interp([mapping['early_step'], mapping['late_step']], np.arange(len(ts)), rel)
    origin = float(mapping['edge_timestamp_us'] - (early + late) / 2)
    return origin, float(late - early) / 2000, tuple(float(rel[k0 + k] / 1000) for k in WINDOW)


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
    pairs = []
    for i in new[(rx[new] >= begin + u) & (rx[new] < end - u)]:
        # Any frame held during the RS-4 interval is a candidate. Compare
        # the sensor's Q9 and the logger's %.3f (src/logger/logger.c:218).
        lo, hi = np.searchsorted(pi_ms, [rx[i] - u, rx[i] + u], side='right') - 1
        if lo < 0 or hi >= len(frames):
            continue
        def possible(matrix, offset=0):
            samples = matrix[lo + offset:hi + offset + 1]
            words = np.unique(samples[:, c7.P.OFS_IMU_GZ:c7.P.OFS_IMU_GZ + 2], axis=0, return_index=True)[1]
            return {float(format(view_gz(c7.P.decode_imu(bytes(samples[k]))[0]), '.3f')) for k in words}
        sent = possible(frames)
        if case == 'imu_delay100' and sent != possible(true, -100):
            return AMBIGUOUS
        pairs.append((d['gz'][i] in sent, d['gz'][i] in possible(true)))
    return sequence_result(pairs)


def hil_manifest(session, srun, log, frame, r, m, first_active_seq, problems):
    expected = m['esp32'][r['controller']]
    for source, records in (('session ESP32', srun.get('esp32_fw')), ('#fw', hil_edge_map.read_fw(str(log) + '.events.txt'))):
        if not records or any(not sha_matches(f.get('sha'), expected['sha']) or str(f.get('dirty')) != '0'
                              or f.get('env') != expected['env'] for f in records):
            problems.append(f'{source} khác manifest')
    h7 = srun.get('h7_fw')
    if not h7 or any(not sha_matches(f.get('sha'), m['h7_sha']) for f in h7):
        problems.append('H7 khác manifest')
    if not any(sha_matches(line, m['pi_sha']) for line in session.get('pi_git', [])):
        problems.append('Pi khác manifest')
    opts = c7.run_options(srun['args'])
    check_values(problems, 'run_hil', opts, dict(test='A-W1', mu=m['mu'], seed=r['seed'], ground='traction',
                                                swa='arm', imu_noise='20'))
    check_values(problems, 'frames', frame, dict(swa_mode='arm', imu_source='plant'))
    check_values(problems, 'frames.imu_noise', frame.get('imu_noise') or {},
                 dict(rate_hz=20, seed=r['seed'], model='replay'))
    check_values(problems, 'frames.enc_ripple', frame.get('enc_ripple') or {}, dict(seed=r['seed']))
    _, want, _ = rq3_log.read_gain(r['gain_file'], r['controller'], expected_sha=r['gain_sha256'])
    why = run_gain_problem(str(log), want)
    if why:
        problems.append(why)
    elif not any(0 < int(g['first_seq']) <= first_active_seq and int(g['applied_n']) > 0
                 for g in c7._event_kv(str(log) + '.events.txt', '#gain')):
        problems.append('thiếu #gain đã áp trước cạnh run_active')


def hil_run(folder, session, srun, summary, r, manifest):
    import fault_check
    name = srun['name']
    path = folder / 'frames' / f'{name}_frames.npz'
    log = folder / 'pi' / (name + '.csv')
    required_files(path, log, Path(str(log) + '.events.txt'))
    esp, duplicates = c7.read_esp(str(log), required_cols=('timestamp_us', 'log_seq', 'tick', 'motor_on', 'run_active'))
    if manifest:
        require_campaign_columns(esp)
    rising = hil_edge_map.rising_edges(esp['run_active'])
    if not len(rising):
        raise ValueError(f'{log}: thiếu cạnh run_active để xác định dòng bắt đầu')
    first = rising[0]
    pre = {k: v[first - 1] for k, v in esp.items()}
    d = {k: v[first:] for k, v in esp.items()}
    d['us'] = d['timestamp_us'].astype('int64')
    problems = []
    for section, key in (('frames', 'empty_in_run'), ('frames', 'miso_crc_bad'), ('h7', 'stuck_rise')):
        if summary[section][key] is None:
            raise ValueError(f'{name}: thiếu bằng chứng {key}')
        if summary[section][key] > 0:
            problems.append(f'{key}={summary[section][key]}')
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
            hil_manifest(session, srun, log, frame, r, manifest, int(esp['log_seq'][first]), problems)
        check_schedule(problems, r, faults, not manifest)
        if r['case'] != 'base':
            report = folder / f'fault_check_{name}.json'
            required_files(report, folder / 'steps' / f'{name}_steps.csv')
            record = read_json(report)
            required_files(Path(c7._thesis_path(str(folder), record['schedule'])))
            if record.get('ok') is not True:
                problems.append('fault_check lưu trong buổi không ok')
            try:
                c7.check_fault_check(str(folder), dict(name=name, npz=str(path), faults=faults))
            except c7.TableError as exc:
                problems.append(str(exc))
        mapping = hil_edge_map.map_run(str(path), str(log))
        clock = hil_clock(mapping, send, k0)
        result = evaluate(d, clock[0], pre, clock[1], clock[2])
        result.update(rs4_ok=mapping['ok'], rs4_wide_used=not mapping['ok'] and rs4_usable(mapping), rs4_reason=mapping['reason'], rs4_u_t_s=mapping.get('u_t_s'),
                      rs4_early_step=mapping.get('early_step'),
                      rs4_late_step=mapping.get('late_step'), pi_run_step=k0, window_ms=list(clock[2]),
                      duplicate_rows=len(duplicates), arrival=hil_arrival(r['case'], d, pre, frames, true, send, k0, clock))
    if not manifest:
        # C7 uses only [0, duration) active ticks. P1 replay above still includes the tail.
        _, duration = c7.task_duration(srun['args'])
        try:
            _, first_seq, _ = c7.read_gain(str(log) + '.events.txt')
            old, _, nominal, _ = c7.esp_run_rows(name, esp, c7.bench_ticks(duration), first_seq)
            result.update(c7_edges(old, nominal))
        except (c7.TableError, KeyError) as exc:
            result['c7_reference_note'] = str(exc)
    return dict(result, motor_disabled_inside=summary['esp32']['motor_disabled_inside'], problems=problems)


def load_plan(a, platform):
    if not a.plan or not a.manifest:
        raise ValueError('score cần --plan và --manifest')
    m = read_json(a.manifest)
    if (m['platform'] != platform or m['mu'] != .436 or m['seed_convention'] != SEED
            or any(m['esp32'][c]['dirty'] != 0 for c in CONTROLLERS)):
        raise ValueError('manifest sai nền tảng, μ, seed hoặc dirty')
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
            session = read_json(folder / 'session.json')
            summaries = read_json(folder / 'bench_summary.json')
            by_name = {row['name']: row for row in summaries}
            if len(by_name) != len(summaries) or set(by_name) != {s['name'] for s in session['runs']}:
                raise ValueError(f'{folder}: session và bench_summary không khớp')
            for s in session['runs']:
                name = s['name']
                if name in found:
                    raise ValueError(f'trùng tên lần thử {name}')
                found[name] = folder, session, s, by_name[name]
    else:
        for folder in a.fwsim_root.iterdir():
            if folder.is_dir() and (folder.name.startswith(('P1-', 'PID_', 'ADRC_', 'LADRC_'))
                                    or (folder / 'log.csv').exists() or (folder / 'faults.json').exists()):
                found[folder.name] = (folder,)
    if not found:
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
            try:
                out = (hil_run if platform == 'HIL' else fws_run)(*data, r, manifest)
            except (KeyError, ValueError, c7.TableError, OSError) as exc:
                raise ValueError(f'{name}: {exc}') from exc
            problems = out.pop('problems')
            unresolved = out.get('rs4_ok') is False and not out.get('rs4_wide_used')
            if out['covered'] is False:
                problems.append('log không phủ [2000, 6000) ms')
            valid = False if problems else None if unresolved else True
            if unresolved:
                problems.append('RS-4 chưa xác định độ phủ: ' + out['rs4_reason'])
            if not eligible:
                problems.append('giữ lần thử ngoài kế hoạch: lần trước không có bằng chứng hệ đo hỏng')
            status = {True: 'hợp lệ', False: 'hỏng do hệ đo', None: 'chưa xác định'}[valid]
            records.append(dict(r, attempt=attempt, name=name, directory=str(data[0]), valid=valid, eligible=eligible,
                                validity=status, reason=' | '.join(problems), legacy_c7=a.legacy_c7,
                                manifest_check='bỏ qua (C7, gain mặc định)' if a.legacy_c7 else 'đã đối chiếu', **out))
            eligible = eligible and valid is False
    cells, code = summarize(rows, records, a.legacy_c7)
    base = [{k: r[k] for k in ('id', 'name', 'attempt', 'platform', 'controller', 'j', 'gain_set_id', 'legacy_c7',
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
