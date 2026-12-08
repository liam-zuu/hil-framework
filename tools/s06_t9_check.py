#!/usr/bin/env python3
"""
s06_t9_check.py: S06 T9, the panel (H9; spec S06 v3.7 line 135, Z17, L7-19, V10).
CODE 04/12/2026 (local_6051a2db) gave CODE_PLANT_CHIEU this tool after Liam 04/12 ~04:10: "Mấy này HIL chạy
vài tiếng là xong mà, phải làm chứ"; guide 03_CODE/docs/2026-12-04_Huong_dan_buoi_ban_S06_day_du_v1.md section 3
(thesis repo). CODE decided Q5 (the panel in the box, UART ttyAMA0, is the product scored; the web panel is not),
Q6 (the T2 run with the panel is started by hil_bench_session, `--s06 NAME=heavy,610,no-auto-end`; the daemon runs
beside it, view only) and Q7 (ACK <= 100 ms needs this tool; the 120 ms of s06_esp32_check is the duration rule).

Two commands, exit codes 0 pass, 1 fail, 2 input error, 3 inconclusive (CB1/CB2):

  ack --stop META.json --capture DIR [--reason panel] --out DIR
      STOP acknowledgement: from the moment the Pi wrote the STOP command (the daemon's first 'stop_udp' entry with
      the text 'STOP <reason>' in the panel run's meta.json; t_mono_us = time.monotonic_ns() // 1000 taken before
      sendto) to the moment the logger on the Pi received '#run_end' with reason=<reason> (tools/s06_logger.py
      esp32_events.txt, '<t_rx_us>\\t<line>', the same clock: CLOCK_MONOTONIC of the Pi, any process). Pass:
      0 < ACK <= ACK_MAX_US. The '#run_end' must be of the run that was going when STOP was written (run= of the last
      '#run_start' before it). Output DIR/ack.json.

  bang --table T9.csv [--capture-t2 DIR --steps-t2 steps.csv] --out DIR
      the table of the panel functions, one row per operation, written during the session (Claude writes the time
      Liam acted and what the panel showed, Liam says it): columns
        chuc_nang   xem_trang_thai | chon_cau_hinh | start_stop | bao_loi
        lan         1, 2, ...
        gio         local wall time of the operation, ISO (2026-12-05T10:31:07)
        mong_doi    what should happen (chon_cau_hinh: the test name chosen)
        quan_sat    what the panel showed (never empty)
        ket_qua     dung | sai
        bang_chung  files that back the row, ';'-separated, relative to the table (daemon meta.json, run_hil.log,
                    daemon.log, ...); at least one, every one must exist
        ack         start_stop: the ack.json of `ack` for that STOP (must be ok)
        luot        t2 for the operations made during the T2 run with the panel, else empty
      start_stop rows need their own ACK, the STOPPING marker after the first zero transfer, and the ESP32
      idle tail (the periodic S record reports inactive and E sampling has stopped). chon_cau_hinh rows need a
      meta.json among the evidence whose 'test' is mong_doi; bao_loi rows need a meta.json with an 'error' or outcome
      'error', except the luot t2 rows (TS-15, THESIS 07/12): a '#start_refused' line of the daemon log within
      REFUSED_TOL_S of gio (START / RESET DUT pressed on the panel while the PC run holds the bench). A function passes with >= N_PER_FUNC rows 'dung' that pass their checks and no row 'sai' (reading
      of spec line 135 "mỗi chức năng 3 lần làm đúng", CODE 04/12: one wrong time fails the function). With --capture-t2 (the s06_logger folder of
      the T2 run): the rows with luot t2 must hold >= 3 xem_trang_thai and >= 1 bao_loi inside the scored 10 minutes
      [t_rx(#run_start) + 10 s, t_rx(#run_start) + 610 s] (wall time mapped to the Pi clock by capture.yaml
      started_wall / t0_rx_us, accounting for the resolution of both wall times). A refusal uses its daemon
      monotonic time. For a PC copy, keep pi/<run>_esp and session.json in the bench session layout, and the
      step CSV with its run_hil.py .json carrying a csv_sha256 that matches the CSV. H2 uses the same start and
      extends to the first Pi STOP + 1 s, including when the logger reports no_run_end. START precedes H2.
      Output DIR/t9_bang.json.

Limit (V10): the T2 part shows only "no missed deadline seen in 10 minutes with the panel" (spec line 135).
"""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path, PurePosixPath
import re
import shlex
import sys

import yaml

import s06_esp32_check as esp
import s06_stream as stm
import s06_t2_check as t2

PASS, FAIL, BAD, INCONCLUSIVE = 0, 1, 2, 3
ACK_MAX_US = 100_000              # spec S06 line 135: STOP written -> '#run_end' with the STOP reason received
FUNCS = ('xem_trang_thai', 'chon_cau_hinh', 'start_stop', 'bao_loi')
N_PER_FUNC = 3
T2_SKIP_S = 10                    # T2 with the panel: 10 s start-up, not scored
T2_SCORED_S = 600                 # then 10 minutes
T2_NEED = dict(xem_trang_thai=3, bao_loi=1)
# TS-15: the row's gio is written by hand (1 s resolution, Claude notes it as Liam acts) against the daemon's
# own clock: match within this many seconds [ĐỀ XUẤT CODE_S06 07/12, tool tolerance, not a criterion]
REFUSED_TOL_S = 10


class InputError(Exception):
    pass


def kv_of(line):
    """{key: value} of a '#name,k=v,k=v' line (the first field is the name)."""
    out = {}
    for p in line.strip().split(',')[1:]:
        k, sep, v = p.partition('=')
        if sep:
            out.setdefault(k, v)
    return out


def read_events(path):
    """[(t_rx_us, line)] of an s06_logger esp32_events.txt."""
    out = []
    with open(path, encoding='utf-8') as f:
        for raw in f:
            t, sep, line = raw.rstrip('\n').partition('\t')
            if not sep or not t.isdigit():
                raise InputError(f'{path}: expected a Pi timestamp and a tab')
            out.append((int(t), line))
    return out


def first_stop(meta, reason):
    """t_mono_us of the first STOP '<reason>' the daemon sent (meta.json 'stop_udp')."""
    want = f'STOP {reason}'
    if not isinstance(meta['stop_udp'], list):
        raise InputError('meta.json: invalid stop_udp')
    for e in meta['stop_udp']:
        if type(e['t_mono_us']) is not int or type(e['sent']) is not bool:
            raise InputError('meta.json: invalid STOP record')
        if e['text'] == want and e['sent']:
            return e['t_mono_us']
    return None


def idle_tail(events, end_index, end_us, run):
    """Use firmware source times so buffered encoder reads arriving after END are attributed correctly."""
    def tail_records():
        for i in range(end_index + 1, len(events)):
            t, line = events[i]
            if line.startswith('#run_start,'):
                break
            if line.startswith(('S,', 'E,')):
                yield t, line

    tail = esp.parse_events(tail_records())
    status = [s for s in tail['S'] if s['t_us'] > end_us]
    # Field 'run' of the periodic S record is the active flag. E carries the run id.
    idle = next((s['t_us'] for s in status if s['run'] == 0), None)
    last_read = max((e['t_before'] for e in tail['E'] if e['run_id'] == int(run)), default=None)
    ok = (idle is not None and not tail['bad'] and (last_read is None or last_read < idle)
          and all(s['run'] == 0 for s in status if s['t_us'] >= idle))
    return dict(idle_status_esp_us=idle, last_tail_read_esp_us=last_read, idle_tail_ok=ok)


def ack_result(meta, events, reason):
    t_send = first_stop(meta, reason)
    if t_send is None:
        return dict(ok=False, conclusive=False, why=f"no sent 'STOP {reason}' in meta.json stop_udp")
    starts = [i for i, (t, line) in enumerate(events) if t <= t_send and line.startswith('#run_start,')]
    if not starts:
        return dict(ok=False, conclusive=False, t_send_us=t_send, why='no #run_start before the STOP')
    start = starts[-1]
    run = kv_of(events[start][1])['run']
    res = dict(t_send_us=t_send, run=run, reason=reason, ack_max_us=ACK_MAX_US)
    for i in range(start + 1, len(events)):
        t, line = events[i]
        if line.startswith('#run_start,'):
            break
        if line.startswith('#run_end,'):
            kv = kv_of(line)
            if kv['run'] == run:
                res.update(idle_tail(events, i, int(kv['timestamp_us']), run))
                res.update(t_rx_us=t, run_end_reason=kv['reason'], ack_us=t - t_send)
                why = []
                if kv['reason'] != reason:
                    why.append(f"#run_end reason={kv['reason']!r}, expected {reason!r}")
                if not 0 < t - t_send <= ACK_MAX_US:
                    why.append(f'ACK {t - t_send} us outside (0; {ACK_MAX_US}]')
                return dict(res, ok=not why, conclusive=True, why='; '.join(why))
    return dict(res, ok=False, conclusive=True, why=f'no #run_end of run {run}: STOP not acknowledged')


def _make_dir(path):
    if os.path.exists(path) and os.listdir(path):
        raise InputError(f'{path} exists and is not empty: one check, one folder')
    os.makedirs(path, exist_ok=True)


def cmd_ack(a):
    meta = _load_json(a.stop)
    ev = os.path.join(a.capture, 'esp32_events.txt')
    if not os.path.isfile(ev):
        raise InputError(f'{ev}: no events file')
    res = ack_result(meta, read_events(ev), a.reason)
    res.update(stop_meta=os.path.abspath(a.stop), capture=os.path.abspath(a.capture))
    if meta.get('run_id'):
        res['run_id'] = meta['run_id']
    _make_dir(a.out)
    with open(os.path.join(a.out, 'ack.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    print(f"#ack,ok={int(res['ok'])},ack_us={res.get('ack_us')},why={json.dumps(res.get('why', ''), ensure_ascii=True)}")
    return stm.report_result(PASS if res['ok'] else (FAIL if res['conclusive'] else INCONCLUSIVE))


COLS = ('chuc_nang', 'lan', 'gio', 'mong_doi', 'quan_sat', 'ket_qua', 'bang_chung', 'ack', 'luot')


def _load_json(path):
    with open(path, encoding='utf-8') as f:
        obj = json.load(f)
    if not isinstance(obj, dict):
        raise InputError(f'{path}: expected a JSON object')
    return obj


def check_row(r, base, window=None):
    """[why] of one table row (empty = the row's checks pass)."""
    why = []
    if r['chuc_nang'] not in FUNCS or r['ket_qua'] not in ('dung', 'sai'):
        raise InputError(f"table row: invalid chuc_nang/ket_qua {r['chuc_nang']!r}/{r['ket_qua']!r}")
    if not (r.get('quan_sat') or '').strip():
        why.append('quan_sat empty')
    wall_stamp(r['gio'])
    files = [os.path.join(base, p.strip()) for p in (r.get('bang_chung') or '').split(';') if p.strip()]
    if not files:
        raise InputError('no bang_chung')
    missing = [f for f in files if not os.path.isfile(f)]
    if missing:
        raise InputError(f'bang_chung missing: {missing}')
    metas = {p: _load_json(p) for p in files if os.path.basename(p) == 'meta.json'}
    fn = r['chuc_nang']
    if fn == 'start_stop':
        if len(metas) != 1 or not r['ack']:
            raise InputError('start_stop needs one meta.json and its ack.json')
        path, meta = next(iter(metas.items()))
        ack = _load_json(os.path.join(base, r['ack']))
        if ack.get('run_id') and meta.get('run_id'):
            same = ack['run_id'] == meta['run_id']
        else:
            same = os.path.normcase(os.path.realpath(ack['stop_meta'])) == os.path.normcase(os.path.realpath(path))
        if not same:
            raise InputError(f"{r['ack']}: STOP belongs to another meta.json")
        if type(ack['ok']) is not bool:
            raise InputError(f"{r['ack']}: invalid ok")
        if not ack['ok']:
            why.append('start_stop: no ok ack.json (STOP ACK <= 100 ms)')
        else:
            if ack['reason'] != 'panel':
                why.append('start_stop: STOP source is not panel')
            if not meta['stop_request_us'] <= meta['plant_zero_us'] <= ack['t_send_us'] <= ack['t_rx_us']:
                why.append('start_stop: plant zero and STOP ACK out of order')
            if ack['idle_tail_ok'] is not True:
                why.append('start_stop: no idle tail after #run_end')
    elif fn == 'chon_cau_hinh':
        if not any(m['test'] == r.get('mong_doi') for m in metas.values()):
            why.append(f"chon_cau_hinh: no meta.json with test {r.get('mong_doi')!r}")
    elif fn == 'bao_loi' and r.get('luot') == 't2':
        # TS-15 (THESIS 07/12, Q10 (a)): during the T2 run Liam presses START or RESET DUT on the panel, the daemon
        # refuses it (RES_BUSY); the evidence is the daemon log line '#start_refused' at the row's time
        if not refused_near(files, r['gio'], window):
            why.append(f"bao_loi t2: no '#start_refused' line in the evidence within {REFUSED_TOL_S} s of gio")
    elif fn == 'bao_loi':
        if not any(m.get('error') or m.get('outcome') == 'error' for m in metas.values()):
            why.append('bao_loi: no meta.json with an error')
    return why


def refused_near(files, gio, window):
    """Use wall time to identify the press, and the daemon clock to score it (TS-15)."""
    g, _ = wall_stamp(gio)
    for f in files:
        if f.endswith('.json'):
            continue
        with open(f, encoding='utf-8') as fh:
            for line in fh:
                _, tag, fields = line.partition('#start_refused,')
                if not tag:
                    continue
                kv = kv_of(tag + fields)
                if kv['source'] != 'panel' or kv['reason'] != 'PC':
                    continue
                w, _ = wall_stamp(kv['wall'])
                gg = g.replace(tzinfo=w.tzinfo) if g.tzinfo is None else g
                if abs((w - gg).total_seconds()) <= REFUSED_TOL_S and window[0] <= int(kv['t_mono_us']) <= window[1]:
                    return True
    return False


def wall_stamp(value):
    """An ISO wall time truncated to the written unit, and that unit in microseconds."""
    match = re.fullmatch(r'\d{4}-\d\d-\d\d[T ]\d\d:\d\d:\d\d(?:[.,](\d{1,6}))?(?:Z|[+-]\d\d:\d\d)?',
                         value)
    if not match:
        raise InputError(f'invalid ISO wall time: {value!r}')
    return datetime.datetime.fromisoformat(value), 10 ** (6 - len(match[1] or ''))


def t2_capture(capture):
    """Bind the logger's commands and the available firmware markers to the PC-started run."""
    with open(os.path.join(capture, 'capture.yaml'), encoding='utf-8') as f:
        # Preserve the written resolution even for an unquoted YAML timestamp.
        cap = yaml.load(f, Loader=yaml.BaseLoader)
    if (cap['profile'], cap['duration_s'], cap['auto_end']) != ('heavy', '610', '0'):
        raise InputError(f'{capture}: expected heavy,610,no-auto-end')
    cap['t0_rx_us'] = int(cap['t0_rx_us'])
    marks = stm.run_marks(os.path.join(capture, 'esp32_events.txt'))
    if marks['_problem'] or marks['_run'] is None:
        raise InputError(f'{capture}: expected one ESP32 run')
    for name in ('run_start', 'run_end'):
        mark, raw = marks.get(name), cap.get(name)
        if (name == 'run_end' and mark is None and cap.get('result') == 'no_run_end'
                and (raw is None or raw == {'line': '', 't_rx_us': 'null'})):
            continue
        if (mark is None or not isinstance(raw, dict) or not isinstance(raw['line'], str)
                or not raw['line'].startswith('#' + name + ',')
                or kv_of(raw['line']) != mark['kv']
                or int(raw['t_rx_us']) != mark['t_rx']):
            raise InputError(f'{capture}: #{name} differs from esp32_events.txt')
    start, end = marks['run_start']['kv'], marks.get('run_end')
    if ((start['profile'], start['duration_s'], start['auto_end']) != ('heavy', '610', '0')
            or (end is not None and end['kv']['reason'] != 'pi_stop')):
        raise InputError(f'{capture}: wrong ESP32 run configuration or end reason')
    rs = marks['run_start']['t_rx']
    starts, stops = [], []
    for c in cap['commands']:
        if not isinstance(c['cmd'], str):
            raise InputError(f'{capture}: expected a command string')
        words = c['cmd'].split()
        if words[:4] == ['START', 'heavy', '610', '0']:
            starts.append(int(c['t_us']))
        elif words == ['STOP', 'pi_stop']:
            stops.append(int(c['t_us']))
        else:
            raise InputError(f"{capture}: unexpected command {c['cmd']!r}")
    if not starts or not stops or not cap['t0_rx_us'] <= min(starts) <= max(starts) <= rs:
        raise InputError(f'{capture}: missing or misplaced START/STOP')
    stop = min(stops)
    if (stop < rs + 610_000_000 or (end is not None and stop >= end['t_rx'])
            or cap.get('pi_stop_reason', 'pi_stop') != 'pi_stop'):
        raise InputError(f'{capture}: STOP pi_stop does not close this 610 s run')
    return cap, marks, stop


def check_step_identity(path, capture):
    """Match the run_hil outputs to the named logger capture, on the Pi or in a copied bench session."""
    meta = _load_json(path + '.json')
    if meta.get('csv_sha256') != t2.file_sha256(path):
        raise InputError(f'{path}: content differs from csv_sha256 of {path}.json (CSV of another run, or a '
                         'step log written before run_hil.py recorded the digest)')
    argv = meta.get('argv')
    if (not isinstance(argv, list) or not argv or not all(isinstance(a, str) for a in argv)
            or PurePosixPath(argv[0]).name != 'run_hil.py'):
        raise InputError(f'{path}.json: expected run_hil.py argv')
    steps, frames = t2._opt(argv, '--step-log'), t2._opt(argv, '--frame-log')
    if len(steps) != 1 or PurePosixPath(steps[0]).name != Path(path).name:
        raise InputError(f'{path}: CSV name differs from run_hil.py --step-log {steps}')
    cap_dir = Path(capture).resolve()
    name = cap_dir.name.removesuffix('_esp')
    if not name or not cap_dir.name.endswith('_esp'):
        raise InputError(f'{capture}: expected the bench capture <run>_esp')
    frame_name = name + '_frames.npz'
    if frames == [(cap_dir.parent / frame_name).as_posix()]:
        return  # Original Pi directory: hil_bench_session created both outputs side by side.
    if cap_dir.parent.name != 'pi':
        raise InputError(f'{path}: no bench session ties --step-log to {capture}')
    session = _load_json(cap_dir.parent.parent / 'session.json')
    runs = [r for r in session['runs'] if r['name'] == name]
    if len(runs) != 1:
        raise InputError(f'{capture}: expected one run named {name} in session.json')
    s06 = runs[0]['s06']
    if (s06['profile'], s06['duration'], s06['no_auto_end']) != ('heavy', 610, True):
        raise InputError(f'{capture}: bench run {name} is not heavy,610,no-auto-end')

    # Pi paths in the PC command may still use the SSH user's home; sys.argv has shell-expanded paths.
    def pi_path(value):
        p = PurePosixPath(value)
        if p.parts[:1] == ('~',):
            host = session['host']
            if not isinstance(host, str) or '@' not in host:
                raise InputError(f'{capture}: cannot resolve Pi home for {value}')
            user = host.split('@', 1)[0]
            home = PurePosixPath('/root') if user == 'root' else PurePosixPath('/home', user)
            return home.joinpath(*p.parts[1:])
        return p

    planned = t2._opt(shlex.split(runs[0]['args']), '--step-log')
    if (len(planned) != 1 or pi_path(planned[0]) != PurePosixPath(steps[0])
            or frames != [str(pi_path(session['pi_dir']) / frame_name)]):
        raise InputError(f'{path}: run_hil.py outputs differ from bench run {name} in {capture}')


def esp_coverage(capture, marks, stop):
    """§4.3(3): use source time for DATA coverage and Pi receive time for the 610 s duration."""
    path = os.path.join(capture, 'esp32_data.txt')
    data, _, malformed, _ = esp.parse_data(read_events(path))
    rs = marks['run_start']
    lo = int(rs['kv']['first_data_seq'])
    if 'run_end' in marks:
        end = marks['run_end']
        hi = int(end['kv']['last_data_seq'])
        ts = [int(rs['kv']['timestamp_us']), *(r['ts'] for r in data if lo <= r['seq'] <= hi),
              int(end['kv']['timestamp_us'])]
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        duration = end['t_rx'] - rs['t_rx']
        return dict(duration_rx_us=duration, max_gap_us=max(gaps), data_rows=len(ts) - 2,
                    ok=(not malformed and len(ts) > 2 and min(gaps) >= 0 and max(gaps) <= esp.DATA_GAP_US
                        and 610_000_000 <= duration <= 610_000_000 + esp.T9_ACK_US))
    # S6T9-R3-3: without #run_end the coverage law reaches the Pi STOP command (§4.3 V2-1); a loss already
    # seen there stays a failure, only a clean partial prefix is inconclusive. S6T9-R4-1: only rows received
    # up to STOP count (a malformed row of the idle tail after STOP is outside the window). S6T9-R3-3 (vòng 4):
    # the DATA rows carry the logger counters log_qdrop / log_send_err; a rise inside the window is a loss seen
    # even when #run_end and #run_stats are both missing (§4.3 điều 4, Z19).
    data, _, malformed, _ = esp.parse_data([e for e in read_events(path) if e[0] <= stop])
    rows = [r for r in data if r['seq'] >= lo]
    ts = [int(rs['kv']['timestamp_us']), *(r['ts'] for r in rows)]
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    rise = [k for k in ('qdrop', 'send_err') if any(b[k] > a[k] for a, b in zip(rows, rows[1:]))]
    bad = bool(malformed) or bool(rise) or any(g < 0 or g > esp.DATA_GAP_US for g in gaps)
    return dict(max_gap_us=max(gaps) if gaps else None, data_rows=len(ts) - 1, malformed_to_stop=malformed,
                data_counter_rise=rise, ok=False if bad else None, why='missing #run_end (§4.3)')


def view_counts(rows, cap, window):
    """Min/max possible number of views. All rows share the same truncated logger wall-time anchor."""
    wall0, unit0 = wall_stamp(cap['started_wall'])
    w0, w1 = window
    certain, possible, edge = [], [], []
    for row in rows:
        g, unit = wall_stamp(row['gio'])
        if g.tzinfo is None:
            g = g.replace(tzinfo=wall0.tzinfo)
        t = cap['t0_rx_us'] + (g - wall0) // datetime.timedelta(microseconds=1)
        # With an anchor offset d in [0, unit0), the press spans [t-d, t-d+unit-1].
        # These are the offsets for which that span is wholly/partly inside the scored window.
        sure = (max(0, t + unit - 1 - w1), min(unit0 - 1, t - w0))
        maybe = (max(0, t - w1), min(unit0 - 1, t + unit - 1 - w0))
        certain.append(sure)
        possible.append(maybe)
        if maybe[0] <= maybe[1] and sure != (0, unit0 - 1):
            edge.append(f"xem_trang_thai {row['lan']}")

    # Counts can change only at the ends of these integer intervals.
    def counts(intervals):
        offsets = {0}
        for a, b in intervals:
            if a <= b:
                offsets.add(a)
                if b + 1 < unit0:
                    offsets.add(b + 1)
        return [sum(a <= d <= b for a, b in intervals) for d in offsets]

    return min(counts(certain)), max(counts(possible)), edge


def score_t2(rows, cap, marks, window, stop, args):
    good = [r for r in rows if r['luot'] == 't2' and r['dat']]
    views = [r for r in good if r['chuc_nang'] == 'xem_trang_thai']
    low, high, edge = view_counts(views, cap, window)
    counts = dict(xem_trang_thai=low, bao_loi=sum(r['chuc_nang'] == 'bao_loi' for r in good))
    failures, uncertain = [], []
    if any(r['luot'] == 't2' and r['ket_qua'] == 'sai' for r in rows):
        failures.append('T2: thao tác sai')
    if counts['bao_loi'] < T2_NEED['bao_loi']:
        failures.append('T2 bao_loi: no panel refusal by PC ownership in the scored 10 min')
    if high < T2_NEED['xem_trang_thai']:
        failures.append('T2 xem_trang_thai: fewer than three views in the scored 10 min')
    elif low < T2_NEED['xem_trang_thai']:
        uncertain.append('chua_ket_luan')
    h2_window = (window[0], stop + 1_000_000)
    check_step_identity(args.steps_t2, args.capture_t2)
    h2 = t2.check_run(args.steps_t2, window_us=h2_window)
    cover = esp_coverage(args.capture_t2, marks, stop)
    cover['loss_counters'] = lost = marks['_losses']      # #run_end / #run_stats counters > 0 (s06_stream.run_marks)
    if cover['ok'] is False:
        failures.append('T2: ESP32 duration or DATA coverage (§4.3)')
    if lost:
        failures.append('T2: ESP32 loss counters (Z19): ' + ', '.join(lost))
    if cover['ok'] is None:
        uncertain.append('khong_du_dieu_kien')
    if h2['status'] in ('fail', 'fail_data_loss'):
        failures.append('T2 H2: ' + h2['status'])
    elif h2['status'] == 'too_short':
        uncertain.append('khong_du_dieu_kien')
    elif h2['status'] == 'inconclusive':
        uncertain.append('chua_ket_luan')
    result = dict(window_us=window, counts=counts, max_views=high, need=T2_NEED, near_edge=edge,
                  stop_us=stop, h2_window_us=h2_window, h2=h2, esp32_coverage=cover, ok=not (failures or uncertain),
                  note='V10: nếu đạt, chỉ kết luận không thấy lỡ hạn trong 10 phút có panel. '
                       'H2 gồm tới STOP + 1 s. START nằm trước đoạn chấm.')
    return result, failures, uncertain


def cmd_bang(a):
    if bool(a.capture_t2) != bool(a.steps_t2):
        raise InputError('--capture-t2 and --steps-t2 are required together')
    base = os.path.dirname(os.path.abspath(a.table))
    with open(a.table, newline='', encoding='utf-8') as f:
        rd = csv.DictReader(f, strict=True)
        miss = [c for c in COLS if c not in (rd.fieldnames or [])]
        if miss:
            raise InputError(f'{a.table}: columns missing {miss}')
        rows = list(rd)
    window = None
    if a.capture_t2:
        cap, marks, stop = t2_capture(a.capture_t2)
        rs = marks['run_start']['t_rx']
        window = (rs + T2_SKIP_S * 1_000_000, rs + (T2_SKIP_S + T2_SCORED_S) * 1_000_000)
    elif any(r['luot'] == 't2' for r in rows):
        raise InputError('table has T2 rows: supply --capture-t2 and --steps-t2')
    out_rows = []
    for r in rows:
        if None in r or None in r.values() or r['luot'] not in ('', 't2'):
            raise InputError(f'invalid T9 table row: {r}')
        why = check_row(r, base, window)
        out_rows.append(dict(r, kiem=why, dat=(not why and r['ket_qua'] == 'dung')))
    funcs = {}
    for fn in FUNCS:
        mine = [r for r in out_rows if r['chuc_nang'] == fn and r.get('luot') != 't2']
        good = sum(1 for r in mine if r['dat'])
        bad = [r['lan'] for r in out_rows if r['chuc_nang'] == fn and r['ket_qua'] == 'sai']
        funcs[fn] = dict(dung_da_kiem=good, sai=bad, ok=good >= N_PER_FUNC and not bad)
    res = dict(funcs=funcs, rows=out_rows, n_per_func=N_PER_FUNC)
    why = [f'{fn}: {v["dung_da_kiem"]} dung/{N_PER_FUNC}, sai {v["sai"]}' for fn, v in funcs.items() if not v['ok']]
    why += [f"row {r['chuc_nang']} {r['lan']}: {'; '.join(r['kiem'])}" for r in out_rows
            if r['kiem'] and r['luot'] != 't2']
    uncertain = []
    if a.capture_t2:
        res['t2'], failures, uncertain = score_t2(out_rows, cap, marks, window, stop, a)
        why.extend(failures)
        print(res['t2']['note'])
    code = FAIL if why else INCONCLUSIVE if uncertain else PASS
    res['ok'] = code == PASS
    why.extend(dict.fromkeys(uncertain))
    res['why'] = why
    _make_dir(a.out)
    with open(os.path.join(a.out, 't9_bang.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1, ensure_ascii=False)
    for fn, v in funcs.items():
        print(f"{'dat ' if v['ok'] else 'KHONG'} {fn}: {v['dung_da_kiem']} dung da kiem, sai {v['sai']}")
    print(f"#t9_bang,ok={int(res['ok'])},why={json.dumps(why, ensure_ascii=True)}")
    return stm.report_result(code, uncertain)


def main(argv=None):
    for s in (sys.stdout, sys.stderr):
        try:
            s.reconfigure(encoding='utf-8', errors='replace')
        except (AttributeError, ValueError):
            pass
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('ack')
    p.add_argument('--stop', required=True, help="meta.json of the panel run (daemon, 'stop_udp')")
    p.add_argument('--capture', required=True, help='s06_logger folder of the run (esp32_events.txt)')
    p.add_argument('--reason', default='panel', help="reason word of the STOP (default 'panel')")
    p.add_argument('--out', required=True)
    p = sub.add_parser('bang')
    p.add_argument('--table', required=True)
    p.add_argument('--capture-t2', help='s06_logger folder of the T2 run with the panel')
    p.add_argument('--steps-t2', help='run_hil.py step log of the same T2 run')
    p.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    try:
        return cmd_ack(a) if a.cmd == 'ack' else cmd_bang(a)
    except (InputError, OSError, ValueError, KeyError, TypeError, IndexError, csv.Error, yaml.YAMLError) as e:
        print(f'#loi,{type(e).__name__}: {e}', file=sys.stderr)
        return BAD


if __name__ == '__main__':
    sys.exit(main())
