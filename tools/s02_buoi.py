#!/usr/bin/env python3
"""
s02_buoi.py: check an S02 floor-session plan (clips, manifest, recording order, runs.csv), suggest the
classification of its runs without touching runs.csv, and report floor-mark shifts after the drift step.

Plan format `s02_buoi_ke_hoach_v1`:

    {"format": "s02_buoi_ke_hoach_v1",
     "buoi": "buoi1",                 # session folder name under the run dir
     "ngay": "2026-12-01",
     "khoa_s7": "<path>", "moc": "<path>", "hang_so_de_xuat": "<path>", "hang_so_khoa": "<path>",
     "calib": {"zc": 2.632, "plumb": "-0.4802,-0.0329", "car_side": 0.1445, "tag_h": 0.124175},
     "chung": {"a6": "<path>", "xoay_hc": "<path>", "xoay": "<path, optional>"},
     "gate_c8": "<path to gate_c8.json>",
     "thu_tu_clip": "thu_tu_clip.csv",          # optional key
     "doan": {"doan1": {"H_a": "H1a", "H_b": "H1b", "H_m": "H1m", "H_z": "H1z",
                        "thu_tu": ["H1a", "H1b", "HC_goc_s02_1", "A-L1_PID_r1", "H1m", "A-C2_PID_r1", "H1z"]}},
     "clip": {"H1a": "video/run01_AAAA0001.MOV"},
     "clip_ten": {"H1a": "AAAA0001"},
     "luot": [{"luot": "A-L1_PID_r1", "run_id": "A-L1_PID_r1", "doan": "doan1", "log": "logs/A-L1_PID_r1.csv",
               "thao_tac": "<optional: operator error text from the session log>"}],
     "luot_ke_banh": [{"run_id": "A-K1_PID_r1", "log": "logs/A-K1_PID_r1.csv"}],
     "hc": [{"ten": "HC_goc_s02_1", "doan": "doan1", "pi": "pi/HC_goc_s02_1", "goc_a": true}],
     "video_them": [],
     "moc_bao": [10],
     "dung_lai": {"track1": "track33"}}

Request: CLAUDE_THESIS 03_CODE/docs/2026-11-29_Yeu_cau_code_S02_chuoi_sau_buoi_v1.md ("Dau vao ke hoach", "goi y phan
loai", step "t4, drift": mark 10); used by the session chain 05_DATA/results/S02/_quy_trinh/chay_buoi_s02.py.
Paths of the plan: clip, hc[].pi, thu_tu_clip and video/manifest_usb.csv under the session folder (--buoi-dir, default
<run-dir>/<buoi>); luot[].log, luot_ke_banh[].log and runs.csv under --run-dir; khoa_s7, moc, hang_so_*, chung.*,
gate_c8 absolute or under --goc-c8.

kiem: the problems of a plan (kiem_ke_hoach), exit 1 when any:
  K1 format; K2 the keys and their types; K3 every camera segment has H_a, H_b, H_m, H_z, four different clips;
  K4 thu_tu starts with H_a, H_b, ends with H_z, H_m in between; K5 no clip twice, every clip of thu_tu is an H clip,
  a run or an HC clip of that segment; K6 every run has luot, run_id, log, doan and is in the thu_tu of its segment;
  K7 exactly one HC clip marked goc_a (a session without a segment: no HC, no floor run), every HC in its thu_tu, its
  pi folder there; K8 every run is exactly one row of runs.csv (run_id, file = log), platform real, condition floor
  (luot) or lifted (luot_ke_banh), no row twice; K9 the floor runs in the order of runs.csv; K10 every clip is a file
  whose src_name is in manifest_usb.csv with the same size (--sha: the same SHA-256), one src_name one clip; K11 (with
  thu_tu_clip) every clip one row of thu_tu_clip.csv, in the same order, thu_id = run_id or the run's name / the HC
  name; K12 the shared files and the logs exist; K13 video_them placeholders; K14 moc_bao; K15 dung_lai.
goi_y: one line per run of the plan, from tools/s02_metrics.py on a temporary one-row runs.csv (the r_reason of the
  scorer) and <log>_plant_video.json; runs.csv is never written (s02_plan.py: "the operator copies the s02_metrics
  r_reason into reason"). Suggestion: thao_tac of the plan -> replaced, cause_group 3; status broken and a measuring
  fault -> none (the operator decides); broken -> broken; r_reason clock_sync_failed or camera_lost
  (s02_plan.SYSTEM_FAULTS) -> replaced, cause_group 1 (spec S02 P2-5); else completed (any other r_reason is shown).
  The suggestions are put on a copy of runs.csv (rows still empty only) and s02_plan._sync_fail_streaks is run on it:
  3 runs in a row of one test and one controller with clock_sync_failed are printed as CANH BAO (spec S02 v1.17 P2-5),
  before s02_plan.py check can see them.
moc: the shift of the given floor marks between the two clips H of a c7_calib_drift so output (shift_px.per_mark, its
  rank, marks_grown, missing_in_h1 / _h0); a report, no threshold of its own.

Commands:

    python tools/s02_buoi.py kiem --ke-hoach K.json --run-dir RUN [--buoi-dir DIR] [--goc-c8 DIR] [--sha]
    python tools/s02_buoi.py goi_y --ke-hoach K.json --run-dir RUN --out HINTS.csv
    python tools/s02_buoi.py moc --drift DRIFT.json --id 10 [--id N ...] --out REPORT.json

Last line: #ket_qua,ma=0 ok / 1 plan problems / 2 error.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import re
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

FORMAT = 's02_buoi_ke_hoach_v1'
VAI_H = ('H_a', 'H_b', 'H_m', 'H_z')
THEM_KEYS = ('f7_goc', 'a6', 'xoay', 'xoay_hc')
MOC_BAO = (3, 11)                    # SC1-16 (Sol 02/12): marks next to the A-C circle of S02 v1.23 (was 10)


def _slash(p):
    return str(p).replace('\\', '/')


def _abs(p):
    p = _slash(p)
    return os.path.isabs(p) or p[1:3] == ':/'


def _join(base, rel):
    rel = _slash(rel)
    return rel if _abs(rel) else _slash(os.path.join(base, rel))


def _sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def doc_ke_hoach(path):
    """The plan dict; ValueError when the file is not a JSON object of FORMAT."""
    try:
        with open(path, encoding='utf-8') as f:
            k = json.load(f)
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path}: not JSON ({exc})') from exc
    if not isinstance(k, dict):
        raise ValueError(f'{path}: not a JSON object')
    if k.get('format') != FORMAT:
        raise ValueError(f'{path}: format is not {FORMAT}')
    return k


def _is_nonempty_str(x):
    return isinstance(x, str) and bool(x.strip())


def _plan_order(k):
    return [(d, t) for d, x in k['doan'].items() for t in x['thu_tu']]


def _floor_entries(k):
    return list(k.get('luot') or [])


def _lifted_entries(k):
    return list(k.get('luot_ke_banh') or [])


def _csv_rows(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def ghep_runs(k, runs):
    """Match the plan's floor and lifted runs to runs.csv rows (rule K8).

    Returns (pairs, problems); pairs are (entry, zero-based row index, 'floor'|'lifted').
    """
    pairs, problems = [], []
    for kind, entries, want_cond in (('floor', _floor_entries(k), 'floor'), ('lifted', _lifted_entries(k), 'lifted')):
        for e in entries:
            label = e.get('luot') or e.get('run_id') or '?'
            rid, log = str(e.get('run_id') or ''), _slash(e.get('log') or '')
            hit = [i for i, r in enumerate(runs) if (r.get('run_id') or '') == rid and _slash(r.get('file') or '') == log]
            if len(hit) != 1:
                problems.append(f'{kind} run {label}: run_id {rid} with file {log} matches {len(hit)} runs.csv rows, exactly one needed')
                continue
            i = hit[0]
            r = runs[i]
            if (r.get('platform') or '').strip().lower() != 'real':
                problems.append(f'{kind} run {label}: runs.csv platform {r.get("platform")!r} is not real')
            if (r.get('condition') or '').strip() != want_cond:
                problems.append(f'{kind} run {label}: runs.csv condition {r.get("condition")!r} is not {want_cond}')
            pairs.append((e, i, kind))
    seen = {}
    for e, i, kind in pairs:
        if i in seen:
            problems.append(f'runs.csv row {i + 2} is claimed by both {seen[i]} and {e.get("luot") or e.get("run_id")}')
        seen[i] = e.get('luot') or e.get('run_id')
    return pairs, problems


def _k1(k):
    if not isinstance(k, dict) or k.get('format') != FORMAT:
        return [f'format is not {FORMAT}']
    return []


def _k2(k):
    out = []
    for x in ('buoi', 'ngay'):
        if not _is_nonempty_str(k.get(x)):
            out.append(f'{x}: missing or not a non-empty string')
    for x in ('doan', 'clip', 'clip_ten', 'calib', 'chung'):
        if not isinstance(k.get(x), dict):
            out.append(f'{x}: missing or not an object')
    for x in ('luot', 'hc'):
        if not isinstance(k.get(x), list):
            out.append(f'{x}: missing or not a list')
    if isinstance(k.get('calib'), dict):
        for x in ('zc', 'plumb', 'car_side', 'tag_h'):
            if x not in k['calib']:
                out.append(f'calib lacks {x}')
    if isinstance(k.get('chung'), dict):
        for x in ('a6', 'xoay_hc'):
            if x not in k['chung']:
                out.append(f'chung lacks {x}')
    for x in ('khoa_s7', 'moc', 'hang_so_de_xuat', 'hang_so_khoa', 'gate_c8'):
        if not _is_nonempty_str(k.get(x)):
            out.append(f'{x}: missing or not a non-empty string')
    if isinstance(k.get('doan'), dict):
        for d, x in k['doan'].items():
            if not isinstance(x, dict) or not isinstance(x.get('thu_tu'), list):
                out.append(f'doan {d}: missing list thu_tu')
    return out


def _roles_ok(x):
    return all(_is_nonempty_str(x.get(v)) for v in VAI_H) and len({x.get(v) for v in VAI_H}) == 4


def _k3(k):
    out = []
    for d, x in k['doan'].items():
        missing = [v for v in VAI_H if not _is_nonempty_str(x.get(v))]
        names = [x.get(v) for v in VAI_H]
        if missing:
            out.append(f'doan {d}: missing {missing} (each camera segment needs H_a, H_b, H_m, H_z)')
        elif len(set(names)) != 4:
            out.append(f'doan {d}: H_a, H_b, H_m, H_z must be four different clips ({names}) '
                       '(each camera segment needs H_a, H_b, H_m, H_z)')
    return out


def _k4(k):
    out = []
    for d, x in k['doan'].items():
        if not _roles_ok(x):
            continue
        tt = x['thu_tu']
        if not tt or tt[0] != x['H_a'] or len(tt) < 2 or tt[1] != x['H_b'] or tt[-1] != x['H_z'] or x['H_m'] not in tt[2:-1]:
            out.append(f'doan {d}: thu_tu order must be H_a, H_b, ..., H_m, ..., H_z')
    return out


def _k5(k):
    out = []
    used = {}
    luot = {(r.get('luot'), r.get('doan')) for r in _floor_entries(k) if isinstance(r, dict)}
    hc = {(h.get('ten'), h.get('doan')) for h in k.get('hc') or [] if isinstance(h, dict)}
    for d, x in k['doan'].items():
        roles = {x.get(v) for v in VAI_H}
        seen = set()
        for t in x['thu_tu']:
            if t in seen:
                out.append(f'doan {d}: clip {t} twice in thu_tu')
            seen.add(t)
            if t in used:
                out.append(f'clip {t}: in two segments ({used[t]} and {d})')
            used.setdefault(t, d)
            if t not in roles and (t, d) not in luot and (t, d) not in hc:
                out.append(f'doan {d}: unknown clip {t} in thu_tu')
    return out


def _k6(k):
    out, names = [], set()
    for r in _floor_entries(k):
        if not isinstance(r, dict):
            out.append('a luot entry is not an object')
            continue
        label = r.get('luot') or '?'
        for x in ('luot', 'run_id', 'log', 'doan'):
            if not _is_nonempty_str(r.get(x)):
                out.append(f'luot {label}: {x} missing or empty')
        if r.get('doan') in k['doan'] and _is_nonempty_str(r.get('luot')):
            if r['luot'] not in k['doan'][r['doan']]['thu_tu']:
                out.append(f'luot {label}: not in thu_tu of doan {r["doan"]}')
        elif _is_nonempty_str(r.get('doan')):
            out.append(f'luot {label}: doan {r.get("doan")} does not exist')
        if r.get('luot') in names:
            out.append(f'luot {label}: luot name twice')
        names.add(r.get('luot'))
    return out


def _k7(k, buoi_dir):
    out = []
    if not k['doan']:
        if k.get('hc'):
            out.append('hc must be empty in a lifted-only session (no doan)')
        if k.get('luot'):
            out.append('luot must be empty in a lifted-only session (no doan)')
        return out
    if sum(1 for h in k['hc'] if isinstance(h, dict) and h.get('goc_a') is True) != 1:
        out.append('hc: exactly one entry needs goc_a true')
    for h in k['hc']:
        if not isinstance(h, dict):
            out.append('an hc entry is not an object')
            continue
        label = h.get('ten') or '?'
        for x in ('ten', 'doan', 'pi'):
            if not _is_nonempty_str(h.get(x)):
                out.append(f'hc {label}: {x} missing or empty')
        if h.get('doan') in k['doan']:
            if h.get('ten') not in k['doan'][h['doan']]['thu_tu']:
                out.append(f'hc {label}: not in thu_tu of doan {h["doan"]}')
        elif _is_nonempty_str(h.get('doan')):
            out.append(f'hc {label}: doan {h.get("doan")} does not exist')
        if _is_nonempty_str(h.get('pi')) and not os.path.isdir(os.path.join(buoi_dir, _slash(h['pi']))):
            out.append(f'hc {label}: {os.path.join(buoi_dir, _slash(h["pi"]))} is not a directory')
    return out


def _k8(k, run_dir):
    path = os.path.join(run_dir, 'runs.csv')
    try:
        rows = _csv_rows(path)
    except OSError:
        return [f'{path}: missing or unreadable runs.csv']
    if not rows or not all(c in rows[0] for c in ('run_id', 'file', 'platform', 'condition')):
        return [f'{path}: runs.csv lacks columns run_id, file, platform, condition']
    pairs, out = ghep_runs(k, rows)
    return out + _k8_log_khop(run_dir, rows, pairs)


CTRL_LOG = {'PID': 'PID', 'ADRC': 'LADRC'}              # '#gain ... ctrl=' of the firmware -> runs.csv controller


def _last_kv(path, tag):
    """key=value dict of the last line of path holding tag (text before the tag dropped), or None."""
    hit = None
    with open(path, encoding='utf-8', errors='replace') as f:
        for ln in f:
            i = ln.find(tag)
            if i >= 0 and ln[i:].split(',', 1)[0] == tag:
                hit = ln[i:].strip()
    return None if hit is None else dict(x.split('=', 1) for x in hit.split(',')[1:] if '=' in x)


def _k8_log_khop(run_dir, rows, pairs):
    """SC1-5 (Sol 02/12): a log that exists must be the run's own: the controller of its '#gain' line and the test of
    the sender's '#s02_end' line agree with the runs.csv row (two logs swapped in runs.csv are caught)."""
    out = []
    for e, i, kind in pairs:
        row = rows[i]
        log = row.get('file') or ''
        if not _abs(log):
            log = os.path.join(run_dir, log)
        ev = log + '.events.txt'
        if os.path.isfile(ev):
            g = _last_kv(ev, '#gain')
            got = CTRL_LOG.get((g or {}).get('ctrl', ''), (g or {}).get('ctrl', ''))
            if g is not None and got != row.get('controller'):
                out.append(f"K8: {row.get('run_id')}: log {log} has #gain ctrl={g.get('ctrl')}, runs.csv controller "
                           f"{row.get('controller')}")
        snd = os.path.splitext(log)[0] + '_sender.txt'
        if os.path.isfile(snd):
            end = _last_kv(snd, '#s02_end')
            if end is not None and end.get('test') != row.get('test_id'):
                out.append(f"K8: {row.get('run_id')}: sender {snd} has test={end.get('test')}, runs.csv test_id "
                           f"{row.get('test_id')}")
    return out


def _k9(k, run_dir):
    try:
        rows = _csv_rows(os.path.join(run_dir, 'runs.csv'))
    except OSError:
        return []
    pairs, problems = ghep_runs(k, rows)
    if problems:
        return []
    ix = {}
    for e, i, kind in pairs:
        if kind == 'floor':
            ix[e.get('luot')] = i
    seq = [ix[t] for d, t in _plan_order(k) if t in ix]
    if any(b <= a for a, b in zip(seq, seq[1:])):
        return [f'recording order: runs.csv row indices {seq} do not strictly increase in plan order']
    return []


def _manifest(buoi_dir):
    path = os.path.join(buoi_dir, 'video', 'manifest_usb.csv')
    try:
        rows = _csv_rows(path)
    except OSError:
        return None, [f'{path}: missing manifest']
    if not rows or not all(c in rows[0] for c in ('src_name', 'bytes', 'sha256')):
        return None, [f'{path}: manifest lacks columns src_name, bytes, sha256']
    return rows, []


def _k10(k, buoi_dir, sha=False):
    rows, out = _manifest(buoi_dir)
    if rows is None:
        return out
    by_src = {}
    for r in rows:
        by_src.setdefault((r.get('src_name') or '').strip(), []).append(r)
    src_owner = {}
    for d, x in k['doan'].items():
        for t in x['thu_tu']:
            rel = k['clip'].get(t)
            if not _is_nonempty_str(rel):
                out.append(f'clip {t}: no clip path in the plan')
                continue
            path = os.path.join(buoi_dir, _slash(rel))
            if not os.path.isfile(path):
                out.append(f'clip {t}: missing file {path}')
                continue
            src = (k['clip_ten'].get(t) or '').strip()
            if not src:
                out.append(f'clip {t}: no clip_ten src_name')
                continue
            if src in src_owner and src_owner[src] != t:
                out.append(f'manifest src_name {src} serves both {src_owner[src]} and {t}')
            src_owner.setdefault(src, t)
            mr = by_src.get(src, [])
            if not mr:
                out.append(f'clip {t}: src_name {src} not in manifest_usb.csv')
                continue
            vals = {((r.get('sha256') or '').strip().lower(), (r.get('bytes') or '').strip()) for r in mr}
            if len(vals) != 1:
                out.append(f'manifest src_name {src}: rows disagree on sha256 or bytes')
                continue
            sha_m, nbytes = next(iter(vals))
            try:
                if os.path.getsize(path) != int(nbytes):
                    out.append(f'clip {t}: size {os.path.getsize(path)} != manifest bytes {nbytes}')
            except ValueError:
                out.append(f'manifest src_name {src}: bytes {nbytes!r} is not an integer')
            if sha and os.path.isfile(path) and _sha256(path).lower() != sha_m:
                out.append(f'clip {t}: sha256 does not match manifest src_name {src}')
    return out


def _k11(k, buoi_dir):
    if 'thu_tu_clip' not in k:
        return []
    rel = k.get('thu_tu_clip')
    path = os.path.join(buoi_dir, _slash(rel or ''))
    try:
        rows = _csv_rows(path)
    except OSError:
        return [f'{path}: missing thu_tu_clip file']
    if not rows or not all(c in rows[0] for c in ('clip', 'thu_id')):
        return [f'{path}: lacks columns clip, thu_id']
    by_clip = {}
    for i, r in enumerate(rows):
        by_clip.setdefault((r.get('clip') or '').strip(), []).append((i, r))
    out = []
    plan_ix = []
    luot = {r.get('luot'): r for r in _floor_entries(k) if isinstance(r, dict)}
    hc = {h.get('ten'): h for h in k.get('hc') or [] if isinstance(h, dict)}
    order = [t for _, t in _plan_order(k)]
    for t in order:
        src = (k['clip_ten'].get(t) or '').strip()
        hit = by_clip.get(src, [])
        if len(hit) != 1:
            out.append(f'clip {t}: src_name {src} is the clip of {len(hit)} thu_tu_clip rows, exactly one needed')
            continue
        i, row = hit[0]
        plan_ix.append(i)
        tid = (row.get('thu_id') or '').strip()
        if t in luot and tid not in (luot[t].get('run_id'), t):
            out.append(f'clip {t}: thu_id {tid} is neither run_id {luot[t].get("run_id")} nor luot {t}')
        if t in hc and tid != t:
            out.append(f'hc clip {t}: thu_id {tid} != {t}')
    if len(plan_ix) == len(order) and any(b <= a for a, b in zip(plan_ix, plan_ix[1:])):
        out.append(f'thu_tu_clip row indices {plan_ix} do not strictly increase in plan order')
    return out


def _k12(k, run_dir, goc_c8):
    out = []
    def res(p):
        return p if _abs(p) else (_slash(os.path.join(goc_c8, p)) if goc_c8 else p)
    for x in ('khoa_s7', 'moc', 'hang_so_de_xuat', 'hang_so_khoa', 'gate_c8'):
        p = res(k[x])
        if not _abs(p):
            out.append(f'{x} {k[x]}: relative path without --goc-c8')
        elif not os.path.isfile(p):
            out.append(f'{x}: missing file {p}')
    for x in ('a6', 'xoay_hc', 'xoay'):
        if x in k['chung']:
            p = res(k['chung'][x])
            if not _abs(p):
                out.append(f'chung.{x} {k["chung"][x]}: relative path without --goc-c8')
            elif not os.path.isfile(p):
                out.append(f'chung.{x}: missing file {p}')
    for e in _floor_entries(k) + _lifted_entries(k):
        if isinstance(e, dict) and _is_nonempty_str(e.get('log')):
            p = os.path.join(run_dir, _slash(e['log']))
            if not os.path.isfile(p):
                out.append(f'log of {e.get("luot") or e.get("run_id")}: missing file {p}')
    return out


def _k13(k):
    if 'video_them' not in k:
        return []
    x = k.get('video_them')
    if not isinstance(x, list) or not all(isinstance(v, str) for v in x):
        return ['video_them: not a list of strings']
    out = []
    for v in x:
        for key in re.findall(r'\{([^{}]*)\}', v):
            if key not in THEM_KEYS:
                out.append(f'video_them placeholder {{{key}}} not in {list(THEM_KEYS)}')
            if key == 'xoay' and not k['chung'].get('xoay'):
                out.append('video_them placeholder {xoay} needs chung.xoay')
    return out


def _k14(k):
    if 'moc_bao' not in k:
        return []
    x = k.get('moc_bao')
    if not isinstance(x, list) or not x or any(not isinstance(v, int) or isinstance(v, bool) for v in x):
        return ['moc_bao: not a non-empty list of ints']
    return []


def _k15(k):
    if 'dung_lai' not in k:
        return []
    x = k.get('dung_lai')
    if not isinstance(x, dict) or set(x) - {'track1'} or ('track1' in x and not _is_nonempty_str(x['track1'])):
        return ['dung_lai: the only allowed key is track1, a non-empty string']
    return []


def kiem_ke_hoach(k, run_dir, buoi_dir=None, goc_c8=None, sha=False):
    """Problems of a plan (empty list = valid). Never raises on a bad plan."""
    try:
        if not isinstance(k, dict):
            return ['plan is not a JSON object']
        run_dir = _slash(os.path.abspath(run_dir))
        buoi_dir = _slash(os.path.abspath(buoi_dir)) if buoi_dir else _slash(os.path.join(run_dir, str(k.get('buoi', ''))))
        goc_c8 = _slash(os.path.abspath(goc_c8)) if goc_c8 else None
        out = _k1(k)
        if out:
            return out
        out = _k2(k)
        if out:
            return out
        for rule in (_k3, _k4, _k5, _k6):
            try:
                out += rule(k)
            except Exception as exc:                         # noqa: BLE001 - a bad plan is reported, never raised
                out.append(f'{rule.__name__}: plan error ({type(exc).__name__}: {exc})')
        try:
            out += _k7(k, buoi_dir)
        except Exception as exc:
            out.append(f'K7: plan error ({type(exc).__name__}: {exc})')
        for rule in (_k8, _k9):
            try:
                out += rule(k, run_dir)
            except Exception as exc:
                out.append(f'{rule.__name__}: plan error ({type(exc).__name__}: {exc})')
        try:
            out += _k10(k, buoi_dir, sha)
        except Exception as exc:
            out.append(f'K10: plan error ({type(exc).__name__}: {exc})')
        try:
            out += _k11(k, buoi_dir)
        except Exception as exc:
            out.append(f'K11: plan error ({type(exc).__name__}: {exc})')
        try:
            out += _k12(k, run_dir, goc_c8)
        except Exception as exc:
            out.append(f'K12: plan error ({type(exc).__name__}: {exc})')
        for rule in (_k13, _k14, _k15):
            try:
                out += rule(k)
            except Exception as exc:
                out.append(f'{rule.__name__}: plan error ({type(exc).__name__}: {exc})')
        return out
    except Exception as exc:                                 # noqa: BLE001
        return [f'plan error ({type(exc).__name__}: {exc})']


def _cham_mot(run_dir, row):
    """Score one runs.csv row through a temporary one-row runs.csv; never writes the real runs.csv."""
    try:
        import s02_metrics
        with tempfile.TemporaryDirectory() as tmp:
            log = row['file']
            if not _abs(log):
                log = _slash(os.path.join(run_dir, log))
            one = dict(row, file=log, result='', reason='', aborted='', cause_group='', block_status='')
            with open(os.path.join(tmp, 'runs.csv'), 'w', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=list(row.keys()))
                w.writeheader()
                w.writerow(one)
            out = s02_metrics.run_dir_metrics(tmp)
            return out[0]
    except Exception as exc:                             # noqa: BLE001
        return {'loi': f'{type(exc).__name__}: {exc}'}


def goi_y_luot(o, thao_tac=''):
    """The classification suggestion of one scored run (pure rules; empty result = no suggestion)."""
    if str(thao_tac or '').strip():
        return dict(result='replaced', reason=thao_tac, cause_group='3',
                    ghi_chu='operator error from the session log (plan thao_tac), P2-5 group 3')
    if 'loi' in o:
        return dict(result='', reason='', cause_group='', ghi_chu=f'not scored: {o["loi"]}')
    broken = o.get('status') == 'broken'
    import s02_plan
    rr = str(o.get('r_reason') or '')
    fault = s02_plan._system_fault({'reason': rr})
    if broken and fault:
        return dict(result='', reason='', cause_group='',
                    ghi_chu=f'broken ({o.get("status_reason")}) and measuring fault ({rr}): operator decides (P2-5)')
    if broken:
        return dict(result='broken', reason=o.get('status_reason') or '', cause_group='', ghi_chu='')
    if o.get('metric_reason') == 'log_ngan':          # SC1-2 (Sol 02/12): the log stops before T_cmd
        return dict(result='', reason='log_ngan', cause_group='',
                    ghi_chu='log ends before T_cmd: a stopped run (P2-5 aborted), operator decides')
    if fault:
        return dict(result='replaced', reason=rr, cause_group='1',
                    ghi_chu='measuring system fault (P2-5 group 1): needs a later run of the same cell')
    note = f'r_reason {rr}: not a listed measuring fault, operator decides' if rr else ''
    return dict(result='completed', reason='', cause_group='', ghi_chu=note)


def _fmt_num(x):
    if isinstance(x, (int, float)) and not isinstance(x, bool):
        return f'{x:.6g}' if isinstance(x, float) else str(x)
    return '' if x is None else str(x)


def goi_y(k, run_dir):
    """(lines, warnings): one output line dict per matched run, in runs.csv row order."""
    import s02_plan
    run_dir = _slash(os.path.abspath(run_dir))
    with open(os.path.join(run_dir, 'runs.csv'), newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    pairs, problems = ghep_runs(k, rows)
    if problems:
        raise ValueError('\n'.join(problems))
    lines = []
    for e, i, kind in sorted(pairs, key=lambda x: x[1]):
        row = rows[i]
        try:
            o = _cham_mot(run_dir, row)
        except Exception as exc:                             # noqa: BLE001
            o = {'loi': f'{type(exc).__name__}: {exc}'}
        gy = goi_y_luot(o, e.get('thao_tac') or '')
        log = os.path.join(run_dir, _slash(row.get('file') or ''))
        vj = os.path.splitext(log)[0] + '_plant_video.json'
        vok = vreason = ''
        if os.path.isfile(vj):
            try:
                with open(vj, encoding='utf-8') as f:
                    vd = json.load(f)
                vok, vreason = str(vd.get('ok')), str(vd.get('reason') or '')
            except (OSError, ValueError):
                pass
        lines.append(dict(run_id=row.get('run_id', ''), luot=e.get('luot', '') if kind == 'floor' else '',
                          block=row.get('block', ''), test_id=row.get('test_id', ''), controller=row.get('controller', ''),
                          rep=row.get('rep', ''), condition=row.get('condition', ''),
                          result_hien_co=row.get('result', ''), reason_hien_co=row.get('reason', ''),
                          cause_group_hien_co=row.get('cause_group', ''), video_ok=vok, video_reason=vreason,
                          status_metrics=o.get('status', ''), status_reason=o.get('status_reason', ''),
                          r_reason=o.get('r_reason', ''), missing_pct=_fmt_num(o.get('missing_pct', '')),
                          gen_pause_n=_fmt_num(o.get('gen_pause_n', '')), goi_y_result=gy['result'],
                          goi_y_reason=gy['reason'], goi_y_cause_group=gy['cause_group'], ghi_chu=gy['ghi_chu']))
    rows2 = [dict(r) for r in rows]
    for (e, i, _kind), line in zip(sorted(pairs, key=lambda x: x[1]), lines):
        if not rows2[i].get('result', '').strip() and line['goi_y_result']:
            rows2[i]['result'] = line['goi_y_result']
            rows2[i]['reason'] = line['goi_y_reason']
            rows2[i]['cause_group'] = line['goi_y_cause_group']
    warnings = s02_plan._sync_fail_streaks(rows2)
    return lines, warnings


def bao_moc(drift, ids):
    """Floor-mark shift report of a c7_calib_drift `so` output dict; no threshold of our own."""
    sp = drift.get('shift_px')
    if not isinstance(sp, dict):
        raise ValueError('drift output has no shift_px')
    per = sp.get('per_mark') or {}
    vals = {str(x): float(v) for x, v in per.items()}
    grown = {str(x.get('id')): x.get('px') for x in drift.get('marks_grown') or [] if isinstance(x, dict)}
    miss1 = {str(x) for x in drift.get('missing_in_h1') or []}
    miss0 = {str(x) for x in drift.get('missing_in_h0') or []}
    out = []
    for mid in ids:
        s = str(mid)
        v = vals.get(s)
        rank = None if v is None else 1 + sum(1 for x in vals.values() if x > v)
        out.append(dict(id=mid, dich_px=v, hang=rank, du_tang_px=grown.get(s), thieu_o_h1=s in miss1,
                        thieu_o_h0=s in miss0))
    return dict(h0_video=drift.get('h0_video'), h1_video=drift.get('h1_video'), mark_px=drift.get('mark_px'),
                dich_trung_vi_px=sp.get('median'), dich_lon_nhat_px=sp.get('max'), dich_lon_nhat_id=sp.get('max_id'),
                moc=out)


def _cmd_kiem(a):
    try:
        k = doc_ke_hoach(a.ke_hoach)
    except (OSError, ValueError) as exc:
        print(exc)
        print('#ket_qua,ma=2')
        return 2
    problems = kiem_ke_hoach(k, a.run_dir, a.buoi_dir, a.goc_c8, a.sha)
    for p in problems:
        print(p)
    print(f'#ket_qua,ma={1 if problems else 0}')
    return 1 if problems else 0


def _cmd_goi_y(a):
    if os.path.exists(a.out):
        print(f'{a.out} already exists: not overwritten')
        print('#ket_qua,ma=2')
        return 2
    try:
        k = doc_ke_hoach(a.ke_hoach)
    except (OSError, ValueError) as exc:
        print(exc)
        print('#ket_qua,ma=2')
        return 2
    try:
        lines, warnings = goi_y(k, a.run_dir)
    except Exception as exc:                                 # noqa: BLE001
        for x in str(exc).splitlines():
            print(x)
        print('#ket_qua,ma=2')
        return 2
    cols = ['run_id', 'luot', 'block', 'test_id', 'controller', 'rep', 'condition', 'result_hien_co',
            'reason_hien_co', 'cause_group_hien_co', 'video_ok', 'video_reason', 'status_metrics', 'status_reason',
            'r_reason', 'missing_pct', 'gen_pause_n', 'goi_y_result', 'goi_y_reason', 'goi_y_cause_group', 'ghi_chu']
    try:
        with open(a.out, 'x', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows(lines)
    except OSError as exc:
        print(exc)
        print('#ket_qua,ma=2')
        return 2
    print('run_id | goi_y_result | goi_y_cause_group | goi_y_reason | ghi_chu')
    for x in lines:
        print(' | '.join(str(x[c]) for c in ('run_id', 'goi_y_result', 'goi_y_cause_group', 'goi_y_reason', 'ghi_chu')))
    for x in warnings:
        print(f'CANH BAO: {x}')
    print('runs.csv is not modified: copy the chosen result/reason/cause_group into it by hand')
    print('#ket_qua,ma=0')
    return 0


def _yn(x):
    return 'co' if x else 'khong'


def _cmd_moc(a):
    try:
        with open(a.drift, encoding='utf-8') as f:
            drift = json.load(f)
        rep = bao_moc(drift, a.id)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(exc)
        print('#ket_qua,ma=2')
        return 2
    out = dict(rep, drift=os.path.abspath(a.drift), drift_sha256=_sha256(a.drift))
    try:
        with open(a.out, 'x', encoding='utf-8') as f:
            json.dump(out, f, indent=1)
    except OSError as exc:
        print(exc)
        print('#ket_qua,ma=2')
        return 2
    def so3(v):
        return '-' if v is None else f'{v:.3f}'
    nguong = '-' if rep.get('mark_px') is None else f'{rep["mark_px"]:.6g}'
    for x in rep['moc']:
        dich = 'khong co' if x['dich_px'] is None else f'{x["dich_px"]:.3f} px'
        hang = '-' if x['hang'] is None else f'{x["hang"]}/{len((drift.get("shift_px") or {}).get("per_mark") or {})}'
        du = 'khong' if x['du_tang_px'] is None else f'co ({x["du_tang_px"]:.3f} px)'
        print(f'moc {x["id"]}: dich {dich} (trung vi {so3(rep["dich_trung_vi_px"])}, lon nhat '
              f'{so3(rep["dich_lon_nhat_px"])} o moc {rep["dich_lon_nhat_id"]}), hang {hang}; du tang > {nguong} px: {du}; '
              f'thieu o H cuoi: {_yn(x["thieu_o_h1"])}')
    print('#ket_qua,ma=0')
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('kiem')
    p.add_argument('--ke-hoach', required=True)
    p.add_argument('--run-dir', required=True)
    p.add_argument('--buoi-dir')
    p.add_argument('--goc-c8')
    p.add_argument('--sha', action='store_true')
    p = sub.add_parser('goi_y')
    p.add_argument('--ke-hoach', required=True)
    p.add_argument('--run-dir', required=True)
    p.add_argument('--out', required=True)
    p = sub.add_parser('moc')
    p.add_argument('--drift', required=True)
    p.add_argument('--id', type=int, action='append', required=True)
    p.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    return {'kiem': _cmd_kiem, 'goi_y': _cmd_goi_y, 'moc': _cmd_moc}[a.cmd](a)


if __name__ == '__main__':
    raise SystemExit(main())
