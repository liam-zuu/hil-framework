#!/usr/bin/env python3
"""
s06_t9_check.py: S06 T9, the panel (H9; spec S06 v3.7 line 135, Z17, L7-19, V10).
CODE 04/12/2026 (local_6051a2db) gave CODE_PLANT_CHIEU this tool after Liam 04/12 ~04:10: "Mấy này HIL chạy
vài tiếng là xong mà, phải làm chứ"; guide 03_CODE/docs/2026-12-04_Huong_dan_buoi_ban_S06_day_du_v1.md section 3
(thesis repo). CODE decided Q5 (the panel in the box, UART ttyAMA0, is the product scored; the web panel is not),
Q6 (the T2 run with the panel is started by hil_bench_session, `--s06 NAME=heavy,610,no-auto-end`; the daemon runs
beside it, view only) and Q7 (ACK <= 100 ms needs this tool; the 120 ms of s06_esp32_check is the duration rule).

Two commands, exit code 0 pass, 1 fail, 3 bad input / not enough evidence (as the other S06 tools):

  ack --stop META.json --capture DIR [--reason panel] --out DIR
      STOP acknowledgement: from the moment the Pi wrote the STOP command (the daemon's first 'stop_udp' entry with
      the text 'STOP <reason>' in the panel run's meta.json; t_mono_us = time.monotonic_ns() // 1000 taken before
      sendto) to the moment the logger on the Pi received '#run_end' with reason=<reason> (tools/s06_logger.py
      esp32_events.txt, '<t_rx_us>\\t<line>', the same clock: CLOCK_MONOTONIC of the Pi, any process). Pass:
      0 < ACK <= ACK_MAX_US. The '#run_end' must be of the run that was going when STOP was written (run= of the last
      '#run_start' before it). Output DIR/ack.json.

  bang --table T9.csv [--capture-t2 DIR] --out DIR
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
      Checked by machine where the files allow it: start_stop rows need an ok ack.json; chon_cau_hinh rows need a
      meta.json among the evidence whose 'test' is mong_doi; bao_loi rows need a meta.json with an 'error' or outcome
      'error', except the luot t2 rows (TS-15, THESIS 07/12): a '#start_refused' line of the daemon log within
      REFUSED_TOL_S of gio (START / RESET DUT pressed on the panel while the PC run holds the bench). A function passes with >= N_PER_FUNC rows 'dung' that pass their checks and no row 'sai' (reading
      of spec line 135 "mỗi chức năng 3 lần làm đúng", CODE 04/12: one wrong time fails the function). With --capture-t2 (the s06_logger folder of
      the T2 run): the rows with luot t2 must hold >= 3 xem_trang_thai and >= 1 bao_loi inside the scored 10 minutes
      [t_rx(#run_start) + 10 s, t_rx(#run_start) + 610 s] (wall time mapped to the Pi clock by capture.yaml
      started_wall / t0_rx_us; started_wall has 1 s resolution, so a row within 2 s of an edge is reported, not
      counted). The T2 timing itself (H2, the duration rule) is scored by the T2 tools and s06_esp32_check.
      Output DIR/t9_bang.json.

Limit (V10): the T2 part shows only "no missed deadline seen in 10 minutes with the panel" (spec line 135).
"""
import argparse
import csv
import datetime
import json
import os
import re
import sys

PASS, FAIL, BAD = 0, 1, 3
ACK_MAX_US = 100_000              # spec S06 line 135: STOP written -> '#run_end' with the STOP reason received
FUNCS = ('xem_trang_thai', 'chon_cau_hinh', 'start_stop', 'bao_loi')
N_PER_FUNC = 3
T2_SKIP_S = 10                    # T2 with the panel: 10 s start-up, not scored
T2_SCORED_S = 600                 # then 10 minutes
T2_NEED = dict(xem_trang_thai=3, bao_loi=1)
# TS-15: the row's gio is written by hand (1 s resolution, Claude notes it as Liam acts) against the daemon's
# own clock: match within this many seconds [ĐỀ XUẤT CODE_S06 07/12, tool tolerance, not a criterion]
REFUSED_TOL_S = 10
REFUSED_RE = re.compile(r'#start_refused,wall=([0-9T:+\-]+),')
EDGE_S = 2.0                      # wall-time rows this close to an edge of the scored window: reported, not counted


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
    with open(path, encoding='utf-8', errors='replace') as f:
        for raw in f:
            t, sep, line = raw.rstrip('\n').partition('\t')
            if sep and t.strip().isdigit():
                out.append((int(t), line))
    return out


def first_stop(meta, reason):
    """t_mono_us of the first STOP '<reason>' the daemon sent (meta.json 'stop_udp')."""
    want = f'STOP {reason}'
    for e in meta.get('stop_udp') or []:
        if isinstance(e, dict) and e.get('text') == want and e.get('sent') is True \
                and isinstance(e.get('t_mono_us'), int):
            return e['t_mono_us']
    return None


def ack_result(meta, events, reason):
    t_send = first_stop(meta, reason)
    if t_send is None:
        return dict(ok=False, conclusive=False, why=f"no sent 'STOP {reason}' in meta.json stop_udp")
    starts = [(t, kv_of(l)) for t, l in events if l.startswith('#run_start,') and t <= t_send]
    if not starts:
        return dict(ok=False, conclusive=False, t_send_us=t_send, why='no #run_start before the STOP')
    run = starts[-1][1].get('run')
    ends = [(t, kv_of(l)) for t, l in events if l.startswith('#run_end,')]
    mine = [(t, kv) for t, kv in ends if kv.get('run') == run]
    res = dict(t_send_us=t_send, run=run, reason=reason, ack_max_us=ACK_MAX_US)
    if not mine:
        return dict(res, ok=False, conclusive=True, why=f'no #run_end of run {run}: STOP not acknowledged')
    t_rx, kv = min(mine, key=lambda x: x[0])
    res.update(t_rx_us=t_rx, run_end_reason=kv.get('reason'), ack_us=t_rx - t_send)
    why = []
    if kv.get('reason') != reason:
        why.append(f"#run_end reason={kv.get('reason')!r}, not {reason!r}: the run ended by something else")
    if not 0 < t_rx - t_send <= ACK_MAX_US:
        why.append(f'ACK {t_rx - t_send} us outside (0; {ACK_MAX_US}]')
    return dict(res, ok=not why, conclusive=True, why='; '.join(why))


def _make_dir(path):
    if os.path.exists(path) and os.listdir(path):
        raise InputError(f'{path} exists and is not empty: one check, one folder')
    os.makedirs(path, exist_ok=True)


def cmd_ack(a):
    with open(a.stop, encoding='utf-8') as f:
        meta = json.load(f)
    ev = os.path.join(a.capture, 'esp32_events.txt')
    if not os.path.isfile(ev):
        raise InputError(f'{ev}: no events file')
    res = ack_result(meta, read_events(ev), a.reason)
    res.update(stop_meta=os.path.abspath(a.stop), capture=os.path.abspath(a.capture))
    _make_dir(a.out)
    with open(os.path.join(a.out, 'ack.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    print(f"#ack,ok={int(res['ok'])},ack_us={res.get('ack_us')},why={json.dumps(res.get('why', ''), ensure_ascii=True)}")
    return PASS if res['ok'] else (FAIL if res.get('conclusive') else BAD)


COLS = ('chuc_nang', 'lan', 'gio', 'mong_doi', 'quan_sat', 'ket_qua', 'bang_chung', 'ack', 'luot')


def _load_json(path):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def check_row(r, base):
    """[why] of one table row (empty = the row's checks pass)."""
    why = []
    if r['chuc_nang'] not in FUNCS:
        return [f"chuc_nang {r['chuc_nang']!r}"]
    if r['ket_qua'] not in ('dung', 'sai'):
        why.append(f"ket_qua {r['ket_qua']!r}")
    if not (r.get('quan_sat') or '').strip():
        why.append('quan_sat empty')
    try:
        datetime.datetime.fromisoformat(r['gio'])
    except (TypeError, ValueError):
        why.append(f"gio {r.get('gio')!r} not ISO")
    files = [os.path.join(base, p.strip()) for p in (r.get('bang_chung') or '').split(';') if p.strip()]
    if not files:
        why.append('no bang_chung')
    missing = [f for f in files if not os.path.isfile(f)]
    if missing:
        why.append(f'bang_chung missing: {missing}')
    metas = [m for m in (_load_json(f) for f in files if f.endswith('.json') and os.path.isfile(f))
             if isinstance(m, dict)]
    fn = r['chuc_nang']
    if fn == 'start_stop':
        ack = _load_json(os.path.join(base, r['ack'])) if (r.get('ack') or '').strip() else None
        if not isinstance(ack, dict) or ack.get('ok') is not True:
            why.append('start_stop: no ok ack.json (STOP ACK <= 100 ms)')
    elif fn == 'chon_cau_hinh':
        if not any(m.get('test') == r.get('mong_doi') for m in metas):
            why.append(f"chon_cau_hinh: no meta.json with test {r.get('mong_doi')!r}")
    elif fn == 'bao_loi' and r.get('luot') == 't2':
        # TS-15 (THESIS 07/12, Q10 (a)): during the T2 run Liam presses START or RESET DUT on the panel, the daemon
        # refuses it (RES_BUSY); the evidence is the daemon log line '#start_refused' at the row's time
        if not refused_near(files, r.get('gio')):
            why.append(f"bao_loi t2: no '#start_refused' line in the evidence within {REFUSED_TOL_S} s of gio")
    elif fn == 'bao_loi':
        if not any(m.get('error') or m.get('outcome') == 'error' for m in metas):
            why.append('bao_loi: no meta.json with an error')
    return why


def refused_near(files, gio):
    """True when a non-JSON evidence file (daemon log) has a '#start_refused,wall=...' line within
    REFUSED_TOL_S of the row's wall time gio (both local times; the table and the Pi use +07:00)."""
    try:
        g = datetime.datetime.fromisoformat(gio)
    except (TypeError, ValueError):
        return False
    for f in files:
        if f.endswith('.json') or not os.path.isfile(f):
            continue
        with open(f, encoding='utf-8', errors='replace') as fh:
            for line in fh:
                m = REFUSED_RE.search(line)
                if not m:
                    continue
                w = datetime.datetime.fromisoformat(m.group(1))
                gg = g.replace(tzinfo=w.tzinfo) if g.tzinfo is None else g
                if abs((w - gg).total_seconds()) <= REFUSED_TOL_S:
                    return True
    return False


def t2_window(capture):
    """(t0_rx_us, started_wall datetime, scored window on the Pi clock) of the T2 capture."""
    import yaml
    with open(os.path.join(capture, 'capture.yaml'), encoding='utf-8') as f:
        cap = yaml.safe_load(f) or {}
    rs = (cap.get('run_start') or {}).get('t_rx_us')
    if not isinstance(rs, int) or not isinstance(cap.get('t0_rx_us'), int) or not cap.get('started_wall'):
        raise InputError(f'{capture}/capture.yaml: no run_start t_rx_us, t0_rx_us or started_wall')
    if cap.get('auto_end') != 0:
        raise InputError(f'{capture}: auto_end is not 0: not the T9 run (--no-auto-end, Pi STOP at +610 s)')
    wall = datetime.datetime.fromisoformat(str(cap['started_wall']))
    return cap['t0_rx_us'], wall, (rs + T2_SKIP_S * 1_000_000, rs + (T2_SKIP_S + T2_SCORED_S) * 1_000_000)


def cmd_bang(a):
    base = os.path.dirname(os.path.abspath(a.table))
    with open(a.table, newline='', encoding='utf-8') as f:
        rd = csv.DictReader(f)
        miss = [c for c in COLS if c not in (rd.fieldnames or [])]
        if miss:
            raise InputError(f'{a.table}: columns missing {miss}')
        rows = list(rd)
    out_rows = []
    for r in rows:
        why = check_row(r, base)
        out_rows.append(dict(r, kiem=why, dat=(not why and r['ket_qua'] == 'dung')))
    funcs = {}
    for fn in FUNCS:
        mine = [r for r in out_rows if r['chuc_nang'] == fn and r.get('luot') != 't2']
        good = sum(1 for r in mine if r['dat'])
        bad = [r['lan'] for r in mine if r['ket_qua'] == 'sai']
        funcs[fn] = dict(dung_da_kiem=good, sai=bad, ok=good >= N_PER_FUNC and not bad)
    res = dict(funcs=funcs, rows=out_rows, n_per_func=N_PER_FUNC)
    why = [f'{fn}: {v["dung_da_kiem"]} dung/{N_PER_FUNC}, sai {v["sai"]}' for fn, v in funcs.items() if not v['ok']]
    why += [f"row {r['chuc_nang']} {r['lan']}: {'; '.join(r['kiem'])}" for r in out_rows if r['kiem']]
    if a.capture_t2:
        t0, wall0, (w0, w1) = t2_window(a.capture_t2)
        counts, edge = {k: 0 for k in T2_NEED}, []
        for r in out_rows:
            if r.get('luot') != 't2' or r['chuc_nang'] not in T2_NEED or not r['dat']:
                continue
            g = datetime.datetime.fromisoformat(r['gio'])
            if g.tzinfo is None and wall0.tzinfo is not None:
                g = g.replace(tzinfo=wall0.tzinfo)       # the table's local time, the Pi's offset (+07:00)
            t = t0 + int((g - wall0).total_seconds() * 1e6)
            if min(abs(t - w0), abs(t - w1)) < EDGE_S * 1e6:
                edge.append(f"{r['chuc_nang']} {r['lan']}")
            elif w0 <= t <= w1:
                counts[r['chuc_nang']] += 1
        t2_ok = all(counts[k] >= n for k, n in T2_NEED.items())
        res['t2'] = dict(window_us=[w0, w1], counts=counts, need=T2_NEED, near_edge=edge, ok=t2_ok,
                         note='T2 timing (H2) and the duration rule: T2 tools and s06_esp32_check (V10)')
        if not t2_ok:
            why.append(f'T2 with the panel: {counts} in the scored 10 min, need {T2_NEED}')
    res['ok'] = not why
    res['why'] = why
    _make_dir(a.out)
    with open(os.path.join(a.out, 't9_bang.json'), 'x', encoding='utf-8') as f:
        json.dump(res, f, indent=1, ensure_ascii=False)
    for fn, v in funcs.items():
        print(f"{'dat ' if v['ok'] else 'KHONG'} {fn}: {v['dung_da_kiem']} dung da kiem, sai {v['sai']}")
    print(f"#t9_bang,ok={int(res['ok'])},why={json.dumps(why, ensure_ascii=True)}")
    return PASS if res['ok'] else FAIL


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
    p.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    try:
        return cmd_ack(a) if a.cmd == 'ack' else cmd_bang(a)
    except (InputError, OSError, ValueError, KeyError) as e:
        print(f'#loi,{type(e).__name__}: {e}', file=sys.stderr)
        return BAD


if __name__ == '__main__':
    sys.exit(main())
