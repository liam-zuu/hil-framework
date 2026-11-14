"""Ultrasonic diagnosis report (CODE_US, Liam 14/11 session CODE_US 'Duyet, code luon (Recommended)';
design: CLAUDE_THESIS 03_CODE/docs/2026-11-14_Thiet_ke_CODE_US_v1.md sec. 5, 7).

Reads the '#usr' / '#usb' lines that the AGV env us_diag / ladrc_us_diag sends (AGV_MECANUM
feat/us-diag, src/ultrasonic/us_diag.h; agv_logger keeps them in <name>.csv.events.txt, each line
optionally prefixed by the PC time and a space), and optionally the data CSV of the same run.

Prints per sensor (f front, b back, l left, r right):
  - sample counts by result (ok / norise / tmo / rng) and the ok distance spread;
  - SHORT samples (ok and raw distance < --short-cm, default 20 = OBSTACLE_CM of main.c) sorted into
    exactly one class, in this order (design sec. 7):
      G2  pre = 1 (echo already high before TRIG: sensor still busy, tail of an old pulse measured)
      G4  gap >= --gap-us (a poll gap that long means the task was preempted while polling)
      G3  dtp < --dtp-us (TRIG shortly after the previous one: late echo of the previous ping)
      G5  none of the above and the CSV row at that time has a PWM != 0 (motor noise)
      UNX none of the above (or no CSV);
  - flag openings from '#usb' (a sensor's blocked flag going 0 -> 1) with the filter state nv of the
    last '#usr' before it (G1: nv = 1 means one lone sample went straight through the filter);
  - with --csv, the stop chain of each opening: first short raw sample of the episode -> flag
    (#usb) -> first CSV row with all PWM = 0 -> first row after that with every |rpm| < --rpm-stop.
    The raw sample time is when the echo pulse ended (t_trig + rise + w), the moment firmware knew it.

All times are ESP32 esp_timer microseconds (the CSV timestamp_us uses the same clock).
Whether a short sample is FALSE depends on the test (no object within 50 cm): the operator knows,
the script only counts. Exit 0 when the input was read, 2 on a usage or input error.

Run: python tools/us_diag_report.py --events <name>.csv.events.txt [--csv <name>.csv] [--json out.json]
"""
import argparse
import bisect
import csv
import json
import re
import sys

SENSORS = ('f', 'b', 'l', 'r')
SOUND_CM_PER_US = 0.0343 / 2.0          # ultrasonic.c: d = w * 0.0343 / 2
RES = ('ok', 'norise', 'tmo', 'rng')

_SAMPLE = re.compile(r'^(\d)/(ok|norise|tmo|rng|bad)/(\d+)/(\d+)/(\d+)/(\d+)/(-?\d+(?:\.\d+)?)/(\d+)$')


def _strip_prefix(line):
    """'2026-11-14T16:30:49.744651 #usr,...' -> '#usr,...'; a bare '#...' line is kept."""
    line = line.strip()
    i = line.find('#')
    return line[i:] if i >= 0 else ''


def _kv(body):
    out = {}
    for part in body.split(','):
        if '=' not in part:
            raise ValueError(f'field without "=": {part!r}')
        k, v = part.split('=', 1)
        if k in out:
            raise ValueError(f'duplicate field {k!r}')
        out[k] = v
    return out


def parse_usr(line):
    """'#usr,t=..,cyc=..,cyc_us=..,drop=..,f=..,b=..,l=..,r=..' -> dict; ValueError when malformed."""
    s = _strip_prefix(line)
    if not s.startswith('#usr,'):
        raise ValueError('not a #usr line')
    kv = _kv(s[len('#usr,'):])
    need = ('t', 'cyc', 'cyc_us', 'drop') + SENSORS
    if set(kv) != set(need):
        raise ValueError(f'#usr fields {sorted(kv)} != {sorted(need)}')
    rec = {'t': int(kv['t']), 'cyc': int(kv['cyc']), 'cyc_us': int(kv['cyc_us']), 'drop': int(kv['drop']),
           'samples': {}}
    for k in SENSORS:
        m = _SAMPLE.match(kv[k])
        if not m:
            raise ValueError(f'bad sample {k}={kv[k]!r}')
        pre, res, rise, w, gap, dtp, d_f, nv = m.groups()
        rec['samples'][k] = {'pre': int(pre), 'res': res, 'rise': int(rise), 'w': int(w), 'gap': int(gap),
                             'dtp': int(dtp), 'd_f': float(d_f), 'nv': int(nv)}
    return rec


def parse_usb(line):
    """'#usb,t=..,seq=..,drop=..,blk=FBLR,d=f/b/l/r' -> dict; ValueError when malformed."""
    s = _strip_prefix(line)
    if not s.startswith('#usb,'):
        raise ValueError('not a #usb line')
    kv = _kv(s[len('#usb,'):])
    if set(kv) != {'t', 'seq', 'drop', 'blk', 'd'}:
        raise ValueError(f'#usb fields {sorted(kv)}')
    if not re.fullmatch(r'[01]{4}', kv['blk']):
        raise ValueError(f'bad blk {kv["blk"]!r}')
    d = [float(x) for x in kv['d'].split('/')]
    if len(d) != 4:
        raise ValueError(f'bad d {kv["d"]!r}')
    return {'t': int(kv['t']), 'seq': int(kv['seq']), 'drop': int(kv['drop']),
            'blk': {k: int(c) for k, c in zip(SENSORS, kv['blk'])}, 'd': dict(zip(SENSORS, d))}


def read_events(path):
    usr, usb, bad = [], [], []
    with open(path, encoding='utf-8', errors='replace') as fh:
        for n, line in enumerate(fh, 1):
            s = _strip_prefix(line)
            try:
                if s.startswith('#usr,'):
                    usr.append(parse_usr(s))
                elif s.startswith('#usb,'):
                    usb.append(parse_usb(s))
            except ValueError as e:
                bad.append((n, str(e)))
    usr.sort(key=lambda r: r['t'])
    usb.sort(key=lambda r: r['t'])
    return usr, usb, bad


def read_csv(path):
    """Rows of the data CSV with motor_on, the 4 PWM and the 4 rpm, sorted by timestamp_us."""
    rows = []
    with open(path, newline='', encoding='utf-8', errors='replace') as fh:
        for r in csv.DictReader(fh):
            try:
                rows.append({'t': int(float(r['timestamp_us'])),
                             'pwm': [int(float(r[f'pwm_{w}'])) for w in ('fl', 'fr', 'rl', 'rr')],
                             'rpm': [float(r[f'{w}_rpm']) for w in ('fl', 'fr', 'rl', 'rr')],
                             'motor_on': r.get('motor_on', '')})
            except (KeyError, ValueError, TypeError):
                continue
    rows.sort(key=lambda r: r['t'])
    return rows


def raw_cm(s):
    return s['w'] * SOUND_CM_PER_US


def sample_end_us(s):
    """When the firmware knew the sample: echo pulse end (t_trig + rise + w)."""
    return s['t_trig'] + s['rise'] + s['w']


def flatten(usr):
    """One entry per sensor sample, with its own TRIG time (t of the cycle + sum of the earlier dtp)."""
    out = {k: [] for k in SENSORS}
    for rec in usr:
        t = rec['t']
        for i, k in enumerate(SENSORS):
            s = dict(rec['samples'][k])
            if i > 0:
                t += s['dtp']                 # TRIG of sensor i = TRIG of sensor i-1 + dtp
            s['t_trig'] = t
            s['cyc'] = rec['cyc']
            out[k].append(s)
    return out


def csv_row_at(rows, times, t):
    """Last CSV row at or before t (None if none)."""
    i = bisect.bisect_right(times, t) - 1
    return rows[i] if i >= 0 else None


def classify(s, args, rows=None, times=None):
    if s['pre']:
        return 'G2'
    if s['gap'] >= args.gap_us:
        return 'G4'
    if 0 < s['dtp'] < args.dtp_us:
        return 'G3'
    if rows:
        row = csv_row_at(rows, times, s['t_trig'])
        if row is not None and any(p != 0 for p in row['pwm']):
            return 'G5'
    return 'UNX'


def _spread(vals):
    if not vals:
        return None
    v = sorted(vals)
    return {'n': len(v), 'min': round(v[0], 1), 'med': round(v[len(v) // 2], 1), 'max': round(v[-1], 1)}


def stop_chains(samples, usb, rows, args):
    """For each flag opening (0 -> 1) of a sensor: raw short -> flag -> PWM 0 -> wheels stopped (ms)."""
    times = [r['t'] for r in rows]
    prev = {k: 0 for k in SENSORS}
    out = []
    for ev in usb:
        for k in SENSORS:
            if not (prev[k] == 0 and ev['blk'][k] == 1):
                continue
            # first short sample of the episode: walk back from the flag over short ok samples
            sk = [s for s in samples[k] if sample_end_us(s) <= ev['t']]
            j = len(sk) - 1
            first = None
            while j >= 0 and sk[j]['res'] == 'ok' and raw_cm(sk[j]) < args.short_cm:
                first = sk[j]
                j -= 1
            last_far = sk[j] if j >= 0 else None
            ch = {'sensor': k, 't_flag': ev['t'],
                  'raw_to_flag_ms': round((ev['t'] - sample_end_us(first)) / 1000.0, 1) if first else None,
                  'far_to_flag_ms': round((ev['t'] - sample_end_us(last_far)) / 1000.0, 1) if last_far else None,
                  'pwm0_ms': None, 'stop_ms': None}
            if rows:
                i = bisect.bisect_left(times, ev['t'])
                t_pwm0 = next((rows[n]['t'] for n in range(i, len(rows)) if all(p == 0 for p in rows[n]['pwm'])),
                              None)
                if t_pwm0 is not None:
                    ch['pwm0_ms'] = round((t_pwm0 - ev['t']) / 1000.0, 1)
                    i0 = bisect.bisect_left(times, t_pwm0)
                    t_stop = next((rows[n]['t'] for n in range(i0, len(rows))
                                   if all(abs(x) < args.rpm_stop for x in rows[n]['rpm'])), None)
                    if t_stop is not None:
                        ch['stop_ms'] = round((t_stop - ev['t']) / 1000.0, 1)
            out.append(ch)
        prev = dict(ev['blk'])
    return out


def openings(usr, usb):
    """Flag openings with the filter state (d_f, nv) of the last #usr before the flag (G1)."""
    t_usr = [r['t'] for r in usr]
    prev = {k: 0 for k in SENSORS}
    out = []
    for ev in usb:
        i = bisect.bisect_right(t_usr, ev['t']) - 1
        for k in SENSORS:
            if prev[k] == 0 and ev['blk'][k] == 1:
                st = usr[i]['samples'][k] if i >= 0 else None
                out.append({'sensor': k, 't': ev['t'], 'd': ev['d'][k],
                            'nv': st['nv'] if st else None, 'd_f': st['d_f'] if st else None})
        prev = dict(ev['blk'])
    return out


def report(args):
    usr, usb, bad = read_events(args.events)
    rows = read_csv(args.csv) if args.csv else []
    times = [r['t'] for r in rows]
    samples = flatten(usr)
    res = {'events': args.events, 'csv': args.csv, 'usr_lines': len(usr), 'usb_lines': len(usb),
           'bad_lines': bad, 'diag_drop_max': max([r['drop'] for r in usr + usb], default=0),
           'cyc_ms': _spread([r['cyc_us'] / 1000.0 for r in usr if r['cyc_us'] > 0]),
           'params': {'short_cm': args.short_cm, 'gap_us': args.gap_us, 'dtp_us': args.dtp_us,
                      'rpm_stop': args.rpm_stop},
           'sensors': {}}
    for k in SENSORS:
        ss = samples[k]
        short = [s for s in ss if s['res'] == 'ok' and raw_cm(s) < args.short_cm]
        cls = {c: 0 for c in ('G2', 'G4', 'G3', 'G5', 'UNX')}
        detail = []
        for s in short:
            c = classify(s, args, rows, times)
            cls[c] += 1
            row = csv_row_at(rows, times, s['t_trig']) if rows else None
            detail.append({'t_trig': s['t_trig'], 'cm': round(raw_cm(s), 1), 'class': c, 'pre': s['pre'],
                           'rise': s['rise'], 'gap': s['gap'], 'dtp': s['dtp'], 'nv': s['nv'],
                           'pwm': row['pwm'] if row else None})
        res['sensors'][k] = {
            'samples': len(ss),
            'by_result': {r: sum(1 for s in ss if s['res'] == r) for r in RES},
            'ok_cm': _spread([raw_cm(s) for s in ss if s['res'] == 'ok']),
            'gap_us': _spread([s['gap'] for s in ss]),
            'dtp_ms': _spread([s['dtp'] / 1000.0 for s in ss if s['dtp'] > 0]),
            'short': len(short), 'short_by_class': cls, 'short_detail': detail}
    op = openings(usr, usb)
    res['flag_openings'] = op
    res['openings_nv1'] = sum(1 for o in op if o['nv'] == 1)
    if rows:
        res['stop_chains'] = stop_chains(samples, usb, rows, args)
    return res


def print_text(res, out=sys.stdout):
    p = lambda *a: print(*a, file=out)  # noqa: E731
    p(f"events {res['events']}: #usr {res['usr_lines']}, #usb {res['usb_lines']}, bad {len(res['bad_lines'])},"
      f" diag drop max {res['diag_drop_max']}; cycle ms {res['cyc_ms']}")
    for n, why in res['bad_lines'][:10]:
        p(f'  bad line {n}: {why}')
    p(f"params {res['params']}")
    for k, s in res['sensors'].items():
        p(f"[{k}] samples {s['samples']} {s['by_result']} ok_cm {s['ok_cm']} gap_us {s['gap_us']} dtp_ms {s['dtp_ms']}")
        p(f"    short < {res['params']['short_cm']} cm: {s['short']} {s['short_by_class']}")
        for d in s['short_detail'][:20]:
            p(f"      t={d['t_trig']} {d['cm']} cm {d['class']} pre={d['pre']} rise={d['rise']} gap={d['gap']}"
              f" dtp={d['dtp']} nv={d['nv']} pwm={d['pwm']}")
    p(f"flag openings {len(res['flag_openings'])}, with nv=1 {res['openings_nv1']}")
    for o in res['flag_openings'][:30]:
        p(f"    t={o['t']} [{o['sensor']}] d={o['d']} nv={o['nv']}")
    for c in res.get('stop_chains', []):
        p(f"    stop [{c['sensor']}] t={c['t_flag']} raw->flag {c['raw_to_flag_ms']} ms, far->flag "
          f"{c['far_to_flag_ms']} ms, flag->pwm0 {c['pwm0_ms']} ms, flag->stop {c['stop_ms']} ms")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--events', required=True, help='<name>.csv.events.txt from agv_logger')
    ap.add_argument('--csv', help='data CSV of the same run (PWM, rpm)')
    ap.add_argument('--short-cm', type=float, default=20.0)
    ap.add_argument('--gap-us', type=int, default=500)
    ap.add_argument('--dtp-us', type=int, default=25000)
    ap.add_argument('--rpm-stop', type=float, default=5.0)
    ap.add_argument('--json', help='write the full result here')
    args = ap.parse_args(argv)
    try:
        res = report(args)
    except (OSError, ValueError) as e:
        print(f'error: {e}', file=sys.stderr)
        return 2
    print_text(res)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as fh:
            json.dump(res, fh, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
