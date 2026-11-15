"""Ultrasonic diagnosis report (CODE_US, Liam 14/11 session CODE_US 'Duyet, code luon (Recommended)',
'Gop, sua luon (Recommended)'; design: CLAUDE_THESIS 03_CODE/docs/2026-11-14_Thiet_ke_CODE_US_v1.md
sec. 5, 7, 11).

Reads the diagnosis lines that the AGV env us_diag / ladrc_us_diag sends (AGV_MECANUM feat/us-diag,
src/ultrasonic/us_diag.h; agv_logger keeps them in <name>.csv.events.txt, each line optionally prefixed
by the PC time and a space), and optionally the data CSV of the same run:
  '#usr' one line per read_all cycle of the OLD busy-wait measuring (feat/us-diag f841c43 = 5bde4c5 code);
  '#usp' one line per ping of the edge-capture fix (all 4 sensors heard from the same shared TRIG);
  '#usb' one line when a blocked / locked flag changes (both versions).
One file holds one version; both '#usr' and '#usp' in one file is an input error.

Prints per sensor (f front, b back, l left, r right):
  - sample counts by result (ok / norise / tmo / rng for '#usr'; ok / far / unk for '#usp') and the ok
    distance spread; '#usp' also: samples with more than 2 ECHO edges (noise) and how long ECHO stayed
    high on 'far' samples;
  - SHORT samples (ok and distance < --short-cm; default 20 = OBSTACLE_CM of 5bde4c5 for '#usr', 30 =
    lock distance of the fix for '#usp') sorted into exactly one class, in this order (design sec. 7):
      G2    pre = 1 (echo already high before TRIG: sensor still busy, tail of an old pulse measured)
      G4    gap >= --gap-us (a poll gap that long means the task was preempted while polling)
      G3    0 < dtp < --dtp-us (TRIG shortly after the previous one: late echo of the previous ping)
      NOISE edges > 2 between TRIG and decision ('#usp' only: extra pulses on the ECHO wire)
      G5    none of the above and the CSV row at that time has a PWM != 0 (motor noise)
      UNX   none of the above (or no CSV);
  - flag openings from '#usb' (a sensor's flag going 0 -> 1); for '#usr' with the filter state nv of the
    last '#usr' before it (G1: nv = 1 means one lone sample went straight through the old filter);
  - with --csv, the stop chain of each opening: first short sample of the episode -> flag (#usb) ->
    first CSV row with all PWM = 0 -> first row after that with every |rpm| < --rpm-stop. The sample time
    is when the firmware decided it ('#usp': t_trig + dec; '#usr': pulse end t_trig + rise + w); CSV rows
    carry the start time of their control tick (--tick-us); 'DIAG LOST' marks an episode around which
    diagnosis records were dropped (US2-8, Codex round 2).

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
import struct
import sys

SENSORS = ('f', 'b', 'l', 'r')
SOUND_CM_PER_US = 0.0343 / 2.0          # ultrasonic.c: d = w * 0.0343 / 2
RES_USR = ('ok', 'norise', 'tmo', 'rng')
RES_USP = ('ok', 'far', 'unk')
CLASSES = ('G2', 'G4', 'G3', 'NOISE', 'G5', 'UNX')

_SAMPLE = re.compile(r'^(\d)/(ok|norise|tmo|rng|bad)/(\d+)/(\d+)/(\d+)/(\d+)/(-?\d+(?:\.\d+)?)/(\d+)$')
_USP = re.compile(r'^([dfu])/(-?\d+(?:\.\d+)?)/([01])/([012])/(\d+)/(\d+)/(\d+)/(\d+)/([-rbntxe])/(\d+)$')
_USP_KIND = {'d': 'ok', 'f': 'far', 'u': 'unk'}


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


def _f32(x):
    return struct.unpack('<f', struct.pack('<f', x))[0]


def fw_cm(w_us):
    """Distance as the firmware computes it in float32: (float)w * 0.0343f / 2.0f (ultrasonic.c)."""
    return _f32(_f32(_f32(float(w_us)) * _f32(0.0343)) / 2.0)


def parse_usp(line):
    """'#usp,t=..,seq=..,drop=..,f=k/cm/pre/stage/edges/rise/w/dec/why/gl,b=..,l=..,r=..' -> dict (fix
    firmware). 'cm' of a 'd' sample is recomputed from w like the firmware (US-15: the logged value is
    rounded); the logged value is kept as 'cm_log'."""
    s = _strip_prefix(line)
    if not s.startswith('#usp,'):
        raise ValueError('not a #usp line')
    kv = _kv(s[len('#usp,'):])
    need = ('t', 'seq', 'drop') + SENSORS
    if set(kv) != set(need):
        raise ValueError(f'#usp fields {sorted(kv)} != {sorted(need)}')
    rec = {'t': int(kv['t']), 'seq': int(kv['seq']), 'drop': int(kv['drop']), 'samples': {}}
    for k in SENSORS:
        m = _USP.match(kv[k])
        if not m:
            raise ValueError(f'bad sample {k}={kv[k]!r}')
        kind, cm, pre, stage, edges, rise, w, dec, why, gl = m.groups()
        rec['samples'][k] = {'res': _USP_KIND[kind], 'cm_log': float(cm),
                             'cm': fw_cm(int(w)) if kind == 'd' else float(cm), 'pre': int(pre),
                             'stage': int(stage), 'edges': int(edges), 'rise': int(rise), 'w': int(w),
                             'dec': int(dec), 'why': why, 'glitch': int(gl)}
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
    """-> (usr, usb, usp, bad); each list sorted by t."""
    usr, usb, usp, bad = [], [], [], []
    with open(path, encoding='utf-8', errors='replace') as fh:
        for n, line in enumerate(fh, 1):
            s = _strip_prefix(line)
            try:
                rec, dst = None, None
                if s.startswith('#usr,'):
                    rec, dst = parse_usr(s), usr
                elif s.startswith('#usp,'):
                    rec, dst = parse_usp(s), usp
                elif s.startswith('#usb,'):
                    rec, dst = parse_usb(s), usb
                if rec is not None:
                    rec['line'] = n            # file order = order the firmware queued the records (US3-5)
                    dst.append(rec)
            except ValueError as e:
                bad.append((n, str(e)))
    for lst in (usr, usb, usp):
        lst.sort(key=lambda r: r['t'])
    return usr, usb, usp, bad


def read_csv(path):
    """Rows of the data CSV with the 4 PWM, the 4 rpm and log_seq (None when the column is missing), sorted
    by timestamp_us."""
    rows = []
    with open(path, newline='', encoding='utf-8', errors='replace') as fh:
        for r in csv.DictReader(fh):
            try:
                seq = r.get('log_seq')
                rows.append({'t': int(float(r['timestamp_us'])),
                             'seq': int(float(seq)) if seq not in (None, '') else None,
                             'pwm': [int(float(r[f'pwm_{w}'])) for w in ('fl', 'fr', 'rl', 'rr')],
                             'rpm': [float(r[f'{w}_rpm']) for w in ('fl', 'fr', 'rl', 'rr')]})
            except (KeyError, ValueError, TypeError):
                continue
    rows.sort(key=lambda r: r['t'])
    return rows


def raw_cm(s):
    """Distance of a sample: '#usp' carries it, '#usr' has the pulse width."""
    return s['cm'] if 'cm' in s else s['w'] * SOUND_CM_PER_US


def sample_end_us(s):
    """Echo pulse end (t_trig + rise + w)."""
    return s['t_trig'] + s['rise'] + s['w']


def sample_known_us(s):
    """When the firmware decided the sample (US2-8, Codex round 2): '#usp' t_trig + dec (collect time);
    '#usr' has no decision time, the pulse end is used."""
    return s['t_trig'] + s['dec'] if 'dec' in s else sample_end_us(s)


def flatten_usr(usr):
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


def flatten_usp(usp):
    """One entry per sensor sample of the fix firmware; all 4 share the ping time."""
    out = {k: [] for k in SENSORS}
    for rec in usp:
        for k in SENSORS:
            s = dict(rec['samples'][k])
            s.update(t_trig=rec['t'], cyc=rec['seq'], gap=0, dtp=0, nv=None)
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
    if s.get('edges', 0) > 2:
        return 'NOISE'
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


def _is_short(s, args):
    return s['res'] == 'ok' and raw_cm(s) < args.short_cm


def _is_far(s, args):
    """A sample that is really far: no echo in range, or a distance beyond --far-cm (unlock distance)."""
    return s['res'] in ('far', 'tmo') or (s['res'] == 'ok' and raw_cm(s) > args.far_cm)


def _diag_lost(diag, line0, line1):
    """Diagnosis-queue drops seen around the file lines [line0, line1] (US2-8, US3-5 Codex round 3).
    'drop' (records the firmware could not queue before this one) is taken in FILE order, the order the
    records were queued ('#usp.t' is the ping time, earlier than its queueing, so time order is not used):
    True when the first record after line1 (or the last one up to it) has a larger drop than the last record
    before line0 (or 0); None when drop goes down somewhere up to there (order not trusted). False only means
    'no queue drop seen': lost UDP datagrams or CSV rows are checked separately (csv_gap)."""
    upto = [r for r in diag if r['line'] <= line1]
    after = [r for r in diag if r['line'] > line1]
    seq = [r['drop'] for r in upto + after[:1]]
    if any(b < a for a, b in zip(seq, seq[1:])):
        return None
    before = [r['drop'] for r in diag if r['line'] < line0]
    d0 = before[-1] if before else 0
    d1 = after[0]['drop'] if after else (upto[-1]['drop'] if upto else d0)
    return d1 > d0


def _episode_rows(rows, times, ev, ev_end, t_end, tick):
    """(i, i_end, rows_by, csv_gap) of the CSV rows inside a lock episode (US3-3, Codex round 3).
    With log_seq in the CSV: '#usb.seq' is the log_seq of the next data row, i.e. the row of the tick that
    changed the flag (motor on: one row per tick), so the episode is seq(lock) <= log_seq < seq(unlock);
    csv_gap = the lock-tick row is missing or log_seq has a hole inside (lost UDP / queue). Without log_seq
    (old CSV): by time, rows t_flag - tick < t (<= t_unlock - tick when unlocked), which is wrong when the
    flag changed more than one tick after the tick start; rows_by = 'time' marks it, csv_gap None."""
    if rows and all(r['seq'] is not None for r in rows) and 'seq' in ev:
        seqs = [r['seq'] for r in rows]
        i = next((n for n, s in enumerate(seqs) if s >= ev['seq']), len(rows))
        if ev_end is not None:
            i_end = next((n for n in range(i, len(rows)) if seqs[n] >= ev_end['seq']), len(rows))
        else:
            i_end = bisect.bisect_right(times, t_end)
        gap = (i >= len(rows) or seqs[i] != ev['seq'] or
               any(b - a != 1 for a, b in zip(seqs[i:i_end], seqs[i + 1:i_end])) or
               (ev_end is not None and i_end < len(rows) and seqs[i_end] != ev_end['seq']))
        return i, max(i, i_end), 'seq', gap
    i = bisect.bisect_right(times, ev['t'] - tick)
    i_end = bisect.bisect_right(times, t_end - tick if ev_end is not None else t_end)
    return i, i_end, 'time', None


def stop_chains(samples, usb, rows, args, diag=None):
    """For each flag opening (0 -> 1) of a sensor: short sample -> flag -> PWM 0 -> wheels stopped (ms).
    US-14 (Codex round 1): PWM 0 and the stop are searched only inside the lock episode (until that sensor's
    flag goes back to 0, at most --episode-s); rows with PWM != 0 after the first PWM 0 inside the episode
    are counted (a lock that does not hold the brake); 'far' is a really far sample (_is_far).
    US2-8 (Codex round 2): sample times are decision times (sample_known_us).
    Codex round 3 (Liam 15/11 'Sua, do, vong 4 sau'): episode rows by log_seq (_episode_rows, US3-3);
    'lock_to_flag_ms' is from the lock_n-th (2nd) short sample of the run, the one us_guard locks on (US3-4;
    a fault lock after UNKNOWN samples has none); 'pwm0_ticks' = rows from the lock-tick row to the first
    all-PWM-0 row (0 = same tick), 'pwm0_ms' the same from the START time of the lock-tick row (not a PWM
    latency); 'stop_ms' from the flag, resolution one tick; 'diag_lost' (_diag_lost, file order) and
    'csv_gap' mark missing evidence; 'evidence_ok' = rows by log_seq, no CSV gap, no diagnosis drop seen."""
    times = [r['t'] for r in rows]
    tick = getattr(args, 'tick_us', 10000)
    lock_n = getattr(args, 'lock_n', 2)
    prev = {k: 0 for k in SENSORS}
    out = []
    for n_ev, ev in enumerate(usb):
        for k in SENSORS:
            if not (prev[k] == 0 and ev['blk'][k] == 1):
                continue
            t_end = ev['t'] + int(args.episode_s * 1e6)
            ev_end = None
            for later in usb[n_ev + 1:]:
                if later['blk'][k] == 0:
                    if later['t'] <= t_end:
                        t_end, ev_end = later['t'], later
                    break
            # short samples of the run before the flag: walk back over short ok samples
            # ('#usp' unknown samples do not break the run, like us_guard)
            sk = [s for s in samples[k] if sample_known_us(s) <= ev['t']]
            j = len(sk) - 1
            run = []
            while j >= 0 and (_is_short(sk[j], args) or sk[j]['res'] == 'unk'):
                if _is_short(sk[j], args):
                    run.append(sk[j])
                j -= 1
            run.reverse()
            first = run[0] if run else None
            lock_s = run[lock_n - 1] if len(run) >= lock_n else None
            while j >= 0 and not _is_far(sk[j], args):
                j -= 1
            last_far = sk[j] if j >= 0 else None
            ms = lambda s: round((ev['t'] - sample_known_us(s)) / 1000.0, 1) if s else None  # noqa: E731
            if diag is not None:
                line1 = ev_end['line'] if ev_end is not None else max(
                    [r['line'] for r in diag if r['t'] <= t_end] + [ev['line']])
                lost = _diag_lost(diag, ev['line'], line1)
            else:
                lost = None
            ch = {'sensor': k, 't_flag': ev['t'], 't_end': t_end, 'unlocked': ev_end is not None,
                  'pwm_rebound_rows': None, 'raw_to_flag_ms': ms(first), 'lock_to_flag_ms': ms(lock_s),
                  'far_to_flag_ms': ms(last_far), 'pwm0_ticks': None, 'pwm0_ms': None, 'stop_ms': None,
                  'rows_by': None, 'csv_gap': None, 'diag_lost': lost, 'evidence_ok': False}
            if rows:
                i, i_end, ch['rows_by'], ch['csv_gap'] = _episode_rows(rows, times, ev, ev_end, t_end, tick)
                ch['evidence_ok'] = ch['rows_by'] == 'seq' and ch['csv_gap'] is False and lost is False
                n0 = next((n for n in range(i, i_end) if all(p == 0 for p in rows[n]['pwm'])), None)
                if n0 is not None:
                    t_pwm0 = rows[n0]['t']
                    ch['pwm0_ticks'] = n0 - i
                    ch['pwm0_ms'] = round((t_pwm0 - rows[i]['t']) / 1000.0, 1)
                    i0 = n0
                    ch['pwm_rebound_rows'] = sum(1 for n in range(i0, i_end) if any(p != 0 for p in rows[n]['pwm']))
                    t_stop = next((rows[n]['t'] for n in range(i0, i_end)
                                   if all(abs(x) < args.rpm_stop for x in rows[n]['rpm'])), None)
                    if t_stop is not None:
                        ch['stop_ms'] = round((t_stop - ev['t']) / 1000.0, 1)
            out.append(ch)
        prev = dict(ev['blk'])
    return out


def openings(usr, usb):
    """Flag openings; with '#usr' the filter state (d_f, nv) of the last '#usr' before the flag (G1)."""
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
    usr, usb, usp, bad = read_events(args.events)
    if usr and usp:
        raise ValueError('both #usr (old firmware) and #usp (fix) lines in one events file')
    version = 'usp' if usp else 'usr'
    if getattr(args, 'short_cm', None) is None:
        args.short_cm = 30.0 if version == 'usp' else 20.0
    rows = read_csv(args.csv) if args.csv else []
    times = [r['t'] for r in rows]
    samples = flatten_usp(usp) if version == 'usp' else flatten_usr(usr)
    cyc = ([(b['t'] - a['t']) / 1000.0 for a, b in zip(usp, usp[1:])] if version == 'usp'
           else [r['cyc_us'] / 1000.0 for r in usr if r['cyc_us'] > 0])
    res = {'events': args.events, 'csv': args.csv, 'version': version, 'usr_lines': len(usr),
           'usp_lines': len(usp), 'usb_lines': len(usb), 'bad_lines': bad,
           'diag_drop_max': max([r['drop'] for r in usr + usb + usp], default=0),
           'cyc_ms': _spread(cyc),
           'params': {'short_cm': args.short_cm, 'gap_us': args.gap_us, 'dtp_us': args.dtp_us,
                      'rpm_stop': args.rpm_stop, 'far_cm': args.far_cm, 'episode_s': args.episode_s},
           'sensors': {}}
    results = RES_USP if version == 'usp' else RES_USR
    for k in SENSORS:
        ss = samples[k]
        short = [s for s in ss if _is_short(s, args)]
        cls = {c: 0 for c in CLASSES}
        detail = []
        for s in short:
            c = classify(s, args, rows, times)
            cls[c] += 1
            row = csv_row_at(rows, times, s['t_trig']) if rows else None
            detail.append({'t_trig': s['t_trig'], 'cm': round(raw_cm(s), 1), 'class': c, 'pre': s['pre'],
                           'rise': s['rise'], 'gap': s['gap'], 'dtp': s['dtp'], 'nv': s['nv'],
                           'edges': s.get('edges'), 'pwm': row['pwm'] if row else None})
        res['sensors'][k] = {
            'samples': len(ss),
            'by_result': {r: sum(1 for s in ss if s['res'] == r) for r in results},
            'ok_cm': _spread([raw_cm(s) for s in ss if s['res'] == 'ok']),
            'gap_us': _spread([s['gap'] for s in ss]) if version == 'usr' else None,
            'dtp_ms': _spread([s['dtp'] / 1000.0 for s in ss if s['dtp'] > 0]) if version == 'usr' else None,
            'noisy': sum(1 for s in ss if s.get('edges', 0) > 2),
            'far_high_ms': (_spread([s['w'] / 1000.0 for s in ss if s['res'] == 'far' and s.get('why') == '-'])
                            if version == 'usp' else None),
            'why': ({w: sum(1 for s in ss if s.get('why') == w) for w in '-rbntxe'} if version == 'usp' else None),
            'dec_ms': _spread([s['dec'] / 1000.0 for s in ss]) if version == 'usp' else None,
            'short': len(short), 'short_by_class': cls, 'short_detail': detail}
    op = openings(usr, usb)
    res['flag_openings'] = op
    res['openings_nv1'] = sum(1 for o in op if o['nv'] == 1)
    if rows:
        diag = sorted(usb + (usp if version == 'usp' else usr), key=lambda r: r['line'])   # file order (US3-5)
        res['stop_chains'] = stop_chains(samples, usb, rows, args, diag)
    return res


def print_text(res, out=sys.stdout):
    p = lambda *a: print(*a, file=out)  # noqa: E731
    p(f"events {res['events']} ({res['version']}): #usr {res['usr_lines']}, #usp {res['usp_lines']},"
      f" #usb {res['usb_lines']}, bad {len(res['bad_lines'])}, diag drop max {res['diag_drop_max']};"
      f" cycle ms {res['cyc_ms']}")
    for n, why in res['bad_lines'][:10]:
        p(f'  bad line {n}: {why}')
    p(f"params {res['params']}")
    for k, s in res['sensors'].items():
        p(f"[{k}] samples {s['samples']} {s['by_result']} ok_cm {s['ok_cm']} gap_us {s['gap_us']}"
          f" dtp_ms {s['dtp_ms']} noisy {s['noisy']} far_high_ms {s['far_high_ms']}")
        p(f"    short < {res['params']['short_cm']} cm: {s['short']} {s['short_by_class']}")
        for d in s['short_detail'][:20]:
            p(f"      t={d['t_trig']} {d['cm']} cm {d['class']} pre={d['pre']} rise={d['rise']} gap={d['gap']}"
              f" dtp={d['dtp']} nv={d['nv']} edges={d['edges']} pwm={d['pwm']}")
    p(f"flag openings {len(res['flag_openings'])}, with nv=1 {res['openings_nv1']}")
    for o in res['flag_openings'][:30]:
        p(f"    t={o['t']} [{o['sensor']}] d={o['d']} nv={o['nv']}")
    for c in res.get('stop_chains', []):
        p(f"    stop [{c['sensor']}] t={c['t_flag']} short->flag {c['raw_to_flag_ms']} ms, lock sample->flag "
          f"{c['lock_to_flag_ms']} ms, far->flag {c['far_to_flag_ms']} ms, lock tick->pwm0 {c['pwm0_ticks']} ticks"
          f" ({c['pwm0_ms']} ms from tick start), flag->stop {c['stop_ms']} ms, PWM rebound rows "
          f"{c['pwm_rebound_rows']}, rows by {c['rows_by']}"
          f"{' DIAG LOST (missing evidence)' if c['diag_lost'] else ''}"
          f"{' DIAG ORDER?' if c['diag_lost'] is None and c['rows_by'] else ''}"
          f"{' CSV GAP (missing rows)' if c['csv_gap'] else ''}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--events', required=True, help='<name>.csv.events.txt from agv_logger')
    ap.add_argument('--csv', help='data CSV of the same run (PWM, rpm)')
    ap.add_argument('--short-cm', type=float, default=None, help='default 20 (#usr) / 30 (#usp)')
    ap.add_argument('--gap-us', type=int, default=500)
    ap.add_argument('--dtp-us', type=int, default=25000)
    ap.add_argument('--rpm-stop', type=float, default=5.0)
    ap.add_argument('--far-cm', type=float, default=40.0, help='really far: beyond this (unlock 40 cm)')
    ap.add_argument('--episode-s', type=float, default=2.0, help='stop chain search limit after the flag')
    ap.add_argument('--tick-us', type=int, default=10000, help='control tick (CSV row = tick start)')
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
