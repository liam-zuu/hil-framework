#!/usr/bin/env python3
"""Gui lich O1 cho xe tren san khi du dieu kien dau luot va cong troi yaw L140 dat.

Nguon: 05_DATA/results/C8/2026-11-24_run06/gui_khi_yen/gui_khi_yen.py
SHA-256 ban goc: 127bfa4a42203a3f7d38b2320950b485509df95463ea09a5a51b7d64b287d2bf

Chay TREN PI (python3, khong can numpy), sau khi Liam nhan "quay roi" (SWA da bat, logger da chay tu truoc):
  python3 gui_khi_yen.py --csv ~/c8_x/<luot>.csv --o1 O1-F08 --env ladrc --ctrl ADRC [--kho]
Dieu kien gui (tat ca):
  (1) events co '#fw ... env=<env>', '#gain ... ctrl=<ctrl>', '#us,ev=start ... on=0 ... swb=2000' (kiem cu cua CAM);
  (2) da qua it nhat T_MIN = CHO_S + LE_S giay (dong ho Pi) ke tu luc script bat dau. Script bat dau SAU khi Liam
      da bam quay va nhan tin, nen camera da quay it nhat chung do; LE_S = 2 s phong khi Liam nhan truoc luc may
      that su quay (AirPods);
  (3) trong CHO_S giay log cuoi (dong ho xe, timestamp_us): motor_on = 1 o moi dong, bon so dem banh khong doi,
      setpoint = 0, va du dong (>= 90 % cua NHIP_ON x CHO_S dong), khong lo > 0,2 s;
  (4) dong log dau tien som hon lenh it nhat CHO_S (J dong 51).
Khi (1)-(4) dat, l140_yaw_gate.check do tren cung CSV. Sau hold, cho du mot cua so
log moi de do lai. --het-gio chi dem luc con cho (1)-(4), ke ca neu mat dieu kien cu.
Chi pass moi exec pc_sender.py --ip <ip> --o1 <task>. Chan doan ra stderr, stdout danh cho sender.
--kho cung do va ghi quyet dinh, roi thoat 0 khi pass. Loi cong/ghi nhat ky: ma 2; het gio: ma 3.
Moi lan gui/kho tao <csv>.l140.jsonl (them .2, .3,... truoc .jsonl neu da co).
Dong dau ghi tham so va SHA-256; moi hold ghi waiting_s tich luy, dong cuoi ghi total_hold_s.
Hai so nay dem giay don dieu cho rieng cong tu hold dau, khi (1)-(4) dat.
--replay <csv> <t_bat_dau_log_s>: thu ngoai tuyen dieu kien cu (3)+(4) voi moc CHO_S + LE_S.
"""
import argparse
import csv
import hashlib
import itertools
import json
import math
import os
from pathlib import Path
import sys
import time

if __package__:
    from . import l140_yaw_gate
else:
    import l140_yaw_gate

CHO_S = 6.15
LE_S = 2.0
HOLE_S = 0.2
NHIP_ON = 100.0   # Hz khi motor_on = 1 (do 25/11 tren 4 log run03, run05, run06: 100,0-100,1 Hz, dt lon nhat 15 ms; motor tat: 10 Hz)
COUNTS = ('fl_count', 'fr_count', 'rl_count', 'rr_count')
SP = ('sp_vx', 'sp_vy', 'sp_wz')


def check_events(path, env, ctrl):
    try:
        with open(path, encoding='utf-8', errors='replace') as stream:
            txt = stream.read()
    except OSError:
        return False, 'chua co events'
    fw = any('#fw' in l and f'env={env}' in l for l in txt.splitlines())
    gn = any('#gain' in l and f'ctrl={ctrl}' in l for l in txt.splitlines())
    us = any('#us,ev=start' in l and 'on=0' in l and 'swb=2000' in l for l in txt.splitlines())
    miss = [n for n, ok in (('#fw env', fw), ('#gain ctrl', gn), ('#us on=0 swb=2000', us)) if not ok]
    return not miss, ('events du' if not miss else 'thieu ' + ', '.join(miss))


def still_ok(rows):
    """rows: [(t_s, counts, motor_on, sp_zero)] theo thu tu log. (ok, ly_do) cho CHO_S giay cuoi."""
    if len(rows) < 3:
        return False, 'it dong'
    t_end = rows[-1][0]
    if t_end - rows[0][0] < CHO_S:
        return False, f'log moi {t_end - rows[0][0]:.2f} s'
    win = [r for r in rows if r[0] >= t_end - CHO_S]
    if not all(r[2] for r in win):
        return False, 'motor_on chua bat du'
    if len(win) < 0.9 * CHO_S * NHIP_ON:
        return False, 'thieu dong'
    if max(b[0] - a[0] for a, b in zip(win, win[1:])) > HOLE_S:
        return False, 'lo log'
    if not all(r[3] for r in win):
        return False, 'setpoint khac 0'
    if any(r[1] != win[0][1] for r in win):
        return False, 'banh nhich'
    return True, 'dung yen du'


def parse(r):
    return (int(r['timestamp_us']) / 1e6, tuple(int(r[k]) for k in COUNTS), r['motor_on'] == '1',
            all(abs(float(r[k])) == 0.0 for k in SP))


class Tail:
    """Doc dan file CSV dang duoc ghi (logger flush tung dong); chi lay dong da tron."""
    def __init__(self, path):
        self.path, self.pos, self.hdr, self.buf = path, 0, None, ''
        self.rows = []

    def latest(self):
        self.rows = (self.rows + self.new_rows())[-3000:]
        return self.rows

    def new_rows(self):
        try:
            with open(self.path, encoding='utf-8', errors='replace') as f:
                f.seek(self.pos)
                chunk = f.read()
                self.pos = f.tell()
        except OSError:
            return []
        self.buf += chunk
        lines = self.buf.split('\n')
        self.buf = lines.pop()
        out = []
        for ln in lines:
            if not ln.strip():
                continue
            if self.hdr is None:
                self.hdr = ln.strip().split(',')
                continue
            v = ln.strip().split(',')
            if len(v) != len(self.hdr):
                continue
            try:
                out.append(parse(dict(zip(self.hdr, v))))
            except (KeyError, ValueError):
                continue
        return out


def replay(path, t_start_log):
    with open(path, encoding='utf-8') as stream:
        rows = [parse(r) for r in csv.DictReader(stream)]
    t0 = rows[0][0]
    seen, t_first = [], None
    for r in rows:
        seen.append(r)
        t = r[0] - t0
        if t < t_start_log + CHO_S + LE_S:
            continue
        ok, why = still_ok(seen[-2000:])
        if ok:
            t_first = t
            break
    t_cmd = next((r[0] - t0 for r in rows if not r[3]), None)
    command = 'chua co' if t_cmd is None else f'{t_cmd:.2f} s'
    print(f'{os.path.basename(path)}: bat dau {t_start_log:.2f} s -> dieu kien dat luc {t_first} s; lenh that luc {command}')
    # kiem nguoc: trong luc xe chay (tu lenh toi het dong) khong duoc bao dung yen o bat ky dong nao truoc khi xe dung han
    bad = 0
    for k in range(len(rows)):
        if t_cmd is not None and t_cmd < rows[k][0] - t0 < t_cmd + CHO_S:
            ok, _ = still_ok(rows[max(0, k - 2000):k + 1])
            bad += ok
    print(f'   so dong bao "dung yen" trong {CHO_S} s ngay sau lenh (phai 0): {bad}')
    return t_first, bad


def open_audit(csv_path):
    for attempt in itertools.count(1):
        suffix = '' if attempt == 1 else f'.{attempt}'
        try:
            return open(f'{csv_path}.l140{suffix}.jsonl', 'x', encoding='utf-8')
        except FileExistsError:
            continue


def write_record(stream, **fields):
    print(json.dumps({'pi_epoch_s': time.time(), **fields}, allow_nan=False), file=stream, flush=True)


class WaitTimes:
    """Separate monotonic seconds waiting for (1)-(4) and waiting under a yaw hold."""
    def __init__(self, start):
        self.last = start
        self.phase = 'legacy'
        self.legacy_s = self.hold_s = 0.0

    def enter(self, phase):
        now = time.monotonic()
        if self.phase == 'legacy':
            self.legacy_s += now - self.last
        elif self.phase == 'hold':
            self.hold_s += now - self.last
        self.last, self.phase = now, phase


def report(stream, decision, timers):
    status = decision['status']
    duration = {'waiting_s': timers.hold_s} if status == 'hold' else {'total_hold_s': timers.hold_s}
    write_record(stream, **decision, **duration)
    slope = decision.get('slope_deg_s')
    detail = decision['reason'] if slope is None else f'{slope:+.6f} deg/s'
    print(f'#gui_khi_yen L140 {status} | {detail} | hold {timers.hold_s:.3f} s',
          file=sys.stderr, flush=True)


class YawRetry:
    """Schedule measurements on distinct CSV windows; the Pi clock also drives read-error checks."""
    def __init__(self):
        self.held_end_s = None
        self.next_poll = self.verify_at = 0.0

    def poll(self, a, log_end_s, now):
        if now < self.next_poll:
            return None
        self.next_poll = now + 0.5
        if self.held_end_s is not None and log_end_s < self.held_end_s + a.min_still_s:
            if now < self.verify_at:
                return None
            # A stalled CSV can contain a read error. A backward timestamp in
            # the legacy tail can be a duplicate; inspect the gate's deduplicated log.
            self.verify_at = now + max(0.5, a.min_still_s)
            try:
                samples, _ = l140_yaw_gate.read_log(a.csv, require_header=True)
            except l140_yaw_gate.LogNotReady:
                return None
            except l140_yaw_gate.LogError as exc:
                return {'status': 'error', 'reason': str(exc), 'duplicates_ignored': exc.duplicates_ignored}
            if not samples or self.held_end_s <= samples[-1].timestamp_us / 1e6 < self.held_end_s + a.min_still_s:
                return None
        decision = l140_yaw_gate.check(a.csv, threshold=a.threshold,
                                       min_still_s=a.min_still_s, trim_s=a.trim_s)
        if decision['status'] == 'hold':
            self.held_end_s = decision['window_end_us'] / 1e6
            self.verify_at = time.monotonic() + max(0.5, a.min_still_s)
        return decision


def wait_to_send(a, audit, start):
    timers = WaitTimes(start)
    tail, last = Tail(a.csv), ''
    ev_ok = False
    yaw = YawRetry()
    while True:
        rows = tail.latest()
        if not ev_ok:
            ev_ok, ev_why = check_events(a.csv + '.events.txt', a.env, a.ctrl)
        ok, why = still_ok(rows) if ev_ok else (False, ev_why)
        now = time.monotonic()
        el = now - start
        if why != last:
            cho_log = rows[-1][0] - rows[0][0] if rows else 0.0
            print(f'#gui_khi_yen {el:5.1f} s | {why} | log {cho_log:.1f} s', flush=True, file=sys.stderr)
            last = why

        ready = ok and el >= CHO_S + LE_S
        if ready:
            timers.enter('hold' if yaw.held_end_s is not None else 'gate')
            decision = yaw.poll(a, rows[-1][0], now)
            if decision is not None:
                status = decision['status']
                timers.enter('hold' if yaw.held_end_s is not None else 'gate')
                if status == 'error':
                    report(audit, decision, timers)
                    return 2
                if status == 'hold':
                    report(audit, decision, timers)
                if status == 'pass':
                    # Reading yaw can take time on the Pi. Check motor_on and the other
                    # original conditions again, including rows appended during check().
                    ready, why = still_ok(tail.latest())
                    if ready:
                        timers.enter('done')
                        report(audit, decision, timers)
                        print(f'#gui_khi_yen DAT luc {timers.last - start:.2f} s sau khi bat dau '
                              f'(cho_s {CHO_S}, le_s {LE_S})', flush=True, file=sys.stderr)
                        return 0
        if not ready:
            timers.enter('legacy')
            if timers.legacy_s > a.het_gio:
                if ok and el < CHO_S + LE_S:
                    why = 'chua du CHO_S + LE_S tren dong ho Pi'
                report(audit, {'status': 'timeout', 'reason': why}, timers)
                print(f'#gui_khi_yen HET_GIO {timers.legacy_s:.1f} s: KHONG GUI ({why})',
                      flush=True, file=sys.stderr)
                return 3
        time.sleep(0.05)


def finite_float(value):
    result = float(value)
    if not math.isfinite(result):
        raise argparse.ArgumentTypeError('can so huu han')
    return result


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv')
    ap.add_argument('--o1')
    ap.add_argument('--env', default='ladrc')
    ap.add_argument('--ctrl', default='ADRC')
    ap.add_argument('--ip', default='192.168.1.69')
    ap.add_argument('--sender', default=os.path.expanduser('~/hil-framework/rpi5/pc_sender.py'))
    ap.add_argument('--python', default='python3', help='trinh thong dich chay sender (Pi: python3)')
    ap.add_argument('--het-gio', type=float, default=60.0)
    ap.add_argument('--threshold', type=finite_float, default=l140_yaw_gate.DEFAULT_THRESHOLD,
                    help='nguong tri tuyet doi do doc yaw (deg/s)')
    ap.add_argument('--min-still-s', type=finite_float, default=l140_yaw_gate.DEFAULT_MIN_STILL_S,
                    help='thoi luong cua so do yaw (s)')
    ap.add_argument('--trim-s', type=finite_float, default=l140_yaw_gate.DEFAULT_TRIM_S,
                    help='thoi gian cat dau doan dung yen (s)')
    ap.add_argument('--kho', action='store_true')
    ap.add_argument('--replay', nargs=2, metavar=('CSV', 'T_BAT_DAU_S'))
    a = ap.parse_args(argv)
    if a.replay:
        t, bad = replay(a.replay[0], float(a.replay[1]))
        return 0 if t is not None and bad == 0 else 1
    if not a.csv or not (a.o1 or a.kho):
        ap.error('can --csv va (--o1 hoac --kho)')
    start = time.monotonic()
    try:
        with open_audit(a.csv) as audit:
            hashes = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                      for path in (Path(__file__), Path(l140_yaw_gate.__file__))}
            write_record(audit, status='start', csv=a.csv, o1=a.o1, dry_run=a.kho, sha256=hashes,
                         threshold_deg_s=a.threshold, min_still_s=a.min_still_s, trim_s=a.trim_s)
            code = wait_to_send(a, audit, start)
    except OSError as exc:
        print(f'#gui_khi_yen L140 error | {exc}', file=sys.stderr, flush=True)
        return 2
    if code:
        return code
    if a.kho:
        print('#gui_khi_yen KHO: se gui, khong gui', flush=True, file=sys.stderr)
        return 0
    os.execvp(a.python, [a.python, a.sender, '--ip', a.ip, '--o1', a.o1])


if __name__ == '__main__':
    sys.exit(main())
