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
Khi (1)-(4) dat va CSV con dang tang (khong dong cuoi ghi do, khong ngung tang qua STALE_S),
l140_yaw_gate do tren cung anh chup CSV da loai trung. Sau hold, cho du mot cua so log moi
theo vi tri mau sau cua so da giu de do lai. --het-gio dem den khi pass hoac vao hold dau
(ke ca luc L140 not_ready), va dem lai neu mat dieu kien cu trong luc hold.
Khi gui that, khong duoc noi --threshold > 0.015 hay --min-still-s < 7.0 (chi dung voi --kho).
Chi pass (sau khi xac nhan lai duoi CSV) moi exec pc_sender.py --ip <ip> --o1 <task>.
Chan doan ra stderr, stdout danh cho sender.
--kho cung do va ghi quyet dinh, roi thoat 0 khi pass. Loi cong/ghi nhat ky: ma 2; het gio: ma 3;
huy bang Ctrl-C: ghi ban ghi cancelled kem total_hold_s va thoat 130.
Moi lan gui/kho tao <csv>.l140.jsonl (them .2, .3,... truoc .jsonl neu da co).
Dong dau ghi tham so va SHA-256; moi hold ghi waiting_s tich luy, dong cuoi ghi total_hold_s.
Hai so nay dem giay don dieu cho rieng cong tu hold dau, khi (1)-(4) dat.
--replay <csv> <t_bat_dau_log_s>: thu ngoai tuyen dieu kien cu (3)+(4) voi moc CHO_S + LE_S.
"""
import argparse
import csv
import hashlib
import io
import itertools
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import NamedTuple, Optional

if __package__:
    from . import l140_yaw_gate
else:
    import l140_yaw_gate

CHO_S = 6.15
LE_S = 2.0
HOLE_S = 0.2
NHIP_ON = 100.0   # Hz khi motor_on = 1 (do 25/11 tren 4 log run03, run05, run06: 100,0-100,1 Hz, dt lon nhat 15 ms; motor tat: 10 Hz)
STALE_S = 0.5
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


class LogSnapshot(NamedTuple):
    rows: list
    sample_count: int
    epoch_start: int
    duplicates: int
    has_incomplete_tail: bool
    read_pos: int
    file_size: int
    fresh: bool
    error: Optional[dict]


class LogReader:
    """Doc dan CSV theo cung quy tac loai trung va loi cua l140_yaw_gate.read_log."""
    def __init__(self, path):
        self.path = path
        self.initialized = False
        self.last_growth_at = None
        self._reset_parser()

    def _reset_parser(self):
        self.pos = 0
        self.line_number = 0
        self.columns = None
        self.timestamp_col = self.seq_col = self.yaw_col = self.motor_col = None
        self.count_cols = self.setpoint_cols = ()
        self.seen = {}
        self.samples = []
        self.rows = []
        self.epoch_start = 0
        self.duplicates = 0

    def _snapshot(self, *, has_incomplete_tail, file_size, fresh, error=None):
        return LogSnapshot(
            rows=self.rows[self.epoch_start:][-3000:],
            sample_count=len(self.samples),
            epoch_start=self.epoch_start,
            duplicates=self.duplicates,
            has_incomplete_tail=has_incomplete_tail,
            read_pos=self.pos,
            file_size=file_size,
            fresh=fresh,
            error=error,
        )

    def refresh(self, now):
        has_incomplete_tail = False
        file_size = 0
        prev_count = len(self.samples)
        err_line = self.line_number
        try:
            with open(self.path, 'rb') as source:
                source.seek(0, io.SEEK_END)
                if source.tell() < self.pos:
                    self._reset_parser()
                    prev_count = 0
                    err_line = 0
                source.seek(self.pos)

                if self.columns is None:
                    header = source.readline()
                    if not header or not header.endswith(b'\n'):
                        has_incomplete_tail = bool(header)
                        source.seek(0, io.SEEK_END)
                        file_size = source.tell()
                        self.initialized = True
                        return self._snapshot(
                            has_incomplete_tail=has_incomplete_tail,
                            file_size=file_size,
                            fresh=False,
                        )
                    columns = next(csv.reader([header.decode('utf-8-sig')], strict=True))
                    indices = {name: index for index, name in enumerate(columns)}
                    if len(indices) != len(columns):
                        raise ValueError('repeated column name in CSV header')
                    missing = [name for name in l140_yaw_gate.REQUIRED_COLUMNS if name not in indices]
                    if missing:
                        raise ValueError(f'missing CSV columns: {", ".join(missing)}')
                    self.columns = columns
                    self.timestamp_col, self.seq_col, self.yaw_col = (
                        indices[name] for name in l140_yaw_gate.SCALAR_COLUMNS
                    )
                    self.count_cols = tuple(indices[name] for name in l140_yaw_gate.COUNTS)
                    self.setpoint_cols = tuple(indices[name] for name in l140_yaw_gate.SETPOINTS)
                    self.motor_col = indices.get('motor_on')
                    self.pos = source.tell()
                    self.line_number = 1

                while True:
                    line_start = source.tell()
                    line = source.readline()
                    if not line:
                        break
                    if not line.endswith(b'\n'):
                        has_incomplete_tail = True
                        source.seek(line_start)
                        break
                    err_line = self.line_number + 1
                    raw = line.rstrip(b'\r\n')
                    fields = next(csv.reader([raw.decode('utf-8')], strict=True))
                    if len(fields) != len(self.columns):
                        raise ValueError(f'expected {len(self.columns)} fields, found {len(fields)}')
                    seq = int(fields[self.seq_col])
                    if seq in self.seen:
                        if raw != self.seen[seq]:
                            raise ValueError(f'conflicting content for log_seq {seq}')
                        self.duplicates += 1
                        self.line_number = err_line
                        self.pos = source.tell()
                        continue

                    timestamp_us = int(fields[self.timestamp_col])
                    counts = tuple(int(fields[col]) for col in self.count_cols)
                    setpoints = tuple(float(fields[col]) for col in self.setpoint_cols)
                    yaw_rad = float(fields[self.yaw_col])
                    if not math.isfinite(yaw_rad) or not all(map(math.isfinite, setpoints)):
                        raise ValueError('non-finite yaw or setpoint')
                    sp_zero = not any(setpoints)
                    motor_on = (fields[self.motor_col] == '1') if self.motor_col is not None else False
                    if self.samples and timestamp_us < self.samples[-1].timestamp_us:
                        self.epoch_start = len(self.samples)
                    self.samples.append(l140_yaw_gate.Sample(timestamp_us, counts, sp_zero, yaw_rad))
                    self.rows.append((timestamp_us / l140_yaw_gate.US_PER_S, counts, motor_on, sp_zero))
                    self.seen[seq] = raw
                    self.line_number = err_line
                    self.pos = source.tell()

                source.seek(0, io.SEEK_END)
                file_size = source.tell()
        except FileNotFoundError:
            self.initialized = True
            return self._snapshot(has_incomplete_tail=False, file_size=0, fresh=False)
        except (OSError, ValueError, csv.Error) as exc:
            location = f'{self.path}, line {err_line}' if err_line else str(self.path)
            err = l140_yaw_gate.LogError(f'{location}: {exc}', self.duplicates)
            return self._snapshot(
                has_incomplete_tail=has_incomplete_tail,
                file_size=file_size,
                fresh=False,
                error=l140_yaw_gate._error_record(err),
            )

        if not self.initialized:
            self.initialized = True
        elif len(self.samples) > prev_count:
            self.last_growth_at = now
        fresh = self.last_growth_at is not None and (now - self.last_growth_at <= STALE_S)
        return self._snapshot(has_incomplete_tail=has_incomplete_tail, file_size=file_size, fresh=fresh)


def snapshot_tail_ok(snap):
    if snap.has_incomplete_tail:
        return False, 'dong cuoi dang ghi do'
    if not snap.fresh:
        return False, 'log ngung tang'
    return True, 'duoi csv hop le'


def is_same_clean_snapshot(latest, snap):
    return (
        latest.error is None
        and latest.sample_count == snap.sample_count
        and latest.duplicates == snap.duplicates
        and latest.read_pos == snap.read_pos
        and latest.file_size == snap.file_size
        and latest.file_size == latest.read_pos
        and not latest.has_incomplete_tail
        and latest.fresh
    )


def check_snapshot(samples, duplicates, a):
    try:
        l140_yaw_gate._validate_number(a.threshold, 'threshold')
        l140_yaw_gate._validate_number(a.min_still_s, 'min-still-s', positive=True)
        l140_yaw_gate._validate_number(a.trim_s, 'trim-s')
        return l140_yaw_gate._check_samples(
            samples, duplicates, a.threshold, a.min_still_s, a.trim_s
        )
    except (ValueError, ArithmeticError) as exc:
        return l140_yaw_gate._error_record(exc, duplicates)


def has_new_window(samples, epoch_start, held_end_idx, min_still_s):
    if held_end_idx is None:
        return True
    if len(samples) - 1 <= held_end_idx:
        return False
    if epoch_start > held_end_idx:
        return True
    start_us = samples[-1].timestamp_us - min_still_s * l140_yaw_gate.US_PER_S
    if start_us < samples[held_end_idx].timestamp_us:
        return False
    if held_end_idx > epoch_start and samples[held_end_idx - 1].timestamp_us >= start_us:
        return False
    return True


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
    """Schedule measurements on distinct deduplicated CSV windows."""
    def __init__(self):
        self.held_end_idx = None
        self.next_poll = 0.0

    def poll(self, a, samples, snap, now):
        if now < self.next_poll:
            return None
        self.next_poll = now + 0.5
        if not has_new_window(samples, snap.epoch_start, self.held_end_idx, a.min_still_s):
            return None
        decision = check_snapshot(samples, snap.duplicates, a)
        if decision['status'] == 'hold':
            self.held_end_idx = len(samples) - 1
        return decision


class WaitState:
    """Persistent wait-loop state across audit close/reopen verification."""
    def __init__(self, csv_path, start):
        self.start = start
        self.timers = WaitTimes(start)
        self.reader = LogReader(csv_path)
        self.yaw = YawRetry()
        self.ev_ok = False
        self.ev_why = ''
        self.last = ''
        self.gate_why = None


def _confirm_pass(a, reader, snap, decision):
    """Confirm CSV tail has not changed and still passes both legacy and L140 checks.

    Re-evaluates whenever new bytes/samples arrive (including during check_snapshot)
    until a fresh read confirms the checked snapshot is unchanged.
    Returns (outcome, latest_snap, latest_decision, fail_why_or_None, legacy_lost).
    outcome is one of: 'pass', 'hold', 'not_ready', 'error', 'blocked'.
    """
    for _ in range(8):
        latest = reader.refresh(time.monotonic())
        if latest.error is not None:
            return 'error', latest, latest.error, None, False
        if is_same_clean_snapshot(latest, snap):
            return 'pass', latest, decision, None, False
        if latest.file_size > latest.read_pos and not latest.has_incomplete_tail:
            continue
        legacy_ok, why = still_ok(latest.rows)
        if not legacy_ok:
            return 'blocked', latest, decision, why, True
        tail_ok, tail_why = snapshot_tail_ok(latest)
        if not tail_ok:
            return 'blocked', latest, decision, tail_why, False
        if latest.sample_count == snap.sample_count and latest.read_pos == snap.read_pos:
            snap = latest
            continue
        recheck = check_snapshot(reader.samples[:latest.sample_count], latest.duplicates, a)
        status = recheck['status']
        if status in ('error', 'hold', 'not_ready'):
            return status, latest, recheck, None, False
        snap, decision = latest, recheck
    return 'blocked', snap, decision, 'csv dang thay doi lien tuc', False


def _revoke_pass(audit, timers, yaw, reason):
    timers.enter('hold' if yaw.held_end_idx is not None else 'legacy')
    write_record(audit, status='revoked', reason=reason, total_hold_s=timers.hold_s)
    print(f'#gui_khi_yen L140 revoked | {reason}', flush=True, file=sys.stderr)


def wait_to_send(a, audit, state):
    timers, reader, yaw = state.timers, state.reader, state.yaw
    try:
        while True:
            now = time.monotonic()
            snap = reader.refresh(now)
            if snap.error is not None:
                timers.enter('hold' if yaw.held_end_idx is not None else 'legacy')
                report(audit, snap.error, timers)
                return 2, snap
            if not state.ev_ok:
                state.ev_ok, state.ev_why = check_events(a.csv + '.events.txt', a.env, a.ctrl)
            if state.ev_ok:
                legacy_ok, why = still_ok(snap.rows)
                tail_ok, tail_why = snapshot_tail_ok(snap) if legacy_ok else (False, why)
                display_why = tail_why if (legacy_ok and not tail_ok) else why
            else:
                legacy_ok, tail_ok = False, False
                why = display_why = state.ev_why
            el = now - state.start
            if display_why != state.last:
                cho_log = snap.rows[-1][0] - snap.rows[0][0] if snap.rows else 0.0
                print(f'#gui_khi_yen {el:5.1f} s | {display_why} | log {cho_log:.1f} s',
                      flush=True, file=sys.stderr)
                state.last = display_why

            legacy_ready = legacy_ok and el >= CHO_S + LE_S
            ready = legacy_ready and tail_ok
            if ready:
                if yaw.held_end_idx is not None:
                    timers.enter('hold')
                decision = yaw.poll(a, reader.samples[:snap.sample_count], snap, now)
                if decision is not None:
                    status = decision['status']
                    if status == 'error':
                        timers.enter('hold' if yaw.held_end_idx is not None else 'legacy')
                        report(audit, decision, timers)
                        return 2, snap
                    if status == 'not_ready':
                        state.gate_why = f"L140 not_ready: {decision['reason']}"
                    if status == 'hold':
                        timers.enter('hold')
                        report(audit, decision, timers)
                    if status == 'pass':
                        outcome, snap, decision, fail_why, legacy_lost = _confirm_pass(
                            a, reader, snap, decision
                        )
                        if outcome == 'error':
                            timers.enter('hold' if yaw.held_end_idx is not None else 'legacy')
                            report(audit, decision, timers)
                            return 2, snap
                        if outcome == 'hold':
                            yaw.held_end_idx = snap.sample_count - 1
                            yaw.next_poll = time.monotonic() + 0.5
                            timers.enter('hold')
                            report(audit, decision, timers)
                        elif outcome == 'pass':
                            for _ in range(8):
                                timers.enter('hold' if yaw.held_end_idx is not None else 'legacy')
                                report(audit, decision, timers)
                                written_snap = snap
                                outcome, snap2, decision2, fail_why, legacy_lost = _confirm_pass(
                                    a, reader, written_snap, decision
                                )
                                if outcome == 'pass' and is_same_clean_snapshot(snap2, written_snap):
                                    timers.enter('done')
                                    print(f'#gui_khi_yen DAT luc {timers.last - state.start:.2f} s sau khi bat dau '
                                          f'(cho_s {CHO_S}, le_s {LE_S})', flush=True, file=sys.stderr)
                                    return 0, snap2
                                revoke_reason = (
                                    'superseded by newer CSV snapshot'
                                    if outcome == 'pass'
                                    else (fail_why or decision2.get('reason', 'csv changed during audit write'))
                                )
                                _revoke_pass(audit, timers, yaw, revoke_reason)
                                if outcome == 'pass':
                                    snap, decision = snap2, decision2
                                    continue
                                snap, decision = snap2, decision2
                                if outcome == 'error':
                                    timers.enter('hold' if yaw.held_end_idx is not None else 'legacy')
                                    report(audit, decision, timers)
                                    return 2, snap
                                if outcome == 'hold':
                                    yaw.held_end_idx = snap.sample_count - 1
                                    yaw.next_poll = time.monotonic() + 0.5
                                    timers.enter('hold')
                                    report(audit, decision, timers)
                                break
                            else:
                                outcome, fail_why, legacy_lost = 'blocked', 'csv dang thay doi lien tuc', False
                        if outcome == 'not_ready':
                            state.gate_why = f"L140 not_ready: {decision['reason']}"
                        elif outcome == 'blocked' and fail_why is not None:
                            if legacy_lost:
                                legacy_ok, legacy_ready, why = False, False, fail_why
                            else:
                                tail_ok, tail_why = False, fail_why
                            ready = False

            if not legacy_ready or yaw.held_end_idx is None:
                timers.enter('legacy')
                if timers.legacy_s > a.het_gio:
                    if not legacy_ok:
                        timeout_why = why
                    elif el < CHO_S + LE_S:
                        timeout_why = 'chua du CHO_S + LE_S tren dong ho Pi'
                    elif not tail_ok:
                        timeout_why = tail_why
                    else:
                        timeout_why = state.gate_why or 'L140 not_ready'
                    report(audit, {'status': 'timeout', 'reason': timeout_why}, timers)
                    print(f'#gui_khi_yen HET_GIO {timers.legacy_s:.1f} s: KHONG GUI ({timeout_why})',
                          flush=True, file=sys.stderr)
                    return 3, snap
            else:
                timers.enter('hold')
            time.sleep(0.05)
    except KeyboardInterrupt:
        timers.enter('cancelled')
        report(audit, {'status': 'cancelled', 'reason': 'interrupted by user'}, timers)
        return 130, None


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
    if not a.kho:
        if a.threshold > l140_yaw_gate.DEFAULT_THRESHOLD:
            ap.error(
                f'gui that khong duoc noi --threshold > {l140_yaw_gate.DEFAULT_THRESHOLD} '
                '(chi dung voi --kho)'
            )
        if a.min_still_s < l140_yaw_gate.DEFAULT_MIN_STILL_S:
            ap.error(
                f'gui that khong duoc rut --min-still-s < {l140_yaw_gate.DEFAULT_MIN_STILL_S} '
                '(chi dung voi --kho)'
            )
    start = time.monotonic()
    state = WaitState(a.csv, start)
    try:
        audit = open_audit(a.csv)
        audit_path = getattr(audit, 'name', None)
        with audit:
            hashes = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                      for path in (Path(__file__), Path(l140_yaw_gate.__file__))}
            write_record(audit, status='start', csv=a.csv, o1=a.o1, dry_run=a.kho, sha256=hashes,
                         threshold_deg_s=a.threshold, min_still_s=a.min_still_s, trim_s=a.trim_s)
            code, handed_snap = wait_to_send(a, audit, state)
        for _ in range(8):
            if code != 0:
                break
            post = state.reader.refresh(time.monotonic())
            if is_same_clean_snapshot(post, handed_snap):
                break
            if not audit_path:
                print('#gui_khi_yen L140 error | csv changed while closing audit',
                      file=sys.stderr, flush=True)
                return 2
            with open(audit_path, 'a', encoding='utf-8') as audit:
                _revoke_pass(audit, state.timers, state.yaw, 'csv changed while closing audit')
                state.yaw.next_poll = 0.0
                code, handed_snap = wait_to_send(a, audit, state)
        else:
            if code == 0:
                print('#gui_khi_yen L140 error | csv kept changing while closing audit',
                      file=sys.stderr, flush=True)
                return 2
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
