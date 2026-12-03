"""
t8_schedule.py: the locked fault schedules of the S06 T8 type I runs (spec S06 v3.7 row T8: Z14, L7-16, L7-17, V4-3,
T8-F 4, 5, 7; fault design 03_CODE/docs/2026-11-14_Thiet_ke_bom_loi_dot1_v1.md section 8.2) and their check.

Four schedules, one per fault kind, in the format of rpi5/fault_schedule.py (one run each, open loop):
  enc         enc_loss, 5 windows on each wheel (20), the four wheels at four different speeds (run with
              --fixed-omega 5,10,15,20 so a fault on the wrong wheel shows), wheels in turn FL, FR, RL, RR
  imu_loss    imu_loss, 5 windows
  imu_delay   imu_delay d_ms = DELAY_MS, 5 windows, IMU from --imu-profile t8
  gyro_scale  gyro_scale s = GYRO_S, 5 windows, IMU from --imu-profile t8
Times are steps (ms) from t0 = step 0 of a --steps run (fault_schedule: no phases without --finite-run).

check_t8 adds the T8 rules to fault_schedule.check:
  * every window lasts >= MIN_WINDOW_PERIODS report periods at REPORT_HZ (spec: "cửa sổ mất IMU dài >= 10 chu kỳ";
    applied to every kind, CODE choice);
  * enc: 5 windows per wheel; the windows do not overlap; before each window the wheel turns without a fault for
    >= PRE_ENC_MS (spec Z14: |dcount| >= 1 in every 20 ms window of the 0.5 s before) and after it for >= the same
    (recovery), so two windows are >= PRE_ENC_MS apart and the first starts >= PRE_ENC_MS + SETTLE_MS;
  * imu_loss: >= PRE_IMU_MS of fault-free reports before each window (spec Z14: T4 throughput in the 2 s before)
    and >= POST_IMU_MS after (recovery + T4 throughput again within 1 s);
  * imu_delay, gyro_scale: each window widened by WIDEN_MS on each side (the report set of L7-16 (iii)) lies inside
    one monotonic segment of t8_imu_profile and inside the run; the time outside every widened window is >= FREE_MS
    (V4-3: the set that sets the tolerance must cover >= 2 s of source frames);
  * imu_delay: a = d > 2 B / r with B = q + r * u_can (T8-F 7, design bound U_CAN_MS);
  * gyro_scale: |s * gz| >= GYRO_STEPS gz steps over the whole window ("(1 - s) gz lệch nhiều bước lượng tử ở mọi
    điểm của đoạn dốc trong cửa sổ").

Numbers marked [ĐỀ XUẤT CODE_S06 04/12] are not locked by THESIS (spec: "giá trị khóa cùng hồ sơ kích thích, trước
lượt chấm"). Run:  python rpi5/t8_schedule.py --kind enc --out T8_enc.csv   (prints the --steps to use)
                   python rpi5/t8_schedule.py --check T8_enc.csv --kind enc --run-ms 56000
"""
from __future__ import annotations

import argparse
import sys
from fractions import Fraction
from typing import List, Sequence, Tuple

import fault_schedule as fs
import t8_imu_profile as prof
from protocol import IMU_RANGES

REPORT_HZ = 20                      # spec T8: every T8 run at 20 Hz (C4)
PERIOD_MS = 1000 // REPORT_HZ       # 50 ms
MIN_WINDOW_PERIODS = 10             # spec: loss window >= 10 report periods
N_PER_KIND = 5                      # spec T8-F 4: each fault 5 times (enc: 5 per wheel)
PRE_ENC_MS = 500                    # spec Z14: the 0.5 s before an encoder window
SETTLE_MS = 1000                    # [ĐỀ XUẤT] open-loop speeds settled before the first window
PRE_IMU_MS = 2000                   # spec Z14: T4 throughput in the 2 s before the loss
POST_IMU_MS = 1000                  # spec Z14: T4 throughput again within 1 s after recovery
WIDEN_MS = 1000                     # spec L7-16 (iii): [start - 1 s; end + 1 s]
FREE_MS = 2000                      # spec V4-3: >= 2 s of source frames outside every widened window
Q_GZ = IMU_RANGES[0] / 32767        # one gz step of the frame, rad/s (HIL_IMU_GYRO_MAX / 32767)
U_CAN_MS = 0.5                      # [ĐỀ XUẤT] design bound of u_can (spec example), re-checked on the run itself
GYRO_STEPS = 20                     # [ĐỀ XUẤT] "nhiều bước lượng tử": >= 20 gz steps
DELAY_MS = 100                      # [ĐỀ XUẤT] d of the delay windows (type II uses 100 ms too)
GYRO_S = Fraction(3, 10)            # [ĐỀ XUẤT] s of the inconsistency windows (type II uses 0.05 and 0.3)
FIXED_OMEGA = (5, 10, 15, 20)       # spec Q4 example, rad/s, FL FR RL RR (--fixed-omega)

KINDS = ('enc', 'imu_loss', 'imu_delay', 'gyro_scale')
FAULT_OF = {'enc': 'enc_loss', 'imu_loss': 'imu_loss', 'imu_delay': 'imu_delay', 'gyro_scale': 'gyro_scale'}
TAIL_MS = 3000                      # [ĐỀ XUẤT] fault-free tail after the last window


class T8Error(ValueError):
    pass


def make_rows(kind: str) -> Tuple[List[fs.Row], int]:
    """Rows of the locked schedule of one kind and the run length (ms) it needs. Layout [ĐỀ XUẤT]."""
    rows = []
    if kind == 'enc':
        win, gap = 1000, 1500
        t = PRE_ENC_MS + SETTLE_MS + 1500          # 3000 ms
        for k in range(N_PER_KIND):
            for w in fs.WHEELS:
                rows.append(fs.Row(f'ENC-{w}-{k + 1}', 'enc_loss', w, t, t + win))
                t += win + gap
        return rows, t - gap + TAIL_MS
    if kind == 'imu_loss':
        win, gap = 1000, PRE_IMU_MS + POST_IMU_MS
        t = PRE_IMU_MS + 1000
        for k in range(N_PER_KIND):
            rows.append(fs.Row(f'IMU-LOSS-{k + 1}', 'imu_loss', 'imu', t, t + win))
            t += win + gap
        return rows, t - gap + TAIL_MS
    if kind in ('imu_delay', 'gyro_scale'):
        win, gap = 2000, 3000                       # widened windows 1 s apart
        t = WIDEN_MS + FREE_MS + 1000               # 4000 ms: 3 s free before the first widened window
        for k in range(N_PER_KIND):
            if kind == 'imu_delay':
                rows.append(fs.Row(f'IMU-DLY-{k + 1}', 'imu_delay', 'imu', t, t + win, (('d_ms', DELAY_MS),)))
            else:
                rows.append(fs.Row(f'GYRO-S-{k + 1}', 'gyro_scale', 'gz', t, t + win, (('s', GYRO_S),)))
            t += win + gap
        return rows, t - gap + TAIL_MS
    raise T8Error(f'kind {kind!r} not in {KINDS}')


def _fmt_param(v) -> str:
    if isinstance(v, Fraction):
        return str(float(v)) if v.denominator != 1 else str(v.numerator)
    return str(v)


def to_csv(rows: Sequence[fs.Row], kind: str, run_ms: int) -> str:
    out = [fs.MAGIC,
           f'# S06 T8 type I, kind {kind}, run --steps {run_ms}, IMU --imu-profile t8, report {REPORT_HZ} Hz'
           + (f', --fixed-omega {",".join(map(str, FIXED_OMEGA))}' if kind == 'enc' else ''),
           ','.join(fs.COLUMNS)]
    for r in rows:
        params = ';'.join(f'{k}={_fmt_param(v)}' for k, v in r.params)
        out.append(f'{r.id},{r.fault},{r.target},{r.start_ms},{r.end_ms},{params}')
    return '\n'.join(out) + '\n'


def _merge(spans: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
    out = []
    for a, b in sorted(spans):
        if out and a <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def check_t8(rows: Sequence[fs.Row], kind: str, run_ms: int) -> None:
    """T8 rules on top of fault_schedule.check (module docstring). Raises T8Error."""
    if kind not in KINDS:
        raise T8Error(f'kind {kind!r} not in {KINDS}')
    imu_source = 'profile'
    try:
        fs.check(rows, run_ms, imu_source, None)
    except fs.ScheduleError as e:
        raise T8Error(str(e)) from None
    want = FAULT_OF[kind]
    bad = [r.id for r in rows if r.fault != want]
    if bad:
        raise T8Error(f'kind {kind}: rows {bad} are not {want}')
    for r in rows:
        if r.end_ms - r.start_ms < MIN_WINDOW_PERIODS * PERIOD_MS:
            raise T8Error(f'{r.id!r}: window {r.end_ms - r.start_ms} ms < {MIN_WINDOW_PERIODS} report periods '
                          f'({MIN_WINDOW_PERIODS * PERIOD_MS} ms at {REPORT_HZ} Hz)')
    rs = sorted(rows, key=lambda r: r.start_ms)
    if kind == 'enc':
        for w in fs.WHEELS:
            n = sum(1 for r in rows if r.target == w)
            if n != N_PER_KIND:
                raise T8Error(f'wheel {w}: {n} windows, need {N_PER_KIND} (spec T8-F 4)')
        if any('+' in r.target for r in rows):
            raise T8Error('one wheel per window (a fault on the wrong wheel must show)')
        if rs[0].start_ms < PRE_ENC_MS + SETTLE_MS:
            raise T8Error(f'{rs[0].id!r}: starts before {PRE_ENC_MS + SETTLE_MS} ms (settle + 0.5 s before)')
        for a, b in zip(rs, rs[1:]):
            if b.start_ms - a.end_ms < PRE_ENC_MS:
                raise T8Error(f'{a.id!r} -> {b.id!r}: {b.start_ms - a.end_ms} ms apart, need >= {PRE_ENC_MS} '
                              f'(recovery, then 0.5 s before the next window)')
        if run_ms - rs[-1].end_ms < PRE_ENC_MS:
            raise T8Error(f'{rs[-1].id!r}: < {PRE_ENC_MS} ms of run after the last window (recovery)')
    elif kind == 'imu_loss':
        if len(rows) != N_PER_KIND:
            raise T8Error(f'{len(rows)} windows, need {N_PER_KIND}')
        if rs[0].start_ms < PRE_IMU_MS:
            raise T8Error(f'{rs[0].id!r}: < {PRE_IMU_MS} ms of reports before it')
        for a, b in zip(rs, rs[1:]):
            if b.start_ms - a.end_ms < POST_IMU_MS + PRE_IMU_MS:
                raise T8Error(f'{a.id!r} -> {b.id!r}: {b.start_ms - a.end_ms} ms apart, need >= '
                              f'{POST_IMU_MS + PRE_IMU_MS} (1 s recovery + 2 s before the next)')
        if run_ms - rs[-1].end_ms < POST_IMU_MS:
            raise T8Error(f'{rs[-1].id!r}: < {POST_IMU_MS} ms of run after the last window')
    else:
        if len(rows) != N_PER_KIND:
            raise T8Error(f'{len(rows)} windows, need {N_PER_KIND}')
        widened = []
        for r in rs:
            a, b = r.start_ms - WIDEN_MS, r.end_ms + WIDEN_MS
            if a < 0 or b > run_ms:
                raise T8Error(f'{r.id!r}: widened window [{a}, {b}) ms not inside the run [0, {run_ms})')
            if prof.segment(a / 1000) != prof.segment((b - 1) / 1000):
                raise T8Error(f'{r.id!r}: widened window [{a}, {b}) ms crosses a turn of the t8 profile '
                              f'(segments of {prof.SEG_S:g} s): wz, ax not monotonic over it')
            widened.append((a, b))
        free = run_ms - sum(b - a for a, b in _merge(widened))
        if free < FREE_MS:
            raise T8Error(f'{free} ms of source frames outside every widened window, need >= {FREE_MS} (V4-3)')
        if kind == 'imu_delay':
            q, r = Q_GZ, prof.WZ_RATE
            bound_ms = 2 * (q + r * U_CAN_MS / 1000) / r * 1000
            for row in rs:
                if row.p('d_ms') <= bound_ms:
                    raise T8Error(f'{row.id!r}: d = {row.p("d_ms")} ms <= 2B/r = {bound_ms:.2f} ms (T8-F 7)')
        else:
            for row in rs:
                s = float(row.p('s'))
                # |gz| is smallest at an end of the window or where it crosses 0 inside it
                g = [abs(prof.gz(t / 1000)) for t in (row.start_ms, row.end_ms - 1)]
                if prof.gz(row.start_ms / 1000) * prof.gz((row.end_ms - 1) / 1000) <= 0:
                    g.append(0.0)
                if abs(s) * min(g) < GYRO_STEPS * Q_GZ:
                    raise T8Error(f'{row.id!r}: |s gz| down to {abs(s) * min(g):.4f} rad/s < {GYRO_STEPS} gz steps '
                                  f'({GYRO_STEPS * Q_GZ:.4f} rad/s)')


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--kind', required=True, choices=KINDS)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--out', help='write the locked schedule of --kind to this CSV')
    g.add_argument('--check', metavar='CSV', help='check a schedule file (needs --run-ms)')
    ap.add_argument('--run-ms', type=int, default=None, help='run length (--steps) for --check')
    a = ap.parse_args(argv)
    try:
        if a.out:
            rows, run_ms = make_rows(a.kind)
            check_t8(rows, a.kind, run_ms)
            text = to_csv(rows, a.kind, run_ms)
            check_t8(fs.parse(text), a.kind, run_ms)          # the file as written parses to the same meaning
            with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
                f.write(text)
            print(f'{a.out}: {len(rows)} windows, kind {a.kind}, run --steps {run_ms}')
        else:
            if a.run_ms is None:
                ap.error('--check needs --run-ms')
            with open(a.check, encoding='utf-8') as f:
                check_t8(fs.parse(f.read()), a.kind, a.run_ms)
            print(f'{a.check}: ok, kind {a.kind}, run {a.run_ms} ms')
    except (T8Error, fs.ScheduleError) as e:
        print(f'loi: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
