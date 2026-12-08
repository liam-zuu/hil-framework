"""
imu_noise_motor.py: gyro z noise of the BNO085 on the car with the wheels lifted, motors turning
versus motors off, from the CAR_LIFTED logs; writes the statistics and the replay file of the
"motors turning" samples (plant part 4, imu_model_motor.MotorImuNoise).

Liam 03/12/2026 at THESIS ("kêu nó làm đi"; HANDOFF_THESIS.md, history_THESIS "Liam chốt làm phần 4"),
task given by CODE local_e0f35cf9 to CODE_KIEMCLIP: fit only on the motor-turning stretches of
CAR_LIFTED 2026-11-10_run01, 2026-11-14_run01, 2026-11-23_run01 (pi/*.csv, column gz); never the
K session of 2026-12-01 (the comparison reference).

Cut (per log line of pi/<test>.csv, logger of the car, 86+ columns):
  - motors turning: max |pwm_fl, pwm_fr, pwm_rl, pwm_rr| > 0.02 (pwm is an integer duty, so any
    non-zero duty); motors off: all four pwm == 0;
  - one sample per gyro report: the line where gyro_n differs from the line before (the logger
    holds gz between 20 Hz reports and logs at 10-100 Hz; a report between two lines that both
    changed gyro_n by 2 is not in the log, counted as n_skipped_reports);
  - g_valid == 1 when the column is there;
  - k_gz = round(gz / 2^-9): the log prints gz with 3 decimals, the chip output is on the 2^-9 grid,
    so |gz/2^-9 - k| <= 0.26 < 0.5 (checked, max written in the header).
Derived files are skipped: *.csv.* (logger side files) and *_sau_boot.csv (cat_sau_boot.py cut of
another log of the same run, 2026-11-23_run01; counting it would repeat the same samples).

Outputs:
  --out DIR:   per_file.csv (one line per source file and state), summary.json, stdout of the run;
  --replay:    rpi5/data/imu_noise_motor_replay_20hz.csv, columns i, k_gz; header with every source
               path, its SHA-256 (LF line ends), rows taken, the cut, and how the seed picks the start.

  python tools/imu_noise_motor.py --root D:/CLAUDE_THESIS \
      --runs 05_DATA/results/CAR_LIFTED/2026-11-10_run01 05_DATA/results/CAR_LIFTED/2026-11-14_run01 \
             05_DATA/results/CAR_LIFTED/2026-11-23_run01 \
      --out 05_DATA/results/IMU_NOISE_MOTOR/2026-12-03_run01 --replay rpi5/data/imu_noise_motor_replay_20hz.csv
"""
import argparse
import csv
import glob
import hashlib
import json
import math
import os
import statistics
import sys

GYRO_STEP = 2.0 ** -9            # rad/s, SH-2 Q9 output step
PWM_ON = 0.02                    # |pwm| above this on any wheel = motors turning (CODE 03/12)
PWM_COLS = ('pwm_fl', 'pwm_fr', 'pwm_rl', 'pwm_rr')
RATE_HZ = 20.0                   # car firmware IMU_REPORT_PERIOD_US 50000 (AGV src/imu/imu.h)
EXCLUDED_K_SESSION = '2026-12-01'   # buổi K: the comparison reference, never fitted


def sha256_lf(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read().replace(b'\r\n', b'\n')).hexdigest()


def source_files(run_dir):
    out = []
    for f in sorted(glob.glob(os.path.join(run_dir, 'pi', '*.csv'))):
        name = os.path.basename(f)
        if '.csv.' in name or name.endswith('_sau_boot.csv'):
            continue
        out.append(f)
    return out


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def read_reports(path):
    """One (state, k_gz) per gyro report of the file, in log order; state 'on', 'off' or None
    (some wheel duty between 0 and PWM_ON: neither). Also the count of reports the log skipped
    and the largest distance of gz / 2^-9 from its integer."""
    out, skipped, snap = [], 0, 0.0
    prev_n = None
    with open(path, newline='', encoding='utf-8') as f:
        rows = csv.DictReader(line for line in f if not line.startswith('#'))
        if 'gz' not in rows.fieldnames or 'gyro_n' not in rows.fieldnames:
            raise SystemExit(f'{path}: no gz / gyro_n column')
        has_valid = 'g_valid' in rows.fieldnames
        for r in rows:
            n = _num(r['gyro_n'])
            if math.isnan(n):
                continue
            new = prev_n is None or n != prev_n
            if prev_n is not None and n - prev_n > 1:
                skipped += int(n - prev_n) - 1
            prev_n = n
            if not new:
                continue
            gz = _num(r['gz'])
            if math.isnan(gz) or (has_valid and _num(r['g_valid']) != 1):
                continue
            p = max(abs(_num(r[c])) for c in PWM_COLS)
            if math.isnan(p):
                continue
            k = gz / GYRO_STEP
            snap = max(snap, abs(k - round(k)))
            state = 'on' if p > PWM_ON else ('off' if p == 0 else None)
            out.append((state, int(round(k))))
    return out, skipped, snap


def per_line_std(path, state):
    """CODE's first estimate (side note 2026-12-03_CODE_gz_std_tam.py): std of gz over every log
    line of the state, repeats of a held report included. Kept only to cross-check."""
    xs = []
    with open(path, newline='', encoding='utf-8') as f:
        for r in csv.DictReader(line for line in f if not line.startswith('#')):
            p = max(abs(_num(r[c])) for c in PWM_COLS)
            gz = _num(r['gz'])
            if math.isnan(gz) or math.isnan(p):
                continue
            if (state == 'on' and p > PWM_ON) or (state == 'off' and p < 1e-6):
                xs.append(gz)
    return statistics.stdev(xs) if len(xs) >= 50 else math.nan, len(xs)


def stats(ks):
    x = [k * GYRO_STEP for k in ks]
    if len(x) < 2:
        return dict(n=len(x), mean=math.nan, std=math.nan, rms=math.nan, p_nonzero=math.nan, max_abs=math.nan)
    return dict(n=len(x), mean=statistics.fmean(x), std=statistics.stdev(x),
                rms=math.sqrt(statistics.fmean(v * v for v in x)),
                p_nonzero=sum(1 for k in ks if k != 0) / len(ks), max_abs=max(abs(v) for v in x))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', required=True, help='thesis root; source labels are relative to it')
    ap.add_argument('--runs', nargs='+', required=True, help='CAR_LIFTED run folders (relative to --root)')
    ap.add_argument('--out', required=True, help='results folder (relative to --root), must be new or empty')
    ap.add_argument('--replay', default=None, help='replay file to write (relative to this repo)')
    ap.add_argument('--static-replay', default=None,
                    help='rpi5/data/imu_noise_replay_20hz.csv, its k_gz std is printed for comparison')
    a = ap.parse_args()
    for r in a.runs:
        if EXCLUDED_K_SESSION in r:
            sys.exit(f'{r}: the K session {EXCLUDED_K_SESSION} is the comparison reference, not fitted')
    out = os.path.join(a.root, a.out)
    if os.path.isdir(out) and os.listdir(out):
        sys.exit(f'{out} already holds data: use a new folder')
    os.makedirs(out, exist_ok=True)

    lines, sources, on_all, off_all = [], [], [], []
    snap_max, file_std = 0.0, {'on': [], 'off': []}
    for run in a.runs:
        files = source_files(os.path.join(a.root, run))
        if not files:
            sys.exit(f'{run}: no pi/*.csv')
        for f in files:
            label = os.path.relpath(f, a.root).replace('\\', '/')
            reps, skipped, snap = read_reports(f)
            snap_max = max(snap_max, snap)
            on = [k for s, k in reps if s == 'on']
            off = [k for s, k in reps if s == 'off']
            n_seg = sum(1 for i, (s, _) in enumerate(reps) if s == 'on' and (i == 0 or reps[i - 1][0] != 'on'))
            sources.append(dict(path=label, sha256=sha256_lf(f), n_on=len(on), n_on_segments=n_seg,
                                skipped_reports=skipped))
            on_all += on
            off_all += off
            for state, ks in (('on', on), ('off', off)):
                s = stats(ks)
                pl_std, pl_n = per_line_std(f, state)
                if s['n'] >= 20:
                    file_std[state].append(s['std'])
                lines.append(dict(source=label, state=state, n_reports=s['n'], mean=s['mean'], std=s['std'],
                                  rms=s['rms'], p_nonzero=s['p_nonzero'], max_abs=s['max_abs'],
                                  n_lines=pl_n, std_per_line=pl_std, skipped_reports_file=skipped))
    if snap_max >= 0.45:
        sys.exit(f'gz not on the 2^-9 grid (max distance {snap_max:.3f} step)')

    with open(os.path.join(out, 'per_file.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(lines[0]), lineterminator='\n')
        w.writeheader()
        for ln in lines:
            w.writerow({k: (f'{v:.6g}' if isinstance(v, float) else v) for k, v in ln.items()})
    summary = dict(
        unit='rad/s', gyro_step=GYRO_STEP, rate_hz=RATE_HZ, pwm_on=PWM_ON, n_files=len(sources),
        pooled={'on': stats(on_all), 'off': stats(off_all)},
        median_file_std={st: statistics.median(v) for st, v in file_std.items()},
        median_file_std_per_line={st: statistics.median([ln['std_per_line'] for ln in lines
                                                         if ln['state'] == st and not math.isnan(ln['std_per_line'])])
                                  for st in ('on', 'off')},
        grid_snap_max_steps=round(snap_max, 4))
    if a.static_replay:
        ks = [int(r['k_gz']) for r in csv.DictReader(line for line in open(a.static_replay, encoding='utf-8')
                                                     if not line.startswith('#'))]
        summary['static_replay_20hz'] = dict(file=os.path.basename(a.static_replay), **stats(ks))
    with open(os.path.join(out, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(summary, f, indent=2)
        f.write('\n')
    print(json.dumps(summary, indent=2))

    if a.replay:
        with open(a.replay, 'w', newline='', encoding='utf-8') as f:
            f.write('# BNO085 gyro z on the car, wheels lifted, motors turning, for replay '
                    '(imu_model_motor.MotorImuNoise), made by tools/imu_noise_motor.py\n')
            f.write(f'# rate_hz: {RATE_HZ}\n# n: {len(on_all)}\n# gyro_step: {GYRO_STEP}\n')
            f.write(f'# cut: max |pwm_fl,pwm_fr,pwm_rl,pwm_rr| > {PWM_ON}; one row per gyro report (gyro_n changed); '
                    f'g_valid == 1; k_gz = round(gz / 2^-9) (grid snap max {snap_max:.3f} step); '
                    'sources in the order below, rows of a source in log order, motor-on stretches joined\n')
            f.write('# skipped: *.csv.* side files, *_sau_boot.csv (cut of another log), K session 2026-12-01\n')
            f.write('# seed: MotorImuNoise start row = numpy default_rng([seed, 1]).integers(n); '
                    'row of report m = (start + m) mod n (as imu_model.ImuNoise)\n')
            f.write(f'# n_sources: {len(sources)}\n')
            for i, s in enumerate(sources):
                f.write(f"# source_{i:02d}: {s['path']} sha256={s['sha256']} rows={s['n_on']} "
                        f"segments={s['n_on_segments']} skipped_reports_file={s['skipped_reports']}\n")
            w = csv.writer(f, lineterminator='\n')
            w.writerow(['i', 'k_gz'])
            w.writerows(enumerate(on_all))
        print(f'replay: {a.replay} n={len(on_all)}')
    print(f'#ket_qua,ma=0,files={len(sources)},n_on={len(on_all)},n_off={len(off_all)}')


if __name__ == '__main__':
    main()
