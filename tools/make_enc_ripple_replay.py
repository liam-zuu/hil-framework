"""
make_enc_ripple_replay.py: build the fixed replay file of the measured encoder speed ripple
(rpi5/data/enc_ripple_replay.csv, read by rpi5/enc_ripple.py EncoderRipple) from the S01
open-loop step runs (wheels lifted, 1 kHz, raw integer encoder counts, 1320 counts/rev).

Input: <src>/runs.csv (run_id, wheel, scenario, pwm_level, direction, rep, file, ...) and
<src>/raw/<run_id>.csv (t_us, wheel, pwm_cmd, en, count, omega_rad_s). Only scenario 'step';
the replay record uses pwm_level 1000 (directions pos and neg, reps 1-5: 10 runs per wheel).

Method (decided by the reviewer), per run (one wheel, one step file):
 1. Window: t_on / t_off = time of the first / last sample with pwm_cmd != 0; keep the samples
    with t_on + 1.0 s <= t <= t_off - 0.05 s (steady hold). The samples must be 1 kHz (every
    step of t_us inside the window within 1000 +- 100 us, else the run is refused).
 2. Trend: least-squares quadratic in t fitted to count over the window; residual
    r = count - trend. The trend must be strictly monotonic over the window (else refused).
 3. Ripple and count quantization: r = real ripple + quantization error. At ~7.6 counts/ms the
    quantization error is close to white over 0-500 Hz (variance 1/12 count^2); the real ripple
    sits below about 12 Hz (wheel revolution ~5.8 Hz and its harmonics). Ripple estimate
    e = sosfiltfilt(butter(4, 15 Hz, fs=1000, output='sos'), r) (zero phase). The quantization
    left inside 0-15 Hz is about 0.289*sqrt(15/500) = 0.05 count RMS. The plant quantizes again
    when it emits counts (floor in fwsim, edges on the H7), so the replay holds e, never r.
 4. Travel domain: a = |trend - trend[0]| [counts] (monotonic). Taper: e times a raised-cosine
    ramp 0 -> 1 over the first 264 counts of travel and 1 -> 0 over the last 264 counts, so
    every segment starts and ends at 0 (no jump at the joins).
 5. Resample e onto the uniform travel grid a = 0, 4, 8, ... counts (linear interpolation), up
    to the last grid point inside the segment.
Per wheel: the 10 segments concatenated in the fixed order pos r1..r5, neg r1..r5 (the first
point of each segment after the first, the 0 that duplicates the previous end, is dropped).
All four wheels are truncated to the length of the shortest (rectangular file).

Output: '# key: value' header lines, then 'i,FL,FR,RL,RR', then rows i, round(e*1000) (unit
0.001 count). source_sha256 = SHA-256 of the sorted lines '<file name>:<sha256 of the file
bytes>' (one per raw file used, joined with LF, trailing LF). Same input -> byte-identical
output (LF line ends, no timestamps).

--summary <csv>: for every wheel x pwm_level {400, 600, 800, 1000} x direction (mean of the 5
reps, steps 1-3 only): counts/s, RMS of e [count], RMS of de/dt (np.gradient, 1 kHz) * 2pi/1320
[rad/s], RMS of r above 100 Hz [count] (sosfiltfilt butter(4, 100 Hz, highpass); white
quantization gives ~0.26) and RMS of r [count].

  python tools/make_enc_ripple_replay.py --src D:/CLAUDE_THESIS/05_DATA/results/S01/2026-10-20_run01 \
      --src-label 05_DATA/results/S01/2026-10-20_run01 --summary docs/enc_ripple_summary_S01.csv
"""
import argparse
import csv
import hashlib
import os

import numpy as np
from scipy.signal import butter, sosfiltfilt

HERE = os.path.dirname(os.path.abspath(__file__))
WHEELS = ('FL', 'FR', 'RL', 'RR')
DIRECTIONS = ('pos', 'neg')
REPS = (1, 2, 3, 4, 5)
REPLAY_PWM = 1000
SUMMARY_PWM = (400, 600, 800, 1000)
COUNTS_PER_REV = 1320
FS_HZ = 1000.0
FC_HZ = 15.0
HF_HZ = 100.0
T_SKIP_S, T_END_S = 1.0, 0.05
GRID_COUNTS = 4
TAPER_COUNTS = 264
SOS_LP = butter(4, FC_HZ, fs=FS_HZ, output='sos')
SOS_HP = butter(4, HF_HZ, btype='highpass', fs=FS_HZ, output='sos')


def sha256(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def read_runs(src):
    """{(wheel, pwm_level, direction, rep): (run_id, raw path)} of the step runs."""
    out = {}
    with open(os.path.join(src, 'runs.csv'), newline='') as f:
        for row in csv.DictReader(f):
            if row['scenario'] != 'step':
                continue
            key = (row['wheel'], int(row['pwm_level']), row['direction'], int(row['rep']))
            if key in out:
                raise SystemExit(f'runs.csv: two step runs for {key}')
            name = os.path.basename(row['file'].replace('\\', '/'))
            out[key] = (row['run_id'], os.path.join(src, 'raw', name))
    return out


def load_run(path):
    d = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
    return d['t_us'].astype(np.int64), d['pwm_cmd'].astype(np.int64), d['count'].astype(np.int64)


def window(t_us, pwm):
    """Step 1: index mask of the steady hold."""
    on = np.flatnonzero(pwm != 0)
    if len(on) == 0:
        raise ValueError('no sample with pwm_cmd != 0')
    t_on, t_off = t_us[on[0]], t_us[on[-1]]
    m = (t_us >= t_on + T_SKIP_S * 1e6) & (t_us <= t_off - T_END_S * 1e6)
    dt = np.diff(t_us[m])
    if m.sum() < 500 or np.any(np.abs(dt - 1000) > 100):
        raise ValueError(f'window not a 1 kHz record (n={m.sum()}, dt {dt.min()}..{dt.max()} us)')
    return m


def estimate(t_us, count):
    """Steps 2-3 on the window samples: (trend, r, e) [counts]."""
    t = (t_us - t_us[0]) * 1e-6
    c = count.astype(float)
    trend = np.polyval(np.polyfit(t, c, 2), t)
    d = np.diff(trend)
    if not (np.all(d > 0) or np.all(d < 0)):
        raise ValueError('quadratic trend not strictly monotonic over the window')
    r = c - trend
    return trend, r, sosfiltfilt(SOS_LP, r)


def taper(a):
    """Step 4: raised-cosine ramp 0 -> 1 over the first and 1 -> 0 over the last TAPER_COUNTS of travel."""
    end = a[-1]
    if end < 2 * TAPER_COUNTS:
        raise ValueError(f'segment travel {end:.0f} counts shorter than two tapers')
    w = np.ones_like(a)
    h, t = a < TAPER_COUNTS, a > end - TAPER_COUNTS
    w[h] = 0.5 * (1.0 - np.cos(np.pi * a[h] / TAPER_COUNTS))
    w[t] = 0.5 * (1.0 - np.cos(np.pi * (end - a[t]) / TAPER_COUNTS))
    return w


def segment(trend, e):
    """Steps 4-5: tapered e on the travel grid 0, GRID_COUNTS, ... [counts]."""
    a = np.abs(trend - trend[0])
    g = GRID_COUNTS * np.arange(int(np.floor(a[-1] / GRID_COUNTS)) + 1)
    return np.interp(g, a, e * taper(a))


def run_estimate(path):
    t_us, pwm, count = load_run(path)
    m = window(t_us, pwm)
    return (t_us[m],) + estimate(t_us[m], count[m])


def build(src):
    runs = read_runs(src)
    used, cols, n_each, ends = [], [], [], 0.0
    for w in WHEELS:
        segs = []
        for dr in DIRECTIONS:
            for rep in REPS:
                key = (w, REPLAY_PWM, dr, rep)
                if key not in runs:
                    raise SystemExit(f'missing step run {key}')
                run_id, path = runs[key]
                _, trend, _, e = run_estimate(path)
                s = segment(trend, e)
                ends = max(ends, abs(s[0]), abs(s[-1]))
                segs.append(s if not segs else s[1:])
                used.append((run_id, path))
        col = np.concatenate(segs)
        cols.append(col)
        n_each.append(len(col))
    n = min(n_each)
    e = np.column_stack([c[:n] for c in cols])
    lines = sorted(f'{os.path.basename(p)}:{sha256(p)}' for _, p in used)
    info = dict(source_sha256=hashlib.sha256(('\n'.join(lines) + '\n').encode()).hexdigest(),
                runs=','.join(r for r, _ in used), wheels=','.join(WHEELS),
                counts_per_rev=COUNTS_PER_REV, fs_hz=int(FS_HZ), grid_counts=GRID_COUNTS, fc_hz=int(FC_HZ),
                filter="sosfiltfilt(butter(4, fc_hz, fs=fs_hz, output='sos'), r), zero phase",
                window=f't_on+{T_SKIP_S}..t_off-{T_END_S}', detrend='quadratic',
                taper_counts=TAPER_COUNTS,
                order='per wheel: pwm 1000 pos r1..r5 then neg r1..r5, first point of each later segment dropped',
                n=n, unit='0.001 count',
                n_per_wheel_before_truncation=','.join(str(k) for k in n_each),
                truncation=f'all wheels cut to the shortest ({n} rows)')
    return info, e, ends


def summary_rows(src):
    runs = read_runs(src)
    rms = lambda x: float(np.sqrt(np.mean(np.square(x))))       # noqa: E731
    out = []
    for w in WHEELS:
        for pwm in SUMMARY_PWM:
            for dr in DIRECTIONS:
                vals = []
                for rep in REPS:
                    if (w, pwm, dr, rep) not in runs:
                        continue
                    t_us, trend, r, e = run_estimate(runs[(w, pwm, dr, rep)][1])
                    vals.append((abs(trend[-1] - trend[0]) / ((t_us[-1] - t_us[0]) * 1e-6), rms(e),
                                 rms(np.gradient(e, 1.0 / FS_HZ)) * 2 * np.pi / COUNTS_PER_REV,
                                 rms(sosfiltfilt(SOS_HP, r)), rms(r)))
                if vals:
                    m = np.mean(vals, axis=0)
                    out.append([w, pwm, dr, len(vals), f'{m[0]:.1f}', f'{m[1]:.4f}', f'{m[2]:.4f}',
                                f'{m[3]:.4f}', f'{m[4]:.4f}'])
    return out


def write_replay(out, info, e):
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    k = np.rint(e * 1000.0).astype(np.int64)
    with open(out, 'w', newline='') as f:
        f.write('# Measured encoder speed ripple for replay (enc_ripple.EncoderRipple), '
                'made by tools/make_enc_ripple_replay.py\n')
        for key, v in info.items():
            f.write(f'# {key}: {v}\n')
        f.write('i,' + ','.join(WHEELS) + '\n')
        for i, row in enumerate(k):
            f.write(f'{i},{row[0]},{row[1]},{row[2]},{row[3]}\n')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--src', required=True, help='S01 run folder (runs.csv, raw/)')
    ap.add_argument('--src-label', required=True, help='path of --src written into the header (repo-neutral)')
    ap.add_argument('--out', default=os.path.join(HERE, '..', 'rpi5', 'data', 'enc_ripple_replay.csv'))
    ap.add_argument('--summary', default=None, help='per wheel x pwm level x direction table (csv)')
    a = ap.parse_args(argv)
    info, e, ends = build(a.src)
    info = dict(source=a.src_label.replace('\\', '/'), **info)
    write_replay(a.out, info, e)
    if a.summary:
        os.makedirs(os.path.dirname(os.path.abspath(a.summary)), exist_ok=True)
        with open(a.summary, 'w', newline='') as f:
            w = csv.writer(f, lineterminator='\n')
            w.writerow(['wheel', 'pwm_level', 'direction', 'n_reps', 'counts_per_s', 'e_rms_count',
                        'e_speed_rms_rad_s', 'r_above_100hz_rms_count', 'r_rms_count'])
            w.writerows(summary_rows(a.src))
    print(f'#ket_qua,ma=0,out={a.out},n={info["n"]},max_abs_e={np.abs(e).max():.4f},'
          f'max_abs_segment_end={ends:.2e}')


if __name__ == '__main__':
    main()
