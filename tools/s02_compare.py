"""
s02_compare.py: spec S02 P2-6 comparison of platforms: delta, 95 % CI per cell, n per side, delta %, label "below
encoder resolution", from the metrics.csv of several run folders (SIM, HIL, car).

Design: 03_CODE/docs/2026-11-15_Thiet_ke_CODE_S02_v1.md (repo luan van) section 22 (a); Liam 15/11 CODE_S02
local_0eb4085a, "CODE_S02 lam (Recommended)"; spec S02 v1.13 P2-6, Viec CODE 10.

    python tools/s02_compare.py --out <folder> [--u-c8 <u_c8_o.csv>] <run_dir_or_metrics.csv> [<run_dir_or_metrics.csv> ...]
    -> <folder>/compare_<YYYY-MM-DD>.csv (never over an existing file); last line '#ket_qua,ma=0 | 2'

Input: lines of metrics.csv (tools/s02_metrics.run_dir_metrics) with status ok only (a run not completed has a
status line and no metric, P2-5); the metric columns are those of <stem>_columns.json with kind 'metric' (family E
or R), else s02_metrics.column_info. Controller names: ADRC (fwsim) is LADRC (the same controller, adrc.c).
Pairs (platform_a = reference, platform_b): SIM -> HIL (delta_HIL = m_HIL - m_SIM), HIL -> REAL, SIM -> REAL, for
each (test, controller, metric) present on both sides.
  n_a, n_b: completed runs with a finite value of that metric (n_metric); n_undef_a, n_undef_b: completed runs
  where it is undefined (e.g. no 0.9 crossing: no rise time). Fewer than MIN_N on a side: label insufficient, no
  number (P2-6 "khong du gia tri").
  Test (P2-6 Kiem dinh): when side a is SIM and every value of it is the same number (SIM without a noise model: the
  runs repeat bit for bit), a one-sample t interval of side b around that number (method one_sample); otherwise
  Welch (method welch, Welch-Satterthwaite degrees of freedom; S2M1-11: a constant HIL side is Welch too).
  Inputs: a file given twice, one (platform, run_id) in two files (S2M1-7), or two status ok lines of one
  (platform, run_id) in any file (S2M2-4), are refused. CI = delta +- t_{0.975, df} se. The SIM determinism check itself
  (Viec CODE 7) is not done here.
  delta_pct = delta / mean_a x 100, only for metrics that cannot be negative (columns info nonneg), and not when
  mean_a = 0 or, for an encoder metric, mean_a < 2 qrms.
  label below_encoder_resolution: an encoder metric (e_vx, e_vy, rms_w_err; e_wz when every run of both sides used
  the encoder source, wz_src_enc_frac = 1) whose whole CI lies within +-qrms (P2-6, descriptive only).
  The car's family R (spec S02 v1.20, v1.21 P2-7 G-2; request 03_CODE/docs/2026-11-29_Yeu_cau_code_S02_chuoi_sau_buoi_v1.md;
  lines with platform_b real and a metric of s02_u_c8.METRIC_P, METRIC_PSI), with --u-c8 <u_c8_o.csv> of
  tools/s02_u_c8.py: U_c8 and nguon_U of the cell (gate_c8_uhat_g2, gate_c8_u_psi, ngoai_mien_C8); co_U: trong_U when
  |delta| <= U (A-F1, A-F2 only), ngoai_mien_C8 (the other floor tests: no U, delta and its CI still reported);
  huong_delta: duong or am (the sign of delta = mean_b - mean_a) only when the CI excludes 0 (0 outside
  [ci_low, ci_high]) AND |delta| > U, else khong_ket_luan with ly_do_huong (trong_U, ci_chua_0, ngoai_mien_C8,
  khong_du_gia_tri, khong_co_U: no --u-c8 or the cell is not in it; joined by ';'). The U of the file decides in
  full, and U_c8 is written in full. The older columns are the same with or without --u-c8.
No other conclusion is written: on every other line the sign of delta is read only where the CI excludes 0 (P2-6),
by the analysis.
Spec S02 v1.21 P2-3 line 170: family R computed with the a of an F7 that is not khoa (r_nhan chan_doan) is
diagnostic only, for the appendix, with no direction of delta. For the metrics of s02_metrics.R_THEO_A those rows
are therefore taken out of the main line and summarised on a separate chan_doan line; e_psi and e_est_psi do not
depend on a and stay in the main line.
A chan_doan line of the car's family R gets huong_delta khong_ket_luan, ly_do_huong chan_doan (merge (a)+(c)).
"""
import argparse
import csv
import datetime
import json
import math
import os
import sys

import numpy as np
from scipy import stats as sst

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import s02_metrics  # noqa: E402
import s02_u_c8 as UC  # noqa: E402

MIN_N = 3
PAIRS = (('sim', 'hil'), ('hil', 'real'), ('sim', 'real'))
CONTROLLER_ALIAS = {'ADRC': 'LADRC'}
ENCODER_METRICS = ('e_vx', 'e_vy', 'rms_w_err')          # e_wz too when its source was the encoder
OUT_COLUMNS = ['test_id', 'controller', 'metric', 'family', 'unit', 'platform_a', 'platform_b', 'mean_a', 'mean_b',
               'n_a', 'n_b', 'n_undef_a', 'n_undef_b', 'method', 'df', 'delta', 'ci_low', 'ci_high', 'ci_width',
               'delta_pct', 'label', 'U_c8', 'nguon_U', 'co_U', 'huong_delta', 'ly_do_huong']
R_CAR = UC.METRIC_P + UC.METRIC_PSI                      # family R of the car on the floor: the metrics with a U rule


def _metrics_path(p):
    return os.path.join(p, 'metrics.csv') if os.path.isdir(p) else p


def load(paths):
    """(rows with status ok, column info) of several metrics.csv; rows keep their source file."""
    rows, info = [], {}
    # S2M1-7 (Codex round 1 of v3): one file given twice (as a folder and as its metrics.csv too), or one run in two
    # files, would count its runs twice: refused
    seen_path, seen_run, seen_ok = {}, {}, set()
    for p in paths:
        mp = _metrics_path(p)
        key = os.path.normcase(os.path.realpath(mp))
        if key in seen_path:
            raise ValueError(f'{mp}: given twice (also as {seen_path[key]})')
        seen_path[key] = mp
        with open(mp, newline='') as f:
            got = list(csv.DictReader(f))
        for r in got:
            rk = ((r.get('platform') or '').strip().lower(), (r.get('run_id') or '').strip())
            if rk in seen_run and seen_run[rk] != mp:
                raise ValueError(f'{mp}: run {rk[1]!r} ({rk[0]}) is also in {seen_run[rk]}')
            seen_run.setdefault(rk, mp)
            # S2M2-4 (Codex round 2 of v3): one completed run twice in the same file counts twice too
            if (r.get('status') or '').strip() == 'ok':
                if rk in seen_ok:
                    raise ValueError(f'{mp}: run {rk[1]!r} ({rk[0]}) has two status ok lines')
                seen_ok.add(rk)
        cj = os.path.splitext(mp)[0] + '_columns.json'
        if os.path.isfile(cj):
            with open(cj, encoding='utf-8') as f:
                info.update(json.load(f).get('columns', {}))
        for r in got:
            if 'status' not in r:
                raise ValueError(f'{mp}: no status column (metrics.csv older than s02_metrics v3)')
            if r['status'].strip() != 'ok':
                continue
            r = dict(r, _src=mp)
            r['platform'] = r['platform'].strip().lower()
            c = r['controller'].strip()
            r['controller'] = CONTROLLER_ALIAS.get(c.upper(), c)
            rows.append(r)
    return rows, info


def _num(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return math.nan
    return v if math.isfinite(v) else math.nan


def metric_columns(rows, info):
    """Metric columns (kind metric, family E or R) present in the rows, in first-seen order."""
    seen = []
    for r in rows:
        for k in r:
            if k not in seen and not k.startswith('_'):
                seen.append(k)
    out = []
    for k in seen:
        i = info.get(k) or s02_metrics.column_info(k)
        if i.get('kind') == 'metric' and i.get('family') in ('E', 'R'):
            out.append(k)
    return out


def interval(a, b, a_is_sim=True):
    """(method, df, delta, ci_low, ci_high) of side b against side a (module docstring). One-sample only when side a
    is SIM (S2M1-11, Codex round 1 of v3: the method follows the platform, not the data; a constant HIL or car side
    goes through Welch, whose interval is then the same, labelled welch)."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if a_is_sim and np.all(a == a[0]):
        d = float(np.mean(b) - a[0])
        se = float(np.std(b, ddof=1) / math.sqrt(len(b)))
        df = len(b) - 1
        method = 'one_sample'
    else:
        d = float(np.mean(b) - np.mean(a))
        va, vb = np.var(a, ddof=1) / len(a), np.var(b, ddof=1) / len(b)
        se = float(math.sqrt(va + vb))
        df = float((va + vb) ** 2 / (va ** 2 / (len(a) - 1) + vb ** 2 / (len(b) - 1))) if va + vb > 0 else math.inf
        method = 'welch'
    h = float(sst.t.ppf(0.975, df) * se) if se > 0 else 0.0
    return method, df, d, d - h, d + h


def _qrms(metric, ra, rb):
    """qrms of an encoder metric for this cell, or None (e_wz only when every run used the encoder source)."""
    if metric in ENCODER_METRICS:
        return s02_metrics.QRMS[metric]
    if metric == 'e_wz' and all(_num(r.get('wz_src_enc_frac')) == 1.0 for r in ra + rb):
        return s02_metrics.QRMS['e_wz']
    return None


def load_u(path):
    """{(test_id, controller, metric): (U or None, source flag)} of u_c8_o.csv (tools/s02_u_c8.py). Refused: a metric
    without a U rule, a source flag that is not the one of the metric, a U that is not a positive number, a U on a
    test outside s02_u_c8.MUC_O1 or none on a test of it (only A-F1, A-F2 inherit the U of C8), a cell given twice
    with different values."""
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    miss = [c for c in ('test_id', 'controller', 'metric', 'U', 'nguon_U') if not rows or c not in rows[0]]
    if miss:
        raise ValueError(f'{path}: no line, or no column {miss} (u_c8_o.csv of tools/s02_u_c8.py)')
    out = {}
    for i, r in enumerate(rows, start=2):
        c = r['controller'].strip()
        tid, metric, src = r['test_id'].strip(), r['metric'].strip(), r['nguon_U'].strip()
        want = UC.NGUON_P if metric in UC.METRIC_P else UC.NGUON_PSI if metric in UC.METRIC_PSI else None
        if want is None:
            raise ValueError(f'{path} line {i}: metric {metric!r} has no U of C8')
        if src not in (want, UC.NGOAI) or (src == UC.NGOAI) == (tid in UC.MUC_O1):
            raise ValueError(f'{path} line {i}: nguon_U {src!r} for {tid} {metric} (a test of {sorted(UC.MUC_O1)}: '
                             f'{want}; any other test: {UC.NGOAI})')
        val = None
        if src == UC.NGOAI:
            if r['U'].strip():
                raise ValueError(f'{path} line {i}: {UC.NGOAI} with a U {r["U"]!r}')
        else:
            val = _num(r['U'])
            if not val > 0.0:
                raise ValueError(f'{path} line {i}: U {r["U"]!r} is not a positive number')
        key = (tid, CONTROLLER_ALIAS.get(c.upper(), c), metric)
        if out.get(key, (val, src)) != (val, src):
            raise ValueError(f'{path} line {i}: {key} given twice with different values')
        out[key] = (val, src)
    return out


def _huong(line, u):
    """U_c8, nguon_U, co_U, huong_delta, ly_do_huong of one line of the car's family R (module docstring; spec S02
    v1.20, v1.21 P2-7 G-2); any other line is left as it is. u: load_u result, or None (no --u-c8)."""
    if line['platform_b'] != 'real' or line['metric'] not in R_CAR:
        return
    got = (u or {}).get((line['test_id'], line['controller'], line['metric']))
    why = []
    line['huong_delta'] = 'khong_ket_luan'
    if got is None:
        why.append('khong_co_U')
    else:
        line['nguon_U'] = got[1]
        if got[0] is None:
            line['co_U'] = UC.NGOAI
            why.append(UC.NGOAI)
        else:
            line['U_c8'] = repr(got[0])
    if line.get('label') == 'insufficient':
        why.append('khong_du_gia_tri')
    elif line.get('label') == 'cua_so_R_lech':           # SC1-3: no delta on a window mismatch
        why.append('cua_so_R_lech')
    elif got is not None and got[0] is not None:
        trong = abs(line['delta']) <= got[0]
        ci0 = line['ci_low'] <= 0.0 <= line['ci_high']
        if trong:
            line['co_U'] = 'trong_U'
            why.append('trong_U')
        if ci0:
            why.append('ci_chua_0')
        if not trong and not ci0:
            line['huong_delta'] = 'duong' if line['delta'] > 0.0 else 'am'
    line['ly_do_huong'] = ';'.join(why)


def _cua_so_r_khop(tid, rows):
    """SC1-3 (Sol 02/12): every row of an A-L cell carries r_t_cat_s = the t_cat of s02_metrics (spec S02 v1.23 P2-3);
    a row without it (a metrics.csv scored before the cut) or with another value is refused for family R."""
    want = s02_metrics.R_T_CAT_S[tid]
    for r in rows:
        try:
            if abs(float(r.get('r_t_cat_s', '')) - want) > 1e-9:
                return False
        except ValueError:
            return False
    return True


def compare(rows, info, u=None):
    """Lines of compare_<date>.csv (module docstring). u: load_u result (--u-c8), or None."""
    out = []
    metrics = metric_columns(rows, info)
    cells = sorted({(r['test_id'], r['controller']) for r in rows})
    for pa, pb in PAIRS:
        for tid, ctrl in cells:
            ra = [r for r in rows if r['platform'] == pa and r['test_id'] == tid and r['controller'] == ctrl]
            rb = [r for r in rows if r['platform'] == pb and r['test_id'] == tid and r['controller'] == ctrl]
            if not ra or not rb:
                continue
            for k in metrics:
                if all(r.get(k, '') == '' for r in ra + rb):
                    continue                                   # metric not of this test (e.g. family R on A-K)
                out_a, out_b = [], []
                ra_main, rb_main = ra, rb
                if k in s02_metrics.R_THEO_A:
                    out_a = [r for r in ra if r.get('r_nhan') == 'chan_doan']
                    out_b = [r for r in rb if r.get('r_nhan') == 'chan_doan']
                    if out_a or out_b:
                        ra_main = [r for r in ra if r.get('r_nhan') != 'chan_doan']
                        rb_main = [r for r in rb if r.get('r_nhan') != 'chan_doan']
                va = [_num(r.get(k)) for r in ra_main]
                vb = [_num(r.get(k)) for r in rb_main]
                fa, fb = [x for x in va if math.isfinite(x)], [x for x in vb if math.isfinite(x)]
                i = info.get(k) or s02_metrics.column_info(k)
                line = dict(test_id=tid, controller=ctrl, metric=k, family=i.get('family', ''), unit=i.get('unit', ''),
                            platform_a=pa, platform_b=pb, n_a=len(fa), n_b=len(fb),
                            n_undef_a=len(va) - len(fa), n_undef_b=len(vb) - len(fb),
                            mean_a=float(np.mean(fa)) if fa else math.nan,
                            mean_b=float(np.mean(fb)) if fb else math.nan)
                if tid in s02_metrics.R_T_CAT_S and i.get('family') == 'R' and not _cua_so_r_khop(tid, ra_main + rb_main):
                    line.update(label='cua_so_R_lech')   # SC1-3 (Sol 02/12): a metrics.csv of another A-L window
                    _huong(line, u)
                    out.append(line)
                    continue
                if len(fa) < MIN_N or len(fb) < MIN_N:
                    line.update(label='insufficient')
                    _huong(line, u)
                    out.append(line)
                else:
                    method, df, d, lo, hi = interval(fa, fb, pa == 'sim')
                    line.update(method=method, df=df, delta=d, ci_low=lo, ci_high=hi, ci_width=hi - lo, label='')
                    q = _qrms(k, ra, rb)
                    ma = line['mean_a']
                    if i.get('nonneg') and ma != 0 and not (q is not None and ma < 2 * q):
                        line['delta_pct'] = d / ma * 100.0
                    if q is not None and -q <= lo and hi <= q:
                        line['label'] = 'below_encoder_resolution'
                    _huong(line, u)
                    out.append(line)
                if out_a or out_b:
                    xa = [_num(r.get(k)) for r in out_a]
                    xb = [_num(r.get(k)) for r in out_b]
                    ca, cb = [x for x in xa if math.isfinite(x)], [x for x in xb if math.isfinite(x)]
                    cd = dict(test_id=tid, controller=ctrl, metric=k, family=i.get('family', ''),
                              unit=i.get('unit', ''), platform_a=pa, platform_b=pb,
                              n_a=len(ca), n_b=len(cb), n_undef_a=len(xa) - len(ca),
                              n_undef_b=len(xb) - len(cb),
                              mean_a=float(np.mean(ca)) if ca else math.nan,
                              mean_b=float(np.mean(cb)) if cb else math.nan, label='chan_doan')
                    if pb == 'real' and k in R_CAR:      # merge (a)+(c): diagnostic line, never a direction (v1.21 P2-3)
                        cd.update(huong_delta='khong_ket_luan', ly_do_huong='chan_doan')
                    out.append(cd)
    return out


def write(lines, path):
    def fmt(x):
        return f'{x:.6g}' if isinstance(x, float) else x
    with open(path, 'x', newline='') as f:
        w = csv.DictWriter(f, fieldnames=OUT_COLUMNS)
        w.writeheader()
        w.writerows({k: fmt(o.get(k, '')) for k in OUT_COLUMNS} for o in lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True, help='folder for compare_<date>.csv')
    ap.add_argument('--date', default=datetime.date.today().isoformat())
    ap.add_argument('--u-c8', dest='u_c8', help='u_c8_o.csv of tools/s02_u_c8.py: the U of C8 of the car\'s family R '
                    '(direction of delta_REAL, spec S02 v1.20, v1.21 P2-7 G-2)')
    ap.add_argument('inputs', nargs='+', help='run folders (metrics.csv inside) or metrics.csv files')
    a = ap.parse_args(argv)
    path = os.path.join(a.out, f'compare_{a.date}.csv')
    if os.path.exists(path):
        print(f'{path} already exists: outputs are not overwritten')
        print('#ket_qua,ma=2')
        return 2
    try:
        rows, info = load(a.inputs)
        lines = compare(rows, info, load_u(a.u_c8) if a.u_c8 else None)
    except (OSError, ValueError, KeyError) as exc:
        print(f'error: {exc}')
        print('#ket_qua,ma=2')
        return 2
    os.makedirs(a.out, exist_ok=True)
    write(lines, path)
    n_ok = sum(1 for x in lines if x.get('label') != 'insufficient')
    print(f'{len(lines)} lines ({n_ok} with an interval, {len(lines) - n_ok} insufficient) -> {path}')
    car = [x for x in lines if x.get('huong_delta')]
    if car:
        n_dir = sum(1 for x in car if x['huong_delta'] != 'khong_ket_luan')
        n_no_u = sum(1 for x in car if 'khong_co_U' in x['ly_do_huong'])
        print(f"family R of the car: {len(car)} lines, direction stated on {n_dir}, without a U of C8 (khong_co_U) "
              f"on {n_no_u}{'' if a.u_c8 else ' (no --u-c8)'}")
    print('#ket_qua,ma=0')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
