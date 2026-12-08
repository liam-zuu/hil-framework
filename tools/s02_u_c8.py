#!/usr/bin/env python3
"""
s02_u_c8.py: the camera bound U of each S02 cell of the car on the floor (family R), inherited from the C8 gate file,
one number per (test, metric): the input of tools/s02_compare.py --u-c8 (spec S02 v1.20, v1.21 P2-7 G-2: the direction
of delta_REAL of a cell is stated only when its CI excludes 0 AND |delta| > U of that metric).

Request: CLAUDE_THESIS 03_CODE/docs/2026-11-29_Yeu_cau_code_S02_chuoi_sau_buoi_v1.md (step "U cua o"); the way to one
number: 06_SPECS/2026-11-29_De_xuat_S02_v1.20_lam_ro_U_ho_R_v1.md sections 5-6 (Liam 29/11 at CODE: "Ke thua U cua C8
(Recommended)"; at THESIS: "chon (a)", "Duyet, ap ca ba").

    python tools/s02_u_c8.py --gate <gate_c8.json> --o <metrics.csv or runs.csv of the car> --out <u_c8_o.csv>
    -> <u_c8_o.csv> and <u_c8_o>_meta.yaml (the block to paste into the run's meta.yaml; the tool never edits
       meta.yaml), never over an existing file; last line '#ket_qua,ma=0 | 2'

Cells: every (test_id, controller) of --o with platform real and a floor test (columns platform, controller, test_id:
metrics.csv of tools/s02_metrics.py and runs.csv of tools/s02_plan.py both have them); one line per cell and metric.
Only A-F1 and A-F2 have a U (MUC_O1: the figure 8 of amplitude 1 m at O, the level of the same speed: A-F1 O1-F02,
A-F2 O1-F05). Both numbers are read from the gate file, none is kept here:
  U_p   = dieu_2b.per_level.<level>.uhat.g2.uhat                      [m]    for e_p_rms, e_p_max, e_est_p_rms,
          e_est_p_max (source flag gate_c8_uhat_g2);
  U_psi = dieu_2b.per_level.<level>.u_psi.hang_rad + the largest u_psi.hang_theo_u[].gia_tri   [rad]   for e_psi_rms,
          e_psi_max, e_est_psi_rms, e_est_psi_max (source flag gate_c8_u_psi).
They are bounds of the whole run (no U_t: family R compares poses on the log clock), not per frame. Where a choice was
left, the larger U or no U (D:/HIL_WT/hil_s02_chuoi/.s02/de_xuat.md section 2, to be approved by CODE):
  uhat, not uhat_duoi (the upper bound of the grid of gate_c8.uhat_level, not its lower bound);
  the largest band of ALL the bands of the level, whichever the S02 schedule meets;
  the same U for the RMS and the max metrics (the bound of every frame is above the RMS over the run);
  a null uhat or a null band: no U, exit 2 (a missing band is never dropped to get a smaller number);
  U written in full (repr), not cut to 6 digits (a cut can lower it).
Every other floor test (A-L, A-C; A-S too): no U, flag ngoai_mien_C8 (outside the image area tested at C8); the value
and its CI are still reported by s02_compare, without a direction.
Checked before a U is given (else exit 2, no file): the test is a figure 8 of the amplitude of o1_feasibility.A at the
speed of o1_tasks.FIG8[level]; u_max of the S02 schedule (u = V + |W| a / sqrt 2 as gate_c8.schedule_samples, a = a_m
of the level) is not above the top of the two hang_theo_u tables; the G2 form of the gate (hang_m + band(u) +
(he_so_r + 2 sin(u_phi_rad / 2)) r, gate_c8._Terms) taken over the S02 schedule is not above uhat. The three numbers
are written next to U (u_max_lich_m_s, u_hi_bang_m_s, can_g2_lich_s02_m).
Limit, written in the file (THESIS, De_xuat v1.20 section 5-6): the A-F of S02 enters the hold speed at t = 0, without
the ramp of C8; the bound follows the speed and the yaw rate, not the acceleration, so the number is the same, but C8
had no run with a step start.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, '..', 'rpi5'), os.path.join(HERE, '..', 'fwsim'), HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)
from trajectory_pub import GROUP_A, LIFTED_TESTS, get_body_velocity, get_reference  # noqa: E402
from o1_feasibility import A as FIG8_A                                              # noqa: E402
from o1_tasks import FIG8                                                           # noqa: E402

MUC_O1 = {'A-F1': 'O1-F02', 'A-F2': 'O1-F05'}
METRIC_P = ('e_p_rms', 'e_p_max', 'e_est_p_rms', 'e_est_p_max')
METRIC_PSI = ('e_psi_rms', 'e_psi_max', 'e_est_psi_rms', 'e_est_psi_max')
NGUON_P, NGUON_PSI, NGOAI = 'gate_c8_uhat_g2', 'gate_c8_u_psi', 'ngoai_mien_C8'
COLUMNS = ['test_id', 'controller', 'metric', 'U', 'don_vi', 'muc_o1', 'nguon_U', 'khoa_json', 'gate_sha256',
           'gate_file', 'u_max_lich_m_s', 'u_hi_bang_m_s', 'can_g2_lich_s02_m', 'gioi_han']
N_LICH = 20001                       # samples of the S02 schedule over [0, T_cmd]
REL_TOL = 1e-12                      # float slack of the comparison of the G2 form with uhat
GIOI_HAN_F = ('the A-F schedule of S02 enters the hold speed at t = 0, without the ramp of the C8 runs; the camera '
              'bound follows the speed and the yaw rate, not the acceleration, so the number is unchanged, but C8 had '
              'no run with a step start (THESIS, De_xuat S02 v1.20 sections 5-6); the moving-mark bound of each S02 '
              'run is not checked')
GIOI_HAN_NGOAI = ('outside the image area tested at C8 (the figure 8 at O): no U; the value and its CI are reported, '
                  'no direction of delta_REAL (spec S02 v1.21 P2-7 G-2)')


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def _so(x, ten):
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        raise ValueError(f'{ten}: {x!r} is not a finite number')
    return float(x)


def _dai(bands, ten):
    """[(u_lo, u_hi, gia_tri)] of a hang_theo_u table; a null gia_tri (no number for that band) is refused."""
    if not isinstance(bands, list):
        raise ValueError(f'{ten}: not a list of bands')
    return [(_so(b.get('u_lo'), f'{ten}[{i}].u_lo'), _so(b.get('u_hi'), f'{ten}[{i}].u_hi'),
             _so(b.get('gia_tri'), f'{ten}[{i}].gia_tri')) for i, b in enumerate(bands)]


def _band(bands, u):
    """Value of the closed bands meeting u (the larger at a shared edge, as gate_c8._band_value); no table: 0."""
    return max((g for lo, hi, g in bands if lo <= u <= hi), default=0.0)


def lich_s02(test_id, a_m, n=N_LICH):
    """(u, r) lists of the S02 schedule of a test on n samples of [0, T_cmd]: u = V + |W| a_m / sqrt 2 (speed of the
    tag corner, gate_c8.schedule_samples), r = distance of the reference from its start."""
    spec = GROUP_A[test_id]
    u, r = [], []
    for k in range(n):
        t = spec.duration * k / (n - 1)
        v, _, w = get_body_velocity(t, spec)
        x, y, _, _ = get_reference(t, spec)
        u.append(v + abs(w) * a_m / math.sqrt(2.0))
        r.append(math.hypot(x, y))
    return u, r


def u_muc(gate, test_id):
    """U_p [m], U_psi [rad] of an A-F test from the gate dict, with their JSON keys and the checks of the module
    docstring; ValueError when a number is missing or the S02 schedule is outside what the level covers."""
    muc = MUC_O1[test_id]
    khoa = f'dieu_2b.per_level.{muc}'
    try:
        blk = gate['dieu_2b']['per_level'][muc]
        up, ups, g2 = blk['u_p'], blk['u_psi'], blk['uhat']['g2']
    except (KeyError, TypeError) as exc:
        raise ValueError(f'gate file: {khoa} (u_p, u_psi, uhat.g2) missing ({exc})') from exc
    spec = GROUP_A[test_id]
    if spec.kind != 'figure8' or spec.radius != FIG8_A or spec.v != FIG8[muc]:
        raise ValueError(f'{test_id} ({spec.kind}, amplitude {spec.radius} m, {spec.v} m/s) is not the figure 8 of '
                         f'{muc} ({FIG8_A} m, {FIG8[muc]} m/s): the U of C8 is not inherited')
    a_m = _so(blk.get('a_m'), f'{khoa}.a_m')
    bp = _dai(up.get('hang_theo_u'), f'{khoa}.u_p.hang_theo_u')
    bs = _dai(ups.get('hang_theo_u'), f'{khoa}.u_psi.hang_theo_u')
    u_p = _so(g2.get('uhat'), f'{khoa}.uhat.g2.uhat')
    u_psi = _so(ups.get('hang_rad'), f'{khoa}.u_psi.hang_rad') + max((g for _, _, g in bs), default=0.0)
    if u_p <= 0.0 or u_psi <= 0.0:
        raise ValueError(f'{khoa}: U_p {u_p!r}, U_psi {u_psi!r} must be positive')
    u, r = lich_s02(test_id, a_m)
    u_max = max(u)
    tops = [b[-1][1] for b in (bp, bs) if b]
    u_hi = min(tops) if tops else None
    if u_hi is not None and u_max > u_hi:
        raise ValueError(f'{test_id}: u_max {u_max:.4f} m/s of the S02 schedule is above the top {u_hi:.4f} m/s of '
                         f'{khoa} hang_theo_u: the U of C8 is not inherited')
    cr = _so(up.get('he_so_r'), f'{khoa}.u_p.he_so_r') + \
        2.0 * math.sin(min(_so(up.get('u_phi_rad'), f'{khoa}.u_p.u_phi_rad'), math.pi) / 2.0)
    c0 = _so(up.get('hang_m'), f'{khoa}.u_p.hang_m')
    can = max(c0 + _band(bp, ui) + cr * ri for ui, ri in zip(u, r))
    if can > u_p * (1.0 + REL_TOL):
        raise ValueError(f'{test_id}: the G2 form of {khoa} over the S02 schedule gives {can!r} m, above uhat '
                         f'{u_p!r} m: the U of C8 is not inherited')
    return dict(muc=muc, U_p=u_p, khoa_p=f'{khoa}.uhat.g2.uhat', U_psi=u_psi,
                khoa_psi=f'{khoa}.u_psi.hang_rad + max({khoa}.u_psi.hang_theo_u[].gia_tri)',
                u_max=u_max, u_hi=u_hi, can_g2=can)


def doc_o(path):
    """Sorted cells (test_id, controller) of the car on the floor in a metrics.csv or a runs.csv."""
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    miss = [c for c in ('platform', 'controller', 'test_id') if not rows or c not in rows[0]]
    if miss:
        raise ValueError(f'{path}: no row, or no column {miss}')
    cells = set()
    for r in rows:
        tid = (r['test_id'] or '').strip()
        if (r['platform'] or '').strip().lower() != 'real' or tid in LIFTED_TESTS:
            continue
        if tid not in GROUP_A:
            raise ValueError(f'{path}: test {tid!r} is not a group A test')
        cells.add((tid, (r['controller'] or '').strip()))
    if not cells:
        raise ValueError(f'{path}: no floor run of the car (platform real)')
    return sorted(cells)


def bang_u(gate, gate_file, gate_sha, cells):
    """(lines of u_c8_o.csv in COLUMNS, {test: u_muc result} of the tests with a U)."""
    per = {t: u_muc(gate, t) for t in sorted({t for t, _ in cells}) if t in MUC_O1}
    out = []
    for tid, ctrl in cells:
        m = per.get(tid)
        for metric in METRIC_P + METRIC_PSI:
            vi_tri = metric in METRIC_P
            line = dict(test_id=tid, controller=ctrl, metric=metric, don_vi='m' if vi_tri else 'rad',
                        gate_sha256=gate_sha, gate_file=gate_file)
            if m is None:
                line.update(U='', muc_o1='', nguon_U=NGOAI, khoa_json='', gioi_han=GIOI_HAN_NGOAI)
            else:
                line.update(U=repr(m['U_p'] if vi_tri else m['U_psi']), muc_o1=m['muc'],
                            nguon_U=NGUON_P if vi_tri else NGUON_PSI,
                            khoa_json=m['khoa_p'] if vi_tri else m['khoa_psi'], u_max_lich_m_s=repr(m['u_max']),
                            u_hi_bang_m_s='' if m['u_hi'] is None else repr(m['u_hi']),
                            can_g2_lich_s02_m=repr(m['can_g2']), gioi_han=GIOI_HAN_F)
            out.append(line)
    return out, per


def meta_yaml(out_path, gate_file, gate_sha, per, ngoai):
    """Text of <u_c8_o>_meta.yaml: the block for the run's meta.yaml (path, JSON keys, SHA-256 of the gate file)."""
    ls = ['# tools/s02_u_c8.py: block for the meta.yaml of the run (the tool does not edit meta.yaml)',
          'u_c8_o:',
          f'  file: {os.path.basename(out_path)}',
          f'  sha256: {sha256(out_path)}',
          f'  gate_file: "{gate_file}"',
          f'  gate_sha256: {gate_sha}',
          '  cong_cu: tools/s02_u_c8.py',
          '  cach_quy: "U_p = uhat.g2.uhat; U_psi = u_psi.hang_rad + max(u_psi.hang_theo_u[].gia_tri); one number per '
          '(test, metric), the bound of the whole run, no U_t (spec S02 v1.20, v1.21 P2-7 G-2)"',
          '  o:']
    for t, m in sorted(per.items()):
        ls += [f'    {t}:',
               f'      muc_o1: {m["muc"]}',
               f'      U_p_m: {m["U_p"]!r}',
               f'      U_p_khoa_json: "{m["khoa_p"]}"',
               f'      U_psi_rad: {m["U_psi"]!r}',
               f'      U_psi_deg: {math.degrees(m["U_psi"])!r}',
               f'      U_psi_khoa_json: "{m["khoa_psi"]}"',
               f'      u_max_lich_m_s: {m["u_max"]!r}',
               f'      u_hi_bang_m_s: {"null" if m["u_hi"] is None else repr(m["u_hi"])}',
               f'      can_g2_lich_s02_m: {m["can_g2"]!r}']
    ls += [f'  ngoai_mien_C8: [{", ".join(ngoai)}]',
           f'  gioi_han: "{GIOI_HAN_F}"',
           f'  gioi_han_ngoai_mien: "{GIOI_HAN_NGOAI}"']
    return '\n'.join(ls) + '\n'


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--gate', required=True, help='gate_c8.json (the C8 gate file)')
    ap.add_argument('--o', required=True, help='metrics.csv or runs.csv of the car: the cells (platform real, floor)')
    ap.add_argument('--out', required=True, help='u_c8_o.csv (new file); <stem>_meta.yaml next to it')
    a = ap.parse_args(argv)
    my = os.path.splitext(a.out)[0] + '_meta.yaml'
    for p in (a.out, my):
        if os.path.exists(p):
            print(f'{p} already exists: outputs are not overwritten')
            print('#ket_qua,ma=2')
            return 2
    try:
        with open(a.gate, encoding='utf-8') as f:
            gate = json.load(f)
        if not isinstance(gate, dict):
            raise ValueError(f'{a.gate}: not a JSON object')
        gate_file = os.path.abspath(a.gate).replace('\\', '/')
        gate_sha = sha256(a.gate)
        cells = doc_o(a.o)
        lines, per = bang_u(gate, gate_file, gate_sha, cells)
    except (OSError, ValueError, KeyError) as exc:
        print(f'error: {exc}')
        print('#ket_qua,ma=2')
        return 2
    if os.path.dirname(a.out):
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, 'x', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows({k: o.get(k, '') for k in COLUMNS} for o in lines)
    ngoai = sorted({t for t, _ in cells if t not in MUC_O1})
    with open(my, 'x', encoding='utf-8', newline='\n') as f:
        f.write(meta_yaml(a.out, gate_file, gate_sha, per, ngoai))
    for t, m in sorted(per.items()):
        print(f'{t} ({m["muc"]}): U_p {m["U_p"]!r} m, U_psi {m["U_psi"]!r} rad ({math.degrees(m["U_psi"]):.4f} deg); '
              f'u_max {m["u_max"]:.4f} m/s <= {"-" if m["u_hi"] is None else format(m["u_hi"], ".4f")} m/s; '
              f'G2 over the S02 schedule {m["can_g2"]!r} m')
    print(f'{NGOAI}: {", ".join(ngoai) or "-"}')
    print(f'{len(lines)} lines ({len(cells)} cells) -> {a.out}; gate sha256 {gate_sha}')
    print('#ket_qua,ma=0')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
