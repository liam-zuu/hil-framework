"""Tests of fwsim/s04_ga.py (spec S04 v5). Synthetic points and S03 folders with a known answer;
the last test needs fwsim/build/fwsim.dll and runs the three phases end to end with a tiny
budget (--tool-check). Run: python -m pytest fwsim/tests -q"""
import argparse
import collections
from contextlib import contextmanager
import csv
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import types
from pathlib import Path

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import fwsim  # noqa: E402
import s03_doe as s3  # noqa: E402
import s03_jobs  # noqa: E402
import s04_ga as s4  # noqa: E402

_DLL = os.path.join(fwsim.HERE, 'build', 'fwsim.dll')
needs_dll = pytest.mark.skipif(not os.path.isfile(_DLL), reason='fwsim.dll not built')

# gain sets inside the range table of tools/gain_table.py (S04 v6.8 section 2: Evaluator.candidate checks them)
G_PID = dict(kp_xy=1.5, ki_xy=0.05, kp_wz=1.0, ki_wz=0.05, pos_kp=6.0, pos_ki=3.0, k_psi=1.0)
G_ADRC = dict(omega_c_xy=8.0, omega_o_xy=30.0, omega_c_wz=8.0, omega_o_wz=30.0, pos_kp=6.0, pos_ki=3.0, k_psi=1.0)
DOM_PID7 = [dict(name=n, L=lo, H=hi, scale='lin') for n, (lo, hi) in zip(s3.FACTORS['PID'], [
    (1.0, 2.0), (0.01, 0.1), (0.5, 2.0), (0.01, 0.1), (2.0, 8.0), (1.0, 4.0), (0.5, 2.0)])]
DOM_ADRC7 = [dict(name=n, L=lo, H=hi, scale='lin') for n, (lo, hi) in zip(s3.FACTORS['ADRC'], [
    (100.0, 190.0), (20.0, 48.0), (5.0, 10.0), (20.0, 30.0), (2.0, 8.0), (1.0, 4.0), (0.5, 2.0)])]


def P(f1, f2, x=(1.0,), seed=1, feasible=True):
    return dict(f1=f1, f2=f2, x=list(x), xga=list(x), ga_seed=seed, feasible=feasible, gen=1, cand_id=0, g1=0, g2=0,
                g3=0, g4=0, g5=0)


# ── selection, Pareto, HV (sections 4.2, 5) ─────────────────────────────────────────

def test_nondominated_keeps_equal_points():
    pts = [P(0.02, 5.0), P(0.02, 5.0), P(0.03, 4.0), P(0.03, 6.0)]
    nd = s4.nondominated(pts)
    assert [(p['f1'], p['f2']) for p in nd] == [(0.02, 5.0), (0.02, 5.0), (0.03, 4.0)]


def test_select_tolerance_then_f2_then_f1_then_gains_then_seed():
    # f1* = 0.020; 0.0299 is within 0.01 and has the smallest f2 -> chosen over f1*
    assert s4.select([P(0.020, 9.0), P(0.0299, 4.0), P(0.031, 1.0)])['f1'] == 0.0299
    # 0.0301 is outside the tolerance even with a smaller f2
    assert s4.select([P(0.020, 9.0), P(0.0301, 4.0)])['f1'] == 0.020
    # equal f2: smaller f1; equal f1 and f2: lexicographic gains, then the smaller seed
    assert s4.select([P(0.025, 4.0), P(0.022, 4.0)])['f1'] == 0.022
    assert s4.select([P(0.02, 4.0, x=(2.0, 1.0)), P(0.02, 4.0, x=(1.0, 9.0))])['x'] == [1.0, 9.0]
    assert s4.select([P(0.02, 4.0, seed=3), P(0.02, 4.0, seed=2)])['ga_seed'] == 2
    assert s4.select([]) is None


def test_select_filters_dominated_first():
    # (0.025, 5.0) is dominated by (0.021, 4.0); the rule never returns a dominated point
    ch = s4.select([P(0.020, 9.0), P(0.025, 5.0), P(0.021, 4.0)])
    assert (ch['f1'], ch['f2']) == (0.021, 4.0)


def test_hypervolume_staircase_and_reference():
    ref = (0.10, 10.0)
    hv, out = s4.hypervolume([P(0.02, 6.0), P(0.06, 2.0)], ref)
    # (0.10 - 0.02)(10 - 6) + (0.10 - 0.06)(6 - 2)
    assert hv == pytest.approx(0.08 * 4 + 0.04 * 4) and out == 0
    hv, out = s4.hypervolume([P(0.10, 1.0), P(0.05, 12.0)], ref)      # on f1 = D, beyond f2 ref
    assert hv == 0.0 and out == 2
    assert s4.hypervolume([], ref) == (0.0, 0)
    # a dominated point adds nothing
    assert s4.hypervolume([P(0.02, 6.0), P(0.03, 7.0)], ref)[0] == pytest.approx(0.08 * 4)


# ── scoring (section 3) ──────────────────────────────────────────────────────────────

def R(completed='true', status='ok', e=0.02, tv=5.0, trk=0.03, bao=0.04, th=2.0):
    return dict(completed=completed, status=status, e_perp_max=e, tv_duty=tv, e_trk_max=trk, e_bao_max=bao,
                e_theta_cmd_max_deg=th)


def test_score_objectives_and_constraints():
    rows = [(0.4, 0.2, R(e=0.03, tv=4.0)), (0.4, 0.5, R(e=0.05, tv=6.0)),
            (0.6, 0.2, R(e=0.02, tv=10.0)), (0.6, 0.5, R(e=0.04, tv=2.0))]
    s = s4.score(rows, False)
    assert s['f1'] == 0.05                                # max over every run
    assert s['f2'] == pytest.approx(6.0)                  # max over mu of the mean over v: max(5, 6)
    assert s['g1'] == 0 and s['g2'] == pytest.approx((0.05 - s4.D) / s4.D)


def test_score_track_error_counts_in_g1_even_when_completed():
    # S04 v5 (B8b-R-1): a track_err run with y1 'true' violates g1; inconclusive and false too
    rows = [(0.5, 0.2, R(status='track_err')), (0.5, 0.5, R('inconclusive', 'track_err')), (0.5, 0.8, R('false'))]
    s = s4.score(rows, False)
    assert s['g1'] == 3 and s['n_track_err'] == 2 and s['n_inconclusive'] == 1 and s['n_false'] == 1


def test_score_run_error_penalty():
    rows = [(0.5, 0.2, R()), (0.5, 0.5, dict(completed='', status='run_error', error='x'))]
    s = s4.score(rows, True)
    assert (s['f1'], s['f2'], s['g1'], s['status']) == (s4.PENALTY, s4.PENALTY, 2.0, 'run_error')


# ── domain, mu rule (sections 2, 3) ──────────────────────────────────────────────────

S03_TEST_TREE = None


@pytest.fixture(scope='module', autouse=True)
def _record_s03_sources(tmp_path_factory):
    """Freeze the sources used by the synthetic S03 run, including uncommitted edits.
    Git writes only a temporary index and objects. S04 reads and compares the real blobs."""
    root = Path(HERE).parents[1]
    tmp = tmp_path_factory.mktemp('s03_sources')
    objects = tmp / 'objects'
    objects.mkdir()
    git = ['git', '-C', str(root)]
    repo_objects = subprocess.check_output(git + ['rev-parse', '--path-format=absolute', '--git-path', 'objects'],
                                          text=True).strip()
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('GIT_ALTERNATE_OBJECT_DIRECTORIES', repo_objects, prepend=os.pathsep)
        env = dict(os.environ, GIT_INDEX_FILE=str(tmp / 'index'), GIT_OBJECT_DIRECTORY=str(objects))
        subprocess.run(git + ['add', '--', *s4.LOCKED_SOURCES], env=env, check=True)
        tree = subprocess.check_output(git + ['write-tree'], env=env, text=True).strip()
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('GIT_ALTERNATE_OBJECT_DIRECTORIES', str(objects), prepend=os.pathsep)
        patch.setattr(sys.modules[__name__], 'S03_TEST_TREE', tree)
        yield


# S03 v8 design: the 257 points of the mu rule (S04 v6 section 9 item 4) and, in design.csv, the
# axial and test points the rule must ignore
_POINTS = [(0, 'centre')] + [(i, 'outer') for i in range(1, 129)] + [(i, 'inner') for i in range(129, 257)]
_V8_EXTRA = [(i, 'axial') for i in range(257, 271)] + [(i, 'test') for i in range(271, 371)]


def _write_w(d):
    import s03_w
    defaults = {'PID': (1.5,.05,1.,.05,6.,3.,1.), 'ADRC': (8.,30.,8.,30.,6.,3.,1.)}
    doc = {}
    for c, values in defaults.items():
        dflt = dict(zip(s3.FACTORS[c], values))
        doc[c] = s03_w.table_box(s03_w.grid(c, dflt), dflt)
    path = d / 'sealed' / 'W' / 'W.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(doc), encoding='utf-8')
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _s03_dir(tmp_path, runs=None, trial=False, mu=(0.4, 0.5, 0.6), levels=None, plant_src=None, o1c=None,
             script=None, imu=None, gate=None, nguon_mien='sang_loc', ly_do='', sealed_levels=True,
             sealed_design=True, sangloc_files=True, screen_u=True, number=b'so goc\n',
             dll=None, ket_qua='default', manifest=True):
    """S03 v8.5 layout: public meta.yaml + levels.csv (old column set: read_domain / mu_rule never open
    them), sealed/levels_sangloc.csv (levels + a, b, b_n, L_nguon, H_nguon, nguon_mien, ly_do; the
    default sang_loc domain lies in W = [a, b_n] = [L, H], C3-42), sealed/design.csv,
    sealed/sangloc/ket_qua.json, sealed/sangloc_thu/so_dem.json, sealed/manifest.json (the raw-byte
    sha256 of every sealed file, as S03 writes it, C3-41), and a root number file recorded in
    meta.yaml under 'sang_loc' file_so (S04 v6.7 section 8). levels: {controller:
    {factor: (L, H)}}; default a synthetic domain. plant_src, o1c, imu, script: the S03 source record
    (S4C-2); default the Git tree captured for the fixture. dll: path whose sha256 goes to
    firmware: dll_sha256 (default the real _DLL). ket_qua: 'default' -> a complete screening result
    (both controllers 'hoan_tat'), a dict -> written as JSON, a str -> written raw, None -> not
    written. gate: the gate speeds (default
    s03_doe.SPEEDS); the real GA trials use 0.2 only, where the default gains meet g3-g5 on fwsim (at
    0.8 the PID default heading error is above 7.5 deg; R134 package)."""
    d = tmp_path / 's03'
    (d / 'sealed' / 'sangloc').mkdir(parents=True)
    (d / 'sealed' / 'sangloc_thu').mkdir(parents=True)
    with open(d / 'levels.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['controller', 'factor', 'L', 'H', 'centre', 'scale', 'default', 'rule_note'])
        for c in s3.CONTROLLERS:
            for k, n in enumerate(s3.FACTORS[c]):
                L, H = levels[c][n] if levels else ((0.5, 8.0) if k % 2 == 0 else (1.0, 3.0))
                w.writerow([c, n, L, H, '', 'log' if L > 0 and H / L >= 4 else 'lin', '', ''])
    if sealed_levels:
        with open(d / 'sealed' / 'levels_sangloc.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['controller', 'factor', 'L', 'H', 'centre', 'scale', 'default', 'rule_note',
                        'a', 'b', 'b_n', 'L_nguon', 'H_nguon', 'nguon_mien', 'ly_do'])
            for c in s3.CONTROLLERS:
                for k, n in enumerate(s3.FACTORS[c]):
                    L, H = levels[c][n] if levels else ((0.5, 8.0) if k % 2 == 0 else (1.0, 3.0))
                    w.writerow([c, n, L, H, '', s3.scale_of(L, H)[0], '', '',
                                L if L > 0 else '', H, H, '', '', nguon_mien, ly_do])
    if sealed_design:
        with open(d / 'sealed' / 'design.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['controller', 'point_id', 'box'])
            for c in s3.CONTROLLERS:
                for pid, box in _POINTS + _V8_EXTRA:
                    w.writerow([c, pid, box])
    if sangloc_files:
        kq = ({'N': None, 'N_da_dung': 0, 'm_min': 86,
               **{c: dict(nhanh='nhan', trang_thai='hoan_tat', ly_do=[], nguon_mien='sang_loc')
                  for c in s3.CONTROLLERS}} if ket_qua == 'default' else ket_qua)
        if kq is not None:
            (d / 'sealed' / 'sangloc' / 'ket_qua.json').write_text(
                kq if isinstance(kq, str) else json.dumps(kq), encoding='utf-8')
        (d / 'sealed' / 'sangloc_thu' / 'so_dem.json').write_text('{}')
    num = tmp_path / 'so_goc.txt'
    num.write_bytes(number)
    y3 = {f'{c} v={v:g}': 5.0 for c in s3.CONTROLLERS for v in s3.SPEEDS}
    dll_sha = s3.sha256_file(dll or _DLL) if os.path.isfile(dll or _DLL) else 'no dll'
    su = ('sang_loc: ' + json.dumps(dict(file_so=dict(file=str(num), sha256=hashlib.sha256(number).hexdigest())))
          + '\n'
          if screen_u else '')
    (d / 'meta.yaml').write_text(
        f'trial: {str(trial).lower()}     # x\nstatus: "ran to the end"\nmu_levels: {json.dumps(list(mu))}\n'
        f'{su}W_sha256: "{_write_w(d)}"\n'
        f'script: {json.dumps(script if script is not None else dict(commit=S03_TEST_TREE, dirty=False))}\n'
        f'firmware:\n  dll_sha256: {dll_sha}\n'
        f'plant: {json.dumps(dict(motor_model="dc", src=plant_src or fwsim.PLANT_SRC))}\n'
        f'o1: {json.dumps(o1c or s4.o1_constants())}\nimu: {json.dumps(imu or s3.IMU)}\n'
        f'gate_speeds: {json.dumps(list(gate or s3.SPEEDS))}\ny3_reference: {json.dumps(y3)}\n', encoding='utf-8')
    if runs is not None:
        s3.write_csv(str(d / 'sealed' / 'runs.csv'), runs)
    if ket_qua == 'default' and sangloc_files:
        for ctrl in s3.CONTROLLERS:
            kq[ctrl]['che_do'] = {'giua': {'tap': {}}}
            for sample, box in zip(s4.SCREEN_SETS, ('centre', 'outer', 'inner')):
                group = [r for r in runs or [] if r.get('box') == box and r['controller'] == ctrl]
                ids = sorted({r['point_id'] for r in group if r['point_id'] in (0, 1, 129)})
                kq[ctrl]['che_do']['giua']['tap'][sample] = dict(n_bo_gain=len(ids), n_kha_thi=len(ids))
                if ids:
                    s3.write_csv(str(d / 'sealed' / 'sangloc' / f'score_{sample}.csv'),
                                 [dict(controller=ctrl, row=i, set=sample, che_do='giua', kha_thi=True) for i in ids])
                    s3.write_csv(str(d / 'sealed' / 'sangloc' / f'evals_{sample}.csv'),
                                 [dict(r, row=r['point_id'], set=sample, attempt=1) for r in group])
        (d / 'sealed' / 'sangloc' / 'ket_qua.json').write_text(json.dumps(kq), encoding='utf-8')
    if manifest:
        _reseal(d)
    return d


def _reseal(d):
    """Rewrite <d>/sealed/manifest.json = {'files': {rel: sha256 of the raw bytes}} over every file under
    sealed/ (rel to sealed/, '/' separators, the manifest itself excluded), as S03 writes it (C3-41):
    for tests that edit a sealed file and then go through s4.main()."""
    files = {}
    for root, _, names in os.walk(d / 'sealed'):
        for n in names:
            p = os.path.join(root, n)
            rel = os.path.relpath(p, d / 'sealed').replace(os.sep, '/')
            if rel != 'manifest.json':
                files[rel] = hashlib.sha256(open(p, 'rb').read()).hexdigest()
    (d / 'sealed' / 'manifest.json').write_text(json.dumps(dict(files=files)), encoding='utf-8')


def _runs(mod=None):
    out = []
    for pid, box in ((0, 'centre'), (1, 'outer'), (129, 'inner')):
        for mu in (0.4, 0.5, 0.6):
            for v in s3.SPEEDS:
                r = dict(controller='PID', point_id=pid, box=box, mu=mu, v=v, status='ok', completed='true',
                         e_perp_max=0.03, tv_duty=5.0,
                         g3_state='dat', g4_state='dat', g5_state='dat')   # v6.7 9.7: gate state columns
                if mod:
                    mod(r)
                out.append(r)
    return out


def test_domain_and_log_coding(tmp_path):
    d = _s03_dir(tmp_path)
    dom = s4.read_rsm_domain(str(d), 'PID')
    lo, hi = s4.ga_bounds(dom)
    assert dom[0]['scale'] == 'log' and lo[0] == pytest.approx(math.log(0.5)) and hi[1] == 3.0
    g = s4.decode(dom, hi)
    assert g[dom[0]['name']] == 8.0 and g[dom[1]['name']] == 3.0          # exp(log H) clipped to H
    mid = (lo + hi) / 2
    assert s4.decode(dom, mid)[dom[0]['name']] == pytest.approx(2.0)      # geometric centre of [0.5, 8]
    assert s4.edge_flags(dom, lo + 0.04 * (hi - lo)) == [x['name'] for x in dom]
    assert s4.edge_flags(dom, mid) == []
    assert all(x['L_src'] == '' and x['H_src'] == '' for x in dom)       # an S03 levels.csv before v8.3


# ── S04 v6.4 (C14-2): edge side and level source (design 03_CODE/docs/2026-11-15_Thiet_ke_S03_v83_luoi_noi_v1.md 6)

def _edit_levels(d, mod=None, **upd):
    """Edit every row of sealed/levels_sangloc.csv (mod(row) per row first, then row.update(upd))."""
    import csv as _csv
    p = d / 'sealed' / 'levels_sangloc.csv'
    rows = list(_csv.DictReader(open(p, encoding='utf-8')))
    for r in rows:
        if mod:
            mod(r)
        r.update(upd)
    with open(p, 'w', newline='', encoding='utf-8') as f:
        w = _csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def test_v64_read_domain_reads_the_level_sources(tmp_path):
    levels = {c: {n: (0.0 if s3.gain_table.lower(c, n) == 0.0 else 0.5, 3.0) for n in s3.FACTORS[c]}
              for c in s3.CONTROLLERS}
    d = _s03_dir(tmp_path, levels=levels, nguon_mien='du_phong')
    _edit_levels(d, mod=lambda r: r.update(L_nguon='0' if float(r['L']) == 0.0 else 'hết lưới dưới'),
                 H_nguon='hết lưới')
    dom = s4.read_rsm_domain(str(d), 'PID')
    for x in dom:
        assert x['L_src'] == ('0' if x['name'] in ('ki_xy', 'ki_wz', 'pos_ki') else 'hết lưới dưới')
        assert x['H_src'] == 'hết lưới'
    assert all(x['L_kiem'] == '' and x['H_kiem'] == '' for x in dom)           # no S03 v8.4 check file


@pytest.mark.parametrize('upd', [dict(H_nguon='hết lưới nối'), dict(b='2.0')])
def test_v66_read_domain_refuses_levels_on_the_extension(tmp_path, upd):
    """S04 v6.6 + v6.7 9.6: the v6.6 original-grid refusal applies to nguon_mien 'du_phong' levels only;
    S03 v8.3 levels (H on the extension) are refused."""
    d = _s03_dir(tmp_path, nguon_mien='du_phong')
    _edit_levels(d, **upd)
    with pytest.raises(SystemExit, match='extension'):
        s4.read_rsm_domain(str(d), 'PID')


@pytest.mark.parametrize('upd', [dict(H_nguon='hết lưới nối'), dict(b='2.0')])
def test_v67_sang_loc_levels_on_the_extension_are_accepted(tmp_path, upd):
    """S04 v6.7 section 9 item 6: nguon_mien 'sang_loc' drops the v6.6 refusal (H may exceed b, up to b_n)."""
    d = _s03_dir(tmp_path)
    _edit_levels(d, L_nguon='biên W', **upd)
    dom = s4.read_rsm_domain(str(d), 'PID')
    assert dom and all(x['L_src'] == 'biên W' for x in dom)


def test_v67_du_phong_h_equal_b_is_accepted(tmp_path):
    """du_phong levels whose H is still on the original grid (H == b) are accepted."""
    d = _s03_dir(tmp_path, nguon_mien='du_phong')
    _edit_levels(d, H_nguon='hết lưới', mod=lambda r: r.update(b=r['H']))
    assert s4.read_rsm_domain(str(d), 'PID')


def test_v66_read_domain_reads_the_out_of_range_check(tmp_path):
    import csv as _csv
    d = _s03_dir(tmp_path)
    cols = ['dong', 'controller', 'factor', 'value', 'can', 'ket_qua']
    rows = [dict(dong='diem', controller='PID', factor='kp_xy', value=str(9 + i), can='H', ket_qua=k)
            for i, k in enumerate(('không cờ', 'không cờ', 'chưa kết luận'))]
    rows += [dict(dong='diem', controller='ADRC', factor='kp_xy', value='9', can='H', ket_qua='cờ'),
             dict(dong='tong', controller='PID', ket_qua='đã kiểm đủ'), dict(dong='tong', controller='ADRC',
                                                                            ket_qua='kiểm dở')]
    with open(d / 'kiem_ngoai_mien.csv', 'w', newline='', encoding='utf-8') as f:
        w = _csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    by = {x['name']: x for x in s4.read_rsm_domain(str(d), 'PID')}
    assert by['kp_xy']['H_kiem'] == '3 điểm: không cờ 2, chưa kết luận 1, cờ 0'
    assert by['kp_xy']['L_kiem'] == '0 điểm' and by['ki_xy']['H_kiem'] == '0 điểm'
    assert s4.read_out_of_range(str(d), 'ADRC')[('pos_kp', 'H')] == '0 điểm (lượt kiểm: kiểm dở)'


def test_v66_fingerprint_locks_the_check_file(tmp_path):
    """S84-2: read_domain reads kiem_ngoai_mien.csv, so the fingerprint of trial / main / post holds its SHA-256
    (None for an S03 run without it); any byte changed after the trial changes the fingerprint."""
    d = _s03_dir(tmp_path)
    dll = str(d / 'levels.csv')                                   # any file: only its hash is taken
    f0 = s4.fingerprint(dll, str(d))
    assert f0['s03_files']['kiem_ngoai_mien.csv'] is None
    k = d / 'kiem_ngoai_mien.csv'
    k.write_bytes('dong,controller,factor,value,can,ket_qua\n'.encode('utf-8'))
    f1 = s4.fingerprint(dll, str(d))
    assert f1['s03_files']['kiem_ngoai_mien.csv'] == s3.sha256_file(str(k)) and f1 != f0
    k.write_bytes('dong,controller,factor,value,can,ket_qua\n\n'.encode('utf-8'))   # a blank line only
    assert s4.fingerprint(dll, str(d)) != f1


def test_v66_check_file_alias_refused_before_it_is_opened(tmp_path, monkeypatch):
    """S84-3: a hard link (or a symbolic link, when the system allows one) at kiem_ngoai_mien.csv to a sealed file is
    refused by read_domain and fingerprint before the file is opened or hashed."""
    import builtins
    d = _s03_dir(tmp_path)
    (d / 'sealed_test').mkdir()
    target = d / 'sealed_test' / 'runs_test.csv'
    target.write_text('controller,point_id\n', encoding='utf-8')
    k = d / 'kiem_ngoai_mien.csv'
    os.link(str(target), str(k))
    opened = []
    real_open = builtins.open

    def spy(f, *a, **kw):
        opened.append(os.path.basename(str(f)))
        return real_open(f, *a, **kw)
    monkeypatch.setattr(builtins, 'open', spy)
    with pytest.raises(SystemExit, match='one name'):
        s4.read_rsm_domain(str(d), 'PID')
    with pytest.raises(SystemExit, match='one name'):
        s4.fingerprint(str(d / 'levels.csv'), str(d))
    monkeypatch.setattr(builtins, 'open', real_open)
    assert 'kiem_ngoai_mien.csv' not in opened and 'runs_test.csv' not in opened
    os.remove(str(k))
    try:
        os.symlink(str(target), str(k))
    except (OSError, NotImplementedError):
        return                                                    # no symlink right on this system
    with pytest.raises(SystemExit, match='link'):
        s4.read_rsm_domain(str(d), 'PID')


DOM64 = [dict(name='a', L=1.0, H=2.0, scale='lin', L_src='hết lưới dưới', H_src='hết lưới', L_kiem='0 điểm',
              H_kiem='2 điểm: không cờ 2, chưa kết luận 0, cờ 0'),
         dict(name='b', L=0.0, H=3.0, scale='lin', L_src='0', H_src='điểm kế tiếp không hoàn thành'),
         dict(name='c', L=1.0, H=2.0, scale='lin', L_src='', H_src='')]


def _limit(dom, limit):
    """S04 v6.6 edge_limit text: 'vùng ngoài biên chưa khảo sát bằng GA: ' + factor:side [kiểm ngoài miền: ...]."""
    if not limit:
        return ''
    by = {d['name']: d for d in dom}
    return 'vùng ngoài biên chưa khảo sát bằng GA: ' + ' '.join(
        f'{n}:{s} [kiểm ngoài miền: {by[n].get(s + "_kiem") or "?"}]' for n, s in (p.split(':') for p in limit.split()))


@pytest.mark.parametrize('x, side, limit', [
    ((1.02, 2.0, 1.5), 'a:L', 'a:L'),                 # near L, a grid end below: limit
    ((1.98, 2.0, 1.5), 'a:H', 'a:H'),                 # near H, the extension end: limit
    ((1.5, 2.95, 1.5), 'b:H', ''),                    # near H, the next point did not complete: no limit
    ((1.5, 0.02, 1.5), 'b:L', ''),                    # within 5% of L = 0 on a linear axis
    ((1.5, 2.0, 1.99), 'c:H', ''),                    # no source (S03 before v8.3): '?', no limit
    ((1.5, 2.0, 1.5), '', ''),                        # no flag: no limit, whatever the sources
])
def test_v64_edge_report_side_source_and_limit(x, side, limit):
    rep = s4.edge_report(DOM64, np.array(x))
    assert rep['edge'] == ' '.join(s4.edge_flags(DOM64, np.array(x)))       # the old flag, unchanged
    assert rep['edge_side'] == side and rep['edge'] == ' '.join(p.split(':')[0] for p in side.split())
    assert rep['edge_limit'] == _limit(DOM64, limit)
    if side:
        n, s = side.split(':')
        src = {('a', 'L'): 'hết lưới dưới', ('a', 'H'): 'hết lưới', ('b', 'H'): 'điểm kế tiếp không hoàn thành',
               ('b', 'L'): '0', ('c', 'H'): '?'}[(n, s)]
        assert rep['edge_src'] == f'{side}:{src}'


def test_v64_summarise_rows_carry_the_edge_columns():
    finals = {1: [P(0.020, 9.0, x=(1.98, 2.0, 1.5), seed=1)], 2: [P(0.022, 4.0, x=(1.98, 2.0, 1.5), seed=2)]}
    rows, _ = s4.summarise('PID', DOM64, finals)
    for r in rows:
        assert r['edge_side'] == 'a:H' and r['edge_limit'] == _limit(DOM64, 'a:H'), r['kind']
        assert r['edge_limit'].endswith('a:H [kiểm ngoài miền: 2 điểm: không cờ 2, chưa kết luận 0, cờ 0]')


DOMLOG = [dict(name='a', L=0.5, H=8.0, scale='log', L_src='hết lưới dưới', H_src='điểm kế tiếp không hoàn thành'),
          dict(name='b', L=0.5, H=8.0, scale='log', L_src='điểm kế tiếp không hoàn thành', H_src='hết lưới')]


@pytest.mark.parametrize('gains, side, limit', [
    ((2.0, 2.0), '', ''),                           # geometric centre: no flag (the gain 2 is near H on a linear axis)
    ((0.51, 2.0), 'a:L', 'a:L'),                    # near L, a grid end below: limit
    ((7.9, 2.0), 'a:H', ''),                        # near H, the next point did not complete: no limit
    ((2.0, 7.9), 'b:H', 'b:H'),                     # near H, the extension end: limit
    ((2.0, 0.51), 'b:L', ''),                       # near positive L, lower neighbour did not complete
])
def test_v64_summarise_uses_the_ga_coordinate_on_a_log_axis(gains, side, limit):
    """S83-6: on a log factor the flag and its side come from the GA coordinate xga = log(gain), not from the
    gain x; the two sides of each factor have different sources."""
    p = [P(0.020, 9.0, x=gains, seed=1), P(0.022, 4.0, x=gains, seed=2)]
    for q in p:
        q['xga'] = [math.log(g) for g in gains]
    rows, _ = s4.summarise('PID', DOMLOG, {1: [p[0]], 2: [p[1]]})
    for r in rows:
        assert r['edge_side'] == side, r['kind']
        assert r['edge_limit'] == _limit(DOMLOG, limit), r['kind']


_TABLE_LIMIT = 'vùng ngoài bảng chặn không thuộc thí nghiệm (DUT từ chối gain đó)'   # S04 v6.8 section 2, the spec text


@pytest.mark.parametrize('x, limit, src', [
    # Codex C3-7: flag + source 'trần bảng chặn' -> the table-ceiling limit, now with the message
    ((4.55, 10.0, 1.5), 'TABLE:kp_wz:H', 'kp_wz:H:trần bảng chặn'),
    ((2.0, 10.0, 1.5), '', ''),                                  # no flag, no limit whatever the source
    ((0.65, 10.0, 1.5), 'vùng ngoài biên chưa khảo sát bằng GA: kp_wz:L [kiểm ngoài miền: 0 điểm]',
     'kp_wz:L:hết lưới dưới'),                                   # the L side has another source: text as before
    ((2.0, 19.0, 1.5), 'TABLE:b:H', 'b:H:trần bảng chặn'),       # exactly on the 5 % edge: 20 - 19 = 0.05 * 20
    ((2.0, 19.0 - 2.0 ** -40, 1.5), '', ''),                     # just outside the 5 %
    ((4.55, 10.0, 1.99), 'vùng ngoài biên chưa khảo sát bằng GA: c:H [kiểm ngoài miền: 1 điểm: không cờ 1, '
     'chưa kết luận 0, cờ 0] | TABLE:kp_wz:H', 'kp_wz:H:trần bảng chặn | c:H:hết lưới'),   # both kinds
    ((2.0, 10.0, 1.02), 'TABLE:c:L', 'c:L:trần bảng chặn'),      # the source decides, on the flagged side
])
def test_v68_edge_report_table_ceiling_limit(x, limit, src):
    """S04 v6.8 section 2 (C3-7): a flagged bound whose source is 'trần bảng chặn' adds the limit
    EDGE_LIMIT_TABLE to edge_limit; a grid end keeps the old text; the two kinds are joined by ' | ';
    no flag, no limit."""
    dom = [dict(name='kp_wz', L=0.6, H=4.6, scale='lin', L_src='hết lưới dưới', H_src='trần bảng chặn',
                L_kiem='0 điểm'),
           dict(name='b', L=0.0, H=20.0, scale='lin', L_src='0', H_src='trần bảng chặn'),
           dict(name='c', L=1.0, H=2.0, scale='lin', L_src='trần bảng chặn', H_src='hết lưới',
                H_kiem='1 điểm: không cờ 1, chưa kết luận 0, cờ 0')]
    rep = s4.edge_report(dom, np.array(x))
    assert rep['edge'] == ' '.join(s4.edge_flags(dom, np.array(x)))              # the old flag, unchanged
    assert rep['edge_side'] == ' '.join(f'{n}:{s}' for n, s in s4.edge_sides(dom, np.array(x)))
    assert rep['edge_src'] == src
    assert rep['edge_limit'] == limit.replace('TABLE:', _TABLE_LIMIT + ': ')


def test_v68_selected_rows_carry_the_table_ceiling_limit(tmp_path):
    """S04 v6.8 section 2 (C3-7): through read_domain + summarise the table-ceiling limit reaches
    selected.csv (edge_limit) for a selected point at the flagged bound."""
    d = _s03_dir(tmp_path)
    _edit_levels(d, L_nguon='biên W', H_nguon='trần bảng chặn', b='8.0')
    dom = s4.read_rsm_domain(str(d), 'PID')
    lo, hi = s4.ga_bounds(dom)
    xga = (lo + hi) / 2
    xga[0] = hi[0]                                              # the FIRST factor at its H bound
    x = [s4.decode(dom, xga)[dd['name']] for dd in dom]
    finals = {1: [P(0.020, 9.0, x=x, seed=1)], 2: [P(0.022, 4.0, x=x, seed=2)]}
    for p in finals[1] + finals[2]:
        p['xga'] = list(xga)
    rows, _ = s4.summarise('PID', dom, finals)
    for r in rows:
        assert r['edge_side'] == f"{dom[0]['name']}:H" and \
            r['edge_limit'] == _TABLE_LIMIT + f": {dom[0]['name']}:H", r['kind']


def test_v68_table_ceiling_texts_are_those_of_the_spec():
    """S04 v6.8 section 2 (C3-7): the source label of S03 v8.6 and the limit text of the spec, literally."""
    assert s4.TABLE_CEILING_SOURCE == 'trần bảng chặn'
    assert s4.EDGE_LIMIT_TABLE == _TABLE_LIMIT


def test_mu_rule_mid_when_every_point_satisfies(tmp_path):
    d = _s03_dir(tmp_path, _runs())
    dec, rep = s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    assert dec == 'mid' and rep['points_checked'] == 3 * 3 and rep['points_failing'] == 0
    assert rep['gain_sets_checked'] == 3     # S04 v6 9.4: to lock.yaml


@pytest.mark.parametrize('mod, why', [
    (lambda r: r.update(status='track_err') if r['point_id'] == 129 and r['mu'] == 0.6 and r['v'] == 0.8 else None,
     'track_err'),
    (lambda r: r.update(completed='inconclusive') if r['point_id'] == 1 and r['mu'] == 0.4 else None, 'inconclusive'),
    (lambda r: r.update(completed='false') if r['point_id'] == 0 and r['mu'] == 0.6 else None, 'differs'),
    (lambda r: r.update(e_perp_max=0.0411) if r['point_id'] == 1 and r['mu'] == 0.4 else None, 'dY2'),
    (lambda r: r.update(tv_duty=6.01) if r['point_id'] == 0 and r['mu'] == 0.6 else None, 'dY3'),
    # v6.7 9.7: a G3, G4 or G5 gate state that changes over mu fails the rule
    (lambda r: r.update(g3_state='khong_dat') if r['point_id'] == 1 and r['mu'] == 0.4 else None, 'g3 state differs'),
    (lambda r: r.update(g4_state='chua_ket_luan') if r['point_id'] == 0 and r['mu'] == 0.6 else None,
     'g4 state differs'),
    (lambda r: r.update(g5_state='khong_dat') if r['point_id'] == 129 and r['mu'] == 0.5 else None,
     'g5 state differs'),
])
def test_mu_rule_all_when_one_point_fails(tmp_path, mod, why):
    """S04 3 (v4, B8b-4, B8b-5): one failing point of any box -> evaluate at the three mu."""
    d = _s03_dir(tmp_path, _runs(mod))
    dec, rep = s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    assert dec == 'all' and rep['points_failing'] >= 1 and any(why in w for w in rep['first'][0]['why'])


@pytest.mark.parametrize('e, tv, dec', [
    # S04 v6.8: |dY3| <= 0.4 1/s absolute (no S03 y3_reference any more); same inclusive-bound convention
    (0.04, 5.4, 'mid'),            # exactly on both bounds: 0.04 - 0.03 = 0.010000000000000002, 5.4 - 5.0 =
                                   # 0.40000000000000036 in binary64 (S4C-14)
    (0.02, 4.6, 'mid'),            # the bounds below the middle mu
    (0.0401, 5.0, 'all'),          # just outside dY2
    (0.03, 5.4001, 'all'),         # just outside dY3
    (0.03, 5.4 + 1e-9, 'all'),     # 1e-9 beyond the bound is outside: the tolerance covers rounding only
])
def test_mu_rule_tolerances_are_inclusive_at_the_bound(tmp_path, e, tv, dec):
    def mod(r):
        if r['point_id'] == 1 and r['mu'] == 0.4:
            r.update(e_perp_max=e, tv_duty=tv)
    assert s4.mu_rule(str(_s03_dir(tmp_path, _runs(mod))), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])[0] == dec


@pytest.mark.parametrize('key, mid, low, dec', [
    ('tv_duty', 4.0, 4.4000000000002, 'all'),      # Codex C3-6: above 0.4, inside the old 0.4 * (1 + 1e-12)
    ('tv_duty', 4.0, 4.4, 'mid'),                  # exactly on the bound (binary64 difference 0.40000000000000036)
    ('tv_duty', 4.0, 4.3999999999998, 'mid'),      # just below
    ('tv_duty', 4.0, 4.400000001, 'all'),          # 1e-9 above
    ('tv_duty', 4.0, 3.6, 'mid'),                  # the bound below the middle mu
    ('tv_duty', 4.0, 3.5999999999998, 'all'),
    ('e_perp_max', 0.03, 0.0400000000005, 'all'),  # inside the old additive band 0.01 + 1e-12
    ('e_perp_max', 0.03, 0.04, 'mid'),
    ('e_perp_max', 0.03, 0.0399999999995, 'mid'),
    ('e_perp_max', 0.03, 0.040000001, 'all'),
    ('e_perp_max', 0.03, 0.02, 'mid'),
    ('e_perp_max', 0.03, 0.0199999999995, 'all'),
    ('tv_duty', 4.0, float('nan'), 'all'),         # not finite: not comparable
    ('e_perp_max', 0.03, float('inf'), 'all'),
])
def test_mu_rule_bounds_use_the_s03_exact_convention(tmp_path, key, mid, low, dec):
    """C3-6: the mu-rule Y2 / Y3 bounds are compared as S03 compares (s03_doe.not_above_by: inclusive,
    exact on the decimal of each number as written in runs.csv, no tolerance of its own); a Y2 or Y3
    that is not finite does not satisfy the rule. The mod changes point 1 at ONE speed (v == 0.5):
    mu 0.5 and 0.6 at mid, mu 0.4 at low."""
    def mod(r):
        if r['point_id'] == 1 and r['v'] == 0.5:
            r[key] = low if r['mu'] == 0.4 else mid
    d = _s03_dir(tmp_path, _runs(mod))
    decision, rep = s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    assert decision == dec
    if dec == 'all':
        assert rep['points_failing'] == 1
        first = rep['first'][0]
        assert first['point_id'] == '1' and first['v'] == 0.5
        text = 'dY3 > 0.4 1/s' if key == 'tv_duty' else 'dY2 > 0.01 m'
        assert (text if math.isfinite(low) else f'{key} not finite') in first['why']
    # with the gate [0.2, 0.8] the changed speed 0.5 is not in the gate: 'mid' whatever the bound
    assert s4.mu_rule(str(d), 'PID', [0.2, 0.8], [0.4, 0.5, 0.6])[0] == 'mid'


def test_mu_rule_refuses_missing_or_duplicate_runs(tmp_path):
    """S4C-5: a design point missing at a gate speed, a duplicate run or a point not in design.csv
    stops the rule; it never concludes 'mid' on a partial S03 table."""
    runs = [r for r in _runs() if not (r['point_id'] == 129 and r['v'] == 0.8)]
    decision, report = s4.mu_rule(str(_s03_dir(tmp_path / 'a', runs)), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    assert decision == 'all' and report['points_failing'] == 1
    runs = _runs() + [dict(_runs()[0], status='ok')]
    with pytest.raises(SystemExit, match='duplicate'):
        s4.mu_rule(str(_s03_dir(tmp_path / 'b', runs)), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    runs = _runs() + [dict(r, point_id=999) for r in _runs() if r['point_id'] == 1]
    with pytest.raises(SystemExit, match='unknown screening row'):
        s4.mu_rule(str(_s03_dir(tmp_path / 'c', runs)), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])


def test_mu_rule_ignores_v8_axial_and_test_points(tmp_path):
    """S04 v6 section 9 item 4: axial rows (in sealed/runs.csv) and test rows are filtered out by
    box in both files; a failing axial run does not change the rule, and the 257 point_id are
    locked (a missing centre / outer / inner point stops)."""
    axial = [dict(controller='PID', point_id=p, box='axial', mu=mu, v=v, status='track_err', completed='false',
                  e_perp_max=0.5, tv_duty=50.0) for p in range(257, 271) for mu in (0.4, 0.5, 0.6) for v in s3.SPEEDS]
    dec, rep = s4.mu_rule(str(_s03_dir(tmp_path / 'a', _runs() + axial)), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    assert dec == 'mid' and rep['points_checked'] == 3 * 3
    d = _s03_dir(tmp_path / 'b', _runs())
    dz = d / 'sealed' / 'design.csv'
    rows = dz.read_text().splitlines()
    dz.write_text('\n'.join(r for r in rows if r != 'PID,200,inner') + '\n')
    assert s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])[0] == 'mid'


@pytest.mark.parametrize('branch', ['khong_chay_sang_loc', 'nhan'])
def test_v610_mu_no_mid_feasible_sets(tmp_path, branch):
    d = _s03_dir(tmp_path, _runs())
    path = d / 'sealed' / 'sangloc' / 'ket_qua.json'
    result = json.loads(path.read_text())
    result['PID']['nhanh'] = branch
    for name in s4.SCREEN_SETS:
        result['PID']['che_do']['giua']['tap'][name]['n_kha_thi'] = 0
        score = d / 'sealed' / 'sangloc' / f'score_{name}.csv'
        score.write_text(score.read_text().replace('true', 'false'))
    path.write_text(json.dumps(result))
    decision, report = s4.mu_rule(str(d), 'PID', s3.SPEEDS, [.4, .5, .6])
    assert decision == 'all' and report['gain_sets_checked'] == 0


def test_v610_domain_reads_locked_W(tmp_path):
    d = _s03_dir(tmp_path)
    for ctrl in s3.CONTROLLERS:
        dom = s4.read_domain(str(d), ctrl)
        for r in dom:
            n = r['name']
            assert (r['L'], r['H'], r['scale']) == (s4.gain_table.positive_lower(ctrl, n),
                                                    s4.gain_table.upper(ctrl, n), 'log')
        low, high = s4.ga_bounds(dom)
        assert s4.EDGE_LIMIT_TABLE in s4.edge_report(dom, high)['edge_limit']
        assert '0 và (0, a_i)' in s4.edge_report(dom, low)['edge_limit']


def test_mu_rule_only_gate_speeds(tmp_path):
    d = _s03_dir(tmp_path, _runs(lambda r: r.update(status='track_err') if r['v'] == 0.8 else None))
    assert s4.mu_rule(str(d), 'PID', [0.2, 0.5], [0.4, 0.5, 0.6])[0] == 'mid'
    assert s4.mu_rule(str(d), 'PID', [0.2, 0.5, 0.8], [0.4, 0.5, 0.6])[0] == 'all'


# ── seeds, summary (sections 3, 5) ───────────────────────────────────────────────────

def test_summary_union_and_infeasible_seeds():
    dom = [dict(name='a', L=1.0, H=2.0, scale='lin')]
    finals = {1: [P(0.020, 9.0, x=(1.1,), seed=1), P(0.05, 3.0, x=(1.2,), seed=1)],
              2: [P(0.022, 4.0, x=(1.3,), seed=2)],
              3: [P(0.01, 1.0, x=(1.4,), seed=3, feasible=False)]}
    rows, stats = s4.summarise('PID', dom, finals)
    per = [r for r in rows if r['kind'] == 'per_seed']
    assert [r['feasible'] for r in per] == [True, True, False]
    send = rows[-1]
    # per seed: seed 1 picks (0.020, 9.0) (0.05 is out of tolerance); union: (0.022, 4.0) of seed 2
    assert per[0]['f1'] == 0.020 and send['kind'] == 'send_to_HIL' and send['f1'] == 0.022 and send['ga_seed'] == 2
    assert send['a'] == repr(1.3) and float(send['a_f32']) == float(np.float32(1.3))
    assert stats['n_feasible_seeds'] == 2 and stats['per_seed_selected']['f1']['median'] == pytest.approx(0.021)


@pytest.mark.parametrize('order', [0, 1, 2])
def test_summary_union_is_not_two_level(order):
    """S4C-15: seed 1 has A (0.020, 3) and B (0.029, 1) -> picks B; seed 2 has C (0.015, 4). On the
    union of the sets f1* = 0.015, keep f1 <= 0.025: A wins (f2 3). Choosing among the per-seed picks
    (B, C) would give C. Point order inside a seed must not matter."""
    dom = [dict(name='a', L=1.0, H=2.0, scale='lin')]
    s1 = [P(0.020, 3.0, x=(1.1,), seed=1), P(0.029, 1.0, x=(1.2,), seed=1)]
    if order:
        s1 = s1[::-1]
    finals = {1: s1, 2: [P(0.015, 4.0, x=(1.3,), seed=2)]}
    if order == 2:
        finals = {2: finals[2], 1: finals[1]}
    rows, _ = s4.summarise('PID', dom, finals)
    per = {r['ga_seed']: r for r in rows if r['kind'] == 'per_seed'}
    assert per[1]['f1'] == 0.029 and per[2]['f1'] == 0.015
    send = rows[-1]
    assert (send['f1'], send['f2'], send['ga_seed']) == (0.020, 3.0, 1)


def test_summary_stops_when_more_than_half_infeasible():
    dom = [dict(name='a', L=1.0, H=2.0, scale='lin')]
    finals = {s: [P(0.02, 4.0, seed=s, feasible=s <= 2)] for s in range(1, 6)}
    rows, stats = s4.summarise('PID', dom, finals)
    assert rows[-1]['feasible'] is False and 'tell Liam' in rows[-1]['note'] and stats['n_feasible_seeds'] == 2
    finals = {s: [P(0.02, 4.0, seed=s, feasible=s <= 3)] for s in range(1, 6)}
    assert s4.summarise('PID', dom, finals)[0][-1]['feasible'] is True


def test_seed_error_rate_counts_first_attempts_only():
    ev = [dict(controller='PID', ga_seed=1, attempt=a, completed=c, status=st)
          for a, c, st in [(1, 'true', 'ok')] * 9 + [(1, '', 'run_error'), (2, 'true', 'ok'), (1, 'inconclusive', 'track_err')]]
    r = s4.seed_error_rates(ev, 'PID')[1]
    assert r['n'] == 11 and r['rate'] == pytest.approx(2 / 11) and r['over_10pct']


def test_meta_value():
    t = 'trial: true     # x\nmu_levels: [0.5]\nstatus: "ran to the end"\n'
    assert s4.meta_value(t, 'trial') is True and s4.meta_value(t, 'mu_levels') == [0.5]
    assert s4.meta_value(t, 'status') == 'ran to the end'


# ── guards (sections 4.2, 4.3, L56) ──────────────────────────────────────────────────

@pytest.mark.parametrize('extra, msg', [
    ([], 'main S03 run'),                                          # trial S03 without --tool-check
])
def test_guard_needs_main_s03(tmp_path, monkeypatch, extra, msg):
    d = _s03_dir(tmp_path, trial=True, mu=(0.5,))
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--controller', 'PID', '--s03', str(d),
                                      '--out', str(tmp_path / 'o')] + extra)
    with pytest.raises(SystemExit, match=msg):
        s4.main()


def test_guard_l56_and_preconditions_and_budget(tmp_path, monkeypatch):
    d = _s03_dir(tmp_path, _runs())
    base = ['s04_ga.py', '--phase', 'trial', '--controller', 'PID', '--s03', str(d), '--out', str(tmp_path / 'o')]
    monkeypatch.setattr(sys, 'argv', base)
    with pytest.raises(SystemExit, match='L56'):
        s4.main()
    monkeypatch.setattr(sys, 'argv', base + ['--pop', '6'])
    with pytest.raises(SystemExit, match='budget is locked'):
        s4.main()
    monkeypatch.setattr(sys, 'argv', base + ['--seeds', '1', '2'])
    with pytest.raises(SystemExit, match='seeds 1-5'):
        s4.main()
    monkeypatch.setattr(sys, 'argv', base + ['--s03-unsealed', '--gate-speeds', '0.2'])       # S4C-3
    with pytest.raises(SystemExit, match='gate speeds are those of the S03 run'):
        s4.main()
    monkeypatch.setattr(sys, 'argv', base + ['--tool-check', '--seeds', '1', '1'])            # S4C-13
    with pytest.raises(SystemExit, match='repeated seed'):
        s4.main()
    if os.path.isfile(_DLL):
        for bad in ('', None, False, 0, [], {}):                                             # S4C-4
            pre = tmp_path / 'pre.json'
            pre.write_text(json.dumps(dict(s03_run_and_locked='x', final_test_set_locked=bad,
                                           ctrl_imu_checked_on_board='y', x3_compared='z')))
            monkeypatch.setattr(sys, 'argv', base + ['--s03-unsealed', '--dll', _DLL, '--preconditions', str(pre)])
            with pytest.raises(SystemExit, match='final_test_set_locked'):
                s4.main()


def _lock(out, d, tool_check_common, tool_check_ctrl=None, fp=None, pre=None, budget=None):
    pop, base, mx = budget or (s4.POP, s4.GEN_BASE, s4.GEN_MAX)
    L = dict(tool_check=tool_check_common if tool_check_ctrl is None else tool_check_ctrl,
             domain=s4.read_domain(str(d), 'PID'), s03_run=os.path.abspath(str(d)), speeds=list(s3.SPEEDS),
             eval_mu=[0.5], pop=pop, n_gen=base, gen_rule=dict(base=base, max=mx), seeds=list(s4.SEEDS),
             preconditions=pre if pre is not None else {k: 'x' for k in s4.PRECONDITIONS}, hv_ref=[s4.D, 50.0],
             stop=None)
    out.mkdir(parents=True, exist_ok=True)
    unsealed = not tool_check_common
    lock = dict(controllers=dict(PID=L), common=dict(tool_check=tool_check_common, s03_run=os.path.abspath(str(d)),
                                                    fingerprint=fp or s4.fingerprint(_DLL, str(d), unsealed=unsealed),
                                                    s03_mu_levels=[0.4, 0.5, 0.6], unsealed=unsealed),
                s03_mu_levels=[0.4, 0.5, 0.6])
    (out / 'lock.yaml').write_text(json.dumps(lock))


@needs_dll
def test_guard_one_mode_and_one_source_per_folder(tmp_path, monkeypatch):
    """S4C-1: the trial and main guards refuse a lock.yaml (written by hand here) whose mode, budget,
    preconditions or fingerprint do not fit the run. The fingerprint against real changed files,
    through a real trial and the post phase: test_lock_from_a_real_trial_catches_changed_sources."""
    d = _s03_dir(tmp_path, _runs())
    out = tmp_path / 'o'
    pre = tmp_path / 'pre.json'
    pre.write_text(json.dumps({k: 'checked in x' for k in s4.PRECONDITIONS}))
    main_trial = ['s04_ga.py', '--phase', 'trial', '--controller', 'ADRC', '--s03', str(d), '--s03-unsealed',
                  '--preconditions', str(pre), '--dll', _DLL, '--out', str(out)]
    _lock(out, d, True)                                    # PID trial was a tool check
    monkeypatch.setattr(sys, 'argv', main_trial)
    with pytest.raises(SystemExit, match='never share a folder'):
        s4.main()
    main_pid = ['s04_ga.py', '--phase', 'main', '--controller', 'PID', '--s03', str(d), '--s03-unsealed',
                '--dll', _DLL, '--out', str(out)]
    _lock(out, d, False, tool_check_ctrl=True)             # common flag forged to false, PID locked as a tool check
    monkeypatch.setattr(sys, 'argv', main_pid)
    with pytest.raises(SystemExit, match='differ in --tool-check'):
        s4.main()
    _lock(out, d, False, budget=(6, 3, 5))                 # main flag but a small budget in the lock
    with pytest.raises(SystemExit, match='not a main-run lock'):
        s4.main()
    _lock(out, d, False, pre={})                           # main flag but no preconditions
    with pytest.raises(SystemExit, match='not a main-run lock'):
        s4.main()
    fp = s4.fingerprint(_DLL, str(d), unsealed=True)
    _lock(out, d, False, fp=dict(fp, dll_sha256='0' * 64))
    with pytest.raises(SystemExit, match='dll_sha256'):
        s4.main()
    _lock(out, d, False, fp=dict(fp, s03_files=dict(fp['s03_files'], **{'levels.csv': 'x'})))
    with pytest.raises(SystemExit, match='s03_files'):
        s4.main()


@needs_dll
def test_main_stops_when_the_domain_source_differs(tmp_path, monkeypatch):
    """S04 v6.7 9.6: nguon_mien and ly_do are locked at the trial and copied into meta.yaml; a main
    run whose lock records another domain source than the sealed levels stops (S04 7)."""
    d = _s03_dir(tmp_path, _runs())
    out = tmp_path / 'o'
    _lock(out, d, False)
    lock = json.loads((out / 'lock.yaml').read_text(encoding='utf-8'))
    lock['controllers']['PID'].update(nguon_mien='du_phong', ly_do='')   # sealed file says sang_loc
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'main', '--controller', 'PID', '--s03', str(d),
                                    '--s03-unsealed', '--dll', _DLL, '--out', str(out)])
    with pytest.raises(SystemExit, match='source'):
        s4.main()


def _levels_near_defaults():
    fw = fwsim.FirmwareSim(_DLL)                  # a domain around the firmware defaults: both controllers feasible
    return {c: {n: ((v * 0.8, v * 1.25) if v > 0 else (0.0, 0.1)) for n, v in s3.defaults(fw, c).items()}
            for c in s3.CONTROLLERS}


@needs_dll
def test_lock_from_a_real_trial_catches_changed_sources(tmp_path, monkeypatch):
    """S4C-2, S4C-16: the lock is written by a real trial; one changed byte in a real S03 file
    (levels.csv) stops main, and with the file restored main runs; one changed byte in
    sealed/design.csv stops post, and with it restored post runs; a trial whose S03 meta.yaml
    records another DLL
    SHA-256 stops (the S03 record is changed here, not the DLL file). The other S03 source checks
    of the first trial: test_first_trial_refuses_a_source_s03_did_not_use."""
    # The B4 rule has its own traced tests. Keep this real-DLL integration run to levels 0 and 1.
    monkeypatch.setattr(s4, 'budget_sufficient', lambda *args: True)
    bounds = _levels_near_defaults()
    for ctrl, axes in bounds.items():
        for source, i in [(s4.gain_table.POSITIVE_LO, 0), (s4.gain_table.HI, 1)]:
            monkeypatch.setitem(source, ctrl, tuple(axes[n][i] for n in s3.FACTORS[ctrl]))
    d = _s03_dir(tmp_path, trial=True, mu=(0.5,), levels=bounds, gate=(0.2,))
    out = tmp_path / 'run'
    common = ['--tool-check', '--controller', 'PID', '--s03', str(d), '--pop', '4', '--gen-base', '1',
              '--gen-max', '1', '--dll', _DLL, '--out', str(out)]
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--t-ga-hours', '2', '--t-s3-hours', '1'] + common)
    assert s4.main() in (0, 2)
    lv = d / 'levels.csv'
    orig = lv.read_bytes()
    lv.write_bytes(orig + b'\n')                                       # same content, other bytes
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'main', '--seeds', '1'] + common)
    with pytest.raises(SystemExit, match='s03_files'):
        s4.main()
    lv.write_bytes(orig)
    s4.main()                                                          # unchanged sources: main runs
    dz = d / 'sealed' / 'design.csv'
    dorig = dz.read_bytes()
    dz.write_bytes(dorig + b'\n')
    with pytest.raises(SystemExit, match='s03_files'):
        s4.post(s4_args(out))
    dz.write_bytes(dorig)
    assert s4.post(s4_args(out)) == 0                                  # unchanged sources: post runs
    meta = d / 'meta.yaml'
    meta.write_text(meta.read_text(encoding='utf-8').replace(s3.sha256_file(_DLL), '0' * 64), encoding='utf-8')
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--tool-check', '--controller', 'ADRC',
                                      '--s03', str(d), '--pop', '4', '--gen-base', '1', '--gen-max', '1',
                                      '--dll', _DLL, '--out', str(tmp_path / 'run2')])
    with pytest.raises(SystemExit, match='not the DLL of the S03 run'):
        s4.main()


def _other_blob(b):
    return ('0' if b[0] != '0' else '1') + b[1:]


@needs_dll
@pytest.mark.parametrize('kw, msg', [
    (dict(plant_src='plant'), 'not the S03 plant.src'),                       # params.py changed after S03
    (dict(o1c='D'), 'not the S03 o1'),                                         # an O1 constant changed after S03
    (dict(imu='rate'), 'not the S03 imu'),                                     # s03_doe.IMU changed after S03
    (dict(script='dirty'), 'no clean script commit'),
    (dict(script='unknown'), 'cannot be read in this repository'),             # git cannot read the commit
])
def test_first_trial_refuses_a_source_s03_did_not_use(tmp_path, monkeypatch, kw, msg):
    """S4C-2 (Codex rounds 3, 4): the first trial checks the S03 meta.yaml, so it cannot lock a
    plant, O1 constants or IMU configuration that the S03 run did not use, nor run when the S03 commit
    is not clean or not readable; these stop a --tool-check too, before any lock is written."""
    src = dict(fwsim.PLANT_SRC)
    arg = dict(plant_src=dict(src, params_py=_other_blob(src['params_py'])) if 'plant_src' in kw else None,
               o1c=dict(s4.o1_constants(), D=0.2) if 'o1c' in kw else None,
               imu=dict(s3.IMU, rate_hz=10.0) if 'imu' in kw else None,
               script={'dirty': dict(commit=S03_TEST_TREE, dirty=True), 'unknown': dict(commit='0' * 40, dirty=False)}
               .get(kw.get('script')))
    d = _s03_dir(tmp_path, trial=True, mu=(0.5,), **arg)
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--tool-check', '--controller', 'PID',
                                      '--s03', str(d), '--pop', '4', '--gen-base', '1', '--gen-max', '1',
                                      '--dll', _DLL, '--out', str(tmp_path / 'run')])
    with pytest.raises(SystemExit, match=msg):
        s4.main()
    assert not (tmp_path / 'run' / 'lock.yaml').exists()


@needs_dll
@pytest.mark.parametrize('path', s4.SIM_SOURCES)
def test_each_sim_source_is_compared(tmp_path, monkeypatch, capsys, path):
    """S4C-R5-1: a blob at the S03 commit that differs for this one module (and no other) is
    reported as exactly that module; a main start stops, a --tool-check warns and returns it."""
    meta = (_s03_dir(tmp_path, trial=True, mu=(0.5,)) / 'meta.yaml').read_text(encoding='utf-8')
    fp = s4.fingerprint(_DLL, str(tmp_path / 's03'))
    real = s4.blob_at
    monkeypatch.setattr(s4, 'blob_at', lambda c, p: _other_blob(real(c, p)) if p == path else real(c, p))
    assert [n for n, _, _ in s4.source_diff(S03_TEST_TREE)] == [path]
    with pytest.raises(SystemExit, match=f'not the sources of the S03 script commit: {path} '):
        s4.check_s03_source(meta, fp, _DLL)
    assert [g['path'] for g in s4.check_s03_source(meta, fp, _DLL, tool_check=True)] == [path]
    assert f'WARNING (--tool-check): not the sources of the S03 script commit: {path} ' in capsys.readouterr().out


S03_COMMIT_OLD_FWSIM = '49bbb50'   # feat/s03-doe, pushed: fwsim/fwsim.py there is older than on feat/s04-ga


@needs_dll
def test_sources_compared_by_class_with_the_s03_commit(tmp_path, monkeypatch, capsys):
    """S4C-2 (Codex round 4): every module of SIM_SOURCES (all S04 imports for simulation and
    scoring) is compared, through git, with its recorded S03 blob. At the fixture's
    tree nothing differs; at the fixed older commit S03_COMMIT_OLD_FWSIM fwsim/fwsim.py differs
    (real git history, no mock): a main trial stops before any lock, a --tool-check only warns and
    returns the difference. A source that differs only through a mocked blob is caught too, and an
    S03 meta.yaml without the plant line is refused."""
    assert set(s4.SIM_SOURCES) == set(s4.SOURCES) | {s4.S03_SCREEN_SCRIPT}   # v6.7 9.6: this script + the
    assert s4.source_diff(S03_TEST_TREE) == []                             # screening script compared too
    old = s4.source_diff(S03_COMMIT_OLD_FWSIM)
    assert 'fwsim/fwsim.py' in [n for n, _, _ in old] and all(now != then for _, now, then in old)
    d = _s03_dir(tmp_path, _runs(), script=dict(commit=S03_COMMIT_OLD_FWSIM, dirty=False))
    pre = tmp_path / 'pre.json'
    pre.write_text(json.dumps({k: 'checked in x' for k in s4.PRECONDITIONS}))
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--controller', 'PID', '--s03', str(d),
                                      '--s03-unsealed', '--preconditions', str(pre), '--dll', _DLL,
                                      '--out', str(tmp_path / 'run')])
    with pytest.raises(SystemExit, match='not the sources of the S03 script commit: .*fwsim/fwsim.py'):
        s4.main()
    assert not (tmp_path / 'run' / 'lock.yaml').exists()
    meta = (d / 'meta.yaml').read_text(encoding='utf-8')
    fp = s4.fingerprint(_DLL, str(d))
    got = s4.check_s03_source(meta, fp, _DLL, tool_check=True)
    assert 'fwsim/fwsim.py' in [g['path'] for g in got] and 'WARNING (--tool-check)' in capsys.readouterr().out
    head_meta = (_s03_dir(tmp_path / 'h', trial=True, mu=(0.5,)) / 'meta.yaml').read_text(encoding='utf-8')
    assert s4.check_s03_source(head_meta, fp, _DLL) == []
    real = s4.blob_at
    monkeypatch.setattr(s4, 'blob_at', lambda c, p: _other_blob(real(c, p)) if p == 'rpi5/imu_model.py' else real(c, p))
    with pytest.raises(SystemExit, match='rpi5/imu_model.py'):
        s4.check_s03_source(head_meta, fp, _DLL)
    monkeypatch.setattr(s4, 'blob_at', real)
    no_plant = '\n'.join(l for l in head_meta.splitlines() if not l.startswith('plant:'))
    with pytest.raises(SystemExit, match="no 'plant' line"):
        s4.check_s03_source(no_plant, fp, _DLL)


# ── GA loop: generation rule, re-evaluation, run_error (sections 3, 4.3) ─────────────

class FakeEv:
    """Deterministic candidate scores from the gains, no fwsim."""
    ctrl = 'PID'

    def __init__(self):
        self.calls = []

    def candidate(self, g, ga_seed, gen, cand):
        v = list(g.values())
        self.calls.append((gen, cand))
        f1 = 0.01 + 0.05 * abs(v[0] - 1.5)
        f2 = 1.0 + abs(v[1] - 2.0) + 0.1 * v[0]
        return dict(f1=f1, f2=f2, g1=0.0, g2=(f1 - s4.D) / s4.D, g3=-0.5, g4=-0.5, g5=-0.5, status='ok', n_runs=1,
                    n_false=0, n_inconclusive=0,
                    n_track_err=0, n_run_error=0)


DOM2 = [dict(name='a', L=1.0, H=2.0, scale='lin'), dict(name='b', L=1.0, H=3.0, scale='lin')]


# TODO(C2-b part 2): compare per-run and aggregate digests with real DLL workers at jobs 1 and N.
def test_c2b_generation_collects_reversed_results_by_run_id(monkeypatch):
    batches, retries = [], []
    speeds, mus = [.8, .2], [.6, .4]  # preserve the declared order of both axes
    failed_gains = None

    def gate(fw, path, ctrl, g, v, mu):
        nonlocal failed_gains
        if failed_gains is None:
            failed_gains = g.copy()
        if g == failed_gains and (mu, v) == (.6, .8):
            return R(status='run_error'), None
        return R(e=g['omega_c_xy'] / 4000, tv=g['k_psi'] * v + mu), {'t': [*g.values(), mu, v]}

    def diagnose(dll, runs, work):
        retries.extend(runs)
        return [dict(row=R(), digest=None)]

    @contextmanager
    def pool(jobs, initializer, initargs):
        assert jobs == 3 and initializer is s03_jobs.init_sim and initargs == ('x.dll',)
        monkeypatch.setattr(s03_jobs, 'firmware', object(), raising=False)
        monkeypatch.setattr(s03_jobs, 'path', object(), raising=False)

        def dispatch(worker, tasks):
            tasks = list(tasks)
            batches.append([key for key, g in tasks])
            return [worker(task) for task in reversed(tasks)]

        yield dispatch

    monkeypatch.setattr(s4, 'safe_run_gate', gate)
    monkeypatch.setattr(s3, 'run_in_new_process', diagnose)
    monkeypatch.setattr(s03_jobs, 'pool', pool)

    def run(jobs):
        ev = s4.Evaluator(None, 'x.dll', 'ADRC', speeds, mus, 'w')
        ev.jobs = jobs
        history, hv = [], []
        final = s4.run_seed(ev, DOM_ADRC7, 3, 12, 2, (s4.D, 50.), history, hv, log=lambda *_: None)
        return final, history, hv, ev.evals

    serial = run(1)
    assert retries == [('ADRC', failed_gains, .8, .6)] and not batches
    retries.clear()
    assert run(3) == serial
    assert retries == [('ADRC', failed_gains, .8, .6)]
    _, history, _, evals = serial
    assert {r['status'] for r in history} == {'ok', 'run_error', 'ngoai_bang'}
    assert len(batches) == 2
    for gen, keys in enumerate(batches, 1):
        wanted = [(r['controller'], 3, gen, r['cand_id'], mu, v, 1)
                  for r in history if r['gen'] == gen and r['status'] != 'ngoai_bang'
                  for mu in mus for v in speeds]
        assert len({key[3] for key in wanted}) > 1
        assert sorted(keys) == sorted(wanted)
        assert [tuple(e[k] for k in ('controller', 'ga_seed', 'gen', 'cand_id', 'mu', 'v', 'attempt'))
                for e in evals if e['gen'] == gen and e['attempt'] == 1] == wanted
    retry_index, = [i for i, e in enumerate(evals) if e['attempt'] == 2]
    first, retry = evals[retry_index - 1:retry_index + 1]
    assert (first['status'], retry['status']) == ('run_error', 'ok')
    assert all(first[k] == retry[k] for k in ('controller', 'ga_seed', 'gen', 'cand_id', 'mu', 'v'))


@pytest.mark.parametrize('jobs', [1, 3])
def test_c2b_generation_checks_last_candidate_before_any_run(monkeypatch, jobs):
    ev = s4.Evaluator(None, 'x.dll', 'PID', [.2], [.5], 'w')
    ev.jobs = jobs
    gains = iter([G_PID, G_PID, dict(G_PID, kp_wz=7.26)])
    monkeypatch.setattr(s4, 'decode', lambda dom, x: next(gains))
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *args: pytest.fail('simulated before checking all gains'))

    @contextmanager
    def pool(*args):
        yield lambda *args: pytest.fail('dispatched before checking all gains')

    monkeypatch.setattr(s03_jobs, 'pool', pool)
    with pytest.raises(s3.S03Stop, match=r'cand 2.*outside the range table'):
        s4.run_seed(ev, DOM_PID7, 1, 3, 1, (s4.D, 50.), [], [])
    assert not ev.evals


def test_c2b_cli_rejects_nonpositive_jobs(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--out', 'w', '--jobs', '0'])
    with pytest.raises(SystemExit):
        s4.main()
    assert '--jobs must be >= 1' in capsys.readouterr().err


@pytest.mark.parametrize('first, expected', [
    (R(status='run_error', completed=''), [(1, 'run_error'), (2, 'ok')]),
    (R(tv=None), [(1, 'ok')]),
], ids=['run_error', 'missing_tv_duty'])
def test_c2b_diagnosis_precedes_later_clamp_stop(monkeypatch, first, expected):
    def gate(fw, path, ctrl, g, v, mu):
        return (first if v == .2 else dict(R(), kep_note='kep_lech')), None

    def diagnose(dll, runs, work):
        assert runs == [('PID', G_PID, .2, .5)]
        return [dict(row=R(), digest=None)]

    monkeypatch.setattr(s4, 'safe_run_gate', gate)
    monkeypatch.setattr(s3, 'run_in_new_process', diagnose)
    monkeypatch.setattr(s03_jobs, 'firmware', None, raising=False)
    monkeypatch.setattr(s03_jobs, 'path', None, raising=False)
    ev = s4.Evaluator(None, 'x.dll', 'PID', [.2, .5], [.5], 'w')
    with pytest.raises(s4.ClampStop, match='kep_lech'):
        ev.generation([G_PID], 1, 1, lambda worker, tasks: map(worker, reversed(list(tasks))))
    assert [(e['v'], e['attempt'], e['status']) for e in ev.evals] == [(.2, a, s) for a, s in expected]


@pytest.mark.parametrize('hv, spread, f1, f2, enough', [
    (99, .01, .03, 8., True), (98.99, .01, .03, 8., False),
    (100, .01001, .03, 8., False), (100, 0, .019, 10., False),
    (100, 0, .03, 7.99, False),
    # S04 v6.10 4.3 item 3 is two-sided (R2 tolerance of 12.5): a much better level-k pick is NOT within tolerance
    # (|df1| = 0.02 > 0.01 m, |df2| = 5 > 0.2 * 10); a worse pick inside both tolerances is
    (100, 0, .05, 5., False), (100, 0, .035, 11.9, True)])
def test_v610_budget_conditions(hv, spread, f1, f2, enough):
    pick = dict(ga_seed=1, f1=f1, f2=f2, feasible=True)
    selections = [dict(pick, f1=0.), dict(pick, ga_seed=2, f1=spread), pick]
    trace = [dict(ga_seed=i, gen=g, hv=h) for i in (1, 2) for g, h in [(30, hv), (40, 100)]]
    assert s4.budget_sufficient(selections, trace, 40, dict(pick, f1=.03, f2=10)) == enough


@pytest.mark.parametrize('initial, quarter, last, enough', [
    (99., 101., 100., True), (98., 101., 100., False),
    (99., 101.01, 100., False), (0., 0., 0., False)])
def test_v77_budget_early_hv_per_seed(initial, quarter, last, enough):
    picks = [dict(ga_seed=i, feasible=True, f1=.03, f2=2.) for i in (1, 2, 3)]
    trace = [dict(ga_seed=seed, gen=g, hv=h) for seed, pairs in enumerate((
        [(0, initial), (1, last)], [(3, 0), (4, quarter), (5, 0), (6, last)],
        [(15, last), (20, last)]), start=1) for g, h in pairs]
    assert s4.budget_sufficient([*picks, picks[0]], trace, 20, picks[0]) == enough


def test_v77_run_seed_no_offspring_uses_initial_population(monkeypatch):
    from pymoo.core.mating import Mating
    from pymoo.core.population import Population
    monkeypatch.setattr(Mating, 'do', lambda *args, **kwargs: Population.empty())
    ev, history, hv = FakeEv(), [], []
    ref = (s4.D, s4.HV_REF_F2)
    final, generations, _ = s4.run_seed(ev, DOM2, 1, 4, 20, ref, history, hv)
    assert generations == 1 and len(history) == len(ev.calls) == 4
    expected, _ = s4.hypervolume([p for p in final if p['feasible']], ref)
    assert expected > 0 and [(r['gen'], r['hv']) for r in hv] == [(0, expected), (1, expected)]


@pytest.mark.parametrize('f1, f2, old_f2, enough', [
    (.02, 8., 10., True), (.04, 12., 10., True), (.0199, 10., 10., False),
    (.0401, 10., 10., False), (.03, 7.99, 10., False), (.03, 12.01, 10., False),
    (.03, 0., 0., True), (.03, .00001, 0., False)])
def test_v77_budget_r2_two_sided_and_zero(f1, f2, old_f2, enough):
    row = dict(ga_seed=1, feasible=True, f1=f1, f2=f2)
    trace = [dict(ga_seed=1, gen=g, hv=10.) for g in (3, 4)]
    assert s4.budget_sufficient([row, row], trace, 4, dict(row, f1=.03, f2=old_f2)) == enough


def test_v77_budget_majority_infeasible():
    points = {i: [P(.03, 1., x=(1.5, 2.), seed=i, feasible=i <= 2)] for i in s4.SEEDS}
    picks, _ = s4.summarise('PID', DOM2, points)
    assert not picks[-1]['feasible']
    assert not s4.budget_sufficient(picks, [], 4, picks[0])


def test_fixed_trial_budget_is_repeatable(monkeypatch):
    """A rising HV leaves the trial at its planned generation count."""
    n = iter(range(1, 100))
    monkeypatch.setattr(s4, 'hypervolume', lambda feas, ref: (float(next(n)), 0))
    ev1, ev2 = FakeEv(), FakeEv()
    h1, h2 = [], []
    f1, g1, e1 = s4.run_seed(ev1, DOM2, 3, 6, 5, (s4.D, 1e9), h1, [], log=lambda *_: None)
    f2, g2, _ = s4.run_seed(ev2, DOM2, 3, 6, 5, (s4.D, 1e9), h2, [], log=lambda *_: None)
    assert not e1 and g1 == g2 == 5
    assert [r['x_a'] for r in h1] == [r['x_a'] for r in h2] and ev1.calls == ev2.calls
    assert [p['xga'] for p in f1] == [p['xga'] for p in f2]
    # every final point carries its own evaluation id, and that evaluation holds the point's F, G
    hist = {(r['gen'], r['cand_id']): r for r in h1}
    for p in f1:
        assert p['gen'] != '' and 'does not match' not in p['id_note'] and 'no eval_id' not in p['id_note']
        h = hist[(p['gen'], p['cand_id'])]
        assert (h['f1'], h['f2']) == (p['f1'], p['f2'])


def test_points_of_uses_the_eval_id_on_the_individual():
    """S4C-6: a vector evaluated twice with the SAME F, G (for example two run_error penalties) maps
    to the evaluation id the Individual carries, not to the first evaluation of the vector."""
    from pymoo.core.individual import Individual
    X, F, G = np.array([1.2, 2.0]), np.array([1e6, 1e6]), np.array([3.0, 1e6])
    ind = Individual(X=X, F=F, G=G)
    ind.set('eval_id', (3, 2))
    seen = {X.tobytes(): [(1, 4, (1e6, 1e6, 3.0, 1e6)), (3, 2, (1e6, 1e6, 3.0, 1e6))]}
    p = s4.points_of([ind], DOM2, 1, seen)[0]
    assert (p['gen'], p['cand_id']) == (3, 2) and 'more than once' in p['id_note']
    bad = Individual(X=X, F=np.array([0.5, 0.5]), G=G)
    bad.set('eval_id', (3, 2))
    assert 'does not match' in s4.points_of([bad], DOM2, 1, seen)[0]['id_note']
    assert 'no eval_id' in s4.points_of([Individual(X=X, F=F, G=G)], DOM2, 1, seen)[0]['id_note']


def test_pareto_rows_feasible_and_infeasible_and_empty(tmp_path):
    """S4C-R-2: pareto.csv holds the non-dominated feasible points and, separately, the non-dominated
    infeasible ones; an empty set still gives a file with the header, and the merged file exists."""
    pts = [P(0.02, 5.0, x=(1.1,)), P(0.03, 6.0, x=(1.2,)), P(0.01, 1.0, x=(1.3,), feasible=False),
           P(0.02, 2.0, x=(1.4,), feasible=False)]
    rows = s4.pareto_rows('PID', {1: pts})
    assert [(r['feasible'], r['f1']) for r in rows] == [(True, 0.02), (False, 0.01)]
    flags = [(r['feasible'], r['nondominated_feasible'], r['nondominated_in_group']) for r in rows]
    assert flags == [(True, True, True), (False, False, True)]                      # S4C-R3-1: both flags
    full = s4.population_rows('PID', {1: pts})                                      # dominated points too
    assert [(r['f1'], r['nondominated_feasible'], r['nondominated_in_group']) for r in full] == [
        (0.02, True, True), (0.03, False, False), (0.01, False, True), (0.02, False, False)]
    s4.write_rows(str(tmp_path / 'pareto_PID.csv'), s4.pareto_rows('PID', {1: []}), s4.POP_COLS)
    s4.merge_controllers(str(tmp_path))
    with open(tmp_path / 'pareto.csv', newline='') as f:
        r = list(csv.reader(f))
    assert r == [s4.POP_COLS]


def test_root_meta_keeps_code_notes(tmp_path):
    """S4C-R-1: notes of CODE in code_notes.json survive every rewrite of meta.yaml."""
    yaml = pytest.importorskip('yaml')
    (tmp_path / 'code_notes.json').write_text(json.dumps({'PID seed 3': 'rate 12 %: lane reversal, no tool error'}))
    for _ in range(2):
        s4.write_root_meta(str(tmp_path), _DLL, dict(controllers={}, common=dict(tool_check=True)))
    m = yaml.safe_load(open(tmp_path / 'meta.yaml', encoding='utf-8'))
    assert m['code_notes'] == {'PID seed 3': 'rate 12 %: lane reversal, no tool error'}
    assert set(m['pymoo_files']) == set(s4.PYMOO_FILES)                  # S4C-18
    assert m['spec'] == s4.SPEC and m['spec'].startswith('S04 v6.10 ')    # S83-2


def test_default_gains_must_give_a_valid_reference(monkeypatch):
    """S4C-7: no HV reference from a run_error penalty or a non-positive f2."""
    rows = iter([(dict(status='run_error', completed='', error='x'), None)])
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: next(rows))
    monkeypatch.setattr(s3, 'run_in_new_process', lambda dll, jobs, work: [dict(row=dict(status='ok'), digest=None)])
    monkeypatch.setattr(s3, 'defaults', lambda fw, c: dict(G_PID))   # v6.8 2: candidate() checks the gain set
    assert s4.default_f2(None, 'x.dll', 'PID', [0.2], 0.5, 'w')[3] is False
    for tv in (0.0, -3.0, float('nan'), float('inf')):                 # f2 not finite or not > 0
        rows = iter([(R(tv=tv), None)])
        assert s4.default_f2(None, 'x.dll', 'PID', [0.2], 0.5, 'w')[3] is False, tv
    rows = iter([(R(tv=3.0), None)])
    assert s4.default_f2(None, 'x.dll', 'PID', [0.2], 0.5, 'w')[3] is True


def test_check_eval_keys_refuses_duplicates():
    """S4C-13."""
    e = dict(controller='PID', ga_seed=1, gen=1, cand_id=0, v=0.2, mu=0.5, attempt=1)
    s4.check_eval_keys([e, dict(e, attempt=2)])
    with pytest.raises(SystemExit, match='not unique'):
        s4.check_eval_keys([e, dict(e)])


def test_run_error_retry_ok_keeps_the_first_attempt_penalty(monkeypatch):
    """S04 3 (B8b-20): a run_error is run once more in a new process for diagnosis; even when that
    attempt succeeds, the candidate keeps the penalty of the first attempt."""
    ok = dict(status='ok', completed='true', e_perp_max=0.02, tv_duty=4.0)
    calls = iter([(ok, None), (dict(status='run_error', completed='', error='x'), None)])
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: next(calls))
    monkeypatch.setattr(s3, 'run_in_new_process', lambda dll, jobs, work: [dict(row=ok, digest=None)])
    ev = s4.Evaluator(None, 'x.dll', 'PID', [0.2, 0.5], [0.5], 'w')
    s = ev.candidate(G_PID, 1, 1, 0)
    assert (s['status'], s['f1'], s['g1']) == ('run_error', s4.PENALTY, 2.0)
    assert [(e['v'], e['attempt'], e['status']) for e in ev.evals] == [(0.2, 1, 'ok'), (0.5, 1, 'run_error'),
                                                                       (0.5, 2, 'ok')]


def test_three_mu_findings_flag_track_err_even_when_completed():
    """S4C-9 (v6.7 9.7: the pass comes from the gate state columns, not the maximum)."""
    dat = dict(g1_state='dat', g2_state='dat', g3_state='dat', g4_state='dat', g5_state='dat')
    rows = [dict(controller='PID', v=0.2, mu=0.4, status='track_err', completed='true', e_perp_max=0.03, **dat),
            dict(controller='PID', v=0.5, mu=0.4, status='ok', completed='true', e_perp_max=0.03, **dat),
            dict(controller='PID', v=0.8, mu=0.6, status='ok', completed='true', e_perp_max=0.2,
                 **dict(dat, g2_state='khong_dat'))]
    f = s4.three_mu_findings(rows, 'PID')
    assert len(f) == 2 and 'track_err' in f[0] and 'v=0.8' in f[1] and 'G2 khong_dat' in f[1]


def test_plant_dump_keeps_nested_values():
    """S4C-8: every attribute, nested objects included."""
    p = fwsim.plant_params(__import__('argparse').Namespace(ground='traction', mu=0.5))
    d = s4.plant_dump(p)
    assert set(d) == set(vars(p))
    assert isinstance(d['slip'], dict) and d['slip']                      # a nested object, not dropped
    json.dumps(d)


# ── end to end, tiny budget (needs the DLL) ──────────────────────────────────────────

@needs_dll
def test_c2b_real_trial_digests_and_machine_across_jobs(tmp_path, monkeypatch):
    speeds = (0.2, 0.5)
    s03 = _s03_dir(tmp_path, trial=True, mu=(0.5,), gate=speeds)
    trials = []
    combined = []
    for jobs in (1, 2):
        out = tmp_path / f'jobs{jobs}'
        if jobs == 2:
            # Spawned workers import the real gate. Catch a silent fallback to the parent.
            monkeypatch.setattr(s4, 'safe_run_gate', lambda *args: pytest.fail('parallel trial ran in the parent'))
        monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--tool-check', '--controller', 'PID',
                                         '--s03', str(s03), '--dll', _DLL, '--out', str(out), '--jobs', str(jobs),
                                         '--pop', '4', '--gen-base', '1', '--gen-max', '1', '--seeds', '1',
                                         '--t-ga-hours', '1'])
        assert s4.main() == 0
        trial = out / 'trial' / 'PID'
        trials.append(trial)
        rows = s4.read_csv(trial / 'evals.csv')
        assert [(r['controller'], r['ga_seed'], r['gen'], int(r['cand_id']), float(r['mu']), float(r['v']),
                 r['attempt']) for r in rows] == [
            ('PID', '1', '1', cand, 0.5, v, '1') for cand in range(4) for v in speeds]
        hashes = [r['log_sha256'] for r in rows]
        assert all(re.fullmatch(r'[0-9a-f]{64}', h) for h in hashes)
        combined.append(hashlib.sha256(b''.join(bytes.fromhex(h) for h in hashes)).hexdigest())
        assert [r['cand_id'] for r in s4.read_csv(trial / 'history.csv')] == ['0', '1', '2', '3']

    for name in ('evals.csv', 'history.csv'):
        assert (trials[0] / name).read_bytes() == (trials[1] / name).read_bytes(), name
    assert combined[0] == combined[1]

    for jobs, trial in enumerate(trials, start=1):
        meta = (trial / 'meta.yaml').read_text(encoding='utf-8')
        machine = s4.meta_value(meta, 'machine')
        root = (trial.parents[1] / 'meta.yaml').read_text(encoding='utf-8')
        assert s4.meta_value(root, 'phases')[-1]['machine'] == s4.meta_value(root, 'machine') == machine
        assert machine['jobs'] == jobs and machine['cpu'] == s03_jobs.machine_info(jobs)['cpu']
        assert machine['logical_threads'] == os.cpu_count()
        assert machine['python'] == sys.version and machine['numpy'] == np.__version__
        assert "'simd_extensions':" in machine['numpy_runtime'] and "'found':" in machine['numpy_runtime']
        assert machine['NPY_DISABLE_CPU_FEATURES'] == os.getenv('NPY_DISABLE_CPU_FEATURES')


@needs_dll
def test_tool_check_three_phases(tmp_path, monkeypatch, capsys):
    """trial -> lock.yaml, main (2 seeds) -> selected.csv with a send_to_HIL row whose gains read back
    from the file reproduce every GA run bit for bit in a new process (post)."""
    yaml = pytest.importorskip('yaml')
    # The B4 rule has its own traced tests. Keep this real-DLL integration run to levels 0 and 1.
    monkeypatch.setattr(s4, 'budget_sufficient', lambda *args: True)
    bounds = _levels_near_defaults()
    for c in s3.CONTROLLERS:
        for key, i in [(s4.gain_table.LO, 0), (s4.gain_table.POSITIVE_LO, 0), (s4.gain_table.HI, 1)]:
            monkeypatch.setitem(key, c, tuple(bounds[c][n][i] for n in s3.FACTORS[c]))
    d = _s03_dir(tmp_path, trial=True, mu=(0.5,), levels=bounds, gate=(0.2,))
    out = tmp_path / 'run'
    for ctrl in s3.CONTROLLERS:
        common = ['--tool-check', '--controller', ctrl, '--s03', str(d), '--pop', '4', '--gen-base', '1',
                  '--gen-max', '2', '--dll', _DLL, '--out', str(out)]
        monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--t-ga-hours', '2', '--t-s3-hours', '1',
                                          '--jobs', '2'] + common)
        assert s4.main() in (0, 2)
        meta = yaml.safe_load(open(out / 'meta.yaml', encoding='utf-8'))
        assert meta['tool_check'] is True and meta['phases'][-1]['jobs'] == 2
    lock = json.load(open(out / 'lock.yaml'))
    assert lock['common']['s03_source_diff'] == []                         # S4C-2: S03 record of this checkout
    # C3-45: the fingerprint locks the union of every phase's sources (screening script + mo_hinh_con too)
    assert set(lock['common']['fingerprint']['scripts']) == set(s4.LOCKED_SOURCES)
    for ctrl in s3.CONTROLLERS:
        L = lock['controllers'][ctrl]
        assert L['eval_mu'] == [0.5] and L['n_gen'] in (1, 2) and L['hv_ref'][0] == s4.D and L['tool_check']
        assert L['nguon_mien'] == 'W' and 'ly_do' in L            # S04 v6.7 9.6: locked source
        assert L['gen_rule']['multiplier'] == 2
        # S04 v6.8 4.2: the fixed reference (D; 800 1/s), the default gains no longer run
        assert L['hv_ref'] == [s4.D, 800.0] and 'default_f2' not in L
    assert lock['common']['tool_check'] is True
    for ctrl in s3.CONTROLLERS:                                              # S04 v6.8 4.2: no default-gains run
        tr = list(csv.DictReader(open(out / 'trial' / ctrl / 'evals.csv')))
        assert tr and all(e['ga_seed'] != '0' for e in tr)
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'main', '--tool-check',
                                      '--s03', str(d), '--seeds', '1', '2', '--dll', _DLL, '--out', str(out)])
    (out / s4.MAIN_RUNNING).write_text('{}')                     # RX5-17: an interrupted main run
    with pytest.raises(SystemExit, match='interrupted'):
        s4.main()
    (out / s4.MAIN_RUNNING).unlink()
    # X5V2-7: a main run whose T_GA preflight refuses (estimate too large) spends nothing and leaves no
    # mark, so the next main run in the folder is accepted
    estimate = s4.ControllerBudget.estimate
    s4.ControllerBudget.estimate = lambda self, level: 1e12
    try:
        with pytest.raises(SystemExit, match='T_GA cannot cover'):
            s4.main()
    finally:
        s4.ControllerBudget.estimate = estimate
    assert not (out / s4.MAIN_RUNNING).exists()
    s4.main()
    assert not (out / s4.MAIN_RUNNING).exists()
    m_adrc = yaml.safe_load(open(out / 'meta_ADRC.yaml', encoding='utf-8'))
    assert m_adrc['jobs'] == 1
    assert 'screen_u' not in open(out / 'meta_PID.yaml', encoding='utf-8').read()   # C3-45: stale wording gone
    # S04 v6.8 2: the outside-triangle count of every seed (0 here: the domain lies inside the triangle)
    assert m_adrc['run']['n_ngoai_bang_per_seed'] == {'1': 0, '2': 0}
    rates = m_adrc['run']['seed_error_rates']                                   # X5S-10: per budget level
    assert rates and all(set(r) == {'1', '2'} for r in rates.values())         # C3-10: one entry per seed run
    assert m_adrc['run']['hill_error_rate']['n'] >= 0
    evals = list(csv.DictReader(open(out / 'evals.csv')))
    keys = [(e['controller'], e.get('budget_level'), e['ga_seed'], e['gen'], e['cand_id'], e['v'], e['mu'], e['attempt']) for e in evals]
    assert len(keys) == len(set(keys)) and {e['controller'] for e in evals} == set(s3.CONTROLLERS)   # S04 8
    for e in evals:                                                    # S03 v8.6 11.6: KEP columns, ADRC empty
        for k in s4.KEP_FRAC_COLS + ['kep_note']:
            assert k in e
        if e['controller'] == 'ADRC':
            assert all(e[k] == '' for k in s4.KEP_FRAC_COLS + ['kep_note'])
        elif e['status'] != 'run_error':
            # C3-48: a PID run of a DLL with the kep channel has three finite clamp fractions in [0, 1]
            assert all(math.isfinite(float(e[k])) and 0.0 <= float(e[k]) <= 1.0 for k in s4.KEP_FRAC_COLS)
            assert e['kep_note'] == ''
        else:
            assert all(e[k] == '' or math.isfinite(float(e[k])) for k in s4.KEP_FRAC_COLS)
    sel = list(csv.DictReader(open(out / 'selected.csv', encoding='utf-8')))   # V7-8: hill_note is Vietnamese
    hist = list(csv.DictReader(open(out / 'history.csv')))
    for send in (r for r in sel if r['kind'] == 'send_to_HIL'):
        h = next(r for r in hist if all(r[k] == send[k] for k in ('controller', 'budget_level', 'ga_seed', 'gen', 'cand_id')))
        assert float(h['f1']) == float(send['f1'])                       # selected row is a GA candidate
    par = list(csv.DictReader(open(out / 'pareto.csv')))
    pop = list(csv.DictReader(open(out / 'final_population.csv')))
    assert par and len(pop) >= len(par)                                  # S4C-17
    assert all(r['nondominated_in_group'] == 'true' for r in par)        # S4C-R3-1: both groups, flag per group
    assert all(r['nondominated_feasible'] == r['feasible'] for r in par)
    assert sum(r['nondominated_in_group'] == 'true' for r in pop) == len(par)
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'post', '--dll', _DLL, '--out', str(out)])
    rc = s4.post(s4_args(out))
    pc = out / 'post_checks'
    det = list(csv.DictReader(open(pc / 'determinism.csv')))
    assert det and all(r['equal'] == 'true' and r['tool_check'] == 'true' for r in det)
    sens = list(csv.DictReader(open(pc / 'sensitivity.csv')))
    assert {r['r_factor'] for r in sens if r['check'] == 'r_factor'} == {repr(k) for k in s4.R_FACTORS}
    assert {r['b0_factor'] for r in sens if r['check'] == 'b0_factor'} == {repr(k) for k in s4.B0_FACTORS}
    changed = [json.loads(r['plant_changed']) for r in sens if r['check'] == 'r_factor' and r['r_factor'] != '1.0']
    assert changed and all(set(c) == {'motor_R'} for c in changed)       # only R changes (S04 6)
    full = json.load(open(pc / 'plant_params.json'))['entries']          # S4C-8
    assert any('r_factor=1.2' in k for k in full) and all(set(v) == {'before', 'after'} for v in full.values())
    notes = json.load(open(pc / 'notes.json'))
    assert notes['tool_check'] is True                                   # S4C-10
    assert rc == (2 if notes['cho_liam'] else 0) and 'cho_liam_note' in notes  # a cho_liam finding -> rc 2
    assert all(c['check'] in ('pre_hil', 'three_mu', 'spectral_radius', 'b0_factor', 'r_factor',
                              'determinism')                                    # C3-46
               for c in notes['cho_liam'])
    assert notes['notes']['PID three_mu']['done'] is False and 'NOT done' in notes['notes']['PID three_mu']['note']
    for r in sens:                                                       # S04 v6.7 9.7: gate state columns
        assert all(r[f'{c}_state'] in s4.og.STATES for c in s4.og.CONDS)
        assert all(k in r for k in ('e_trk_max', 'e_bao_max', 'e_theta_cmd_max_deg'))
    mu3 = list(csv.DictReader(open(pc / 'three_mu.csv')))
    assert all(all(f'{c}_state' in r for c in s4.og.CONDS) for r in mu3)
    mh = s4.mo_hinh_con
    for c in s3.CONTROLLERS:                                             # S04 v6.8 6: pre-HIL check ran
        ph = notes['notes'][f'{c} pre_hil']
        assert ph['ok'] is True and isinstance(ph['spectral_radius'], float)
        send = next(s for s in sel if s['controller'] == c and s['kind'] == 'send_to_HIL')
        gains = {n: float(send[n]) for n in s3.FACTORS[c]}
        assert ph['spectral_radius'] == mh.ban_kinh_pho(c, gains)
        assert ph['spectral_radius_states'] == list(mh.TEN[c]) or ph['spectral_radius_dropped']
        assert ph['spectral_radius_state'] in ('on_dinh', 'khong_on_dinh')
        assert ph['spectral_radius_model']['module'] == 'tools/mo_hinh_con.py'
    assert 'G3, G4 or G5 state' in notes['criterion']
    root_meta = yaml.safe_load(open(out / 'meta.yaml', encoding='utf-8'))
    assert set(root_meta['pre_hil']) == {'PID pre_hil', 'ADRC pre_hil'}
    machines = {(p['phase'], p['controller']): p['machine'] for p in root_meta['phases']
                if p['phase'] in ('trial', 'main')}
    for c in s3.CONTROLLERS:                                             # S04 v6.7 9.6: in meta.yaml too
        for phase, jobs, path in [('trial', 2, out / 'trial' / c / 'meta.yaml'), ('main', 1, out / f'meta_{c}.yaml')]:
            machine = s4.meta_value(path.read_text(encoding='utf-8'), 'machine')
            assert machines[phase, c] == machine and machine['jobs'] == jobs
        assert root_meta['controllers'][c]['nguon_mien'] == 'W'
        assert 'ly_do' in root_meta['controllers'][c]
    for p in [out / 'meta.yaml', out / 'meta_PID.yaml', out / 'meta_ADRC.yaml', out / 'trial' / 'PID' / 'meta.yaml',
              out / 'trial' / 'ADRC' / 'meta.yaml', out / 'lock.yaml']:
        m = yaml.safe_load(open(p, encoding='utf-8'))                    # S4C-11: valid YAML on Windows paths
        if p.name.startswith('meta'):
            assert m['spec'] == s4.SPEC and m['spec'].startswith('S04 v6.10 '), p   # S83-2: one version line

    # S04 v6.8 6: --phase sens_after (report only) adds sens_after/ and changes no hashed input
    hashed = [out / 'phases.json', out / 'meta.yaml', out / 'lock.yaml'] + sorted(pc.iterdir())
    snap = {p: p.read_bytes() for p in hashed if p.is_file()}
    assert s4.sens_after(argparse.Namespace(out=str(out), dll=_DLL, io_delay_ms=None)) == 0
    rows = list(csv.DictReader(open(out / 'sens_after' / 'delay.csv')))
    for c in s3.CONTROLLERS:
        mine = [r for r in rows if r['controller'] == c]
        assert len(mine) == 3 and [r['io_delay_ms'] for r in mine] == ['0', '1', '2']   # 1 speed x 1 mu
        assert [r['baseline'] for r in mine] == ['true', 'false', 'false']
        assert all(r[f'{c_}_state'] in s4.og.STATES for r in mine for c_ in s4.og.CONDS)
        send = next(s for s in sel if s['controller'] == c and s['kind'] == 'send_to_HIL')
        e = next(x for x in evals if x['attempt'] == '1' and all(
            x[k] == send[k] for k in ('controller', 'budget_level', 'ga_seed', 'gen', 'cand_id')))
        assert float(mine[0]['e_perp_max']) == float(e['e_perp_max'])    # io_delay_ms 0 = the GA condition
    n = json.load(open(out / 'sens_after' / 'notes.json'))
    assert n['report_only'] is True and n['io_delay_ms_run'] == [1, 2] and n['measured_io_delay_ms'] is None
    assert 'not_in_this_script' not in n                                 # C3 note: key dropped
    assert n['variants'] == ['io_delay_ms'] + list(s4.PLANT_VARIANTS)    # S04 v6.1 6, RB-1
    assert set(n['plant_variants']) == set(s4.PLANT_VARIANTS) and 's01_identify' in n['plant_basis']
    assert 'seal is opened' in n['when']
    # S04 v6.1 6, RB-1: plant.csv = 1 baseline + one row per variant per (controller, v, mu)
    pl = list(csv.DictReader(open(out / 'sens_after' / 'plant.csv')))
    assert list(pl[0].keys()) == s4.PLANT_SENS_COLS
    for c in s3.CONTROLLERS:
        mine = [r for r in pl if r['controller'] == c]
        assert len(mine) == 1 + len(s4.PLANT_VARIANTS)                   # 1 speed x 1 mu x (base + 4)
        assert mine[0]['variant'] == 'baseline' and mine[0]['baseline'] == 'true'
        assert mine[0]['plant_changed'] == '[]' and mine[0]['tv_duty'] != ''
        assert [r['variant'] for r in mine[1:]] == list(s4.PLANT_VARIANTS)
        assert all(r['baseline'] == 'false' and r['tv_duty'] != '' for r in mine[1:])
        assert all(r[f'{c_}_state'] in s4.og.STATES for r in mine for c_ in s4.og.CONDS)
        send = next(s for s in sel if s['controller'] == c and s['kind'] == 'send_to_HIL')
        e = next(x for x in evals if x['attempt'] == '1' and all(
            x[k] == send[k] for k in ('controller', 'budget_level', 'ga_seed', 'gen', 'cand_id')))
        assert float(mine[0]['e_perp_max']) == float(e['e_perp_max'])    # baseline = the GA condition
        changed = {r['variant']: json.loads(r['plant_changed']) for r in mine[1:]}
        assert changed['R0.82_only'] == ['motor_R'] and changed['Vbatt11.1'] == ['V_batt']
        for vn in ('R0.8_JbTcTs', 'R1.25_JbTcTs'):
            assert 'motor_R' in changed[vn] and 'motor_K' not in changed[vn]
    pp = json.load(open(out / 'sens_after' / 'plant_params.json'))
    assert set(pp) >= {'note', 'definitions', 'entries'} and set(pp['definitions']) == set(s4.PLANT_VARIANTS)
    assert {k.split(' ', 1)[1].rsplit(' mu=', 1)[0] for k in pp['entries']} == set(s4.PLANT_VARIANTS)
    for k, ent in pp['entries'].items():
        vn = k.split(' ', 1)[1].rsplit(' mu=', 1)[0]
        assert set(ent['changed']) == set(ent['expected']) | set(ent['derived'])
        assert len(ent['slip_nsub']) == 2 and all(isinstance(x, int) for x in ent['slip_nsub'])  # [before, after]
        if vn in ('R0.8_JbTcTs', 'R1.25_JbTcTs'):
            assert 'motor_K' not in ent['changed'] and 'motor_u0' not in ent['changed']
    assert all(p.read_bytes() == b for p, b in snap.items())             # report only: no hashed input changes
    with pytest.raises(SystemExit, match='already holds data'):
        s4.sens_after(argparse.Namespace(out=str(out), dll=_DLL, io_delay_ms=None))


def s4_args(out):
    import argparse
    return argparse.Namespace(out=str(out), dll=_DLL)


# ── g3-g5 and penalty flags (S04 v6.2 SC-8, v6.3 RS2-8; R134 package) ─────────────────

def test_score_g3_g4_g5_are_maxima_over_runs():
    rows = [(0.5, 0.2, R(trk=0.03, bao=0.05, th=2.0)), (0.5, 0.5, R(trk=0.12, bao=0.04, th=9.0))]
    s = s4.score(rows, False)
    assert s['g3'] == pytest.approx((0.12 - s4.D) / s4.D) and s['g4'] == pytest.approx((0.05 - s4.D) / s4.D)
    assert s['g5'] == pytest.approx((9.0 - 7.5) / 7.5) and s4.THETA_MAX_DEG == 7.5
    assert (s['pen_f1'], s['n_pen_runs']) == (0, 0)


@pytest.mark.parametrize('key', ['e_perp_max', 'e_trk_max', 'e_bao_max', 'e_theta_cmd_max_deg'])
@pytest.mark.parametrize('bad', [None, '', 'nan', float('nan'), float('inf'), 'x'])
def test_missing_or_non_finite_quantity_is_penalised_and_flagged(key, bad):
    row = R()
    if bad is None:
        del row[key]
    else:
        row[key] = bad
    prepared = s4.validate_attempt_one('ADRC', row)
    assert prepared[key] == 1e6 and prepared['pen_' + key] == 1 and prepared['status'] == 'ok'
    vals, flags = s4.run_values(prepared)
    assert vals[key] == s4.PENALTY and flags['pen_' + key] == 1
    assert all(flags['pen_' + k] == 0 and vals[k] == float(R()[k]) for k in s4.PEN_KEYS if k != key)
    s = s4.score([(0.5, 0.2, row), (0.5, 0.5, R())], False)
    assert s4.score([(0.5, 0.2, prepared), (0.5, 0.5, R())], False) == s
    assert (s['n_run_error'], s['g1'], s['f2']) == (1, 0, 5.0)
    gi = {'e_perp_max': 'g2', 'e_trk_max': 'g3', 'e_bao_max': 'g4', 'e_theta_cmd_max_deg': 'g5'}[key]
    lim = s4.THETA_MAX_DEG if key == 'e_theta_cmd_max_deg' else s4.D
    assert s[gi] == pytest.approx((s4.PENALTY - lim) / lim) and s['n_pen_runs'] == 1
    assert s['pen_f1'] == int(key == 'e_perp_max') and all(math.isfinite(s[f'g{i}']) for i in range(1, 6))


def test_run_error_flags_every_quantity_and_penalises_every_constraint():
    vals, flags = s4.run_values(dict(status='run_error', completed='', e_trk_max=0.01))
    assert all(v == s4.PENALTY for v in vals.values()) and all(f == 1 for f in flags.values())
    rows = [(0.5, 0.2, R()), (0.5, 0.5, dict(completed='', status='run_error', error='x'))]
    s = s4.score(rows, True)
    assert (s['f1'], s['f2'], s['g1'], s['status'], s['pen_f1'], s['n_pen_runs']) == (
        s4.PENALTY, s4.PENALTY, 2.0, 'run_error', 1, 1)
    assert s['g3'] == s['g4'] == pytest.approx((s4.PENALTY - s4.D) / s4.D)
    assert s['g5'] == pytest.approx((s4.PENALTY - 7.5) / 7.5)


def test_score_refuses_a_constraint_that_is_not_finite(monkeypatch):
    """G is checked before the optimiser even if preparation returns an infinite value."""
    monkeypatch.setattr(s4, 'apply_run_penalties', lambda row: dict(row, e_perp_max=float('inf'),
                                                                    **dict.fromkeys(s4.PEN_COLS, 0)))
    with pytest.raises(RuntimeError, match='not finite'):
        s4.score([(0.5, 0.2, R())], False)


def test_evals_rows_carry_e_bao_and_the_flags(monkeypatch):
    calls = iter([(R(bao=float('nan')), None), (R(), None)])
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: next(calls))
    ev = s4.Evaluator(None, 'x.dll', 'PID', [0.2, 0.5], [0.5], 'w')
    s = ev.candidate(G_PID, 1, 1, 0)
    assert [e['pen_e_bao_max'] for e in ev.evals] == [1, 0] and s['g4'] == pytest.approx((s4.PENALTY - s4.D) / s4.D)
    assert all(set(s4.PEN_COLS) <= set(e) for e in ev.evals) and {'e_bao_max'} <= set(s4.EVAL_COLS)


def test_g5_alone_makes_the_point_infeasible():
    from pymoo.core.individual import Individual
    X = np.array([1.2, 2.0])
    G = np.array([0.0, -0.5, -0.5, -0.5, 0.2])
    ind = Individual(X=X, F=np.array([0.05, 3.0]), G=G)
    ind.set('eval_id', (1, 0))
    seen = {X.tobytes(): [(1, 0, (0.05, 3.0, 0.0, -0.5, -0.5, -0.5, 0.2))]}
    p = s4.points_of([ind], DOM2, 1, seen)[0]
    assert p['feasible'] is False and p['g5'] == 0.2 and p['id_note'] == ''
    row = s4.population_rows('PID', {1: [p]})[0]
    assert (row['g3'], row['g4'], row['g5']) == (-0.5, -0.5, 0.2) and set(s4.POP_COLS) >= {'g3', 'g4', 'g5'}


GATE_FIELD = re.compile(r'^(e_bao_max|gate_[a-z_]+|g[1-5]_[a-z_]+)$')     # G1-G5 fields an s03_doe row may carry


def _same_fields(a, b):
    """run_gate row b against s03_doe.run_one row a: b adds e_bao_max and the kep report fields
    (S03 v8.6 11.6); every field of b keeps the value of a; a field of a that b has not is a G1-G5 field
    of an s03_doe that writes them (hil feat/s03-gate, S3G-5; CODE 15/11), and an e_bao_max in a equals
    the one of b bit for bit."""
    added = {'e_bao_max'} | set(s4.KEP_FRAC_COLS) | {'kep_note'}
    assert 'e_bao_max' in b and set(b) - set(a) <= added
    # the gate columns s03_doe writes (v8.2 GATE_RUN_COLS, B81-3 G1_RUN_COLS 15/11): by name, not a pattern (the
    # pattern missed g1_t1, g1_t_done_1)
    gate_cols = set(getattr(s3, 'GATE_RUN_COLS', ())) | set(getattr(s3, 'G1_RUN_COLS', ()))
    assert set(a) - set(b) <= gate_cols and all(GATE_FIELD.match(k) or k in gate_cols for k in set(a) - set(b)), \
        sorted(set(a) - set(b) - gate_cols)
    keys = [k for k in b if k not in added]
    assert s3.row_text({k: a[k] for k in keys}) == s3.row_text({k: b[k] for k in keys})
    if 'e_bao_max' in a:
        assert s3._bits(a['e_bao_max']) == s3._bits(b['e_bao_max'])


@needs_dll
def test_run_gate_matches_run_one_and_adds_e_bao():
    """The gate run is s03_doe.run_one with o1_gate_eval: every field of run_one keeps its value."""
    fw = fwsim.FirmwareSim(_DLL)
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    import o1_feasibility as o1
    path = o1.Path8()
    g = s3.defaults(fw, 'PID')
    a, la = s3.run_one(fw, path, 'PID', g, 0.5, 0.436)
    b, lb = s4.run_gate(fw, path, 'PID', g, 0.5, 0.436)
    assert s3.log_digest(la) == s3.log_digest(lb)
    _same_fields(a, b)
    assert math.isfinite(b['e_bao_max'])


# ── after Codex round 1 (R134C-7, R134C-13; Liam 14/11 CODE_R134 "Sua + vong 2 (Recommended)") ──

def test_safe_run_gate_lets_s03stop_through(monkeypatch):
    """R134C-7: a tool / configuration error stops the GA as in s03_doe.safe_run, not a run_error row."""
    def stop(*a, **k):
        raise s3.S03Stop('PID kd != 0')
    monkeypatch.setattr(s4, 'run_gate', stop)
    with pytest.raises(s3.S03Stop):
        s4.safe_run_gate(None, None, 'PID', {}, 0.5, 0.5)
    ev = s4.Evaluator(None, 'x.dll', 'PID', [0.2], [0.5], 'w')
    with pytest.raises(s3.S03Stop):
        ev.candidate(G_PID, 1, 1, 0)
    assert ev.evals == []

    def boom(*a, **k):
        raise ValueError('evaluator')
    monkeypatch.setattr(s4, 'run_gate', boom)
    row, log = s4.safe_run_gate(None, None, 'PID', {}, 0.5, 0.5)
    assert row['status'] == 'run_error' and 'ValueError' in row['error'] and log is None


def test_g3_g4_g5_maxima_found_at_another_mu():
    """R134C-13: the largest e_trk, e_bao, e_theta of the candidate is at the second mu, not the first."""
    rows = [(0.4, 0.2, R(trk=0.03, bao=0.04, th=2.0)), (0.4, 0.5, R(trk=0.04, bao=0.03, th=3.0)),
            (0.6, 0.2, R(trk=0.11, bao=0.02, th=1.0)), (0.6, 0.5, R(trk=0.05, bao=0.09, th=8.5))]
    s = s4.score(rows, False)
    assert s['g3'] == pytest.approx((0.11 - s4.D) / s4.D) and s['g4'] == pytest.approx((0.09 - s4.D) / s4.D)
    assert s['g5'] == pytest.approx((8.5 - 7.5) / 7.5)


class InfeasibleEv(FakeEv):
    """Every candidate breaks one constraint only (g5 > 0 by default), through the real score()."""

    def __init__(self, bad='g5'):
        super().__init__()
        self.bad = bad

    def candidate(self, g, ga_seed, gen, cand):
        self.calls.append((gen, cand))
        r = R(e=0.02, tv=5.0, trk=0.03, bao=0.04, th=2.0)
        r.update({'g3': dict(e_trk_max=0.2), 'g4': dict(e_bao_max=0.2), 'g5': dict(e_theta_cmd_max_deg=9.0)}[self.bad])
        return s4.score([(0.5, 0.2, r)], False)


@pytest.mark.parametrize('bad', ['g3', 'g4', 'g5'])
def test_one_constraint_alone_leaves_no_feasible_point_and_no_send(bad):
    """R134C-13: candidates that break only G3, G4 or G5, evaluated through run_seed: no feasible point,
    HV 0 through the planned generations, and summarise sends nothing."""
    hist, hv_rows = [], []
    pts, n_gen, ext = s4.run_seed(InfeasibleEv(bad), DOM2, 1, 6, 5, (s4.D, 50.0), hist, hv_rows,
                                  log=lambda *_: None)
    assert pts and not any(p['feasible'] for p in pts) and all(p[bad] > 0 for p in pts)
    assert all(h['hv'] == 0.0 and h['n_feasible'] == 0 for h in hv_rows) and (ext, n_gen) == (False, 5)
    rows, st = s4.summarise('PID', DOM2, {1: pts, 2: pts})
    send = [r for r in rows if r['kind'] == 'send_to_HIL']
    assert len(send) == 1 and send[0]['feasible'] is False and st['n_feasible_seeds'] == 0


@needs_dll
@pytest.mark.parametrize('ctrl, v, mu', [('PID', 0.2, 0.6), ('ADRC', 0.5, 0.436), ('ADRC', 0.8, 0.3)])
def test_run_gate_matches_run_one_for_both_controllers(ctrl, v, mu):
    """R134C-13: run_gate = s03_doe.run_one + e_bao_max for both controllers, other speeds and mu."""
    fw = fwsim.FirmwareSim(_DLL)
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    import o1_feasibility as o1
    path = o1.Path8()
    g = s3.defaults(fw, ctrl)
    a, la = s3.run_one(fw, path, ctrl, g, v, mu)
    b, lb = s4.run_gate(fw, path, ctrl, g, v, mu)
    assert s3.log_digest(la) == s3.log_digest(lb)
    _same_fields(a, b)
    assert math.isfinite(b['e_bao_max'])


@pytest.mark.parametrize('bad, row_mod', [('g3', dict(e_trk_max=0.2)), ('g4', dict(e_bao_max=0.2)),
                                          ('g5', dict(e_theta_cmd_max_deg=9.0))])
def test_each_constraint_through_the_real_evaluator(monkeypatch, bad, row_mod):
    """R134C2-10: G3, G4, G5 through Evaluator.candidate (only the simulation row is made up), then
    run_seed: no feasible point, and the breaking constraint is the only one above 0."""
    def fake_gate(fw, path, ctrl, g, v, mu):
        return dict(R(), **row_mod), None
    monkeypatch.setattr(s4, 'safe_run_gate', fake_gate)
    ev = s4.Evaluator(None, 'x.dll', 'PID', [0.2, 0.5], [0.4, 0.6], 'w')
    s = ev.candidate(G_PID, 1, 1, 0)
    assert s[bad] > 0 and all(s[g] <= 0 for g in ('g1', 'g2', 'g3', 'g4', 'g5') if g != bad)
    assert len(ev.evals) == 4 and all(e['attempt'] == 1 for e in ev.evals)
    pts, _, _ = s4.run_seed(ev, DOM_PID7, 1, 4, 2, (s4.D, 50.0), [], [], log=lambda *_: None)  # v6.8: 7 names
    assert pts and not any(p['feasible'] for p in pts)


# ── S04 v6.8: gain table, GA condition, pre-HIL check, sens_after ─────────────────────

# The PID kp_xy ceiling comes from gain_table, not a literal (38.77 in bang_v6, 36.29 in bang_san), as in
# test_rsm_compare: the ceiling itself, a binary64 above it whose float32 is the float32 ceiling, and the
# next float32 above the ceiling.
_HI_KP = s4.gain_table.upper('PID', 'kp_xy')
_HI_KP_F32 = float(np.float32(_HI_KP))
_KP_SAME_F32 = float(np.nextafter(max(_HI_KP, _HI_KP_F32), np.inf))
_KP_OUT = float(np.nextafter(np.float32(_HI_KP), np.float32(np.inf)))


def test_kp_xy_ceiling_cases_keep_their_meaning():
    """Preconditions of the derived kp_xy values (fail here, not silently, if a table makes them moot)."""
    assert _KP_SAME_F32 > _HI_KP and float(np.float32(_KP_SAME_F32)) == _HI_KP_F32
    assert _KP_OUT > _HI_KP_F32


def test_gain_check_table_and_triangle():
    """S04 v6.8 section 2: tools/gain_table.check on the float32 values the firmware gets; the range
    violations start with '<gain>=', the ADRC triangle violation is the only other kind; the warnings
    of check() are not violations."""
    assert s4.gain_check('PID', G_PID) == ([], [])
    assert s4.gain_check('PID', dict(G_PID, kp_xy=_HI_KP)) == ([], [])          # the bound is allowed
    assert s4.gain_check('PID', dict(G_PID, kp_xy=_KP_SAME_F32)) == ([], [])    # float32 is the float32 bound
    t, tri = s4.gain_check('PID', dict(G_PID, kp_xy=_KP_OUT))
    assert len(t) == 1 and t[0].startswith('kp_xy=') and tri == []
    assert s4.gain_check('PID', dict(G_PID, kp_wz=-0.1))[0]
    t, _ = s4.gain_check('PID', dict(G_PID, ki_xy=float('nan')))
    assert len(t) == 1 and 'is not finite' in t[0]
    assert s4.gain_check('ADRC', G_ADRC) == ([], [])
    t, tri = s4.gain_check('ADRC', dict(G_ADRC, omega_c_xy=150.0, omega_o_xy=48.0))
    assert t == [] and len(tri) == 1 and 'omega_c_xy' in tri[0]
    # binary64 sum 199.999999999 < 200, but the float32 value of 104.0 - 1e-9 is 104.0: sum 200 -> outside
    assert s4.gain_check('ADRC', dict(G_ADRC, omega_c_xy=104.0 - 1e-9, omega_o_xy=48.0))[1]
    assert s4.gain_check('ADRC', dict(G_ADRC, omega_c_xy=103.9, omega_o_xy=48.0)) == ([], [])
    for bad in ({k: v for k, v in G_PID.items() if k != 'k_psi'}, {}):        # check() cannot read it
        with pytest.raises(s3.S03Stop):
            s4.gain_check('PID', bad)
    assert 'tools/gain_table.py' in s4.SOURCES and 'tools/gain_table.py' in s4.SIM_SOURCES


_Verdict = collections.namedtuple('Verdict', 'trong_bang trong_tam_giac vi_pham_bang vi_pham_tam_giac')


def _fake_classify(ctrl, gains):
    """C3a gain_table.classify interface (the Verdict NamedTuple), with deliberately different wording:
    the texts check() writes are NOT what gain_check reports — the Verdict fields decide."""
    gt = s4.gain_table
    g = gt._gains(ctrl, gains)                 # float32 values; ValueError on a malformed set
    bang = [f'ngoai bang: {n} ({g[n]!r})' for i, n in enumerate(gt.NAMES[ctrl])
            if not (math.isfinite(g[n]) and gt._f32(gt.LO[ctrl][i]) <= g[n] <= gt._f32(gt.HI[ctrl][i]))]
    tam, ok = [], True
    if ctrl == 'ADRC':
        for ax in ('xy', 'wz'):
            c, o = g[f'omega_c_{ax}'], g[f'omega_o_{ax}']
            if not (math.isfinite(c) and math.isfinite(o)):
                ok = False
            elif not c + 2.0 * o < 200.0:      # binary64 sum of the float32 values, both axes hard
                tam.append(f'ngoai tam giac truc {ax}')
                ok = False
    return _Verdict(not bang, ok, tuple(bang), tuple(tam))


def test_gain_check_uses_classify_when_the_table_has_it(monkeypatch):
    """C3-11: with classify(), its Verdict fields decide what a table or a triangle violation is,
    never the wording of a message; a table without it is a tool error (C3-25, next tests — the
    real table of this worktree has it, the fake here only changes the wording)."""
    monkeypatch.setattr(s4.gain_table, 'classify', _fake_classify, raising=False)
    assert s4.gain_check('PID', G_PID) == ([], [])
    assert s4.gain_check('ADRC', G_ADRC) == ([], [])
    t, tri = s4.gain_check('PID', dict(G_PID, kp_xy=_KP_OUT))
    assert len(t) == 1 and t[0].startswith('ngoai bang: kp_xy') and tri == []
    assert s4.gain_check('PID', dict(G_PID, kp_xy=_KP_SAME_F32)) == ([], [])    # float32 is the float32 bound
    # Codex: 150 + 2 x 25 = 200 must block (the fake writes its own text for it)
    assert s4.gain_check('ADRC', dict(G_ADRC, omega_c_wz=150.0, omega_o_wz=25.0)) == \
        ([], ['ngoai tam giac truc wz'])
    # Codex's distinguishing float32 case: binary64 sum 199.99999237060547 < 200
    assert s4.gain_check('ADRC', dict(G_ADRC, omega_c_xy=103.99999237060547, omega_o_xy=48.0)) == ([], [])
    t, tri = s4.gain_check('ADRC', dict(G_ADRC, omega_c_xy=float('nan')))
    assert len(t) == 1 and tri == []
    with pytest.raises(s3.S03Stop):                        # a malformed set (a key missing)
        s4.gain_check('PID', {k: v for k, v in G_PID.items() if k != 'k_psi'})
    # the flags decide without texts: empty violation tuples still give one text each
    monkeypatch.setattr(s4.gain_table, 'classify', lambda c, g: _Verdict(True, False, (), ()))
    t, tri = s4.gain_check('ADRC', G_ADRC)
    assert t == [] and len(tri) == 1
    monkeypatch.setattr(s4.gain_table, 'classify', lambda c, g: _Verdict(False, True, (), ()))
    t, tri = s4.gain_check('ADRC', G_ADRC)
    assert len(t) == 1 and tri == []
    monkeypatch.setattr(s4.gain_table, 'classify', _fake_classify)             # back to the fake
    # through the callers (with _fake_classify)
    calls = []
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: calls.append(a))
    ev = s4.Evaluator(None, 'x.dll', 'ADRC', [0.2, 0.5], [0.5], 'w')
    s = ev.candidate(dict(G_ADRC, omega_c_wz=150.0, omega_o_wz=25.0), 1, 1, 0)
    assert s['status'] == 'ngoai_bang' and calls == [] and ev.evals == []
    ph = s4.pre_hil_check('ADRC', dict(G_ADRC, omega_c_wz=150.0, omega_o_wz=25.0))
    assert (ph['ok'], ph['in_table'], ph['in_triangle']) == (False, True, False)
    with pytest.raises(s3.S03Stop, match='range table'):
        s4.Evaluator(None, 'x.dll', 'PID', [0.2, 0.5], [0.5], 'w').candidate(dict(G_PID, kp_wz=7.26), 1, 1, 0)


def test_gain_check_without_classify_is_a_tool_error(monkeypatch):
    """C3-25: a tools/gain_table without callable classify() (stand-in exposing only check and NAMES) is a
    tool error (S03Stop) in gain_check, Evaluator.candidate and pre_hil_check — never a text fallback, and
    no simulation is called."""
    real = s4.gain_table
    monkeypatch.setattr(s4, 'gain_table', types.SimpleNamespace(check=real.check, NAMES=real.NAMES))
    assert not hasattr(s4.gain_table, 'classify')
    for f in (lambda: s4.gain_check('PID', dict(G_PID, kp_xy=38.77001)),
              lambda: s4.gain_check('ADRC', dict(G_ADRC, omega_c_xy=150.0, omega_o_xy=48.0)),
              lambda: s4.gain_check('PID', {})):
        with pytest.raises(s3.S03Stop, match='classify'):
            f()
    calls = []
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: calls.append(a))
    with pytest.raises(s3.S03Stop, match='classify'):
        s4.Evaluator(None, 'x.dll', 'ADRC', [0.2], [0.5], 'w').candidate(G_ADRC, 1, 1, 0)
    with pytest.raises(s3.S03Stop, match='classify'):            # not swallowed into a table violation
        s4.pre_hil_check('PID', G_PID)
    assert calls == []


def test_triangle_cases_through_the_real_classify(monkeypatch):
    """C3-25 through the REAL tools/gain_table.classify (no stand-in): ADRC omega_c_wz 150 + 2 x 25
    = 200 is a triangle violation in gain_check, a ngoai_bang candidate with no run in
    Evaluator.candidate and in_triangle False in pre_hil_check; omega_c_xy = float32
    103.99999237060547 with omega_o_xy 48 (binary64 sum 199.99999237060547 < 200) passes all three."""
    calls = []
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: calls.append(a))
    g = dict(G_ADRC, omega_c_wz=150.0, omega_o_wz=25.0)
    t, tri = s4.gain_check('ADRC', g)
    assert t == [] and len(tri) == 1 and 'omega_c_wz' in tri[0]
    ev = s4.Evaluator(None, 'x.dll', 'ADRC', [0.2, 0.5], [0.5], 'w')
    s = ev.candidate(g, 1, 1, 0)
    assert s['status'] == 'ngoai_bang' and calls == [] and ev.evals == []
    ph = s4.pre_hil_check('ADRC', g)
    assert (ph['ok'], ph['in_table'], ph['in_triangle']) == (False, True, False)
    g2 = dict(G_ADRC, omega_c_xy=float(np.float32(103.99999237060547)), omega_o_xy=48.0)
    assert s4.gain_check('ADRC', g2) == ([], [])
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: (calls.append(a), (R(), None))[1])
    s = ev.candidate(g2, 1, 1, 0)
    assert s['status'] == 'ok' and len(calls) == 2               # 1 eval mu x 2 gate speeds
    ph = s4.pre_hil_check('ADRC', g2)
    assert (ph['ok'], ph['in_table'], ph['in_triangle']) == (True, True, True)


def test_main_post_sens_after_stop_without_classify(tmp_path, monkeypatch):
    """C3-25: with a gain_table stand-in without classify, main() (trial, --tool-check), post() and
    sens_after() raise SystemExit matching 'classify' and FirmwareSim is never created."""
    real = s4.gain_table
    monkeypatch.setattr(s4, 'gain_table', types.SimpleNamespace(check=real.check, NAMES=real.NAMES))
    calls = []
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda *a, **k: calls.append(a))
    d = _s03_dir(tmp_path, trial=True)
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--tool-check', '--controller',
                                    'PID', '--s03', str(d), '--out', str(tmp_path / 'o')])
    with pytest.raises(SystemExit, match='classify'):
        s4.main()
    out = _lock_dir(tmp_path / 'r', tool_check=True, s03=d, unsealed=False)
    for f in (lambda: s4.post(argparse.Namespace(out=str(out), dll='x.dll')),
              lambda: s4.sens_after(argparse.Namespace(out=str(out), dll='x.dll', io_delay_ms=None))):
        with pytest.raises(SystemExit, match='classify'):
            f()
    assert calls == []


def test_candidate_outside_the_table_stops_before_any_run(monkeypatch):
    """S04 v6.8 section 2: a gain outside the range table of the campaign binary is a tool error, so
    the GA domain lies inside the table: the run stops before any simulation of the candidate."""
    calls = []
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: calls.append(a))
    ev = s4.Evaluator(None, 'x.dll', 'PID', [0.2, 0.5], [0.5], 'w')
    with pytest.raises(s3.S03Stop, match='range table'):
        ev.candidate(dict(G_PID, kp_wz=7.26), 1, 1, 0)
    assert calls == [] and ev.evals == []


@pytest.mark.parametrize('c', [150.0, 104.0 - 1e-9])
def test_candidate_outside_the_triangle_is_not_run(monkeypatch, c):
    """S04 v6.8 section 2 (G-Q2): an ADRC candidate outside the triangle is not run; it gets the
    penalty of a run_error candidate of section 3 with status ngoai_bang and no evals row."""
    calls = []
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: calls.append(a))
    ev = s4.Evaluator(None, 'x.dll', 'ADRC', [0.2, 0.5], [0.4, 0.5, 0.6], 'w')
    s = ev.candidate(dict(G_ADRC, omega_c_xy=c, omega_o_xy=48.0), 1, 1, 0)
    assert s['status'] == 'ngoai_bang' and calls == [] and ev.evals == []
    assert (s['g1'], s['n_runs'], s['n_run_error']) == (6.0, 0, 0)            # g1 = the expected runs
    ref = s4.score([(m, v, dict(status='run_error', completed=''))
                    for m in (0.4, 0.5, 0.6) for v in (0.2, 0.5)], True)
    assert all(s[k] == ref[k] for k in ('f1', 'f2', 'g1', 'g2', 'g3', 'g4', 'g5')) and set(s) == set(ref)
    assert all(math.isfinite(s[g]) for g in ('g1', 'g2', 'g3', 'g4', 'g5'))
    # the pass side of the same check: inside the triangle the candidate runs
    calls.clear()
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: (calls.append(a), (R(), None))[1])
    s = ev.candidate(dict(G_ADRC, omega_c_xy=103.9, omega_o_xy=48.0), 1, 2, 0)
    assert s['status'] == 'ok' and len(calls) == 6 and len(ev.evals) == 6


def test_run_seed_with_candidates_outside_the_triangle(monkeypatch):
    """S04 v6.8 section 2: through run_seed an outside-triangle candidate writes a history.csv row
    with status ngoai_bang and no evals.csv row, is never feasible, and is in neither part of the
    seed error rate (CC1-3)."""
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: (R(), None))
    ev = s4.Evaluator(None, 'x.dll', 'ADRC', [0.2, 0.5], [0.4, 0.6], 'w')
    hist, hv = [], []
    pts, _, _ = s4.run_seed(ev, DOM_ADRC7, 1, 12, 2, (s4.D, s4.HV_REF_F2), hist, hv, log=lambda *_: None)
    out = [h for h in hist if h['status'] == 'ngoai_bang']
    ok = [h for h in hist if h['status'] != 'ngoai_bang']
    for h in hist:
        g = {d['name']: h[d['name']] for d in DOM_ADRC7}
        assert (h['status'] == 'ngoai_bang') == bool(s4.gain_check('ADRC', g)[1])
    assert out and ok
    assert all(h['f1'] == s4.PENALTY and h['g1'] == 4.0 for h in out)         # 2 mu x 2 speeds expected
    assert {(e['gen'], e['cand_id']) for e in ev.evals} == {(h['gen'], h['cand_id']) for h in ok}
    assert s4.ngoai_bang_counts(hist, 'ADRC') == {1: len(out)}
    r = s4.seed_error_rates(ev.evals, 'ADRC')[1]
    assert r['n'] == 4 * len(ok) and r['rate'] == 0.0
    assert all(not p['feasible'] for p in pts if p['f1'] == s4.PENALTY)


def test_seed_error_rate_ignores_ngoai_bang_rows():
    """S04 v6.8 section 2 (CC1-3): a ngoai_bang row is in neither the numerator nor the denominator."""
    ev = [dict(controller='PID', ga_seed=1, attempt=a, completed=c, status=st)
          for a, c, st in [(1, 'true', 'ok')] * 9 + [(1, '', 'run_error'), (2, 'true', 'ok'),
                                                     (1, 'inconclusive', 'track_err')]]
    ev += [dict(controller='PID', ga_seed=1, attempt=1, completed='', status='ngoai_bang')] * 5
    r = s4.seed_error_rates(ev, 'PID')[1]
    assert r['n'] == 11 and r['rate'] == pytest.approx(2 / 11)
    hist = [dict(controller='ADRC', ga_seed=1, status='ok'),
            dict(controller='ADRC', ga_seed=1, status='ngoai_bang'),
            dict(controller='ADRC', ga_seed=2, status='ok'),
            dict(controller='PID', ga_seed=1, status='ngoai_bang')]
    assert s4.ngoai_bang_counts(hist, 'ADRC') == {1: 1, 2: 0}


def test_seed_error_rate_reports_a_seed_without_runs():
    """C3-10: a seed of the locked list with no first-attempt run (every candidate ngoai_bang, not
    run) is reported with n = 0 and rate None (JSON null), not left out."""
    ev = [dict(controller='ADRC', ga_seed=1, attempt=1, completed='true', status='ok')] * 10
    ev += [dict(controller='ADRC', ga_seed=1, attempt=1, completed='', status='run_error'),
           dict(controller='ADRC', ga_seed=1, attempt=2, completed='true', status='ok')]
    ev += [dict(controller='ADRC', ga_seed=3, attempt=1, completed='', status='ngoai_bang')] * 4
    r = s4.seed_error_rates(ev, 'ADRC', seeds=[1, 2, 3])
    assert list(r) == [1, 2, 3]
    assert r[2] == r[3] == dict(rate=None, n=0, over_10pct=False)
    assert r[1]['n'] == 11 and r[1]['rate'] == pytest.approx(1 / 11)
    assert json.loads(json.dumps(r))['2']['rate'] is None
    assert list(s4.seed_error_rates(ev, 'ADRC', seeds=[2])) == [1, 2]   # a seed in evals is still reported
    assert set(s4.seed_error_rates(ev, 'ADRC')) == {1}                  # without seeds: as before


def test_seed_with_only_ngoai_bang_candidates_is_reported(monkeypatch):
    """C3-10: a seed whose candidates are all outside the LADRC triangle runs nothing (no evals.csv
    row, ngoai_bang in history); seed_error_rates(evals, ctrl, [seed]) still reports it, n = 0."""
    calls = []
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a, **k: calls.append(a))
    ev = s4.Evaluator(None, 'x.dll', 'ADRC', [0.2, 0.5], [0.4, 0.6], 'w')
    dom = [dict(d) for d in DOM_ADRC7]
    dom[0]['L'], dom[0]['H'] = 150.0, 190.0                    # omega_c_xy: every candidate has xy sum >= 230
    dom[1]['L'], dom[1]['H'] = 40.0, 48.0                      # omega_o_xy
    hist, hv = [], []
    s4.run_seed(ev, dom, 1, 8, 2, (s4.D, s4.HV_REF_F2), hist, hv, log=lambda *_: None)
    assert calls == [] and ev.evals == []
    assert hist and all(h['status'] == 'ngoai_bang' for h in hist)
    assert s4.ngoai_bang_counts(hist, 'ADRC') == {1: len(hist)}
    assert s4.seed_error_rates(ev.evals, 'ADRC') == {}
    assert s4.seed_error_rates(ev.evals, 'ADRC', [1]) == {1: dict(rate=None, n=0, over_10pct=False)}


@pytest.mark.parametrize('bad', [None, '', float('nan'), float('inf'), float('-inf'), 'x'])
def test_v76_tv_penalty_before_score(monkeypatch, bad):
    clean = R()
    missing = R(tv=bad)
    if bad is None:
        del missing['tv_duty']
    rows = iter([clean, missing])
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *args: (next(rows), None))
    monkeypatch.setattr(s3, 'run_in_new_process', lambda *args: pytest.fail('unexpected diagnosis'))
    score = s4.score

    def check_score(runs, error):
        first, second = [r for _, _, r in runs]
        assert first['pen_tv_duty'] == 0
        assert (second['status'], second['tv_duty'], second['pen_tv_duty']) == ('ok', 1e6, 1)
        return score(runs, error)

    monkeypatch.setattr(s4, 'score', check_score)
    ev = s4.Evaluator(None, 'x.dll', 'PID', [.2, .5], [.5], 'w')
    s = ev.candidate(G_PID, 1, 1, 0)
    assert [r['attempt'] for r in ev.evals] == [1, 1]
    assert s == score([(.5, .2, clean), (.5, .5, missing)], False)
    assert (s['status'], s['f1'], s['f2'], s['g1']) == ('ok', clean['e_perp_max'], 1e6, 1)
    assert all(s[f'g{i}'] <= 0 for i in range(2, 6))
    assert (s['n_run_error'], s['n_pen_runs'], s['pen_f1']) == (1, 1, 0)
    assert (ev.evals[1]['tv_duty'], ev.evals[1]['pen_tv_duty']) == (1e6, 1)
    assert all(ev.evals[1]['pen_' + k] == 0 for k in s4.PEN_KEYS if k != 'tv_duty')


def test_v76_penalty_flags_count_once_per_first_attempt():
    base = dict(R(), controller='PID', ga_seed='1', attempt='1', pen_tv_duty='0')
    flagged = dict(base, pen_tv_duty='1', pen_e_bao_max='1', status='track_err')
    rows = [base, flagged, dict(flagged, completed='inconclusive'), dict(base, status='run_error'),
            dict(flagged, attempt='2')]
    assert s4.seed_error_rates(rows, 'PID')[1] == dict(n=4, rate=.75, over_10pct=True)
    s = s4.score([(.5, .2, base), (.5, .5, flagged)], False)
    assert (s['g1'], s['f2'], s['n_pen_runs'], s['n_run_error']) == (1, 1e6, 1, 1)
    assert s['g4'] == (1e6 - s4.D) / s4.D


def test_v76_mu_rule_rejects_flagged_screening_run(tmp_path):
    def mod(r):
        r['pen_e_trk_max'] = int((r['point_id'], r['v'], r['mu']) == (1, .5, .6))
    d = _s03_dir(tmp_path, _runs(mod))
    decision, report = s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [.4, .5, .6])
    assert decision == 'all' and report['points_failing'] == 1
    assert (report['first'][0]['point_id'], report['first'][0]['v']) == ('1', .5)


def test_v76_s3_counts_classifiable_sets(monkeypatch):
    rows = iter([R(), R(bao=None)])
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *args: (next(rows), None))
    ev = s4.Evaluator(None, 'x.dll', 'ADRC', [.2], [.5], 'w')
    nodes = {k: [v, v] for k, v in G_ADRC.items()}
    nodes['omega_c_xy'] = [G_ADRC['omega_c_xy'], 150.]
    p = P(.02, 5., x=list(G_ADRC.values()))
    points, report = s4.control_comparison(ev, nodes, np.array([[0.] * 7, [.1] * 7, [1.] * 7]), [p], p['x'])
    assert [r['classifiable'] for r in points] == [True, False, True]
    assert (report['n3'], report['n_unclassified'], report['n_outside_triangle']) == (2, 1, 1)


def test_v76_clean_score_and_csv(tmp_path, monkeypatch):
    states = dict(g3_state='dat', g4_state='chua_ket_luan', g5_state='khong_dat')
    row = dict(R(), **states)
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *args: (row, None))
    ev = s4.Evaluator(None, 'x.dll', 'PID', [.2], [.5], 'w')
    s = ev.candidate(G_PID, 1, 1, 0)
    assert s == dict(f1=.02, f2=5., g1=0., g2=(.02-.1)/.1, g3=(.03-.1)/.1,
                     g4=(.04-.1)/.1, g5=(2.-7.5)/7.5, status='ok', n_runs=1, n_false=0,
                     n_inconclusive=0, n_track_err=0, n_run_error=0, pen_f1=0, n_pen_runs=0)
    path = tmp_path / 'evals.csv'
    s4.write_rows(path, ev.evals, s4.EVAL_COLS)
    [saved] = s4.read_csv(path)
    expected = dict(controller='PID', ga_seed='1', gen='1', cand_id='0', attempt='1', v='0.2', mu='0.5',
                    **{k: str(v) for k, v in row.items()}, **dict.fromkeys(s4.PEN_COLS, '0'))
    assert saved == {k: expected.get(k, '') for k in s4.EVAL_COLS}
    assert {k: saved[k] for k in states} == states


def test_v76_failed_gate_states_reach_evals(tmp_path, monkeypatch):
    def fail(*args):
        raise RuntimeError('no scored frames')

    monkeypatch.setattr(s4, 'run_gate', fail)
    monkeypatch.setattr(s3, 'run_in_new_process', fail)
    ev = s4.Evaluator(None, 'x.dll', 'PID', [.2], [.5], str(tmp_path))
    raw, log = s4.safe_run_gate(None, ev.path, 'PID', G_PID, .2, .5)
    keys = ('g3_state', 'g4_state', 'g5_state')
    assert raw['status'] == 'run_error' and log is None
    assert [raw[k] for k in keys] == ['chua_ket_luan'] * 3
    score = ev.candidate(G_PID, 1, 1, 0)
    assert score['n_run_error'] == 1
    path = tmp_path / 'evals.csv'
    s4.write_rows(path, ev.evals, s4.EVAL_COLS)
    rows = s4.read_csv(path)
    assert [(r['attempt'], r['status']) for r in rows] == [('1', 'run_error'), ('2', 'diagnosis_failed')]
    for r in rows:
        assert [r[k] for k in keys] == ['chua_ket_luan'] * 3
        assert all(r[k] == '1' for k in s4.PEN_COLS)


@needs_dll
def test_v76_missing_gate_maximum_keeps_frame_state(monkeypatch):
    evaluate = s4.oge.evaluate_fig8

    def without_maximum(*args, **kwargs):
        summary, samples, frames = evaluate(*args, **kwargs)
        del summary['e_bao_max']
        return summary, samples, frames

    monkeypatch.setattr(s4.oge, 'evaluate_fig8', without_maximum)
    fw = fwsim.FirmwareSim(_DLL)
    row, log = s4.safe_run_gate(fw, s4.o1.Path8(), 'PID', s3.defaults(fw, 'PID'), .2, .5)
    assert row['status'] == 'ok' and log is not None
    prepared = s4.apply_run_penalties(row)
    assert (prepared['e_bao_max'], prepared['pen_e_bao_max'], prepared['g4_state']) == (1e6, 1, 'dat')
    score = s4.score([(.5, .2, prepared)], False)
    assert score['g4'] > 0 and score['g1'] == 0 and score['n_run_error'] == 1


def test_hypervolume_reference_d_800():
    """S04 v6.8 section 4.2: the reference is fixed at (D; 800 1/s); a point on or beyond it adds 0
    and is counted in n_nd_on_or_beyond_ref."""
    assert s4.HV_REF_F2 == 800.0
    ref = (s4.D, s4.HV_REF_F2)
    assert s4.hypervolume([P(s4.D, 1.0)], ref) == (0.0, 1)                 # f1 = D exactly adds 0, counted
    assert s4.hypervolume([P(0.05, 800.0)], ref) == (0.0, 1)
    hv, out = s4.hypervolume([P(0.05, 800.0 - 1e-9)], ref)
    assert out == 0 and hv > 0
    hv, out = s4.hypervolume([P(s4.D - 1e-12, 5.0)], ref)
    assert out == 0 and hv > 0
    hv, out = s4.hypervolume([P(0.02, 100.0), P(s4.D, 50.0), P(0.01, 800.0)], ref)
    assert hv == pytest.approx((s4.D - 0.02) * 700.0) and out == 2


def test_mu_rule_reads_the_gate_state_columns(tmp_path):
    """S04 v6.7 9.7: the mu rule compares the gate state columns g3_state .. g5_state of
    sealed/runs.csv; a state that is the same at the three mu satisfies the rule whatever it is; a
    non-run_error row without a state column stops the script. S04 v6.8: no S03 y3_reference read."""
    for name, st in (('a', dict(g4_state='khong_dat')), ('b', dict(g5_state='chua_ket_luan'))):
        def mod(r, st=st):
            if r['point_id'] == 1:
                r.update(st)
        d = _s03_dir(tmp_path / name, _runs(mod))
        dec, _ = s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
        assert dec == 'mid', name                                   # the same state at the three mu passes

    def mod(r):                                                     # (c) no g5_state column at all
        r.pop('g5_state')
    d = _s03_dir(tmp_path / 'c', _runs(mod))
    with pytest.raises(SystemExit, match='g5_state'):
        s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])

    def mod(r):                                                     # (d) a state text that is not a state
        if r['point_id'] == 1 and r['mu'] == 0.5:
            r.update(g3_state='x')
    d = _s03_dir(tmp_path / 'd', _runs(mod))
    with pytest.raises(SystemExit, match='g3_state'):
        s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    d = _s03_dir(tmp_path / 'e', _runs())                           # (e) meta.yaml without y3_reference
    mt = d / 'meta.yaml'
    mt.write_text('\n'.join(l for l in mt.read_text(encoding='utf-8').splitlines()
                            if not l.startswith('y3_reference:')) + '\n', encoding='utf-8')
    dec, _ = s4.mu_rule(str(d), 'PID', list(s3.SPEEDS), [0.4, 0.5, 0.6])
    assert dec == 'mid'


def test_judge_reads_the_gate_state_columns():
    """S04 v6.2 section 6 (v6.7 9.7): a change of the G3, G4 or G5 gate state against factor 1.0
    makes the sensitivity row 'sensitive'."""
    def J(k, **kw):
        return dict(dict(v=0.2, mu=0.5, r_factor=k, completed='true', e_perp_max=0.03,
                         g3_state='dat', g4_state='dat', g5_state='dat'), **kw)
    assert s4.judge([J(1.0), J(0.8), J(1.2)], 'r_factor') == (False, [])
    for c, st in (('g3', 'khong_dat'), ('g4', 'chua_ket_luan'), ('g5', 'khong_dat')):
        sens, why = s4.judge([J(1.0), J(0.8, **{f'{c}_state': st})], 'r_factor')
        assert sens is True and any(f'{c.upper()} state dat -> {st}' in w for w in why)
    row = J(0.8)
    del row['g5_state']
    with pytest.raises(KeyError):
        s4.judge([J(1.0), row], 'r_factor')


def test_three_mu_findings_read_states_not_maxima():
    """S04 v6.2 section 6 (v6.7 9.7): a three-mu run passes only with status ok and the five gate
    states dat, read from the state columns — a maximum above its threshold with states dat passes,
    a state not dat with every maximum below does not."""
    def T(**kw):
        return dict(dict(controller='PID', v=0.2, mu=0.4, status='ok', completed='true', e_perp_max=0.03,
                         e_trk_max=0.03, e_bao_max=0.03, e_theta_cmd_max_deg=2.0, g1_state='dat',
                         g2_state='dat', g3_state='dat', g4_state='dat', g5_state='dat'), **kw)
    assert s4.three_mu_findings([T()], 'PID') == []
    f = s4.three_mu_findings([T(g3_state='chua_ket_luan')], 'PID')
    assert len(f) == 1 and 'G3 chua_ket_luan' in f[0]
    assert s4.three_mu_findings([T(e_perp_max=0.2)], 'PID') == []    # the state column decides, not the max
    row = T()
    del row['g5_state']
    f = s4.three_mu_findings([row], 'PID')
    assert len(f) == 1 and 'G5 missing' in f[0]
    assert len(s4.three_mu_findings([T(status='run_error')], 'PID')) == 1
    assert s4.three_mu_findings([dict(T(), controller='ADRC')], 'PID') == []


_DIG = {'t': ['float64', [3], 'ab' * 32]}   # a fixed log digest the stubbed runs share (C3-46)


def _fake_post(tmp_path, monkeypatch, gains=G_PID, ctrl='PID', eval_mu=(0.5,), levels=(0.4, 0.5, 0.6),
               tool_check=False, mu3_mod=None, sens_mod=None, det_mod=None, evals_mod=None,
               use_real_determinism=False, sel_extra=None):
    """The real s4.post through s4.main() without a DLL: GA outputs (lock.yaml with the REAL fingerprint
    and the real S03 fixture, selected.csv with one send_to_HIL row, evals.csv attempt-1 rows with a
    valid log_sha256) and every sim call is stubbed; write_root_meta and log_phase run for real.
    mu3_mod(row, v, mu) modifies a three-mu run row; sens_mod(row, kind, factor, v, mu) modifies a
    b0/R run row; det_mod(jobs, res) -> res replaces the new-process result list (C3-46),
    unless use_real_determinism leaves the launcher in place;
    evals_mod(rows) -> rows replaces the GA evals rows before they are written. Returns (return code,
    notes.json, out, selected.csv bytes before post)."""
    out = tmp_path / 'run'
    out.mkdir(parents=True)
    dll = tmp_path / 'fake.dll'
    dll.write_bytes(b'fake dll')
    runs = None if tool_check else [dict(controller=ctrl, v=0.2, mu=0.5)]
    s03 = _s03_dir(tmp_path, runs=runs, trial=tool_check, mu=levels, dll=str(dll))
    speeds = [0.2, 0.5]
    lock = dict(common=dict(tool_check=tool_check, s03_run=str(s03),
                            fingerprint=s4.fingerprint(str(dll), str(s03), unsealed=not tool_check),
                            unsealed=not tool_check, s03_source_diff=[]),
                s03_mu_levels=list(levels),
                controllers={ctrl: dict(eval_mu=list(eval_mu), speeds=speeds)})
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    s3.write_csv(str(out / 'selected.csv'),
                 [dict(kind='send_to_HIL', controller=ctrl, ga_seed=1, feasible='true', gen=1, cand_id=0,
                       f1=0.03, f2=5.0, **{n: repr(float(v)) for n, v in gains.items()}, **(sel_extra or {}))])
    erows = [dict(controller=ctrl, ga_seed=1, gen=1, cand_id=0, v=v, mu=mu, attempt=1,
                  log_sha256=s4.digest_sha(_DIG))
             for mu in eval_mu for v in speeds]
    if evals_mod:
        erows = evals_mod(erows)
    s3.write_csv(str(out / 'evals.csv'), erows)

    def row(**kw):
        return dict(dict(status='ok', completed='true', e_perp_max=0.03, tv_duty=5.0, e_trk_max=0.03,
                         e_bao_max=0.03, e_theta_cmd_max_deg=2.0,
                         **{f'{c}_state': 'dat' for c in s4.og.CONDS}), **kw)

    def fake_safe(fw, path, c, g, v, mu):
        r = row()
        if mu3_mod:
            mu3_mod(r, v, mu)
        return r, None

    def fake_custom(fw, path, c, g, v, mu, **kw):
        r = row()
        if sens_mod:
            for kind in ('b0_factor', 'r_factor'):
                if kind in kw:
                    sens_mod(r, kind, kw[kind], v, mu)
        return r, None, {}, dict(motor_R=1.0), dict(motor_R=1.0)

    def fake_new(dll_, jobs, work):
        res = [dict(key=(c, v, mu), digest=dict(_DIG)) for c, _, v, mu in jobs]
        return det_mod(jobs, res) if det_mod else res

    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll_: None)
    if not use_real_determinism:
        monkeypatch.setattr(s4, 'run_determinism', fake_new)
    monkeypatch.setattr(s4, 'run_custom', fake_custom)
    monkeypatch.setattr(s3, 'safe_run', fake_safe)
    sel = (out / 'selected.csv').read_bytes()
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'post', '--out', str(out), '--dll', str(dll)])
    rc = s4.main()
    notes = json.load(open(out / 'post_checks' / 'notes.json', encoding='utf-8'))
    return rc, notes, out, sel


class _Reached(Exception):
    """s4.run_seed was entered: every input gate before it passed (C3-41/42/44)."""


def _run_main(monkeypatch, tmp_path, d, phase='trial', ctrl='PID', tool_check=True, extra=()):
    """Run s4.main() on an S03 fixture with a fake dll file and FirmwareSim stub (kep_cols = 7), and
    run_seed stubbed to raise _Reached. 'Accepted' = pytest.raises(_Reached); 'refused' =
    pytest.raises(SystemExit) (and no lock.yaml under out for a trial). For --phase main the caller
    writes the lock by hand with _lock AFTER the tampering, so the fingerprint comparison cannot be
    what refuses (C3-41)."""
    fake = tmp_path / 'fake.dll'
    fake.write_bytes(b'fake dll')
    out = tmp_path / 'out'
    fw = types.SimpleNamespace(kep_cols=7, build_info={'esp32': {'dirty': False}})
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: fw)
    monkeypatch.setattr(s4, 'run_seed',
                        lambda *a, **k: (_ for _ in ()).throw(_Reached()))
    argv = ['s04_ga.py', '--t-ga-hours', '2', '--t-s3-hours', '1', '--phase', phase, '--controller', ctrl, '--s03', str(d), '--dll', str(fake),
            '--out', str(out)]
    if tool_check:
        argv += ['--tool-check', '--pop', '4', '--gen-base', '1', '--gen-max', '1']
    else:
        pre = tmp_path / 'pre.json'
        pre.write_text(json.dumps({k: 'checked' for k in s4.PRECONDITIONS}), encoding='utf-8')
        argv += ['--s03-unsealed', '--preconditions', str(pre)]
    monkeypatch.setattr(sys, 'argv', argv + list(extra))
    return s4.main()


def _c3_lock(out, s03, tool_check, ctrl='PID', dll=None):
    """A lock.yaml as the trial of this script writes it, for --phase main tests: the REAL fingerprint
    and domain of <s03>, computed now (write it AFTER any tampering so the fingerprint comparison is
    not what refuses, C3-41/C3-44)."""
    out.mkdir(parents=True, exist_ok=True)
    dll = dll or _DLL
    fp = s4.fingerprint(str(dll), str(s03), unsealed=not tool_check)
    dom = s4.read_domain(str(s03), ctrl)
    src = dict(nguon_mien='W', ly_do=s4.gain_table.TABLE_VERSION)
    lock = dict(common=dict(tool_check=tool_check, s03_run=os.path.abspath(str(s03)), fingerprint=fp, T_GA=1,
                            s03_mu_levels=[0.4, 0.5, 0.6], unsealed=not tool_check, s03_source_diff=[]),
                s03_mu_levels=[0.4, 0.5, 0.6], rule=s4.SELECTION_RULE, pymoo='0',
                controllers={ctrl: dict(tool_check=tool_check, domain=dom,
                                        s03_run=os.path.abspath(str(s03)), speeds=list(s3.SPEEDS),
                                        eval_mu=[0.5], mu_decision='mid', mu_rule_report={}, trial_elapsed_s=1, T_GA=1,
                                        pop=(4 if tool_check else s4.POP), n_gen=(1 if tool_check else s4.GEN_BASE),
                                        gen_rule=(dict(base=1, max=1) if tool_check else
                                                  dict(base=s4.GEN_BASE, max=s4.GEN_MAX)),
                                        seeds=([1] if tool_check else list(s4.SEEDS)),
                                        preconditions=({k: 'checked' for k in s4.PRECONDITIONS}
                                                       if not tool_check else {}),
                                        hv_ref=[s4.D, s4.HV_REF_F2], **src)})
    if not tool_check:
        other = 'ADRC' if ctrl == 'PID' else 'PID'
        lock['controllers'][other] = dict(lock['controllers'][ctrl], domain=s4.read_domain(str(s03), other))
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    return lock


class _OpenSpy:
    """Wraps builtins.open AND os.open; after the real call records the opened TARGET: the real path of
    the name and the (st_dev, st_ino) of the opened descriptor. Assertions use the opened target,
    never only the name (C3-44: a hard link may carry the expected name but open another file)."""

    def __init__(self, monkeypatch):
        import builtins
        self.seen = []                                  # real paths and (st_dev, st_ino) pairs
        real_open, real_osopen = builtins.open, os.open

        def spy(f, *a, **kw):
            fh = real_open(f, *a, **kw)
            self._rec(f, fh)
            return fh

        def ospy(f, *a, **kw):
            fd = real_osopen(f, *a, **kw)
            self._rec(f, fd)
            return fd

        monkeypatch.setattr(builtins, 'open', spy)
        monkeypatch.setattr(os, 'open', ospy)

    def _rec(self, name, fh):
        try:
            if isinstance(name, (str, bytes, os.PathLike)):
                self.seen.append(os.path.normcase(os.path.realpath(name)))
        except (OSError, TypeError, ValueError):
            pass
        try:
            st = os.fstat(fh if isinstance(fh, int) else fh.fileno())
            self.seen.append((st.st_dev, st.st_ino))
        except (OSError, TypeError, ValueError, AttributeError):
            pass

    def opened(self, path):
        st = os.stat(path)
        return ((st.st_dev, st.st_ino) in self.seen or
                os.path.normcase(os.path.realpath(path)) in self.seen)

    def under(self, dirpath):
        root = os.path.normcase(os.path.realpath(dirpath))
        return any(isinstance(x, str) and x.startswith(root + os.sep) for x in self.seen)


@pytest.mark.parametrize('case', 'abcdefg')
def test_post_three_mu_findings_wait_for_liam(tmp_path, monkeypatch, case):
    """C3-8: a run of the three-mu check not passing G1-G5 (three mu levels, check done) is listed in
    post_checks/notes.json cho_liam with the pre-HIL failures, and post returns 2 (no reselection:
    the selected gains are kept, never chosen again here)."""
    if case == 'a':
        rc, notes, out, sel = _fake_post(
            tmp_path / 'a', monkeypatch,
            mu3_mod=lambda r, v, mu: r.update(g4_state='khong_dat') if (mu, v) == (0.4, 0.2) else None)
        assert rc == 2                                                  # Codex C3-8 (old code: 0)
        assert notes['cho_liam'] == [dict(controller='PID', check='three_mu', lan_thu=1,      # V7-8: post_checks carry lan_thu
                                        reasons=notes['notes']['PID three_mu']['findings'])]
        assert len(notes['cho_liam'][0]['reasons']) == 1
        assert 'mu=0.4' in notes['cho_liam'][0]['reasons'][0]
        assert 'G4 khong_dat' in notes['cho_liam'][0]['reasons'][0]
        assert notes['notes']['PID three_mu']['done'] is True
        assert notes['notes']['PID pre_hil']['ok'] is True
        assert 'cho_liam_note' in notes
        assert (out / 'selected.csv').read_bytes() == sel               # no reselection
    elif case == 'b':
        rc, notes, _, _ = _fake_post(tmp_path / 'b', monkeypatch)
        assert rc == 0 and notes['cho_liam'] == []
    elif case == 'c':
        rc, notes, _, _ = _fake_post(
            tmp_path / 'c', monkeypatch,
            mu3_mod=lambda r, v, mu: r.update(g5_state='chua_ket_luan') if mu == 0.6 else None)
        assert rc == 2
        cl = [c for c in notes['cho_liam'] if c['check'] == 'three_mu']
        assert len(cl) == 1 and cl[0]['reasons']
    elif case == 'd':
        rc, notes, _, _ = _fake_post(
            tmp_path / 'd', monkeypatch,
            mu3_mod=lambda r, v, mu: r.update(status='track_err') if (mu, v) == (0.6, 0.5) else None)
        assert rc == 2
        assert any(c['check'] == 'three_mu' for c in notes['cho_liam'])
    elif case == 'e':
        # the GA already evaluated three mu: no three-mu check at all
        rc, notes, _, _ = _fake_post(
            tmp_path / 'e', monkeypatch, eval_mu=(0.4, 0.5, 0.6),
            mu3_mod=lambda r, v, mu: r.update(g4_state='khong_dat') if (mu, v) == (0.4, 0.2) else None)
        assert rc == 0 and notes['cho_liam'] == []
        assert 'PID three_mu' not in notes['notes']
    elif case == 'f':
        # a tool check on an S03 run with one mu level: the check was NOT done (unchanged path)
        rc, notes, _, _ = _fake_post(
            tmp_path / 'f', monkeypatch, levels=(0.5,), tool_check=True,
            mu3_mod=lambda r, v, mu: r.update(g4_state='khong_dat'))
        assert rc == 0 and notes['cho_liam'] == []
        assert notes['notes']['PID three_mu']['done'] is False
    else:  # g: the selected gains outside the range table (kp_wz 7.26 > the v4 ceiling 7.25)
        rc, notes, _, _ = _fake_post(tmp_path / 'g', monkeypatch, gains=dict(G_PID, kp_wz=7.26))
        assert rc == 2                                                  # as before this change
        cl = notes['cho_liam']
        assert len(cl) == 1 and cl[0]['check'] == 'pre_hil' and cl[0]['reasons']


def test_pre_hil_check():
    """S04 v6.8 section 6: range table and (LADRC) triangle on the float32 values before HIL, plus the
    spectral radius of the linear sub-model (tools/mo_hinh_con.py, report only) with the kept states."""
    mh = s4.mo_hinh_con
    ph = s4.pre_hil_check('PID', G_PID)
    assert ph['ok'] is True and ph['in_table'] is True and ph['in_triangle'] is None
    assert ph['spectral_radius'] == mh.ban_kinh_pho('PID', G_PID) and ph['spectral_radius_state'] == 'on_dinh'
    assert ph['spectral_radius_states'] == list(mh.TEN['PID']) and ph['spectral_radius_dropped'] == []
    m = ph['spectral_radius_model']
    assert (m['G'], m['tau'], m['T'], m['b0'], m['module']) == (mh.G_MAC_DINH, mh.TAU, mh.T_TICK, None,
                                                              'tools/mo_hinh_con.py')
    assert m['sha256'] == s4.s3.sha256_file(os.path.join(s4._TOOLS, 'mo_hinh_con.py'))
    assert 'report only' in ph['spectral_radius_note']
    ph = s4.pre_hil_check('PID', dict(G_PID, pos_kp=0.0004, pos_ki=3.0))   # pos_kp at its lower bound (AGV 1882010)
    assert ph['ok'] is True and ph['spectral_radius_state'] == 'khong_on_dinh'  # report only: ok unchanged
    ph = s4.pre_hil_check('PID', dict(G_PID, kp_wz=7.26))
    assert ph['ok'] is False and ph['in_table'] is False and ph['table_violations']
    ph = s4.pre_hil_check('ADRC', dict(G_ADRC, omega_c_xy=150.0, omega_o_xy=48.0))
    assert ph['ok'] is False and ph['in_table'] is True and ph['in_triangle'] is False
    ph = s4.pre_hil_check('ADRC', G_ADRC)
    assert ph['ok'] is True and ph['in_triangle'] is True
    assert ph['spectral_radius'] == mh.ban_kinh_pho('ADRC', G_ADRC)
    assert ph['spectral_radius_model']['b0'] == mh.B0_XY
    assert s4.submodel_spectral_radius('PID', G_PID) == mh.ban_kinh_pho('PID', G_PID)
    assert s4.submodel_spectral_radius('PID', {k: v for k, v in G_PID.items() if k != 'k_psi'}) is None


def test_delay_steps():
    """S04 v6.8 section 6: the io_delay_ms values of the loop-delay variant and their rule text."""
    assert s4.delay_steps(None)[0] == [1, 2]
    assert s4.delay_steps(2.0)[0] == [2]
    assert s4.delay_steps(1.9999999995)[0] == [2]                    # within 1e-9 ms of a whole number
    assert s4.delay_steps(2.0000000005)[0] == [2]
    assert s4.delay_steps(1.4)[0] == [1, 2]                          # rounding down and up
    assert s4.delay_steps(0.3)[0] == [0, 1]
    assert s4.delay_steps(2.000001)[0] == [2, 3]
    assert s4.delay_steps(0)[0] == [0]
    for bad in (float('nan'), float('inf'), -1.0):
        with pytest.raises(SystemExit, match='io-delay-ms'):
            s4.delay_steps(bad)
    for x in (None, 2.0, 1.4, 0.3, 0):
        steps, rule = s4.delay_steps(x)
        assert steps and isinstance(rule, str) and rule


@pytest.mark.parametrize('ph', ('trial', 'main', 'post'))
def test_io_delay_only_with_sens_after(tmp_path, monkeypatch, ph):
    """S04 v6.8 section 6: --io-delay-ms belongs to --phase sens_after only."""
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', ph, '--out', str(tmp_path / 'o'),
                                      '--io-delay-ms', '1.4'])
    with pytest.raises(SystemExit, match='io-delay-ms only with --phase sens_after'):
        s4.main()


def test_run_gate_stops_on_another_slip_omega_s(monkeypatch):
    """S04 v6.14 section 6 / S03 v8.12 section 8 condition 12: the GA condition is slip_omega_s 0.33, slip_nsub 7
    and io_delay_ms 0; another plant slip_omega_s or slip_nsub stops as a tool error, also through safe_run_gate.
    03/12 (L196): was slip_omega_s 0.1 (v6.8 / v8.6), no slip_nsub condition."""
    assert (s4.GA_IO_DELAY_MS, s4.GA_SLIP_OMEGA_S, s4.GA_SLIP_NSUB) == (0, 0.33, 7)
    p = fwsim.MecanumParams()
    assert (p.slip_omega_s, p.slip_nsub) == (s4.GA_SLIP_OMEGA_S, s4.GA_SLIP_NSUB)    # the default plant is the GA one
    for bad in (dict(slip_omega_s=0.2, slip_nsub=7), dict(slip_omega_s=0.1, slip_nsub=7),
                dict(slip_omega_s=0.33, slip_nsub=None), dict(slip_omega_s=0.33, slip_nsub=2)):
        monkeypatch.setattr(s4.fwsim, 'plant_params',
                            lambda a, bad=bad: types.SimpleNamespace(lx=0.1, ly=0.1, **bad))
        with pytest.raises(s3.S03Stop, match='slip_omega_s'):
            s4.run_gate(None, None, 'PID', G_PID, 0.2, 0.5)
        with pytest.raises(s3.S03Stop, match='slip_omega_s'):
            s4.safe_run_gate(None, None, 'PID', G_PID, 0.2, 0.5)


@needs_dll
def test_run_gate_runs_the_ga_condition(monkeypatch):
    """S04 v6.14 section 6: run_gate simulates with io_delay_ms = 0, slip_omega_s = 0.33, slip_nsub 7 (03/12; was 0.1) (the GA
    condition), explicit in the fwsim.simulate call."""
    fw = fwsim.FirmwareSim(_DLL)
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    import o1_feasibility as o1
    seen = []
    real = s4.fwsim.simulate

    def spy(fw_, sp, dur, params=None, **kw):
        seen.append((kw.get('io_delay_ms'), params.slip_omega_s, params.slip_nsub))
        return real(fw_, sp, dur, params=params, **kw)
    monkeypatch.setattr(s4.fwsim, 'simulate', spy)
    s4.run_gate(fw, o1.Path8(), 'PID', s3.defaults(fw, 'PID'), 0.2, 0.436)
    assert seen == [(0, 0.33, 7)]                       # 03/12: was [(0, 0.1)]


@needs_dll
def test_run_custom_gate_states_and_io_delay():
    """S04 v6.7 9.7 / v6.8 6: run_custom io_delay_ms = 0 gives the same log as s03_doe.run_one and
    the gate state columns of o1_gate.gate; io_delay_ms = 2 gives another log with valid states."""
    fw = fwsim.FirmwareSim(_DLL)
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    import o1_feasibility as o1
    path, g = o1.Path8(), s3.defaults(fw, 'PID')
    a, la = s3.run_one(fw, path, 'PID', g, 0.2, 0.436)
    res, log, back, before, after = s4.run_custom(fw, path, 'PID', g, 0.2, 0.436)
    assert s3.log_digest(log) == s3.log_digest(la)
    assert all(res[f'{c}_state'] == a[f'{c}_state'] for c in s4.og.CONDS)
    assert (res['e_perp_max'], res['tv_duty'], res['e_bao_max']) == (a['e_perp_max'], a['tv_duty'],
                                                                   a['e_bao_max'])
    assert before == after                                          # no plant variant asked for
    res2, log2, *_ = s4.run_custom(fw, path, 'PID', g, 0.2, 0.436, io_delay_ms=2)
    assert s3.log_digest(log2) != s3.log_digest(log)
    assert all(res2[f'{c}_state'] in s4.og.STATES for c in s4.og.CONDS)


# ── S04 v6.7 section 8 / 9.6, v6.8 (sealed inputs, classify, kep, spectral radius, plant) ──

def test_v67_read_domain_reads_the_sealed_levels_only(tmp_path):
    """S04 v6.7 9.6: the domain comes from sealed/levels_sangloc.csv only; the public levels.csv is
    ignored (other numbers) and may be absent; no sealed file -> sys.exit (an S03 run before v8.5)."""
    d = _s03_dir(tmp_path)
    dom = s4.read_rsm_domain(str(d), 'PID')
    with open(d / 'levels.csv', 'w', newline='') as f:                 # a public file with other numbers
        w = csv.writer(f)
        w.writerow(['controller', 'factor', 'L', 'H', 'centre', 'scale', 'default', 'rule_note'])
        for c in s3.CONTROLLERS:
            for n in s3.FACTORS[c]:
                w.writerow([c, n, 9.0, 99.0, '', 'lin', '', ''])
    assert s4.read_rsm_domain(str(d), 'PID') == dom                        # the sealed values, not 9..99
    os.remove(str(d / 'levels.csv'))
    assert s4.read_rsm_domain(str(d), 'PID') == dom                        # no public file at all
    d2 = _s03_dir(tmp_path / 'm', sealed_levels=False)
    with pytest.raises(SystemExit, match='sealed/levels_sangloc.csv'):
        s4.read_rsm_domain(str(d2), 'PID')
    with pytest.raises(SystemExit, match='sealed/levels_sangloc.csv'):
        s4.domain_source(str(d2), 'PID')


@pytest.mark.parametrize('upd', [dict(nguon_mien=''), dict(nguon_mien='khac')])
def test_v67_nguon_mien_must_be_one_known_value(tmp_path, upd):
    """S04 v6.7 9.6: nguon_mien empty or unknown stops; a mixed domain stops too."""
    d = _s03_dir(tmp_path)
    _edit_levels(d, **upd)
    for f in (s4.read_rsm_domain, s4.domain_source):
        with pytest.raises(SystemExit, match='nguon_mien'):
            f(str(d), 'PID')
    d2 = _s03_dir(tmp_path / 'x')
    _edit_levels(d2, mod=lambda r: r.update(nguon_mien='du_phong')
                 if (r['controller'], r['factor']) == ('PID', 'kp_xy') else None)
    with pytest.raises(SystemExit, match='nguon_mien'):
        s4.read_rsm_domain(str(d2), 'PID')


def test_v67_domain_source(tmp_path):
    """domain_source: the identical nguon_mien and the unique non-empty ly_do joined by ' | '."""
    d = _s03_dir(tmp_path)
    assert s4.domain_source(str(d), 'PID') == dict(nguon_mien='sang_loc', ly_do='')
    d = _s03_dir(tmp_path / 'a', ly_do='sang loc 1')
    assert s4.domain_source(str(d), 'ADRC') == dict(nguon_mien='sang_loc', ly_do='sang loc 1')
    _edit_levels(d, mod=lambda r: r.update(ly_do='a' if r['factor'] == 'kp_xy' else
                                           ('b' if r['factor'] == 'ki_xy' else '')))
    assert s4.domain_source(str(d), 'PID') == dict(nguon_mien='sang_loc', ly_do='a | b')


def _tran_levels(tmp_path, ctrl='PID', name='pos_kp', b=None, bn=None, h=None,
                 h_nguon='trần bảng chặn'):
    """du_phong levels with <name> at H = T (the table ceiling), b_n = H, b within TRAN_RTOL of T."""
    T = s4.V87_CEILINGS[ctrl][s3.FACTORS[ctrl].index(name)]
    if b is None:
        b = repr(math.nextafter(T, 0.0))
    d = _s03_dir(tmp_path, nguon_mien='du_phong')
    _edit_levels(d, mod=lambda r: r.update(H=repr(h if h is not None else T), b=b,
                                           b_n=repr(bn if bn is not None else T),
                                           H_nguon=h_nguon)
                 if (r['controller'], r['factor']) == (ctrl, name) else None)
    return d, T


def _sweep(d, ctrl, name, rows):
    """A public sweep.csv: rows = (value, v, tran)."""
    with open(d / 'sweep.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['controller', 'factor', 'value', 'v', 'tran'])
        for val, v, tr in rows:
            w.writerow([ctrl, name, val, v, tr])


@pytest.mark.parametrize('ctrl, name', [('PID', 'pos_kp'), ('ADRC', 'omega_c_xy')])
@pytest.mark.parametrize('b', ['199.9999999', None])
def test_v67_du_phong_table_ceiling_extension_accepted(tmp_path, ctrl, name, b):
    """C3-7 / C3-26 (S03 v8.6 3.1 rule (2)): du_phong with H = b_n = T, b within TRAN_RTOL of T
    (the exact S03 output b = 199.9999999, b_n = H = T = 200.0, and the nextafter boundary),
    H_nguon 'trần bảng chặn' and every sweep row at H 'tran' is accepted; a feasible point at
    the H edge makes the send_to_HIL row of summarise() carry EDGE_LIMIT_TABLE as '<name>:H'."""
    d, T = _tran_levels(tmp_path, ctrl=ctrl, name=name, b=b)
    assert T == 200.0                                            # b is the exact S03 number
    _sweep(d, ctrl, name, [(repr(T), v, 'true') for v in s3.SPEEDS] + [('', 0.2, 'false')])
    dom = s4.read_rsm_domain(str(d), ctrl)
    assert {x['name']: x for x in dom}[name]['H'] == T
    lo, hi = s4.ga_bounds(dom)
    rep = s4.edge_report(dom, hi)
    assert f'{name}:H' in rep['edge_limit'] and s4.EDGE_LIMIT_TABLE in rep['edge_limit']
    assert f'{name}:H:{s4.TABLE_CEILING_SOURCE}' in rep['edge_src']
    rows, _ = s4.summarise(ctrl, dom, {1: [P(0.02, 5.0, x=list(hi))]})
    send = [r for r in rows if r['kind'] == 'send_to_HIL'][0]
    assert send['feasible'] and f'{name}:H' in send['edge_limit']
    assert s4.EDGE_LIMIT_TABLE in send['edge_limit']


def test_v67_du_phong_table_ceiling_extension_refused(tmp_path):
    """C3-7 / C3-26: every failing condition of the exception falls back to the v6.6 refusal."""
    d, T = _tran_levels(tmp_path)
    with pytest.raises(SystemExit, match='extension'):                        # no sweep.csv
        s4.read_rsm_domain(str(d), 'PID')
    _sweep(d, 'PID', 'pos_kp', [(repr(T), v, 'true') for v in s3.SPEEDS[:1]] +
           [(repr(T), s3.SPEEDS[1], 'false')])
    with pytest.raises(SystemExit, match='extension'):                        # one tran false row
        s4.read_rsm_domain(str(d), 'PID')
    _sweep(d, 'PID', 'pos_kp', [(repr(T / 2), v, 'true') for v in s3.SPEEDS])
    with pytest.raises(SystemExit, match='extension'):                        # no sweep row at H
        s4.read_rsm_domain(str(d), 'PID')
    for i, kw in enumerate((dict(b='199.999999'), dict(bn='250.0'),
                            dict(h=math.nextafter(200.0, math.inf)), dict(h_nguon='hết lưới'))):
        d2, T2 = _tran_levels(tmp_path / f'r{i}', **kw)
        _sweep(d2, 'PID', 'pos_kp', [(repr(T2), v, 'true') for v in s3.SPEEDS])
        with pytest.raises(SystemExit, match='extension'):
            s4.read_rsm_domain(str(d2), 'PID')
    # kp_wz at H written through float32, not the binary64 4.6 of the ceiling: H != T -> refused (b
    # within TRAN_RTOL of 4.6, so only the H != T condition fails). The lower float32 neighbour of
    # 4.6 (4.599999904632568) lies below every b within TRAN_RTOL of T (b >= 4.6 - 4.6e-9), so the
    # float32 neighbour ABOVE 4.6 is the one that is on the extension (H > b) and != T.
    h = float(np.nextafter(np.float32(4.6), np.float32(np.inf)))
    assert h > 4.6 * (1 - 5e-10) and h != 4.6
    d3, _ = _tran_levels(tmp_path / 'w', name='kp_wz', b=repr(4.6 * (1 - 5e-10)), bn=h, h=h)
    _sweep(d3, 'PID', 'kp_wz', [(repr(h), v, 'true') for v in s3.SPEEDS])
    with pytest.raises(SystemExit, match='extension'):
        s4.read_rsm_domain(str(d3), 'PID')


def test_v67_fingerprint_locks_the_sealed_files_and_the_root_number(tmp_path):
    """S04 v6.7 8: fingerprint hashes meta.yaml, levels.csv, sweep.csv, the four S03_SEALED_LOCK
    files (the root design.csv is NOT hashed), sealed/runs.csv when unsealed, kiem_ngoai_mien.csv,
    plus so_goc; one changed byte in each sealed file and in the number file is caught."""
    d = _s03_dir(tmp_path)
    dll = str(d / 'levels.csv')
    fp = s4.fingerprint(dll, str(d))
    assert set(fp['s03_files']) == {'meta.yaml', 'levels.csv', 'sweep.csv', 'kiem_ngoai_mien.csv'} \
        | set(s4.S03_SEALED_LOCK)
    assert 'design.csv' not in fp['s03_files'] and fp['s03_files']['sweep.csv'] is None
    assert all(fp['s03_files'][n] for n in s4.S03_SEALED_LOCK)
    sg = fp['so_goc']
    assert sg['file'] == str(tmp_path / 'so_goc.txt') \
        and sg['s03_sha256'] == hashlib.sha256(b'so goc\n').hexdigest()
    for n in s4.S03_SEALED_LOCK:
        p = d / n
        orig = p.read_bytes()
        p.write_bytes(orig + b'\n')
        assert s4.fingerprint(dll, str(d))['s03_files'][n] != fp['s03_files'][n]
        p.write_bytes(orig)
    fpu = s4.fingerprint(dll, str(d), unsealed=True)
    assert set(s4.MU_FILES) <= fpu['s03_files'].keys() and not set(s4.MU_FILES) & fp['s03_files'].keys()
    num = tmp_path / 'so_goc.txt'
    num.write_bytes(b'so goc\r\n')                                    # CRLF form of the recorded bytes
    assert s4.so_goc(str(d))['file'] == sg['file']
    num.write_bytes(b'other number\n')
    with pytest.raises(SystemExit, match='not the number file'):
        s4.so_goc(str(d))
    num.write_bytes(b'so goc\n')
    d2 = _s03_dir(tmp_path / 'n', screen_u=False)
    assert s4.so_goc(str(d2)) is None
    fp2 = s4.fingerprint(dll, str(d2))
    s4.check_s03_sealed(fp2, tool_check=True)                          # tool-check: two sealed files only
    with pytest.raises(SystemExit, match='sealed'):
        s4.check_s03_sealed(fp2, tool_check=False)                     # a main run needs so_goc too
    d3 = _s03_dir(tmp_path / 'd', sealed_design=False)
    with pytest.raises(SystemExit, match='sealed'):
        s4.check_s03_sealed(s4.fingerprint(dll, str(d3)), tool_check=True)


def test_v67_mu_rule_needs_the_sealed_design(tmp_path):
    """S04 v6.7 9.6: a public design.csv alone cannot stand in for sealed/design.csv."""
    d = _s03_dir(tmp_path, _runs(), sealed_design=False)
    with open(d / 'design.csv', 'w', newline='') as f:
        csv.writer(f).writerow(['controller', 'point_id', 'box'])
    fp = s4.fingerprint(str(d / 'levels.csv'), str(d))
    with pytest.raises(SystemExit, match='sealed'):
        s4.check_s03_sealed(fp, tool_check=False)


def _lock_dir(tmp_path, tool_check, s03, unsealed):
    """A run folder with the files post() / sens_after() read before the S03 gate: lock.yaml,
    selected.csv, evals.csv."""
    out = tmp_path
    out.mkdir(parents=True)
    lock = dict(common=dict(tool_check=tool_check, s03_run=str(s03), fingerprint={}, unsealed=unsealed),
                s03_mu_levels=[0.5], controllers=dict(PID=dict(eval_mu=[0.5], speeds=[0.2])))
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    s3.write_csv(str(out / 'selected.csv'),
                 [dict(kind='send_to_HIL', controller='PID', feasible='true',
                       **{n: '1.0' for n in s3.FACTORS['PID']})])
    s3.write_csv(str(out / 'evals.csv'), [dict(controller='PID', log_sha256='')])
    return out


def test_v67_gates_open_nothing_under_sealed(tmp_path, monkeypatch):
    """S04 v6.7 8: --tool-check on an S03 run that is not --trial exits before read_domain /
    fingerprint (nothing under sealed/ is opened); post() and sens_after() do the same through the
    lock, and a main lock needs an unsealed S03 run."""
    import builtins
    d = _s03_dir(tmp_path, trial=False)                                # an S03 main run
    opened = []
    real = builtins.open

    def spy(f, *a, **kw):
        opened.append(str(f))
        return real(f, *a, **kw)
    monkeypatch.setattr(builtins, 'open', spy)
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--tool-check', '--controller',
                                      'PID', '--s03', str(d), '--out', str(tmp_path / 'o')])
    with pytest.raises(SystemExit, match='tool-check'):
        s4.main()
    assert not any('/sealed/' in p.replace('\\', '/') for p in opened)
    out = _lock_dir(tmp_path / 'r1', tool_check=True, s03=d, unsealed=False)
    for f in (lambda: s4.post(argparse.Namespace(out=str(out), dll='x.dll')),
              lambda: s4.sens_after(argparse.Namespace(out=str(out), dll='x.dll', io_delay_ms=None))):
        with pytest.raises(SystemExit, match='not an S03 --trial'):
            f()
    assert not any('/sealed/' in p.replace('\\', '/') for p in opened)
    out2 = _lock_dir(tmp_path / 'r2', tool_check=False, s03=d, unsealed=False)
    with pytest.raises(SystemExit, match='unsealed'):
        s4.post(argparse.Namespace(out=str(out2), dll='x.dll'))
    assert not any('/sealed/' in p.replace('\\', '/') for p in opened)


def test_v67_source_diff_covers_this_script_and_the_screening_script(monkeypatch):
    """S04 v6.7 9.6: source_diff compares the working-tree blob of fwsim/s04_ga.py and of
    fwsim/s03_sangloc.py against the S03 commit; a script missing at the commit (blob_at None) is
    reported."""
    real_w, real_b = s4.work_blob, s4.blob_at
    for path in ('fwsim/s04_ga.py', s4.S03_SCREEN_SCRIPT):
        monkeypatch.setattr(s4, 'work_blob',
                            lambda p, path=path: _other_blob(real_w(p) or 'a') if p == path else real_w(p))
        assert [n for n, _, _ in s4.source_diff(S03_TEST_TREE)] == [path]
        monkeypatch.setattr(s4, 'work_blob', real_w)
        monkeypatch.setattr(s4, 'blob_at', lambda c, p, path=path: None if p == path else real_b(c, p))
        assert [n for n, _, _ in s4.source_diff(S03_TEST_TREE)] == [path]     # missing at the S03 commit
        monkeypatch.setattr(s4, 'blob_at', real_b)


def test_kep_log_hash_uses_only_the_bit_exact_keys(monkeypatch):
    """S03 v8.6 11.6: digest_sha hashes fwsim.BIT_EXACT_KEYS only (adding/removing 'kep' changes
    nothing; the old formula for a digest without it); an unknown key is a ValueError."""
    dig = {k: [0.0, 1.0] for k in fwsim.BIT_EXACT_KEYS}
    old = hashlib.sha256(json.dumps(dig, sort_keys=True).encode()).hexdigest()
    assert s4.digest_sha(dig) == old
    assert s4.digest_sha(dict(dig, kep=[1, 2, 3])) == old            # the channel is not compared
    assert s4.digest_sha(dict(dig, kep=[])) == old
    with pytest.raises(ValueError, match='BIT_EXACT_KEYS'):
        s4.digest_sha(dict(dig, other=[0.0]))
    assert s4.log_sha(None) == ''
    monkeypatch.setattr(s3, 'log_digest', lambda log: dict(dig, **({'kep': [1]} if log == 'with' else {})))
    assert s4.log_sha('with') == s4.log_sha('plain') == old


def test_kep_fields_report_only(monkeypatch):
    """kep_fields: ADRC all ''; PID the fwsim.kep_indicator values; a ValueError gives '' fractions
    and the message, never a change of status or score."""
    assert s4.kep_fields('ADRC', 'log', 1.0) == dict(kep_frac_vx='', kep_frac_vy='', kep_frac_wz='',
                                                    kep_note='')
    monkeypatch.setattr(fwsim, 'kep_indicator',
                        lambda log, t: dict(kep_frac_vx=0.1, kep_frac_vy=0.2, kep_frac_wz=0.3))
    log = {'kep': object()}
    assert s4.kep_fields('PID', log, 1.0) == dict(kep_frac_vx=0.1, kep_frac_vy=0.2, kep_frac_wz=0.3, kep_note='')
    monkeypatch.setattr(fwsim, 'kep_indicator',
                        lambda log, t: (_ for _ in ()).throw(ValueError('no kep channel in log')))
    k = s4.kep_fields('PID', log, 1.0)
    assert k['kep_frac_vx'] == '' and 'no kep channel' in k['kep_note']


def test_plant_variants_change_exactly_the_declared_keys(monkeypatch):
    """S04 v6.1 6 (RB-1): apply_plant_variant of each variant changes exactly the declared keys
    (motor_K and motor_u0 never); an unexpected change is an S03Stop."""
    assert s4.PLANT_VARIANTS == ('R0.8_JbTcTs', 'R1.25_JbTcTs', 'R0.82_only', 'Vbatt11.1')

    def plant():
        return fwsim.plant_params(argparse.Namespace(ground='traction', mu=0.5))

    for name, k in (('R0.8_JbTcTs', 0.8), ('R1.25_JbTcTs', 1.25)):
        p = plant()
        b = s4.plant_dump(p)
        rep = s4.apply_plant_variant(p, name)
        a = s4.plant_dump(p)
        assert set(rep['expected']) == {'motor_R'} | set(s4.PLANT_COUPLED)
        assert set(rep['changed']) == set(rep['expected']) | set(rep['derived'])
        assert rep['derived'] and set(rep['derived']) <= set(s4.PLANT_DERIVED)
        assert np.allclose(np.asarray(a['motor_R']), np.asarray(b['motor_R']) * k)
        for n in s4.PLANT_COUPLED:
            assert np.allclose(np.asarray(a[n]), np.asarray(b[n]) / k)
        assert np.array_equal(np.asarray(a['motor_K']), np.asarray(b['motor_K']))
        assert np.array_equal(np.asarray(a['motor_u0']), np.asarray(b['motor_u0']))
    p = plant()
    b = s4.plant_dump(p)
    rep = s4.apply_plant_variant(p, 'R0.82_only')
    assert rep['changed'] == ['motor_R'] and rep['derived'] == []
    assert np.allclose(np.asarray(s4.plant_dump(p)['motor_R']), np.asarray(b['motor_R']) * 0.82)
    p = plant()
    rep = s4.apply_plant_variant(p, 'Vbatt11.1')
    assert rep['changed'] == ['V_batt'] and s4.plant_dump(p)['V_batt'] == 11.1
    with pytest.raises(s3.S03Stop, match='unknown plant variant'):
        s4.apply_plant_variant(plant(), 'R2')
    p = plant()                                                     # an unexpected key changes
    monkeypatch.setattr(p, 'update_physical',
                        lambda **kw: setattr(p, 'motor_K', np.asarray(p.motor_K) * 2.0))
    with pytest.raises(s3.S03Stop, match='not the expected'):
        s4.apply_plant_variant(p, 'R0.8_JbTcTs')


def test_sens_after_pre_checks_every_variant_before_any_simulation(tmp_path, monkeypatch):
    """S04 v6.8 6: sens_after runs the plant-variant pre-check of EVERY controller's eval mu and
    EVERY variant before the first simulation of any controller (the pre-check is its own loop over
    all send_to_HIL rows, not one per controller inside the run loop)."""
    d = _s03_dir(tmp_path, trial=True)
    out, dll = tmp_path / 'r', tmp_path / 'x.dll'
    out.mkdir()
    dll.write_bytes(b'x')
    lock = dict(common=dict(tool_check=True, s03_run=str(d), fingerprint={}, unsealed=False),
                s03_mu_levels=[0.5],
                controllers={c: dict(eval_mu=[0.5], speeds=[0.2]) for c in s3.CONTROLLERS})
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    s3.write_csv(str(out / 'selected.csv'),
                 [dict(kind='send_to_HIL', controller=c, feasible='true',
                       **{n: '1.0' for n in s3.FACTORS[c]}) for c in s3.CONTROLLERS])
    calls, real_variant = [], s4.apply_plant_variant
    monkeypatch.setattr(s4, 'fingerprint', lambda *a, **k: {})
    monkeypatch.setattr(s4, 'check_s03_source', lambda *a, **k: [])   # C3-45: fp is stubbed, so this too
    monkeypatch.setattr(s4.fwsim, 'FirmwareSim', lambda *a, **k: object())
    monkeypatch.setattr(s4, 'apply_plant_variant',
                        lambda p, name: (calls.append(('pre', name)), real_variant(p, name))[1])
    res = {c: '0' for c in s4.SENS_AFTER_COLS[7:]}
    res.update(status='ok', completed='true')
    monkeypatch.setattr(s4, 'run_custom',
                        lambda *a, **k: (calls.append(('run', k.get('plant_variant'))),
                                         (res, None, None, {}, {}))[1])
    assert s4.sens_after(argparse.Namespace(out=str(out), dll=str(dll), io_delay_ms=None)) == 0
    n_pre = len(s3.CONTROLLERS) * len(s4.PLANT_VARIANTS)               # one eval mu, all variants
    pre = [i for i, c in enumerate(calls) if c[0] == 'pre']
    run = [i for i, c in enumerate(calls) if c[0] == 'run']
    assert len(pre) == n_pre and run and max(pre) < min(run)


def test_post_spectral_radius_waits_for_liam(tmp_path, monkeypatch):
    """S04 v6.8 6: rho >= 1 (or not computable although inside the table) is a cho_liam item —
    post returns 2, selected.csv unchanged, meta.yaml pre_hil holds the radius and the states;
    rho == 1.0 is the unstable boundary."""
    g = dict(G_PID, pos_kp=0.0004, pos_ki=3.0)                       # inside the table (LO 0.0004, X5), rho >= 1
    rc, notes, out, sel = _fake_post(tmp_path, monkeypatch, gains=g)
    assert rc == 2 and len(notes['cho_liam']) == 1
    assert notes['cho_liam'][0]['check'] == 'spectral_radius' and notes['cho_liam'][0]['reasons']
    assert (out / 'selected.csv').read_bytes() == sel                # the selected gains are kept
    yaml = pytest.importorskip('yaml')
    ph = yaml.safe_load(open(out / 'meta.yaml', encoding='utf-8'))['pre_hil']['PID pre_hil']
    assert ph['spectral_radius'] >= 1 and ph['spectral_radius_state'] == 'khong_on_dinh'
    assert ph['spectral_radius_states'] or ph['spectral_radius_dropped']
    mh = s4.mo_hinh_con
    real = mh.ban_kinh_pho_va_trang_thai

    def fake_rho(rho):
        def f(ctrl, g_):
            m = dict(real(ctrl, g_))
            m['ban_kinh_pho'], m['trang_thai'] = rho, mh.trang_thai(rho)
            return m
        return f
    monkeypatch.setattr(mh, 'ban_kinh_pho_va_trang_thai', fake_rho(1.0))
    rc, notes, *_ = _fake_post(tmp_path / 'b', monkeypatch)
    assert rc == 2 and notes['cho_liam'][0]['check'] == 'spectral_radius'   # rho == 1 is not stable
    monkeypatch.setattr(mh, 'ban_kinh_pho_va_trang_thai', fake_rho(math.nextafter(1.0, 0.0)))
    rc, notes, *_ = _fake_post(tmp_path / 'c', monkeypatch)
    assert rc == 0 and notes['cho_liam'] == []
    monkeypatch.setattr(mh, 'ban_kinh_pho_va_trang_thai',             # inside the table, not computable
                        lambda c, g_: (_ for _ in ()).throw(ValueError('bad gains')))
    rc, notes, *_ = _fake_post(tmp_path / 'd', monkeypatch)
    assert rc == 2 and notes['cho_liam'][0]['check'] == 'spectral_radius'


def test_post_sensitivity_waits_for_liam(tmp_path, monkeypatch):
    """S04 v6.8 6: judge() 'sensitive' for b0 (LADRC) or motor R appends a cho_liam item and post
    returns 2; unchanged runs give rc 0."""
    def mod(r, kind, f, v, mu):
        if f != 1.0:
            r.update(completed='false')
    rc, notes, *_ = _fake_post(tmp_path / 'a', monkeypatch, sens_mod=mod)
    assert rc == 2 and [c['check'] for c in notes['cho_liam']] == ['r_factor']
    assert notes['cho_liam'][0]['reasons']
    rc, notes, *_ = _fake_post(tmp_path / 'b', monkeypatch, ctrl='ADRC', gains=G_ADRC, sens_mod=mod)
    assert rc == 2 and {c['check'] for c in notes['cho_liam']} == {'b0_factor', 'r_factor'}
    rc, notes, *_ = _fake_post(tmp_path / 'c', monkeypatch)
    assert rc == 0 and notes['cho_liam'] == []


def test_x5v3_8_post_notes_count_the_determinism_runs_made(tmp_path, monkeypatch):
    """X5V3-8 (Fable, near case): the new-process launcher returns no result; notes.json records n_runs 0
    (runs made) and n_runs_planned 2, the determinism rows carry chay_moi false."""
    rc, notes, out, _ = _fake_post(tmp_path, monkeypatch, det_mod=lambda jobs, res: [])
    d = notes['notes']['PID determinism']
    assert (d['n_runs'], d['n_runs_planned'], d['all_equal']) == (0, 2, False)
    rows = s4.read_csv(out / 'post_checks' / 'determinism.csv')
    assert len(rows) == 2 and {r['chay_moi'] for r in rows} == {'false'}


def test_post_findings_gate_the_gain_send(tmp_path, monkeypatch, capsys):
    """S04 6 hand-over: a post with a cho_liam finding makes gain_send --s04-run refuse (5, nothing
    sent); --liam-da-quyet '<reason>' sends once and logs the reason; a clean post sends. CQ-2: a
    three_mu finding of the controller is never overridden."""
    import gain_send as gs
    rc, notes, out3, _ = _fake_post(
        tmp_path / 'm', monkeypatch,
        mu3_mod=lambda r, v, mu: r.update(g3_state='khong_dat') if mu == 0.4 else None)
    assert rc == 2 and [c['check'] for c in notes['cho_liam']] == ['three_mu']

    def sens(r, kind, f, v, mu):
        if f != 1.0:
            r.update(completed='false')
    rc, notes, out, _ = _fake_post(tmp_path / 'a', monkeypatch, sens_mod=sens)
    assert rc == 2 and notes['cho_liam']
    calls = []

    def exch(ip, port, make_packet, timeout, tries, log=print):
        calls.append(make_packet(7))
        return dict(ok='1', req_id='1', id='1', ctrl='PID', mac='aa', boot='1', sha='s', env='e',
                    applied_n='0', **{n: repr(float(np.float32(v))) for n, v in G_PID.items()}), 1
    monkeypatch.setattr(gs, 'exchange', exch)
    gains = ','.join(f'{n}={v}' for n, v in G_PID.items())
    base = ['--ip', '127.0.0.1', '--port', '9', '--ctrl', 'PID', '--id', '1', '--gains', gains]
    assert gs.main(base + ['--s04-run', str(out3), '--liam-da-quyet', 'Liam checked']) == 5 and calls == []
    capsys.readouterr()
    assert gs.main(base + ['--s04-run', str(out)]) == 5 and calls == []
    txt = capsys.readouterr()
    assert '# cho_liam:' in txt.err and txt.out.rstrip().endswith('#ket_qua,ma=5')
    assert gs.main(base + ['--s04-run', str(out), '--liam-da-quyet', 'Liam checked']) == 0
    assert len(calls) == 1
    txt = capsys.readouterr().out
    assert '#ban_giao_s04,' in txt and 'Liam checked' in txt and '# ban_kinh_pho=' in txt
    assert txt.count('# ack ') == 1 and txt.rstrip().endswith('#ket_qua,ma=0')
    rc, notes, out2, _ = _fake_post(tmp_path / 'b', monkeypatch)
    assert rc == 0 and notes['cho_liam'] == []
    assert gs.main(base + ['--s04-run', str(out2)]) == 0
    txt = capsys.readouterr().out
    assert 'liam_da_quyet=""' in txt and txt.rstrip().endswith('#ket_qua,ma=0')
    assert gs.main(base + ['--liam-da-quyet', 'x']) == 1               # reason without --s04-run


@needs_dll
def test_run_gate_records_the_kep_columns(monkeypatch):
    """S03 v8.6 11.6: the PID evals row holds the three kep fractions of fwsim.kep_indicator (report
    only); the ADRC row has '' everywhere; a ValueError gives '' + kep_note, status/score unchanged."""
    fw = fwsim.FirmwareSim(_DLL)
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    import o1_feasibility as o1
    path, g = o1.Path8(), s3.defaults(fw, 'PID')
    res, log = s4.run_gate(fw, path, 'PID', g, 0.2, 0.436)
    if getattr(fw, 'kep_cols', 0):
        k = fwsim.kep_indicator(log, res['t_end'])
        assert (res['kep_frac_vx'], res['kep_frac_vy'], res['kep_frac_wz']) == \
            (k['kep_frac_vx'], k['kep_frac_vy'], k['kep_frac_wz']) and res['kep_note'] == ''
    else:                                       # an old DLL without the export: note, report only
        assert res['kep_frac_vx'] == '' and res['status'] != 'run_error'
    res2, _ = s4.run_gate(fw, path, 'ADRC', s3.defaults(fw, 'ADRC'), 0.2, 0.436)
    assert res2['kep_frac_vx'] == res2['kep_frac_vy'] == res2['kep_frac_wz'] == res2['kep_note'] == ''
    if getattr(fw, 'kep_cols', 0):
        monkeypatch.setattr(fwsim, 'kep_indicator',
                            lambda *a: (_ for _ in ()).throw(ValueError('no kep channel in log')))
        res3, _ = s4.run_gate(fw, path, 'PID', g, 0.2, 0.436)
        assert res3['kep_frac_vx'] == '' and 'no kep channel' in res3['kep_note']
        assert res3['status'] != 'run_error' and math.isfinite(float(res3['e_perp_max']))


def test_main_refuses_a_dll_without_the_kep_channel(tmp_path, monkeypatch):
    """S03 v8.6 section 11 item 6 (c): a PID trial stops when the DLL has no clamp export
    (kep_cols 0); an ADRC trial is not stopped by that check."""
    d = _s03_dir(tmp_path, trial=True)
    calls = []

    class _NoKep:
        kep_cols = 0
        build_info = {}

    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: (calls.append(dll), _NoKep())[1])
    monkeypatch.setattr(s4, 'fingerprint', lambda *a, **k: sys.exit('past the kep check'))
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--tool-check', '--controller',
                                    'PID', '--s03', str(d), '--out', str(tmp_path / 'o'), '--dll', 'x.dll'])
    assert s4.main() == 2
    stop = tmp_path / 'o' / 'sealed' / 'trial' / 'PID' / 'stop.json'
    assert 'no kep channel' in json.loads(stop.read_text(encoding='utf-8'))['stop']
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'trial', '--tool-check', '--controller',
                                    'ADRC', '--s03', str(d), '--out', str(tmp_path / 'o2'), '--dll', 'x.dll'])
    with pytest.raises(SystemExit, match='past the kep check'):       # stopped later, not by kep_cols
        s4.main()
    assert len(calls) == 2


# CODE 23/11 (gop thu dot 2): so_goc doc dung dong 'sang_loc:' ma fwsim/s03_doe.py ghi (D2a 13d0a76)
def test_so_goc_doc_dong_sang_loc_cua_s03_doe(tmp_path):
    num = tmp_path / 'so.csv'
    num.write_bytes(b'set,row\r\nS0,1\r\n')
    raw = num.read_bytes()
    plan = dict(che_do='chinh', m_min=86, ghi_chu='kế hoạch, không có kết quả',
                file_so=dict(file=str(num), sha256=hashlib.sha256(raw).hexdigest(),
                             sha256_lf=hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest()))
    (tmp_path / 'meta.yaml').write_text(
        'spec: S03 v8.6\n'
        f"sang_loc: {json.dumps(plan, ensure_ascii=False)}   # PLAN of S03 3.1b (item 10, 8.10)\n",
        encoding='utf-8')
    got = s4.so_goc(str(tmp_path))
    assert got['file'] == str(num) and got['s03_sha256'] == plan['file_so']['sha256']
    (tmp_path / 'meta.yaml').write_text(
        'sang_loc: ' + json.dumps(dict(che_do='khong_chay: --trial mot muc mu')) + '\n', encoding='utf-8')
    assert s4.so_goc(str(tmp_path)) is None
    (tmp_path / 'meta.yaml').write_text('spec: S03 v8.6\n', encoding='utf-8')
    assert s4.so_goc(str(tmp_path)) is None


# ---------------- C3: the Codex round-3 input gates (each must fail on the pre-C3 code) ----------------

_C3_MODES = ('tc_trial', 'mm_trial', 'tc_main', 'mm_main')


def _fake_dll(tmp_path):
    """A bytes file standing in for the DLL; write BEFORE _s03_dir so meta.yaml records its sha256."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    p = tmp_path / 'fake.dll'
    p.write_bytes(b'fake dll')
    return p


def _set_trial(d, value):
    """Rewrite the first 'trial:' line of <d>/meta.yaml to 'trial: <value>' (a raw YAML scalar)."""
    p = d / 'meta.yaml'
    t = p.read_text(encoding='utf-8')
    p.write_text(re.sub(r'trial: \S+', f'trial: {value}', t, count=1), encoding='utf-8')


def _s03_for_mode(tmp_path, mode, **kw):
    """The S03 fixture of one C3 mode: 'tc' = a --tool-check run on a --trial S03 run, 'mm' = a main
    run (three mu, sealed/runs.csv) on a main S03 run. Returns (d, tool_check)."""
    tool_check = mode.startswith('tc')
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, None if tool_check else _runs(), trial=tool_check, dll=str(fake), **kw)
    return d, tool_check


def _go(monkeypatch, tmp_path, d, mode):
    """Run s4.main() for one C3 mode; for a *_main phase the lock is written here, AFTER the caller's
    tampering, so check_fingerprint cannot be what refuses (C3-41). Accepted = _Reached."""
    tool_check = mode.startswith('tc')
    phase = mode.rsplit('_', 1)[1]
    if phase == 'main':
        _c3_lock(tmp_path / 'out', d, tool_check, dll=tmp_path / 'fake.dll')
    return _run_main(monkeypatch, tmp_path, d, phase, 'PID', tool_check)


@pytest.mark.parametrize('mode', _C3_MODES)
def test_c3_41_untouched_fixture_accepted(tmp_path, monkeypatch, mode):
    d, _ = _s03_for_mode(tmp_path, mode)
    with pytest.raises(_Reached):
        _go(monkeypatch, tmp_path, d, mode)


@pytest.mark.parametrize('mode', _C3_MODES)
@pytest.mark.parametrize('tamper', ('empty', 'dang_chay', 'not_object', 'not_json', 'missing'))
def test_c3_41_ket_qua_gate(tmp_path, monkeypatch, mode, tamper):
    """C3-41 (S03 v8.6 3.1b item 11): a missing, malformed or unfinished sealed/sangloc/ket_qua.json
    refuses the run in every mode."""
    d, _ = _s03_for_mode(tmp_path, mode)
    p = d / 'sealed' / 'sangloc' / 'ket_qua.json'
    if tamper == 'missing':
        p.unlink()
    else:
        doc = json.loads(p.read_text(encoding='utf-8'))
        if tamper == 'empty':
            doc = {}
        elif tamper == 'dang_chay':
            doc['PID']['trang_thai'] = 'dang_chay'
        elif tamper == 'not_object':
            doc['PID'] = 5
        p.write_text('{oops' if tamper == 'not_json' else json.dumps(doc), encoding='utf-8')
        _reseal(d)                                       # only the ket_qua check may refuse
    with pytest.raises(SystemExit, match='ket_qua'):
        _go(monkeypatch, tmp_path, d, mode)


@pytest.mark.parametrize('mode', _C3_MODES)
def test_c3_41_every_controller_screened(tmp_path, monkeypatch, mode):
    """C3-41: a main run needs BOTH controllers hoan_tat; a tool-check needs only the one it runs."""
    d, _ = _s03_for_mode(tmp_path, mode)
    p = d / 'sealed' / 'sangloc' / 'ket_qua.json'
    doc = json.loads(p.read_text(encoding='utf-8'))
    if mode.startswith('tc'):
        del doc['ADRC']
        p.write_text(json.dumps(doc), encoding='utf-8')
        _reseal(d)
        with pytest.raises(_Reached):
            _go(monkeypatch, tmp_path, d, mode)
    else:
        doc['ADRC']['trang_thai'] = 'dang_chay'
        p.write_text(json.dumps(doc), encoding='utf-8')
        _reseal(d)
        with pytest.raises(SystemExit, match='ADRC'):
            _go(monkeypatch, tmp_path, d, mode)


_C3_SEALED_FILES = ('sealed/levels_sangloc.csv', 'sealed/design.csv', 'sealed/sangloc/ket_qua.json',
                    'sealed/sangloc_thu/so_dem.json')


@pytest.mark.parametrize('mode', _C3_MODES)
@pytest.mark.parametrize('rel', _C3_SEALED_FILES)
def test_c3_41_manifest_catches_a_tampered_sealed_file(tmp_path, monkeypatch, mode, rel):
    """C3-41: a sealed file whose bytes differ from the manifest the S03 run sealed refuses the run."""
    d, _ = _s03_for_mode(tmp_path, mode)
    p = d.joinpath(*rel.split('/'))
    p.write_bytes(p.read_bytes() + b'\n')                            # tamper WITHOUT _reseal
    with pytest.raises(SystemExit, match='manifest'):
        _go(monkeypatch, tmp_path, d, mode)


@pytest.mark.parametrize('mode', ('mm_trial', 'mm_main'))
def test_c3_41_manifest_catches_a_tampered_runs_csv(tmp_path, monkeypatch, mode):
    """S04 v6.10 3 (B3): the main-mode input of the mu rule is the screening files (MU_FILES), not
    sealed/runs.csv (the name of this test is kept): one tampered screening evaluation file is caught."""
    d, _ = _s03_for_mode(tmp_path, mode)
    p = d / 'sealed' / 'sangloc' / f'evals_{s4.SCREEN_SETS[0]}.csv'
    p.write_bytes(p.read_bytes() + b'\n')
    with pytest.raises(SystemExit, match='manifest'):
        _go(monkeypatch, tmp_path, d, mode)


def test_c3_41_main_requires_runs_missing_from_disk_and_manifest(tmp_path, monkeypatch):
    """S04 v6.10 §3 (B3): the mu rule of a main run reads the screening files, not sealed/runs.csv (the
    v6.9 form of this test required runs.csv). A screening set with feasible rows whose evaluation file is
    missing (gone from the disk and from the manifest) is refused; runs.csv alone missing is not.
    The mu rule runs in the trial of a main run (its decision and the MU_FILES fingerprint are locked there;
    the main phase reads the lock), so the missing evaluation file is refused at the trial."""
    for mode in ('mm_trial', 'mm_main'):
        d, _ = _s03_for_mode(tmp_path / mode, mode)
        (d / 'sealed' / 'runs.csv').unlink()
        _reseal(d)
        with pytest.raises(_Reached):
            _go(monkeypatch, tmp_path / mode, d, mode)
    d2, _ = _s03_for_mode(tmp_path / 'b', 'mm_trial')
    (d2 / 'sealed' / 'sangloc' / f'evals_{s4.SCREEN_SETS[0]}.csv').unlink()
    _reseal(d2)
    with pytest.raises(SystemExit, match=r'missing screening scores or evaluations'):
        _go(monkeypatch, tmp_path / 'b', d2, 'mm_trial')


@pytest.mark.parametrize('closed, mode', (('sealed_test', 'mm_trial'), ('sealed', 'tc_trial')))
def test_c3_53_main_does_not_open_a_closed_phase_as_the_root_number(tmp_path, monkeypatch, closed, mode):
    d, _ = _s03_for_mode(tmp_path, mode)
    phase_dir = d / closed
    phase_dir.mkdir(exist_ok=True)
    target = phase_dir / 'runs_test.csv'
    raw = b'private runs\n'
    target.write_bytes(raw)
    meta = d / 'meta.yaml'
    lines = [line for line in meta.read_text(encoding='utf-8').splitlines() if not line.startswith('sang_loc:')]
    lines.append('sang_loc: ' + json.dumps(dict(file_so=dict(file=str(target),
                                                            sha256=hashlib.sha256(raw).hexdigest()))))
    meta.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    spy = _OpenSpy(monkeypatch)
    with pytest.raises(SystemExit, match='sealed phase that is still closed'):
        _go(monkeypatch, tmp_path, d, mode)
    assert not spy.opened(target)


def test_c3_53_root_number_rechecks_opened_descriptor(tmp_path, monkeypatch):
    import builtins

    d = _s03_dir(tmp_path)
    number = tmp_path / 'so_goc.txt'
    substitute = tmp_path / 'substitute.txt'
    substitute.write_bytes(number.read_bytes())
    real_open = builtins.open

    def swap(path, *args, **kwargs):
        return real_open(substitute if path == str(number) else path, *args, **kwargs)

    monkeypatch.setattr(builtins, 'open', swap)
    spy = _OpenSpy(monkeypatch)
    with pytest.raises(SystemExit, match='the file opened is not the plain single-name file'):
        s4.so_goc(str(d))
    assert spy.opened(substitute)


@pytest.mark.parametrize('mode', _C3_MODES)
@pytest.mark.parametrize('tamper', ('missing', 'not_object', 'no_files'))
def test_c3_41_manifest_gate(tmp_path, monkeypatch, mode, tamper):
    """C3-41: a missing or malformed sealed/manifest.json refuses the run."""
    d, _ = _s03_for_mode(tmp_path, mode, manifest=(tamper != 'missing'))
    if tamper == 'not_object':
        (d / 'sealed' / 'manifest.json').write_text('[]')
    elif tamper == 'no_files':
        (d / 'sealed' / 'manifest.json').write_text('{}')
    with pytest.raises(SystemExit, match='manifest'):
        _go(monkeypatch, tmp_path, d, mode)


@pytest.mark.parametrize('mode', _C3_MODES)
def test_c3_41_manifest_listing_a_deleted_file(tmp_path, monkeypatch, mode):
    """C3-41: so_dem.json deleted but still listed in the manifest is a manifest/file mismatch (for a
    main mode the missing sealed input is caught even earlier)."""
    d, _ = _s03_for_mode(tmp_path, mode)
    (d / 'sealed' / 'sangloc_thu' / 'so_dem.json').unlink()
    with pytest.raises(SystemExit, match='manifest|sealed'):
        _go(monkeypatch, tmp_path, d, mode)


def test_c3_41_trial_s03_without_so_dem_accepted(tmp_path, monkeypatch):
    """C3-41: a --trial S03 run has no sangloc_thu/so_dem.json; absent in the run AND in the manifest
    (None == None) a tool-check is accepted."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, trial=True, dll=str(fake))
    (d / 'sealed' / 'sangloc_thu' / 'so_dem.json').unlink()
    _reseal(d)
    with pytest.raises(_Reached):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', True)


def _edit_row(d, factor, ctrl='PID', **upd):
    """row.update(upd) on the {ctrl, factor} row of sealed/levels_sangloc.csv, then _reseal (C3-41)."""
    import csv as _csv
    p = d / 'sealed' / 'levels_sangloc.csv'
    rows = list(_csv.DictReader(open(p, encoding='utf-8')))
    for r in rows:
        if r['controller'] == ctrl and r['factor'] == factor:
            r.update({k: '' if v is None else str(v) for k, v in upd.items()})
    with open(p, 'w', newline='', encoding='utf-8') as f:
        w = _csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    _reseal(d)


def _s03_with_pos_kp(tmp_path, trial=False, **upd):
    """S03 fixture + fake dll with the sealed PID pos_kp row updated; returns the s03 dir."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, dll=str(fake), trial=trial)
    _edit_row(d, 'pos_kp', **upd)
    return d


def test_c3_42_codex_domain_outside_the_reference_box(tmp_path, monkeypatch):
    """C3-42 (S03 v8.6 3.1b item 2), the Codex counter-example: sang_loc pos_kp L=2, a=0.2, b=20,
    b_n=40, H=50 -- [2, 50] is not inside W = [0.2, 40]; refused by read_domain and by s4.main."""
    d = _s03_with_pos_kp(tmp_path, trial=True, L=2, H=50, a=0.2, b=20, b_n=40,
                         scale=s3.scale_of(2, 50)[0])
    with pytest.raises(SystemExit, match='W = '):
        s4.read_rsm_domain(str(d), 'PID')
    with pytest.raises(_Reached):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', True)
    assert not (tmp_path / 'out' / 'lock.yaml').exists()


@pytest.mark.parametrize('case,bad', (
    ('H_eq_bn', False), ('H_above_bn', True), ('H_rel_eps', True), ('L_eq_a', False),
    ('L_below_a', True), ('a_zero', True), ('a_empty', True), ('a_nan', True), ('bn_inf', True)))
def test_c3_42_reference_box_edges(tmp_path, case, bad):
    """C3-42: the W = [a, b_n] check is binary64 and inclusive at the bound: equal is inside, one ulp
    (or a 5e-10 relative step, far below 1e-9) outside is refused; a > 0; a and b_n finite."""
    L, H, a, b_n = 2.0, 8.0, 2.0, 8.0                     # the accepted edges: L == a, H == b_n
    if case == 'H_above_bn':
        H = math.nextafter(8.0, math.inf)
    elif case == 'H_rel_eps':
        H = 8.0 * (1 + 5e-10)
    elif case == 'L_below_a':
        L = math.nextafter(2.0, 0.0)
    upd = dict(L=L, H=H, a=a, b=20.0, b_n=b_n, scale=s3.scale_of(L, H)[0])
    if case == 'a_zero':
        upd['a'] = 0.0
    elif case == 'a_empty':
        upd['a'] = None
    elif case == 'a_nan':
        upd['a'] = 'nan'
    elif case == 'bn_inf':
        upd['b_n'] = 'inf'
    d = _s03_with_pos_kp(tmp_path, **upd)
    if bad:
        with pytest.raises(SystemExit):
            s4.read_rsm_domain(str(d), 'PID')
    else:
        assert s4.read_rsm_domain(str(d), 'PID')


@pytest.mark.parametrize('val', ('nan', 'inf', ''))
@pytest.mark.parametrize('field', ('L', 'H'))
@pytest.mark.parametrize('nguon', ('sang_loc', 'du_phong'))
def test_c3_42_non_finite_level_refused(tmp_path, val, field, nguon):
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, dll=str(fake), nguon_mien=nguon)
    _edit_row(d, 'pos_kp', **{field: val})
    with pytest.raises(SystemExit, match='finite'):
        s4.read_rsm_domain(str(d), 'PID')


@pytest.mark.parametrize('sc', ('xyz', 'lin'))          # pos_kp [0.5, 8] wants 'log'
@pytest.mark.parametrize('nguon', ('sang_loc', 'du_phong'))
def test_c3_42_wrong_scale_refused(tmp_path, sc, nguon):
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, dll=str(fake), nguon_mien=nguon)
    _edit_row(d, 'pos_kp', scale=sc)
    with pytest.raises(SystemExit, match='scale'):
        s4.read_rsm_domain(str(d), 'PID')


@pytest.mark.parametrize('nguon', ('sang_loc', 'du_phong'))
def test_c3_42_exactly_one_row_per_gain(tmp_path, nguon):
    """C3-42: a factor twice (the last row used to win), a row that is not a gain of the controller,
    and a missing factor (the old message) are all refused by read_domain and domain_source."""
    import csv as _csv
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, dll=str(fake), nguon_mien=nguon)
    p = d / 'sealed' / 'levels_sangloc.csv'
    rows = list(_csv.DictReader(open(p, encoding='utf-8')))
    pos = next(r for r in rows if r['controller'] == 'PID' and r['factor'] == 'pos_kp')
    keep = [r for r in rows if r['controller'] != 'PID' or r['factor'] != 'pos_kp']

    def wr(rr):
        with open(p, 'w', newline='', encoding='utf-8') as f:
            w = _csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rr)
        _reseal(d)

    wr(keep + [dict(pos, H='9.9')] + [pos])                             # the last row used to win
    with pytest.raises(SystemExit, match='exactly one row'):
        s4.read_rsm_domain(str(d), 'PID')
    with pytest.raises(SystemExit, match='exactly one row'):
        s4.domain_source(str(d), 'PID')
    wr(keep + [dict(pos, factor='not_a_gain')] + [pos])
    with pytest.raises(SystemExit, match='not a gain'):
        s4.read_rsm_domain(str(d), 'PID')
    with pytest.raises(SystemExit, match='not a gain'):
        s4.domain_source(str(d), 'PID')
    wr(keep)
    with pytest.raises(SystemExit, match='has no level for'):
        s4.read_rsm_domain(str(d), 'PID')


@pytest.mark.parametrize('case,bad', (('at_cap', False), ('above_cap', True), ('above_cap_f32', True)))
def test_c3_42_omega_o_cap(tmp_path, case, bad):
    """C3-42 (S03 2.1): an omega_o upper level above the cap 48 is refused even inside W; H == 48 and
    b_n == 48 is the accepted edge."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, dll=str(fake))
    if case == 'at_cap':
        upd = dict(L=20, H=48.0, a=20.0, b=60.0, b_n=48.0, scale=s3.scale_of(20, 48)[0])
    elif case == 'above_cap':
        upd = dict(L=20, H=48.0000001, a=20.0, b=60.0, b_n=60.0, scale=s3.scale_of(20, 48.0000001)[0])
    else:
        H = float(np.nextafter(np.float32(48), np.float32(np.inf)))
        upd = dict(L=20, H=H, a=20.0, b=60.0, b_n=60.0, scale=s3.scale_of(20, H)[0])
    _edit_row(d, 'omega_o_xy', ctrl='ADRC', **upd)
    if bad:
        with pytest.raises(SystemExit, match='omega_o'):
            s4.read_rsm_domain(str(d), 'ADRC')
    else:
        assert s4.read_rsm_domain(str(d), 'ADRC')


def test_c3_42_out_of_range_result_only_at_the_same_point(tmp_path):
    """C3-42 'same point only': a sang_loc side gets its kiem_ngoai_mien result only when the sealed
    bound equals the sweep level of that side (the public levels.csv; never read for the domain)."""
    import csv as _csv
    d = _s03_dir(tmp_path)
    cols = ['dong', 'controller', 'factor', 'value', 'can', 'ket_qua']
    rows = [dict(dong='diem', controller='PID', factor='kp_xy', value=str(9 + i), can='H',
                 ket_qua='khong cod')
            for i in range(3)]
    rows += [dict(dong='diem', controller='PID', factor='kp_xy', value='0.4', can='L',
                  ket_qua='cod'),
             dict(dong='tong', controller='PID', ket_qua='da kiem du')]
    with open(d / 'kiem_ngoai_mien.csv', 'w', newline='', encoding='utf-8') as f:
        w = _csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    _reseal(d)
    by = {x['name']: x for x in s4.read_rsm_domain(str(d), 'PID')}
    assert by['kp_xy']['H_kiem'] != '' and by['kp_xy']['L_kiem'] != ''      # sweep H == sealed H == 8
    _edit_row(d, 'kp_xy', H=9.0, b_n=9.0, scale=s3.scale_of(0.5, 9.0)[0])   # sealed bound moved
    by = {x['name']: x for x in s4.read_rsm_domain(str(d), 'PID')}
    assert by['kp_xy']['H_kiem'] == '' and by['kp_xy']['L_kiem'] != ''
    (d / 'levels.csv').unlink()
    _reseal(d)
    by = {x['name']: x for x in s4.read_rsm_domain(str(d), 'PID')}
    assert by['kp_xy']['H_kiem'] == '' and by['kp_xy']['L_kiem'] == ''
    # du_phong: attached as before (no same-point rule)
    d2 = _s03_dir(tmp_path / 'b', nguon_mien='du_phong')
    import shutil
    shutil.copy(d / 'kiem_ngoai_mien.csv', d2 / 'kiem_ngoai_mien.csv')
    by = {x['name']: x for x in s4.read_rsm_domain(str(d2), 'PID')}
    assert by['kp_xy']['H_kiem'] != '' and by['kp_xy']['L_kiem'] != ''


@pytest.mark.parametrize('trial_val', ('1', '"true"'))
def test_c3_44_trial_must_be_a_bool(tmp_path, monkeypatch, trial_val):
    """C3-44: trial: 1 and trial: "true" are not the JSON bool; nothing under sealed/ is opened."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, trial=True, dll=str(fake))
    _set_trial(d, trial_val)
    spy = _OpenSpy(monkeypatch)
    with pytest.raises(SystemExit, match='bool'):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', True)
    assert not spy.under(d / 'sealed')
    assert not (tmp_path / 'out' / 'lock.yaml').exists()


def test_c3_44_main_mode_trial_must_be_a_bool(tmp_path, monkeypatch):
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, _runs(), dll=str(fake))
    _set_trial(d, '1')
    with pytest.raises(SystemExit, match='bool'):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', False)


def test_c3_44_post_and_sens_after_trial_must_be_a_bool(tmp_path):
    """post() and sens_after() go through check_s03_trial -> the same exact-bool rule on the lock's
    S03 run."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, trial=True, dll=str(fake))
    _set_trial(d, '1')
    out = _lock_dir(tmp_path / 'r', tool_check=True, s03=d, unsealed=False)
    for f in (lambda: s4.post(argparse.Namespace(out=str(out), dll=str(fake))),
              lambda: s4.sens_after(argparse.Namespace(out=str(out), dll=str(fake), io_delay_ms=None))):
        with pytest.raises(SystemExit, match='bool'):
            f()


_C3_LINK_FILES = ('sealed/levels_sangloc.csv', 'sealed/design.csv', 'sealed/sangloc/ket_qua.json',
                  'sealed/sangloc_thu/so_dem.json', 'sealed/manifest.json')


@pytest.mark.parametrize('rel', _C3_LINK_FILES)
def test_c3_44_hard_link_alias_refused(tmp_path, monkeypatch, rel):
    """C3-44: a sealed S03 file hard-linked to an outside file is refused before it is opened; the
    outside file is never opened (identity of the opened descriptor, not the name)."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, trial=True, dll=str(fake))
    target = d / 'sealed_test' / 'runs_test.csv'
    target.parent.mkdir(parents=True)
    target.write_bytes(b'sealed test bytes')
    p = d.joinpath(*rel.split('/'))
    p.unlink()
    os.link(target, p)
    spy = _OpenSpy(monkeypatch)
    with pytest.raises(SystemExit, match='one name'):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', True)
    assert not spy.opened(target)


def test_c3_44_hard_link_on_runs_csv_refused(tmp_path, monkeypatch):
    """A main-mode input hard-linked to an outside file: refused, never opened. S04 v6.10 3 (B3): the main-mode
    input of the mu rule is a screening file (MU_FILES), no longer sealed/runs.csv (the test name is kept)."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, _runs(), dll=str(fake))
    target = d / 'sealed_test' / 'runs_test.csv'
    target.parent.mkdir(parents=True)
    target.write_bytes(b'sealed test bytes')
    linked = d / 'sealed' / 'sangloc' / f'evals_{s4.SCREEN_SETS[0]}.csv'
    linked.unlink()
    os.link(target, linked)
    spy = _OpenSpy(monkeypatch)
    with pytest.raises(SystemExit, match='one name'):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', False)
    assert not spy.opened(target)


def test_c3_44_junction_on_sangloc_thu_refused(tmp_path, monkeypatch):
    """C3-44: sealed/sangloc_thu replaced by a junction to another folder is refused (realpath check);
    the file behind the junction is never opened."""
    import _winapi
    if not hasattr(_winapi, 'CreateJunction'):
        pytest.skip('junctions need Windows')
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, trial=True, dll=str(fake))
    other = tmp_path / 'elsewhere' / 'sangloc_thu'
    other.mkdir(parents=True)
    (other / 'so_dem.json').write_text('{}')
    import shutil
    shutil.rmtree(d / 'sealed' / 'sangloc_thu')
    _winapi.CreateJunction(str(other), str(d / 'sealed' / 'sangloc_thu'))
    spy = _OpenSpy(monkeypatch)
    with pytest.raises(SystemExit, match='link|resolves'):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', True)
    assert not spy.opened(other / 'so_dem.json')


def test_c3_44_symlink_on_sangloc_thu_refused(tmp_path, monkeypatch):
    """Same as the junction case with a directory symlink (skipped where os.symlink is not allowed)."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, trial=True, dll=str(fake))
    other = tmp_path / 'elsewhere2' / 'sangloc_thu'
    other.mkdir(parents=True)
    (other / 'so_dem.json').write_text('{}')
    import shutil
    shutil.rmtree(d / 'sealed' / 'sangloc_thu')
    try:
        os.symlink(str(other), str(d / 'sealed' / 'sangloc_thu'), target_is_directory=True)
    except OSError as e:
        pytest.skip(f'os.symlink not permitted: {e}')
    spy = _OpenSpy(monkeypatch)
    with pytest.raises(SystemExit, match='link|resolves'):
        _run_main(monkeypatch, tmp_path, d, 'trial', 'PID', True)
    assert not spy.opened(other / 'so_dem.json')


def test_c3_44_opened_file_identity_rechecked(tmp_path, monkeypatch):
    """C3-44, the fstat branch: when the descriptor of the opened file is not the checked directory
    entry (here a forced st_nlink = 2), s03_read refuses."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, trial=True, dll=str(fake))
    real_fstat = os.fstat
    want_ino = os.lstat(d / 'sealed' / 'design.csv').st_ino

    def fake_fstat(fd):
        st = real_fstat(fd)
        if st.st_ino == want_ino:
            seq = list(st)
            seq[3] = 2                                    # st_nlink
            st = os.stat_result(seq)
        return st

    monkeypatch.setattr(os, 'fstat', fake_fstat)
    with pytest.raises(SystemExit, match='opened'):
        s4.s03_read(str(d), 'sealed/design.csv')


def test_c3_45_source_lock_covers_every_phase_source(tmp_path):
    """C3-45: the fingerprint locks the union of the phase source lists (the screening script and
    tools/mo_hinh_con.py at the first trial); SIM_SOURCES itself is unchanged."""
    fake = _fake_dll(tmp_path)
    d = _s03_dir(tmp_path, dll=str(fake))
    fp = s4.fingerprint(str(fake), str(d))
    assert set(fp['scripts']) == set(s4.LOCKED_SOURCES)
    assert s4.S03_SCREEN_SCRIPT in fp['scripts'] and 'tools/mo_hinh_con.py' in fp['scripts']
    assert list(s4.SIM_SOURCES) == list(s4.SOURCES) + [s4.S03_SCREEN_SCRIPT]


@pytest.mark.parametrize('diff_file', ('tools/mo_hinh_con.py',))
def test_c3_45_post_compares_the_changed_source(tmp_path, monkeypatch, diff_file):
    """C3-45: a source that differs from the S03 script commit stops the post phase at the start
    (a main lock), and only warns for a tool-check lock."""
    real_blob = s4.blob_at
    monkeypatch.setattr(s4, 'blob_at',
                        lambda c, n: 'changed' if n == diff_file else real_blob(c, n))
    with pytest.raises(SystemExit, match=f'not the sources of the S03 script commit: {diff_file}'):
        _fake_post(tmp_path, monkeypatch)


@pytest.mark.parametrize('diff_file', ('tools/mo_hinh_con.py',))
def test_c3_45_tool_check_lock_only_warns(tmp_path, monkeypatch, capsys, diff_file):
    real_blob = s4.blob_at
    monkeypatch.setattr(s4, 'blob_at',
                        lambda c, n: 'changed' if n == diff_file else real_blob(c, n))
    rc, notes, *_ = _fake_post(tmp_path, monkeypatch, tool_check=True, levels=(0.5,))
    assert rc == 0 and 'WARNING (--tool-check)' in capsys.readouterr().out


def test_c3_45_post_compares_the_screening_script(tmp_path, monkeypatch):
    real_blob = s4.blob_at
    monkeypatch.setattr(s4, 'blob_at',
                        lambda c, n: 'changed' if n == s4.S03_SCREEN_SCRIPT else real_blob(c, n))
    with pytest.raises(SystemExit, match='not the sources of the S03 script commit: fwsim/s03_sangloc.py'):
        _fake_post(tmp_path, monkeypatch)


def test_c3_45_sens_after_compares_the_sources(tmp_path, monkeypatch):
    """sens_after on a finished post folder runs the same source comparison."""
    rc, notes, out, sel = _fake_post(tmp_path, monkeypatch)
    assert rc == 0
    real_blob = s4.blob_at
    monkeypatch.setattr(s4, 'blob_at',
                        lambda c, n: 'changed' if n == 'tools/mo_hinh_con.py' else real_blob(c, n))
    with pytest.raises(SystemExit, match='not the sources of the S03 script commit: tools/mo_hinh_con.py'):
        s4.sens_after(argparse.Namespace(out=str(out), dll=str(tmp_path / 'fake.dll'),
                                         io_delay_ms=None))


def test_c3_45_lock_fingerprint_difference_stops_post(tmp_path, monkeypatch):
    """A lock whose fingerprint['scripts']['tools/mo_hinh_con.py'] differs is refused by
    check_fingerprint before any check of the run data."""
    rc, notes, out, sel = _fake_post(tmp_path, monkeypatch)
    assert rc == 0
    lock = json.loads((out / 'lock.yaml').read_text(encoding='utf-8'))
    lock['common']['fingerprint']['scripts']['tools/mo_hinh_con.py'] = 'changed'
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    import shutil
    shutil.rmtree(out / 'post_checks')                     # post refuses a finished folder earlier
    with pytest.raises(SystemExit, match='scripts'):
        s4.post(argparse.Namespace(out=str(out), dll=str(tmp_path / 'fake.dll')))


def test_c3_46_determinism_all_equal(tmp_path, monkeypatch):
    """C3-46: identical digests in the GA evals rows and the new-process runs -> rc 0, no cho_liam."""
    rc, notes, out, sel = _fake_post(tmp_path, monkeypatch)
    assert rc == 0 and notes['cho_liam'] == []
    assert notes['determinism_all_equal'] is True
    assert notes['notes']['PID determinism']['all_equal'] is True
    assert notes['notes']['PID determinism']['n_runs'] == 2
    det = list(csv.DictReader(open(out / 'post_checks' / 'determinism.csv', encoding='utf-8')))
    assert len(det) == 2 and all(r['equal'] == 'true' for r in det)


@pytest.mark.parametrize('case, error_type', [('exit', 'S03Stop'), ('missing', 'FileNotFoundError'),
                                            ('bad_pickle', 'UnpicklingError')])
def test_c3_46_determinism_launch_failure_waits_for_liam(tmp_path, monkeypatch, capsys, case, error_type):
    real_run = subprocess.run
    secret = 'private determinism child stderr'

    def run(cmd, *args, **kwargs):
        if '--determinism-child' not in cmd:
            return real_run(cmd, *args, **kwargs)
        if case == 'bad_pickle':
            Path(cmd[-1] + '.out').write_bytes(b'\xff')
        return subprocess.CompletedProcess(cmd, 7 if case == 'exit' else 0, '', secret)

    monkeypatch.setattr(subprocess, 'run', run)
    rc, notes, out, selected = _fake_post(tmp_path, monkeypatch, tool_check=True, use_real_determinism=True)
    assert rc == 2 and notes['post_trang_thai'] == s4.POST_DONE
    assert notes['determinism_all_equal'] is False
    check = notes['notes']['PID determinism']
    assert check['all_equal'] is False and check['n_runs_planned'] == 2 and check['n_runs'] == 0   # X5V3-8
    assert check['reasons'][0] == f'PID: determinism worker failed ({error_type})'
    assert notes['cho_liam'] == [dict(controller='PID', check='determinism', lan_thu=1, reasons=check['reasons'])]
    with (out / 'post_checks' / 'determinism.csv').open(encoding='utf-8') as f:
        det = list(csv.DictReader(f))
    assert len(det) == 2 and all(r['equal'] == 'false' for r in det)
    assert (out / 'selected.csv').read_bytes() == selected
    captured = capsys.readouterr()
    assert 'TELL LIAM' in captured.out
    assert secret not in captured.out + captured.err + json.dumps(notes)


def _c3_det_case(case):
    """det_mod / evals_mod kwargs of _fake_post for one C3-46 counter-example."""
    if case == 'drop_last':
        return dict(det_mod=lambda j, r: r[:-1])
    if case == 'extra':
        return dict(det_mod=lambda j, r: r + [dict(r[-1], key=('ADRC', j[-1][2], j[-1][3]))])
    if case == 'duplicate_first':
        return dict(det_mod=lambda j, r: [r[0], r[0]])
    if case == 'digest_none':
        return dict(det_mod=lambda j, r: [dict(rr, digest=None) if i == 1 else rr
                                          for i, rr in enumerate(r)])
    if case == 'digest_diff':
        return dict(det_mod=lambda j, r: [dict(rr, digest={'t': ['float64', [3], 'cd' * 32]})
                                          if i == 1 else rr for i, rr in enumerate(r)])
    if case == 'ga_missing':
        return dict(evals_mod=lambda rows: rows[:-1])
    if case == 'ga_hash_empty':
        return dict(evals_mod=lambda rows: [dict(rr, log_sha256='') if i == 0 else rr
                                            for i, rr in enumerate(rows)])
    if case == 'ga_hash_bad':
        return dict(evals_mod=lambda rows: [dict(rr, log_sha256='xyz') if i == 0 else rr
                                            for i, rr in enumerate(rows)])
    if case == 'ga_extra_key':
        return dict(evals_mod=lambda rows: rows + [dict(rows[-1], v=9.9, mu=9.9)])
    raise AssertionError(case)


@pytest.mark.parametrize('case', ('drop_last', 'extra', 'duplicate_first', 'digest_none', 'digest_diff', 'ga_missing',
                                  'ga_hash_empty', 'ga_hash_bad', 'ga_extra_key'))
def test_c3_46_determinism_mismatch_waits_for_liam(tmp_path, monkeypatch, case):
    """C3-46: every mismatch between the GA attempt-1 rows and the new-process runs gives rc 2 with a
    cho_liam determinism item; determinism.csv keeps one row per expected key, equal false for it."""
    rc, notes, out, sel = _fake_post(tmp_path, monkeypatch, **_c3_det_case(case))
    assert rc == 2 and notes['cho_liam'] and notes['cho_liam'][0]['check'] == 'determinism'
    assert notes['determinism_all_equal'] is False
    assert notes['notes']['PID determinism']['all_equal'] is False
    assert notes['notes']['PID determinism']['reasons']
    det = list(csv.DictReader(open(out / 'post_checks' / 'determinism.csv', encoding='utf-8')))
    assert len(det) == 2
    if case in ('drop_last', 'digest_none', 'digest_diff', 'ga_missing'):
        assert det[1]['equal'] == 'false' and det[0]['equal'] == 'true'
    elif case in ('extra', 'ga_extra_key'):
        assert all(r['equal'] == 'true' for r in det)         # an extra row: the keys still match
    elif case == 'duplicate_first':
        assert all(r['equal'] == 'false' for r in det)
        reasons = notes['notes']['PID determinism']['reasons']
        assert any('2 new-process results' in reason for reason in reasons)
        assert any('missing row' in reason for reason in reasons)
    else:
        assert det[0]['equal'] == 'false'


def test_c3_46_determinism_matches_reordered_child_results(tmp_path, monkeypatch):
    other = {'t': ['float64', [3], 'cd' * 32]}
    rc, notes, _, _ = _fake_post(tmp_path, monkeypatch,
                                det_mod=lambda jobs, res: [dict(res[1], digest=other), res[0]],
                                evals_mod=lambda rows: [rows[0], dict(rows[1], log_sha256=s4.digest_sha(other),
                                                                      log_sha256_full=s4.digest_sha_full(other))])
    assert rc == 0 and notes['determinism_all_equal'] is True and notes['cho_liam'] == []


@needs_dll
def test_c3_46_real_child_returns_run_key_and_digest(tmp_path):
    fw = fwsim.FirmwareSim(_DLL)
    _, log = s4.run_gate(fw, s4.o1.Path8(), 'PID', G_PID, 0.2, 0.5)
    [child] = s4.run_determinism(_DLL, [('PID', G_PID, 0.2, 0.5)], str(tmp_path))
    assert child['key'] == ('PID', 0.2, 0.5)
    assert s4.digest_sha(child['digest']) == s4.log_sha(log)


def test_c3_46_determinism_rows_unit(tmp_path):
    """The (v, mu) counting of determinism_rows: a duplicated GA row and a result outside the runs are
    reasons (the row-level duplicates are caught even earlier by check_eval_keys)."""
    dig = s4.digest_sha(_DIG)
    jobs = [('PID', {}, 0.2, 0.5)]
    ga = [dict(controller='PID', v='0.2', mu='0.5', attempt='1', log_sha256=dig),
          dict(controller='PID', v='0.2', mu='0.5', attempt='1', log_sha256=dig)]
    child = [dict(key=('PID', 0.2, 0.5), digest=dict(_DIG))]
    rows, why = s4.determinism_rows('PID', False, jobs, child, ga)
    assert len(rows) == 1 and rows[0]['equal'] is False and why and '2 GA evals rows' in why[0]
    rows, why = s4.determinism_rows('PID', False, jobs, child,
                                    [dict(controller='PID', v='9.9', mu='9.9', attempt='1',
                                          log_sha256=dig)])
    assert why and 'extra row' in why[0]
    rows, why = s4.determinism_rows('PID', True, [], child,
                                    [dict(controller='PID', v='1', mu='2', attempt='1',
                                          log_sha256=dig)])
    assert len(rows) == 0 and len(why) == 3           # count, extra GA row, extra result


def _gs_stub(monkeypatch):
    """gain_send with a fake ESP32 that answers the applied gains as float32 reprs."""
    import gain_send as gs
    calls = []

    def exch(ip, port, make_packet, timeout, tries, log=print):
        calls.append(make_packet(7))
        return dict(ok='1', req_id='1', id='1', ctrl='PID', mac='aa', boot='1', sha='s', env='e',
                    applied_n='0', **{n: repr(float(np.float32(v))) for n, v in G_PID.items()}), 1

    monkeypatch.setattr(gs, 'exchange', exch)
    return gs, calls


def _gain_base():
    gains = ','.join(f'{n}={v}' for n, v in G_PID.items())
    return ['--ip', '127.0.0.1', '--port', '9', '--ctrl', 'PID', '--id', '1', '--gains', gains]


def test_c3_47_post_notes_commit_selected_and_send(tmp_path, monkeypatch, capsys):
    """C3-8: post writes post_trang_thai hoan_tat, selected_sha256 of the raw bytes and tool_check
    false; gain_send --s04-run on that folder sends."""
    rc, notes, out, sel = _fake_post(tmp_path / 'a', monkeypatch)
    assert rc == 0
    assert notes['post_trang_thai'] == 'hoan_tat'
    assert notes['selected_sha256'] == hashlib.sha256(sel).hexdigest()
    assert notes['selected_sha256_lf'] == hashlib.sha256(sel.replace(b'\r\n', b'\n')).hexdigest()
    assert notes['tool_check'] is False
    gs, calls = _gs_stub(monkeypatch)
    assert gs.main(_gain_base() + ['--s04-run', str(out)]) == 0 and calls
    txt = capsys.readouterr().out
    assert '#ban_giao_s04,' in txt and 'selected_sha256=' in txt


def test_c3_47_send_refused_when_selected_changed_after_post(tmp_path, monkeypatch, capsys):
    """C3-8: selected.csv changed after the post checks hashed it -> refused (5), nothing sent;
    the same content with CRLF line ends is accepted through selected_sha256_lf."""
    rc, notes, out, sel = _fake_post(tmp_path / 'a', monkeypatch)
    assert rc == 0
    gs, calls = _gs_stub(monkeypatch)
    base = _gain_base() + ['--s04-run', str(out)]
    p = out / 'selected.csv'
    p.write_bytes(sel + b'\n')
    assert gs.main(base) == 5 and calls == []
    assert capsys.readouterr().out.rstrip().endswith('#ket_qua,ma=5')
    p.write_bytes(sel)
    assert gs.main(base) == 0 and len(calls) == 1
    b2 = bytearray(sel)
    i = b2.index(b'1')
    b2[i:i + 1] = b'9' if b2[i:i + 1] != b'9' else b'8'
    p.write_bytes(bytes(b2))
    assert gs.main(base) == 5 and len(calls) == 1
    p.write_bytes(sel.replace(b'\r\n', b'\n'))                      # same content, LF line ends
    assert gs.main(base) == 0 and len(calls) == 2


@pytest.mark.parametrize('bad', ([None], [{}], [{'controller': 'PID', 'check': 'x'}],
                                 [{'controller': 'PID', 'check': 'x', 'reasons': 'r'}]))
def test_c3_47_send_refused_for_broken_cho_liam(tmp_path, monkeypatch, capsys, bad):
    """C3-47: a cho_liam item that is not {controller: str, check: str, reasons: list} is a broken
    hand-over record: refused (5), and --liam-da-quyet cannot override it."""
    rc, notes, out, sel = _fake_post(tmp_path / 'a', monkeypatch)
    assert rc == 0
    gs, calls = _gs_stub(monkeypatch)
    p = out / 'post_checks' / 'notes.json'
    n = json.loads(p.read_text(encoding='utf-8'))
    n['cho_liam'] = bad
    p.write_text(json.dumps(n), encoding='utf-8')
    base = _gain_base() + ['--s04-run', str(out)]
    assert gs.main(base) == 5 and calls == []
    assert capsys.readouterr().out.rstrip().endswith('#ket_qua,ma=5')
    assert gs.main(base + ['--liam-da-quyet', 'x']) == 5 and calls == []


@pytest.mark.parametrize('state', ('dang_chay', None))
def test_c3_47_send_refused_when_post_not_done(tmp_path, monkeypatch, capsys, state):
    """C3-8: post_trang_thai 'dang_chay' or absent -> the post phase did not run to its end: refused."""
    rc, notes, out, sel = _fake_post(tmp_path / 'a', monkeypatch)
    assert rc == 0
    gs, calls = _gs_stub(monkeypatch)
    p = out / 'post_checks' / 'notes.json'
    n = json.loads(p.read_text(encoding='utf-8'))
    if state is None:
        del n['post_trang_thai']
    else:
        n['post_trang_thai'] = state
    p.write_text(json.dumps(n), encoding='utf-8')
    assert gs.main(_gain_base() + ['--s04-run', str(out)]) == 5 and calls == []
    assert capsys.readouterr().out.rstrip().endswith('#ket_qua,ma=5')


def test_c3_47_tool_check_post_never_handed_over(tmp_path, monkeypatch, capsys):
    """C3-47: a tool-check S04 run is never handed over to the HIL."""
    rc, notes, out, sel = _fake_post(tmp_path / 'a', monkeypatch, tool_check=True, levels=(0.5,))
    assert rc == 0 and notes['tool_check'] is True
    gs, calls = _gs_stub(monkeypatch)
    assert gs.main(_gain_base() + ['--s04-run', str(out)]) == 5 and calls == []
    assert capsys.readouterr().out.rstrip().endswith('#ket_qua,ma=5')


def test_c3_47_determinism_difference_gates_the_send(tmp_path, monkeypatch, capsys):
    """C3-46 + C3-47: a post with a determinism finding refuses the send; --liam-da-quyet sends."""
    rc, notes, out, sel = _fake_post(tmp_path / 'a', monkeypatch,
                                     det_mod=lambda j, r: r[:-1])
    assert rc == 2 and notes['cho_liam'][0]['check'] == 'determinism'
    gs, calls = _gs_stub(monkeypatch)
    base = _gain_base() + ['--s04-run', str(out)]
    assert gs.main(base) == 5 and calls == []
    assert gs.main(base + ['--liam-da-quyet', 'Liam checked']) == 0 and len(calls) == 1


def test_c3_47_gain_send_needs_a_declared_source(tmp_path, monkeypatch, capsys):
    """C3-8: no --s04-run and no --nguon-gain-tay -> refused (5); a manual set names its source."""
    gs, calls = _gs_stub(monkeypatch)
    base = _gain_base()
    assert gs.main(base) == 5 and calls == []
    assert capsys.readouterr().out.rstrip().endswith('#ket_qua,ma=5')
    assert gs.main(base + ['--nguon-gain-tay', 'thu ban']) == 0 and len(calls) == 1
    txt = capsys.readouterr().out
    assert '#nguon_gain,loai=tay,mo_ta="thu ban"' in txt
    assert gs.main(base + ['--nguon-gain-tay', 'x', '--s04-run', 'y']) == 1
    assert gs.main(base + ['--nguon-gain-tay', '   ']) == 1


@needs_dll
def test_c3_48_kep_values_in_the_ga_evals(tmp_path):
    """C3-48 (S03 v8.6 11.6): the DLL has the kep channel (asserted, never skipped); PID evals rows
    hold three finite clamp fractions in [0, 1] and kep_note ''; ADRC rows are empty everywhere;
    the CSV round-trip keeps both."""
    fw = fwsim.FirmwareSim(_DLL)
    assert getattr(fw, 'kep_cols', 0) != 0, 'fwsim.dll has no kep channel'
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    ev = s4.Evaluator(fw, _DLL, 'PID', [0.2], [0.436], str(tmp_path / 'p'))
    ev.candidate(s3.defaults(fw, 'PID'), 1, 1, 0)
    rows = [e for e in ev.evals if str(e['attempt']) == '1']
    assert rows
    for e in rows:
        for k in s4.KEP_FRAC_COLS:
            v = float(e[k])
            assert math.isfinite(v) and 0.0 <= v <= 1.0
        assert e['kep_note'] == ''
    ev2 = s4.Evaluator(fw, _DLL, 'ADRC', [0.2], [0.436], str(tmp_path / 'a'))
    ev2.candidate(s3.defaults(fw, 'ADRC'), 1, 1, 0)
    rows_a = [e for e in ev2.evals if str(e['attempt']) == '1']
    assert rows_a
    for e in rows_a:
        assert all(e[k] == '' for k in s4.KEP_FRAC_COLS + ['kep_note'])
    p = tmp_path / 'evals.csv'
    s4.write_rows(str(p), rows + rows_a, s4.EVAL_COLS)
    back = {e['controller']: e for e in s4.read_csv(str(p))}
    assert all(0.0 <= float(back['PID'][k]) <= 1.0 for k in s4.KEP_FRAC_COLS)
    assert all(back['ADRC'][k] == '' for k in s4.KEP_FRAC_COLS + ['kep_note'])


@needs_dll
@needs_dll
@pytest.mark.parametrize('phase', ('trial', 'main'))
def test_c3_48_kep_lech_stops_ga_and_seals_reason(tmp_path, monkeypatch, capsys, phase):
    d = _s03_dir(tmp_path, runs=_runs())
    out = tmp_path / 'out'
    lock = None
    if phase == 'main':
        _c3_lock(out, d, False)
        lock = (out / 'lock.yaml').read_bytes()
    pre = tmp_path / 'pre.json'
    pre.write_text(json.dumps({k: 'checked' for k in s4.PRECONDITIONS}), encoding='utf-8')
    simulate = fwsim.simulate

    def simulate_with_kep_lech(*args, **kwargs):
        log = simulate(*args, **kwargs)
        log['kep'][0, fwsim.KEP_COLS.index('kep_lech')] = 1
        return log

    def run_one_candidate(ev, *args, **kwargs):
        ev.candidate(G_PID, 1, 1, 0)
        pytest.fail('GA continued after kep_lech')

    monkeypatch.setattr(fwsim, 'simulate', simulate_with_kep_lech)
    monkeypatch.setattr(s4, 'run_seed', run_one_candidate)
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', phase, '--controller', 'PID', '--s03', str(d),
                                    '--dll', _DLL, '--s03-unsealed', '--preconditions', str(pre), '--out', str(out),
                                    '--t-ga-hours', '2', '--t-s3-hours', '1'])    # B4: T_GA before level 0
    assert s4.main() == 2
    phases = json.loads((out / 'phases.json').read_text(encoding='utf-8'))
    assert phases[-1]['status'] == 'stopped'
    assert s4.meta_value((out / 'meta.yaml').read_text(encoding='utf-8'), 'running') is None
    stop = json.loads((out / phases[-1]['stop_file']).read_text(encoding='utf-8'))
    assert stop['phase'] == phase and 'kep_lech set' in stop['stop']
    assert 'kep_lech' not in capsys.readouterr().out
    assert 'kep_lech' not in (out / 'phases.json').read_text(encoding='utf-8')
    assert not (out / 'selected.csv').exists()
    if lock is None:
        assert not (out / 'lock.yaml').exists()
    else:
        assert (out / 'lock.yaml').read_bytes() == lock


def test_c3_48_hash_compat_with_and_without_kep(tmp_path):
    """C3-48: log_sha is on fwsim.BIT_EXACT_KEYS only, so a log with the kep channel and the same log
    without it hash identically (old-DLL comparisons still work)."""
    fw = fwsim.FirmwareSim(_DLL)
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    import o1_feasibility as o1
    res, log = s4.run_gate(fw, o1.Path8(), 'PID', s3.defaults(fw, 'PID'), 0.2, 0.436)
    assert 'kep' in log
    assert s4.log_sha(log) == s4.log_sha({k: v for k, v in log.items() if k != 'kep'})


@needs_dll
def test_c3_48_same_dll_twice_bit_exact_including_kep(tmp_path):
    """C3-48: the same PID run twice in this process and once in a new process give identical FULL
    log_digest dicts, the 'kep' entry included (not only the kep-blind digest_sha)."""
    fw = fwsim.FirmwareSim(_DLL)
    if not fw.pos_cols:
        pytest.skip('DLL without pos_ctrl.c')
    import o1_feasibility as o1
    path, g = o1.Path8(), s3.defaults(fw, 'PID')
    res1, log1 = s4.run_gate(fw, path, 'PID', g, 0.2, 0.436)
    res2, log2 = s4.run_gate(fw, path, 'PID', g, 0.2, 0.436)
    d1, d2 = s3.log_digest(log1), s3.log_digest(log2)
    assert d1 == d2 and 'kep' in d1
    again = s3.run_in_new_process(_DLL, [('PID', g, 0.2, 0.436)], str(tmp_path / 'w'))[0]
    assert again['digest'] == d1


@pytest.mark.parametrize('hours, improve_again, expected', [(10000, False, 1), (10000, True, 2)])
def test_v610_budget_alternates_population_and_generations(tmp_path, monkeypatch, hours, improve_again, expected):
    calls = []
    ev = types.SimpleNamespace(ctrl='PID', evals=[])
    def seed_run(ev, dom, seed, pop, G, ref, history, trace):
        calls.append((pop, G, seed))
        trace.extend(dict(ga_seed=seed, gen=j, hv=10.) for j in range(1, G + 1))
        f1 = .05 if pop == 24 or not improve_again else .02
        return [P(f1, 2., x=(1.5,), seed=seed)], G, False
    monkeypatch.setattr(s4, 'run_seed', seed_run)
    lock = dict(pop=24, n_gen=20, T_GA=hours, trial_elapsed_s=1)
    seeds = list(s4.SEEDS)
    _, rows, stats = s4.budget_levels(ev, [dict(name='a', L=1., H=2., scale='log')],
                                      lock, seeds, (s4.D, s4.HV_REF_F2), [], [], str(tmp_path))
    assert calls == [(24 * 2**((k+1)//2), 20 * 2**(k//2), seed) for k in range(expected + 1) for seed in seeds]
    assert rows[-1]['budget_level'] == stats['budget_level'] == expected
    assert stats['budget_sufficient'] is True
    with pytest.raises(s3.S03Stop, match='levels 0 and 1'):
        s4.budget_levels(ev, [], dict(lock, T_GA=.001), seeds, (s4.D, s4.HV_REF_F2), [], [], str(tmp_path))


@pytest.mark.parametrize('seconds, delay_level, both_active, last_levels', [
    (29, None, False, None),       # two controller trials predict 30 s for levels 0 + 1
    (30, 0, False, (1, 1)),        # level 0 alone exhausts T_GA
    (49, None, False, (1, 1)),     # 19 s left, ADRC needs 20 s
    (50, None, False, (1, 2)),     # 20 s left, exactly enough for ADRC
    (50, None, True, (1, 1)),      # 20 s left, both need another level
    (70, 2, True, (2, 2)),         # PID overruns at level 2, ADRC still finishes it
])
def test_v77_main_shared_budget(tmp_path, monkeypatch, seconds, delay_level, both_active, last_levels):
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, mu=(.5,), gate=(.2,), dll=str(dll))
    out = tmp_path / 'out'
    lock = _c3_lock(out, s03, True, dll=dll)
    hours = seconds / 3600
    lock['common']['T_GA'] = hours
    pid = lock['controllers']['PID']
    pid.update(T_GA=hours, speeds=[.2], pop=2, n_gen=4, gen_rule=dict(base=4, multiplier=2),
               seeds=list(s4.SEEDS), trial_elapsed_s=1, trial_runs=8)
    lock['controllers']['ADRC'] = dict(pid, domain=s4.read_domain(str(s03), 'ADRC'))
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    fw = types.SimpleNamespace(kep_cols=7, build_info={'esp32': {'dirty': False}})
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: fw)

    now, calls, hills = 0., [], []
    monkeypatch.setattr(s4.time, 'monotonic', lambda: now)

    def run_seed(ev, dom, seed, pop, G, ref, history, hv):
        nonlocal now
        k = {(2, 4): 0, (4, 4): 1, (4, 8): 2}[pop, G]
        assert ref == (s4.D, 800.)
        calls.append((k, ev.ctrl, seed))
        short = k == 1 and ev.ctrl == 'PID' and seed == 1 and not both_active
        actual = 1 if short else G
        lo, hi = s4.ga_bounds(dom)
        xga = (lo + hi) / 2
        gains = s4.decode(dom, xga)
        f2 = 15. if k >= 1 and (ev.ctrl == 'ADRC' or both_active) else 10.
        for gen in range(1, actual + 1):
            for cand in range(pop):
                key = dict(controller=ev.ctrl, ga_seed=seed, gen=gen, cand_id=cand)
                history.append(dict(key, **gains, f1=.03, f2=f2, status='ok'))
                ev.evals.append(dict(key, v=.2, mu=.5, attempt=1, completed='true', status='ok'))
        # A level-0 PID with just two feasible seeds still has a union winner for the next comparison.
        feasible = k != 0 or ev.ctrl != 'PID' or both_active or seed <= 2
        hv.extend(dict(controller=ev.ctrl, ga_seed=seed, gen=g, hv=10. if feasible else 0.)
                  for g in range(actual + 1))
        now += pop * G / 8
        if k == delay_level and ev.ctrl == 'PID' and seed == 1:
            now += 80
        point = P(.03, f2, x=list(gains.values()), seed=seed, feasible=feasible)
        return [dict(point, xga=xga.tolist())], actual, False

    def hill(ev, dom, nodes, pareto, history, steps, level, deadline):
        nonlocal now
        hills.append((ev.ctrl, level, deadline))
        now += 1
        return s4.select(pareto)

    monkeypatch.setattr(s4, 'run_seed', run_seed)
    monkeypatch.setattr(s4, 'hill_climb', hill)
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'main', '--controller', 'PID', '--tool-check',
                                      '--s03', str(s03), '--dll', str(dll), '--out', str(out)])
    if last_levels is None:
        with pytest.raises(SystemExit, match='levels 0 and 1'):
            s4.main()
        assert calls == [] and hills == []
        return
    assert s4.main() == 0
    assert calls == [(k, ctrl, seed) for k in range(max(last_levels) + 1)
                     for ctrl, last in zip(s3.CONTROLLERS, last_levels) if k <= last for seed in s4.SEEDS]
    assert hills == [(ctrl, last, seconds) for ctrl, last in zip(s3.CONTROLLERS, last_levels)]
    for ctrl, last in zip(s3.CONTROLLERS, last_levels):
        stats = s4.meta_value((out / f'meta_{ctrl}.yaml').read_text(encoding='utf-8'), 'run')['selection']
        enough = last == 2 or (ctrl == 'PID' and not both_active)
        assert stats['budget_level'] == last and stats['budget_sufficient'] == enough
        assert stats['budget_note'] == ('đủ' if enough else 'ngân sách chưa đủ theo luật')
        selected = s4.read_csv(out / f'selected_{ctrl}.csv')
        assert {int(r['budget_level']) for r in selected} == {last}
        assert [r['nominal_candidates'] for r in stats['levels']] == [40 * 2**k for k in range(last + 1)]
        level = stats['levels'][1]
        short = ctrl == 'PID' and not both_active
        assert level['actual_candidates'] == (68 if short else 80)
        assert level['candidates_per_seed']['1'] == (4 if short else 16)
        assert level['generations_per_seed']['1'] == (1 if short else 4)
        if delay_level is not None and ctrl == 'PID':
            assert stats['levels'][delay_level]['overrun_s'] == pytest.approx(80)


@pytest.mark.parametrize('change, message', [
    (dict(T_GA=2), 'T_GA'), (dict(hv_ref=[s4.D, 80.]), 'HV reference'),
    (dict(trial_runs=1), 'levels 0 and 1')])
def test_v77_main_checks_second_trial_before_first_seed(tmp_path, monkeypatch, change, message):
    s03, tool_check = _s03_for_mode(tmp_path, 'mm_main')
    out = tmp_path / 'out'
    lock = _c3_lock(out, s03, tool_check, dll=tmp_path / 'fake.dll')
    lock['controllers']['ADRC'].update(change)
    (out / 'lock.yaml').write_text(json.dumps(lock), encoding='utf-8')
    with pytest.raises(SystemExit, match=message):
        _run_main(monkeypatch, tmp_path, s03, 'main', 'PID', tool_check)


class GridEvaluator:
    ctrl = 'PID'
    def __init__(self, objective):
        self.objective = objective
        self.evals = []
    def candidate(self, gains, seed, gen, cand):
        return dict(f1=self.objective(gains), f2=1., status='ok', n_run_error=0, **dict.fromkeys(
                    ('g1', 'g2', 'g3', 'g4', 'g5'), 0.))


def test_v78_hill_order_float32_cache_and_incumbent_tie():
    names = s3.FACTORS['PID']
    nodes = {n: [1., 2., 3.] for n in reversed(names)}
    x = [2. + 1e-9, 2.5, 1., 3., 2., 2., 2.]
    start = P(.04, 1., x, seed=5)
    cached = dict(zip(names, [1. + 1e-9, *x[1:]]))
    history = [dict(cached, gen=7, cand_id=9, ga_seed=1, budget_level=0,
                    f1=.04, f2=1., **dict.fromkeys(('g1', 'g2', 'g3', 'g4', 'g5'), 0.))]
    calls = []
    ev = GridEvaluator(lambda g: calls.append(g) or .04)
    trace = []
    chosen = s4.hill_climb(ev, DOM_PID7, nodes, [start], history, trace, 1)
    assert chosen['x'] == x
    expected = [[1., 3.], [2., 3.], [2.], [2.], [1., 3.], [1., 3.], [1., 3.]]
    assert [(r['factor'], float(np.float32(r[r['factor']]))) for r in trace] == [
        (name, v) for name, ns in zip(names, expected) for v in ns]
    assert trace[0]['origin'] == 'GA' and trace[0]['budget_level'] == 0 and len(calls) == len(trace) - 1
    assert all(r['stopped'] == 'theo_luat' and r['lan_thu'] == 1 for r in trace)
    assert 'không lân cận nào chưa thăm' in chosen['hill_note']


def test_v78_hill_adrc_triangle_never_runs(monkeypatch):
    g = dict(G_ADRC, omega_c_xy=100., omega_o_xy=48.)
    nodes = {n: [g[n]] for n in s3.FACTORS['ADRC']}
    nodes['omega_c_xy'].append(104.)
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *args: pytest.fail('outside triangle was simulated'))
    ev = s4.Evaluator(None, '', 'ADRC', [.2], [.5], '')
    trace = []
    s4.hill_climb(ev, DOM_ADRC7, nodes, [P(.01, 1., g.values())], [], trace, 0)
    assert [(r['status'], r['feasible'], r['stopped']) for r in trace] == [('ngoai_bang', False, 'theo_luat')]
    assert not ev.evals


def test_v78_hill_keeps_new_incumbent_on_second_step_tie():
    names = s3.FACTORS['PID']
    nodes = dict.fromkeys(names, [1., 2., 3.])
    x = [2.] * 7
    y = [2., 3., *x[2:]]
    ev = GridEvaluator(lambda g: .01 if g[names[1]] == 3. else .04)
    trace = []
    winner = s4.hill_climb(ev, DOM_PID7, nodes, [P(.04, 1., x)], [], trace, 0)
    assert winner['x'] == y and max(r['step'] for r in trace) == 2
    assert len([r for r in trace if r['step'] == 1]) == 14
    assert not any(r['chosen'] for r in trace if r['step'] == 2)


@pytest.mark.parametrize('prefix', [0, 1])
def test_v78_hill_T_GA_selects_only_finished_prefix(monkeypatch, prefix):
    names = s3.FACTORS['PID']
    nodes = {n: [1., 2., 3.] for n in names}
    x = [2.] * 7
    clock = [0.]
    monkeypatch.setattr(s4.time, 'monotonic', lambda: clock[0])
    def score(g):
        clock[0] += 2.
        return .01 if g[names[0]] == 1. else .001
    ev = GridEvaluator(score)
    trace = []
    winner = s4.hill_climb(ev, DOM_PID7, nodes, [P(.04, 1., x)], [], trace, 1, deadline=1 + 2 * prefix)
    assert winner['x'] == ([1., *x[1:]] if prefix else x)
    assert winner['hill_stop'] == 'T_GA' and trace[-1]['n_scored'] == prefix
    assert all(r['stopped'] == 'T_GA' and json.loads(r['winner']) == winner['x'] for r in trace)
    assert 'leo đồi dừng vì T_GA' in winner['hill_note'] and 'chưa chấm đủ lân cận' in winner['hill_note']


def _t_ga_step(ctrl, x):
    """X5S-15: the smallest valid lan_thu 1 trace, one step opened after T_GA (no neighbour scored)."""
    return dict(controller=ctrl, lan_thu=1, step=1, start=json.dumps(list(x)), factor='', origin='',
                feasible=False, chosen=False, stopped='T_GA', n_scored=0)


def test_v78_control_comparison_replays_lan_thu_1_prefix():
    names = s3.FACTORS['PID']
    x = [2.] * 7
    p = P(.04, 1., x)
    y = [1., *x[1:]]
    row = dict(zip(names, y), step=1, start=json.dumps(x), f1=.02, f2=2., ga_seed=2,
               chosen=True, feasible=True, stopped='T_GA', lan_thu=1, factor=names[0], n_scored=1)
    later = dict(row, lan_thu=2, start='[]')
    nodes = {n: [1., 2., 3.] for n in names}
    s4.control_comparison(GridEvaluator(None), nodes, [], [p], y, [later, row])


def test_x5s15_s3_ledger_is_one_evals_s3_with_row(tmp_path, monkeypatch):
    """X5S-15 (Sol round 2, S04 v6.11 8, 13.8): two S3 rows, the second with a diagnosis rerun. doi_chung_s3/
    has one evals_s3.csv (columns of evals.csv + row; key controller, row, v, mu, attempt unique) whose every
    row joins a row of points_PID.csv, the rerun included; notes.json counts 2 first attempts, 1 rerun."""
    import s03_sangloc as sl
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, dll=dll)
    out = tmp_path / 'run'
    lock = _c3_lock(out, s03, True, dll=dll)
    lock['common']['T_S3'] = 1
    (out / 'lock.yaml').write_text(json.dumps(lock))
    first = dict(kind='send_to_HIL', controller='PID', feasible=True, lan_thu=1, **G_PID)
    s4.write_rows(out / 'selected.csv', [first])
    s4.write_rows(out / 'pareto.csv', [dict(controller='PID', feasible=True, f1=.03, f2=1., ga_seed=1,
                                           gains=json.dumps(list(G_PID.values())))])
    s4.write_rows(out / 'leo_doi.csv', [_t_ga_step('PID', G_PID.values())])
    (out / 'post_checks').mkdir()
    raw = (out / 'selected.csv').read_bytes()
    (out / 'post_checks' / 'notes.json').write_text(json.dumps(dict(
        post_trang_thai=s4.POST_DONE, selected_sha256=hashlib.sha256(raw).hexdigest(),
        selected_sha256_lf=hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest())))

    class EvS3(GridEvaluator):
        def __init__(self, ctrl):
            super().__init__(lambda g: .5)
            self.ctrl = ctrl

        def candidate(self, gains, seed, gen, cand):
            base = dict(controller=self.ctrl, ga_seed=seed, gen=gen, cand_id=cand, v=.2, mu=.5, status='ok')
            self.evals.append(dict(base, attempt=1))
            if cand == 2:
                self.evals.append(dict(base, attempt=2, cause='run_error'))
            return super().candidate(gains, seed, gen, cand)

    def blob(args, **kwargs):
        return 'abc' if args[-1] == 'HEAD' else (out / args[-1].split(':./')[1]).read_bytes()
    monkeypatch.setattr(s4, 'subprocess', types.SimpleNamespace(check_output=blob))
    monkeypatch.setattr(sl, 'parse_screen_u', lambda text: {'S3': [[.5] * 7, [.25] * 7]})
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: None)
    monkeypatch.setattr(s4, 'Evaluator', lambda fw, dll_, ctrl, *a, **k: EvS3(ctrl))
    assert s4.random_control(types.SimpleNamespace(out=str(out), dll=str(dll))) == 0
    d = out / 'doi_chung_s3'
    ev = s4.read_csv(d / 'evals_s3.csv')
    pts = s4.read_csv(d / 'points_PID.csv')
    assert not (d / 'evals_PID.csv').exists()
    keys = [(e['controller'], e['row'], e['v'], e['mu'], e['attempt']) for e in ev]
    assert len(keys) == len(set(keys)) == 3
    assert {e['row'] for e in ev} == {p['row'] for p in pts} == {'1', '2'}
    assert [e['attempt'] for e in ev if e['row'] == '2'] == ['1', '2']
    report = json.loads((d / 'notes.json').read_text(encoding='utf-8'))
    assert report['PID']['n_runs_actual'] == 2 and report['PID']['n_chay_lai_chan_doan'] == 1


def test_x5v2_6_hill_replay_takes_only_the_prefix_rows():
    """X5V2-6 (S04 v6.11 13.1, 5b): a T_GA step with n_scored 1 gets an extra row factor '' feasible true
    (same stop and count): refused, never a second hill point; a step with no neighbour scored must hold one
    placeholder row, not feasible and not chosen. The clean traces still replay."""
    names = s3.FACTORS['PID']
    x = [2.] * 7
    p = P(.04, 1., x)
    y = [1., *x[1:]]
    nodes = {n: [1., 2., 3.] for n in names}
    row = dict(zip(names, y), step=1, start=json.dumps(x), f1=.02, f2=2., ga_seed=2,
               chosen=True, feasible=True, stopped='T_GA', lan_thu=1, factor=names[0], n_scored=1)
    extra = dict(row, factor='', chosen=False, f1=.5, f2=5., **{names[1]: 3.})
    winner, pts = s4.replay_hill(nodes, [p], y, [row])
    assert winner['x'] == y and len(pts) == 1
    with pytest.raises(s3.S03Stop, match='outside the scored neighbour prefix'):
        s4.replay_hill(nodes, [p], y, [row, extra])
    hold = dict(_t_ga_step('PID', x), **dict(zip(names, x)))
    assert s4.replay_hill(nodes, [p], x, [hold])[1] == []
    bad = dict(hold, feasible=True, f1=.5, f2=5., ga_seed=1, **{names[1]: 3.})
    with pytest.raises(s3.S03Stop, match='placeholder'):
        s4.replay_hill(nodes, [p], x, [bad])


def test_v78_control_comparison_reads_selected_lan_thu_1(tmp_path, monkeypatch):
    import s03_sangloc as sl
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, dll=dll)
    out = tmp_path / 'run'
    lock = _c3_lock(out, s03, True, dll=dll)
    lock['common']['T_S3'] = 1
    (out / 'lock.yaml').write_text(json.dumps(lock))
    first = dict(kind='send_to_HIL', controller='PID', feasible=True, lan_thu=1, **G_PID)
    # X5V3-5: as retry_hil writes it, lan_thu 2 appended after lan_thu 1; the latest post signs the whole file,
    # the lan_thu 1 post (snapshot) the part up to the lan_thu 1 row
    s4.write_rows(out / 'selected.csv', [first, dict(first, lan_thu=2, kp_xy=2.)])
    s4.write_rows(out / 'pareto.csv', [dict(controller='PID', feasible=True, f1=.03, f2=1., ga_seed=1,
                                           gains=json.dumps(list(G_PID.values())))])
    s4.write_rows(out / 'leo_doi.csv', [_t_ga_step('PID', G_PID.values())])
    (out / 'post_checks' / 'lan_thu_PID_1').mkdir(parents=True)
    raw = (out / 'selected.csv').read_bytes()
    (out / 'post_checks' / 'notes.json').write_text(json.dumps(_post_rec(raw, lan_thu=dict(PID=2))))
    (out / 'post_checks' / 'lan_thu_PID_1' / 'notes.json').write_text(json.dumps(
        _post_rec(b''.join(raw.splitlines(keepends=True)[:2]), lan_thu=dict(PID=1))))
    def blob(args, **kwargs):
        return 'abc' if args[-1] == 'HEAD' else (out / args[-1].split(':./')[1]).read_bytes()
    monkeypatch.setattr(s4, 'subprocess', types.SimpleNamespace(check_output=blob))
    monkeypatch.setattr(sl, 'parse_screen_u', lambda text: {'S3': []})
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: None)
    assert s4.random_control(types.SimpleNamespace(out=str(out), dll=str(dll))) == 0
    report = json.loads((out / 'doi_chung_s3' / 'notes.json').read_text(encoding='utf-8'))
    assert report['PID']['union_selected']['x'] == list(G_PID.values())
    # X5S-15: the S3 ledger per controller (first attempts, diagnosis reruns, seconds, sample row key)
    assert report['PID']['n_runs_actual'] == 0 and report['PID']['n_chay_lai_chan_doan'] == 0
    assert report['PID']['giay_may'] >= 0 and report['PID']['khoa_dong_mau']['gen'] == 0
    # KS-14 (S05 3.2 B-chung, Liam 30/11 at CODE): wall-clock ends of S3, per controller and for the whole step
    import datetime as _dt
    p0, p1, w0, w1 = (_dt.datetime.fromisoformat(v) for v in (
        report['PID']['moc_bat_dau'], report['PID']['moc_ket_thuc'], report['moc_bat_dau'], report['moc_ket_thuc']))
    assert w0 <= p0 <= p1 <= w1
    assert all(x.utcoffset() is not None for x in (p0, p1, w0, w1))   # KS-14 round 2: the UTC offset is written


class _TimedHillGrid(GridEvaluator):
    def __init__(self, work, jobs):
        super().__init__(None)
        self.work, self.jobs = str(work), jobs
        self.dll, self.speeds, self.mus = '', [.2], [.5]
        self.now = 0.

    def candidate(self, gains, seed, gen, cand):
        import time
        if self.jobs == 2 and cand == 1:
            limit = time.perf_counter() + 10
            while not (Path(self.work) / 'done_2').exists():
                assert time.perf_counter() < limit, 'third neighbour never ran ahead of the second'
                time.sleep(.01)
        (Path(self.work) / f'done_{cand}').touch()
        self.now = 11. if cand == 1 else 2.
        self.objective = lambda g: .01 if cand == 0 else .001
        return super().candidate(gains, seed, gen, cand)


def _init_timed_hill(dll, ctrl, speeds, mus, work):
    ev = _TimedHillGrid(work, 2)
    s4._hill_ev = ev
    s4.time = types.SimpleNamespace(monotonic=lambda: ev.now)


@pytest.mark.parametrize('jobs', [1, 2])
def test_v78_hill_T_GA_workers_finish_out_of_order(tmp_path, monkeypatch, jobs):
    names = s3.FACTORS['PID']
    ev = _TimedHillGrid(tmp_path, jobs)
    monkeypatch.setattr(s4, 'time', types.SimpleNamespace(monotonic=lambda: ev.now))
    monkeypatch.setattr(s4, '_init_hill_worker', _init_timed_hill, raising=False)
    trace, history = [], []
    x = [2.] * 7
    chosen = s4.hill_climb(ev, DOM_PID7, dict.fromkeys(names, [1., 2., 3.]), [P(.04, 1., x)],
                           history, trace, 0, deadline=10.)
    assert (tmp_path / 'done_2').exists() == (jobs == 2)
    assert [r['cand_id'] for r in trace] == [0] and trace[0]['n_scored'] == 1
    assert [r['cand_id'] for r in history if r['hill_accepted']] == [0] and chosen['x'] == [1., *x[1:]]


def test_v78_lan_thu_retry_after_failed_hil(tmp_path, monkeypatch):
    # the retry flow of lan_thu; the G5 margin of retry_hil (Liam 07/12) has its own tests (test_s04_retry_le.py)
    monkeypatch.setattr(s4, 'RETRY_G5_MARGIN_DEG', {'PID': 0.0, 'ADRC': 0.0})
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, mu=(.5,), gate=(.2,), dll=str(dll))
    out = tmp_path / 'out'
    lock = _c3_lock(out, s03, True, dll=dll)
    L = lock['controllers']['PID']
    dom = L['domain']
    names = s3.FACTORS['PID']
    x = [d['nodes'][0] for d in dom]
    y = [dom[0]['nodes'][1], *x[1:]]
    z = [x[0], dom[1]['nodes'][1], *x[2:]]
    def objective(g):
        coords = list(g.values())
        return .01 if coords == y else .02 if coords == z else .03 if coords == x else .05
    start = dict(P(.03, 1., x), xga=list(map(math.log, x)), budget_level=1)
    ev = GridEvaluator(objective)
    run = s4.ControllerBudget(ev, L, [1])
    run.finals = {1: [start]}
    run.selections, run.stats = s4.summarise('PID', dom, run.finals)
    run.stats.update(budget_level=1, budget_note='đủ')
    run.history.append(dict(zip(names, x), **{k: start[k] for k in
                            ('ga_seed', 'gen', 'cand_id', 'budget_level', 'f1', 'f2', 'g1', 'g2', 'g3', 'g4', 'g5')},
                            controller='PID'))
    args = types.SimpleNamespace(out=str(out), jobs=1, machine={})
    monkeypatch.setattr(s4, 'write_meta', lambda *a: None)
    assert s4.finish_main(args, None, None, run, math.inf) == 0
    p = out / 'selected.csv'
    rows1 = s4.read_csv(p)
    first = rows1[-1]
    assert first['lan_thu'] == '1' and [float(first[n]) for n in names] == y
    # Same DUT vector, different binary64 spelling in the HIL record.
    first[names[0]] = repr(math.nextafter(y[0], math.inf))
    s4.write_rows(p, rows1)
    original = p.read_bytes().replace(b'\r\n', b'\n')
    p.write_bytes(original)
    trace_path = out / 'leo_doi.csv'
    original_trace = trace_path.read_bytes().replace(b'\r\n', b'\n')
    trace_path.write_bytes(original_trace)
    before = s4.read_csv(out / 'leo_doi.csv')
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: None)
    monkeypatch.setattr(s4, 'Evaluator', lambda *args, **kw: GridEvaluator(objective))
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'retry_hil', '--failed-attempt', '1',
                                      '--controller', 'PID', '--out', str(out), '--dll', str(dll)])
    assert s4.main() == 0
    assert p.read_bytes().startswith(original)
    assert trace_path.read_bytes().startswith(original_trace)
    sends = [r for r in s4.read_csv(p) if r['kind'] == 'send_to_HIL']
    assert [r['lan_thu'] for r in sends] == ['1', '2'] and sends[0] == first
    assert [float(sends[1][n]) for n in names] == z
    after = s4.read_csv(out / 'leo_doi.csv')
    assert [r for r in after if r['lan_thu'] == '1'] == before
    second = [r for r in after if r['lan_thu'] == '2']
    assert json.loads(second[0]['start']) == z and second[-1]['stopped'] == 'theo_luat'
    assert any(r['origin'] == 'leo_doi' for r in second)
    assert all(r['chosen'] == 'false' for r in second)
    assert next(r for r in second if [float(r[n]) for n in names] == x)['visited'] == 'true'
    saved = p.read_bytes()
    with pytest.raises(SystemExit, match='lan_thu'):
        s4.main()
    assert p.read_bytes() == saved


def test_v78_lan_thu_post_preserves_first_checks(tmp_path, monkeypatch):
    rc, first, out, _ = _fake_post(tmp_path, monkeypatch)
    assert rc == 0 and first['lan_thu'] == {'PID': 1}
    path = out / 'selected.csv'
    row, = s4.read_csv(path)
    s4.write_rows(path, [dict(row, lan_thu=1), dict(row, lan_thu=2, kp_xy=1.6)])
    pc = out / 'post_checks'
    before = (pc / 'three_mu.csv').read_bytes()
    assert s4.main() == 0
    latest = json.loads((pc / 'notes.json').read_text(encoding='utf-8'))
    assert latest['lan_thu'] == {'PID': 2} and latest['selected_sha256'] == s3.sha256_file(path)
    assert (pc / 'three_mu.csv').read_bytes() == before
    snapshots = [json.loads(p.read_text(encoding='utf-8')) for p in pc.glob('*/notes.json')]
    assert first in snapshots and latest in snapshots
    assert {r['lan_thu'] for p in pc.rglob('determinism.csv') for r in s4.read_csv(p)} == {'1', '2'}


def test_v610_hill_climb_off_node_boundaries_and_selected_gain(tmp_path):
    dom = s4.read_domain(str(_s03_dir(tmp_path)), 'PID')
    nodes = {r['name']: s3.w_nodes('PID', r['name'], 1.) for r in dom}
    x = [nodes[r['name']][0] for r in dom]
    ns = nodes[dom[0]['name']]
    x[0] = (ns[1] + ns[2]) / 2
    ev = GridEvaluator(lambda g: .01 if g[dom[0]['name']] == ns[2] and
                       all(g[r['name']] == x[i] for i, r in enumerate(dom[1:], 1)) else .2)
    start = P(.1, 1., x=x)
    history, trace = [], []
    chosen = s4.hill_climb(ev, dom, nodes, [start], history, trace, 1)
    assert chosen['x'] == [ns[2], *x[1:]]
    assert {r['step'] for r in trace} == {1, 2} and sum(r['chosen'] for r in trace) == 1
    assert len(trace) == 2 * (2 + 6)   # first gain two directions, six gains at their lower bound
    assert all(r['budget_level'] == 1 for r in history)


def test_v610_control_uniform_on_W_and_cost(tmp_path):
    dom = s4.read_domain(str(_s03_dir(tmp_path)), 'PID')
    W = {d['name']: [d['L'], d['H']] for d in dom}
    x = [d['H'] for d in dom]
    p = P(.01, 1., x=x)
    U = np.zeros((3, 7)) + np.array([0, .5, .9])[:, None]
    data, notes = s4.control_comparison(GridEvaluator(lambda g: .09), W, U, [p], x)
    assert notes['n3'] == 3 and notes['upper95'] == pytest.approx(1 - .05 ** (1/3))
    for i, row in enumerate(data):
        for j, d in enumerate(dom):
            assert row[d['name']] == d['L'] * (d['H'] / d['L']) ** U[i, j]
    _, notes = s4.control_comparison(GridEvaluator(lambda g: 0.), W, U, [P(.05, 1., x=x)], x)
    assert notes['k3'] == 3 and notes['upper95'] is None
    assert s4.control_size(6000, 2) == 3000 and s4.control_size(20000, 2) == 10000
    assert s4.control_size(5999, 2) == 3000


# ── V7-9: S04 v6.10 §13 random control (Claude, 29/11) ────────────────────────────────

def _v79_box(tmp_path):
    dom = s4.read_domain(str(_s03_dir(tmp_path)), 'PID')
    W = {d['name']: [d['L'], d['H']] for d in dom}
    return W, [d['L'] for d in dom], [d['H'] for d in dom]


def test_v79_event_keeps_x_star_first_on_ties(tmp_path):
    """§13 item 4: on a tie at every step of the section 5 rule x* comes first, so a set with a smaller
    float32 vector does not count as changing the choice (on 50252a9 it counted, k3 = 1)."""
    W, lo, hi = _v79_box(tmp_path)
    U = np.zeros((1, 7))                       # every gain at its lower bound: a smaller vector than x*
    rows, notes = s4.control_comparison(GridEvaluator(lambda g: .05), W, U, [P(.05, 1., x=hi)], hi)
    assert (notes['n3'], notes['k3']) == (1, 0) and not rows[0]['event']
    assert rows[0]['feasible'] and notes['upper95'] == pytest.approx(.95)


def test_v79_union_drops_duplicates_and_reports_source(tmp_path):
    """§13 item 6 (a): a new set with the float32 values of a point of P is dropped, coinciding new sets
    are kept once; S3 duplicates still count once each in n3 (item 3); the chosen set is reported as a
    new S3 point, with 'GA bo sot' only when history.csv never held it."""
    W, lo, hi = _v79_box(tmp_path)
    U = np.array([[0.] * 7, [0.] * 7, [1.] * 7])
    ev = GridEvaluator(lambda g: .01 if all(g[n] == W[n][0] for n in W) else .05)
    key_lo = s4.gain_key(lo)
    rows, notes = s4.control_comparison(ev, W, U, [P(.05, 1., x=hi)], hi, ga_keys={key_lo})
    assert (notes['n3'], notes['k3'], notes['n_feasible']) == (3, 2, 3)
    assert [e['row'] for e in notes['events']] == [1, 2]
    a = notes['union_6a']
    assert a['n_dropped_duplicates'] == 2 and a['n_points'] == 2
    assert a['nguon'] == 'S3' and a['diem_moi'] and a['khac_x_star']
    assert a['ga_da_danh_gia'] and not a['ga_bo_sot']
    assert notes['union_selected']['x'] == list(rows[0][n] for n in W)
    _, notes = s4.control_comparison(ev, W, U, [P(.05, 1., x=hi)], hi, ga_keys=set())
    assert notes['union_6a']['ga_bo_sot'] and 'k3 = 2' in notes['statement']


def test_v79_union_keeps_point_of_P(tmp_path):
    """§13 item 6 (a): when no new set is better the chosen set is the point of P (x*), not a new point."""
    W, lo, hi = _v79_box(tmp_path)
    _, notes = s4.control_comparison(GridEvaluator(lambda g: .09), W, np.zeros((2, 7)), [P(.05, 1., x=hi)], hi,
                                     ga_keys=set())
    a = notes['union_6a']
    assert a['nguon'] == 'P' and not a['diem_moi'] and not a['khac_x_star'] and 'ga_bo_sot' not in a
    assert notes['k3'] == 0 and 'với độ tin 95 %' in notes['statement']


@pytest.mark.parametrize('f1_min, inside', [(.03, False), (.05, True)])
def test_v79_threshold_of_S1_item_6b(tmp_path, f1_min, inside):
    """§13 item 6 (b): f1 min of P against f1_min,j of S1 and whether x* belongs to C_j (f1 <= f1_min + 0.01)."""
    W, lo, hi = _v79_box(tmp_path)
    thr = dict(f1_min=f1_min, tau=f1_min + s4.F1_TOL)
    _, notes = s4.control_comparison(GridEvaluator(lambda g: .09), W, np.zeros((1, 7)),
                                     [P(.05, 1., x=hi), P(.07, .5, x=lo)], hi, s1_threshold=thr)
    b = notes['s1_6b']
    assert b['f1_min_P'] == .05 and b['f1_min_P_minus_S1'] == pytest.approx(.05 - f1_min)
    assert b['x_star_in_C'] is inside


def test_v79_screening_comparison_item_6c(tmp_path):
    """§13 item 6 (c), [DE XUAT]: P plus the feasible screening sets of the locked mode inside [L, H]; a
    screening set equal to a point of P is dropped."""
    W, lo, hi = _v79_box(tmp_path)
    mid = [(a * b) ** .5 for a, b in zip(lo, hi)]
    screening = [dict(x=list(hi), f1=.001, f2=.1, nguon='S1:1'), dict(x=mid, f1=.02, f2=.5, nguon='S2:4')]
    _, notes = s4.control_comparison(GridEvaluator(lambda g: .09), W, np.zeros((1, 7)), [P(.05, 1., x=hi)], hi,
                                     screening=screening)
    c = notes['sangloc_6c']
    assert c['de_xuat'] and c['n_screening_feasible_in_LH'] == 2 and c['n_dropped_duplicates'] == 1
    assert c['nguon'] == 'S2:4' and c['diem_moi'] and c['chosen']['x'] == mid
    _, notes = s4.control_comparison(GridEvaluator(lambda g: .09), W, np.zeros((1, 7)), [P(.05, 1., x=hi)], hi)
    assert notes['sangloc_6c'] is None and notes['s1_6b'] is None


def test_v79_every_controller_replayed_before_first_S3_set(tmp_path, monkeypatch):
    """§13 item 1: the leo_doi.csv replay of every controller passes before the first gain set of S3 runs
    (on 50252a9 PID ran its S3 sets before the ADRC replay failed)."""
    import s03_sangloc as sl
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, dll=dll)
    out = tmp_path / 'run'
    lock = _c3_lock(out, s03, True, dll=dll)
    lock['common']['T_S3'] = 1
    lock['controllers']['ADRC'] = dict(lock['controllers']['PID'], domain=s4.read_domain(str(s03), 'ADRC'))
    (out / 'lock.yaml').write_text(json.dumps(lock))
    sends = [dict(kind='send_to_HIL', controller='PID', feasible=True, lan_thu=1, **G_PID),
             dict(kind='send_to_HIL', controller='ADRC', feasible=True, lan_thu=1, **G_ADRC)]
    s4.write_rows(out / 'selected.csv', sends)
    s4.write_rows(out / 'pareto.csv', [
        dict(controller=c, feasible=True, f1=.03, f2=1., ga_seed=1, gains=json.dumps(list(g.values())))
        for c, g in (('PID', G_PID), ('ADRC', G_ADRC))])
    bad = dict(controller='ADRC', lan_thu=1, step=1, start=json.dumps([9.] * 7), feasible=True, chosen=True,
               ga_seed=1, f1=.02, f2=1., **G_ADRC)
    s4.write_rows(out / 'leo_doi.csv', [_t_ga_step('PID', G_PID.values()), bad])
    (out / 'post_checks').mkdir()
    (out / 'post_checks' / 'notes.json').write_text(json.dumps(dict(
        post_trang_thai=s4.POST_DONE, selected_sha256=s3.sha256_file(out / 'selected.csv'),
        selected_sha256_lf=hashlib.sha256((out / 'selected.csv').read_bytes().replace(b'\r\n', b'\n')).hexdigest())))
    def blob(args, **kwargs):
        return 'abc' if args[-1] == 'HEAD' else (out / args[-1].split(':./')[1]).read_bytes()
    monkeypatch.setattr(s4, 'subprocess', types.SimpleNamespace(check_output=blob))
    monkeypatch.setattr(sl, 'parse_screen_u', lambda text: {'S3': np.full((1, 7), .5)})
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: None)
    ran = []
    monkeypatch.setattr(s4.Evaluator, 'candidate', lambda self, *args: ran.append(self.ctrl) or 1 / 0)
    with pytest.raises(SystemExit, match='ADRC: hill replay: inconsistent incumbent'):
        s4.random_control(types.SimpleNamespace(out=str(out), dll=str(dll)))
    assert ran == [] and not (out / 'doi_chung_s3').exists()


def test_v79_control_mode_and_inputs(tmp_path):
    """§13 item 6 inputs: the locked mu mode, khoa_S1.json threshold of that mode, the feasible screening
    sets of that mode inside [L, H], and the GA float32 vectors of history.csv (gen >= 0 only)."""
    assert s4.control_mode(dict(mu_decision='mid')) == 'giua'
    assert s4.control_mode(dict(mu_decision='all')) == 'ba_mu'
    assert s4.control_mode(dict(eval_mu=[.4, .5, .6])) == 'ba_mu'
    s03 = _s03_dir(tmp_path)
    dom = s4.read_domain(str(s03), 'PID')
    W = {d['name']: [d['L'], d['H']] for d in dom}
    # X5S-12: the 13.6(c) box is [L, H] of sealed/levels_sangloc.csv (narrower than W here)
    lv = {r['factor']: (float(r['L']), float(r['H'])) for r in s4._domain_rows(str(s03), 'PID')}
    names = list(W)
    lo, hi = [lv[n][0] for n in names], [lv[n][1] for n in names]
    sl_dir = s03 / 'sealed' / 'sangloc'
    sl_dir.mkdir(parents=True, exist_ok=True)
    (sl_dir / 'khoa_S1.json').write_text(json.dumps(dict(PID=dict(nguong=dict(
        giua=dict(f1_min=.04, tau=.05), ba_mu=None)))), encoding='utf-8')
    xs = {1: lo, 2: [h * 2 for h in hi], 3: hi}
    s4.write_rows(sl_dir / 'points_S1.csv', [dict(controller='PID', set='S1', row=r, **{
        f'x{k + 1}': x[k] for k in range(7)}) for r, x in xs.items()])
    s4.write_rows(sl_dir / 'score_S1.csv', [
        dict(controller='PID', set='S1', row=1, che_do='giua', kha_thi=True, f1=.04, f2=1.),
        dict(controller='PID', set='S1', row=2, che_do='giua', kha_thi=True, f1=.01, f2=1.),   # outside [L, H]
        dict(controller='PID', set='S1', row=3, che_do='giua', kha_thi=False, f1=.01, f2=1.),
        dict(controller='PID', set='S1', row=1, che_do='ba_mu', kha_thi=True, f1=.04, f2=1.)])
    out = tmp_path / 'run'
    out.mkdir()
    s4.write_rows(out / 'history_PID.csv', [dict(gen=1, **dict(zip(names, lo))), dict(gen=-1, **dict(zip(names, hi)))])
    hashes = {}
    got = s4.control_inputs(str(out), str(s03), 'PID', dict(mu_decision='mid'), W, hashes)
    assert got['s1_threshold'] == dict(f1_min=.04, tau=.05)
    assert [p['nguon'] for p in got['screening']] == ['S1:1'] and got['screening'][0]['x'] == lo
    assert got['ga_keys'] == {s4.gain_key(lo)}
    assert {'history_PID.csv', 's03:sealed/sangloc/khoa_S1.json', 's03:sealed/sangloc/points_S1.csv',
            's03:sealed/sangloc/score_S1.csv'} <= set(hashes)
    got = s4.control_inputs(str(out), str(s03), 'PID', dict(mu_decision='all'), W, {})
    assert got['s1_threshold'] is None and [p['nguon'] for p in got['screening']] == ['S1:1']


@pytest.mark.parametrize('stop', ['no_candidate', 'wrong_dll', 'no_s03_meta', 'bad_lock', 'three_mu',
                                  'three_mu_snapshot', 'old_snapshot_three_mu'])
def test_x5s1_retry_records_the_failed_attempt_even_without_a_new_candidate(tmp_path, monkeypatch, stop):
    """X5S-1 (Written by Claude, X5 sua gom): retry_hil records lan_thu 1 failed before it searches, so
    tools/gain_send refuses lan_thu 1 even when the retry stops with no new candidate. Sol round 2: also
    when the retry stops at its fingerprint check (a wrong DLL given), before any search."""
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, mu=(.5,), gate=(.2,), dll=str(dll))
    out = tmp_path / 'out'
    lock = _c3_lock(out, s03, True, dll=dll)
    L = lock['controllers']['PID']
    dom = L['domain']
    names = s3.FACTORS['PID']
    x = [d['nodes'][0] for d in dom]
    y = [dom[0]['nodes'][1], *x[1:]]
    z = [x[0], dom[1]['nodes'][1], *x[2:]]
    def objective(g):
        coords = list(g.values())
        return .01 if coords == y else .02 if coords == z else .03 if coords == x else .05
    start = dict(P(.03, 1., x), xga=list(map(math.log, x)), budget_level=1)
    ev = GridEvaluator(objective)
    run = s4.ControllerBudget(ev, L, [1])
    run.finals = {1: [start]}
    run.selections, run.stats = s4.summarise('PID', dom, run.finals)
    run.stats.update(budget_level=1, budget_note='đủ')
    run.history.append(dict(zip(names, x), **{k: start[k] for k in
                            ('ga_seed', 'gen', 'cand_id', 'budget_level', 'f1', 'f2', 'g1', 'g2', 'g3', 'g4', 'g5')},
                            controller='PID'))
    args = types.SimpleNamespace(out=str(out), jobs=1, machine={})
    monkeypatch.setattr(s4, 'write_meta', lambda *a: None)
    assert s4.finish_main(args, None, None, run, math.inf) == 0
    p = out / 'selected.csv'
    rows1 = s4.read_csv(p)
    first = rows1[-1]
    assert first['lan_thu'] == '1' and [float(first[n]) for n in names] == y
    # Same DUT vector, different binary64 spelling in the HIL record.
    first[names[0]] = repr(math.nextafter(y[0], math.inf))
    s4.write_rows(p, rows1)
    original = p.read_bytes().replace(b'\r\n', b'\n')
    p.write_bytes(original)
    trace_path = out / 'leo_doi.csv'
    original_trace = trace_path.read_bytes().replace(b'\r\n', b'\n')
    trace_path.write_bytes(original_trace)
    before = s4.read_csv(out / 'leo_doi.csv')
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: None)
    monkeypatch.setattr(s4, 'Evaluator', lambda *args, **kw: GridEvaluator(objective))
    other = tmp_path / 'other.dll'
    other.write_bytes(b'another build')
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'retry_hil', '--failed-attempt', '1',
                                      '--controller', 'PID', '--out', str(out),
                                      '--dll', str(dll if stop == 'no_candidate' else other)])
    monkeypatch.setattr(s4, 'select', lambda *a, **k: None)
    if stop == 'no_s03_meta':                      # X5V3-4: the S03 folder moved, its meta.yaml is gone
        (s03 / 'meta.yaml').unlink()
    if stop == 'bad_lock':                         # Fable, X5V3-4: a broken lock.yaml, read after the record
        (out / 'lock.yaml').write_text('{broken', encoding='utf-8')
    if stop == 'three_mu':                         # Fable F-X5-3: the post of lan_thu 1 lists three_mu of PID
        (out / 'post_checks').mkdir(exist_ok=True)
        (out / 'post_checks' / 'notes.json').write_text(json.dumps(dict(
            post_trang_thai=s4.POST_DONE, lan_thu=dict(PID=1),
            cho_liam=[dict(controller='PID', check='three_mu', reasons=['r'], lan_thu=1)])), encoding='utf-8')
    if stop == 'three_mu_snapshot':                # X5V4-1: post stopped after its finished snapshot, before
        snap = out / 'post_checks' / 'lan_thu_PID_1'              # the root notes.json was replaced
        snap.mkdir(parents=True, exist_ok=True)
        (snap / 'notes.json').write_text(json.dumps(dict(
            post_trang_thai=s4.POST_DONE, lan_thu=dict(PID=1),
            cho_liam=[dict(controller='PID', check='three_mu', reasons=['r'], lan_thu=1)])), encoding='utf-8')
        (out / 'post_checks' / 'notes.json').write_text(json.dumps(dict(
            post_trang_thai='dang_chay', lan_thu=dict(PID=1), cho_liam=[])), encoding='utf-8')
    if stop == 'old_snapshot_three_mu':            # X5V5-1: an OLDER post (LADRC lan_thu 2) listed three_mu of
        old = out / 'post_checks' / 'lan_thu_LADRC_2_PID_1'       # PID lan_thu 1; the latest finished post
        old.mkdir(parents=True, exist_ok=True)                    # (LADRC 3) checked PID again and passed
        (old / 'notes.json').write_text(json.dumps(dict(
            post_trang_thai=s4.POST_DONE, lan_thu=dict(LADRC=2, PID=1),
            cho_liam=[dict(controller='PID', check='three_mu', reasons=['r'], lan_thu=1)])), encoding='utf-8')
        (out / 'post_checks' / 'notes.json').write_text(json.dumps(dict(
            post_trang_thai=s4.POST_DONE, lan_thu=dict(LADRC=3, PID=1), cho_liam=[])), encoding='utf-8')
    match = {'no_candidate': 'all feasible candidates', 'wrong_dll': 'differ from lock.yaml',
             'old_snapshot_three_mu': 'differ from lock.yaml',
             'no_s03_meta': 'meta.yaml missing', 'bad_lock': None, 'three_mu': 'B stops',
             'three_mu_snapshot': 'B stops'}[stop]
    with pytest.raises(ValueError if stop == 'bad_lock' else SystemExit, match=match):
        s4.main()
    if stop in ('three_mu', 'three_mu_snapshot'):  # not a HIL or vehicle failure: nothing recorded, no row
        assert not (out / 'hil_lan_thu_truot.json').exists()
        assert [r['lan_thu'] for r in s4.read_csv(p) if r['kind'] == 'send_to_HIL'] == ['1']
        return
    assert json.loads((out / 'hil_lan_thu_truot.json').read_text(encoding='utf-8')) == {'PID': [1]}
    assert [r['lan_thu'] for r in s4.read_csv(p) if r['kind'] == 'send_to_HIL'] == ['1']


def test_x5s10_seed_error_rates_fixed_per_level_hill_apart(tmp_path, monkeypatch):
    """X5S-10 (S04 v6.11 3, 4.3): Sol's counterexample. Level 0 seed 1 has 11 flagged runs of 100,
    level 1 has 200 clean runs, the hill climb one clean run (gen -1). The report keeps 11/100 > 10 %
    for level 0 instead of 11/301."""
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, mu=(.5,), gate=(.2,), dll=str(dll))
    out = tmp_path / 'out'
    L = _c3_lock(out, s03, True, dll=dll)['controllers']['PID']
    ev = GridEvaluator(lambda g: .05)

    def row(level, gen, k, bad):
        return dict(controller='PID', ga_seed=1, gen=gen, cand_id=k, v=.2, mu=.5, attempt=1,
                    status='run_error' if bad else 'ok', completed='' if bad else 'true')

    def fake_seed(ev_, dom, seed, pop, G, ref, visited, generations):
        level = len(run.levels)
        n, bad = (100, 11) if level == 0 else (200, 0)
        ev_.evals.extend(row(level, 0, k, k < bad) for k in range(n))
        return [], 1, False

    monkeypatch.setattr(s4, 'run_seed', fake_seed)
    monkeypatch.setattr(s4, 'summarise', lambda ctrl, dom, finals: (
        [dict(feasible=False, note='none', f1=1., f2=1.)], dict(n_feasible_seeds=0, union_pick=None)))
    run = s4.ControllerBudget(ev, L, [1])
    run.run_level(0, 1., math.inf)
    run.run_level(1, 1., math.inf)
    ev.evals.append(dict(row(1, -1, 0, False), budget_level=1))
    seen = {}
    monkeypatch.setattr(s4, 'write_meta', lambda path, a, fw, ctrl, d, *rest: seen.update(d))
    args = types.SimpleNamespace(out=str(out), jobs=1, machine={})
    s4.finish_main(args, None, None, run, math.inf)
    assert seen['seed_error_rates'][0][1] == dict(rate=.11, n=100, over_10pct=True)
    assert seen['seed_error_rates'][1][1] == dict(rate=0., n=200, over_10pct=False)
    assert seen['seeds_over_10pct'] == [[0, 1]]
    assert seen['hill_error_rate'] == dict(rate=0., n=1, over_10pct=False)


def test_x5s11_hill_climb_does_not_open_a_step_after_t_ga(monkeypatch):
    """X5S-11 (S04 v6.11 5b): clock 10, deadline 9, every neighbour already in the history. The
    climb must not walk on cached results after T_GA: it returns x* with hill_stop T_GA."""
    names = s3.FACTORS['PID']
    nodes = {n: [1., 2., 3.] for n in names}
    x = [2.] * 7
    start = P(.04, 1., x, seed=5)
    history = []
    k = 0
    for i, n in enumerate(names):
        for v in (1., 3.):
            # every neighbour of x (and of the next points) is cached, better ones first
            g = dict(zip(names, x))
            g[n] = v
            history.append(dict(g, gen=3, cand_id=k, ga_seed=1, budget_level=0, f1=.01 if i == 0 and v == 1. else .05,
                                f2=1., **dict.fromkeys(('g1', 'g2', 'g3', 'g4', 'g5'), 0.)))
            k += 1
    ev = GridEvaluator(lambda g: pytest.fail('ran a new candidate after T_GA'))
    monkeypatch.setattr(s4.time, 'monotonic', lambda: 10.)
    trace = []
    chosen = s4.hill_climb(ev, DOM_PID7, nodes, [start], history, trace, 0, deadline=9.)
    assert chosen['x'] == x and chosen['hill_stop'] == 'T_GA'
    assert [r['step'] for r in trace] == [1] and trace[0]['n_scored'] == 0 and trace[0]['stopped'] == 'T_GA'


def test_x5s12_control_inputs_filter_by_lh_not_w(tmp_path):
    """X5S-12 (S04 v6.11 13.6 c): two different boxes. W is wider than [L, H] on kp_xy; a feasible
    screening set inside W but outside [L, H] is not a 13.6(c) set; one inside [L, H] is."""
    s03 = _s03_dir(tmp_path)
    dom = s4.read_domain(str(s03), 'PID')
    lv = {r['factor']: (float(r['L']), float(r['H'])) for r in s4._domain_rows(str(s03), 'PID')}
    names = [d['name'] for d in dom]
    W = {n: [lv[n][0], lv[n][1]] for n in names}
    W['kp_xy'] = [lv['kp_xy'][0], lv['kp_xy'][1] * 4]                      # W wider than [L, H]
    inside = [lv[n][0] for n in names]
    in_w_only = [lv['kp_xy'][1] * 2, *inside[1:]]
    sl_dir = s03 / 'sealed' / 'sangloc'
    sl_dir.mkdir(parents=True, exist_ok=True)
    s4.write_rows(sl_dir / 'points_S1.csv', [dict(controller='PID', set='S1', row=r, **{
        f'x{k + 1}': x[k] for k in range(7)}) for r, x in {1: inside, 2: in_w_only}.items()])
    s4.write_rows(sl_dir / 'score_S1.csv', [
        dict(controller='PID', set='S1', row=1, che_do='giua', kha_thi=True, f1=.04, f2=1.),
        dict(controller='PID', set='S1', row=2, che_do='giua', kha_thi=True, f1=.01, f2=.5)])
    out = tmp_path / 'run'
    out.mkdir()
    hashes = {}
    got = s4.control_inputs(str(out), str(s03), 'PID', dict(mu_decision='mid'), W, hashes)
    assert [p['nguon'] for p in got['screening']] == ['S1:1']
    assert 's03:sealed/levels_sangloc.csv' in hashes


def test_cq1_lexicographic_tie_is_on_float32_everywhere():
    """CQ-1 (THESIS 29/11): two points tie on f1, f2. Gain 1 differs in binary64 but not in float32,
    gain 2 has the reverse order. The float32 order picks b, with or without an incumbent, so the GA
    pick, the hill start and the retry_hil start give the same firmware gains."""
    one = float(np.float32(1.))
    a = dict(f1=.02, f2=1., x=[one, 3.] + [1.] * 5, ga_seed=1)
    b = dict(f1=.02, f2=1., x=[float(np.nextafter(one, 2.)), 2.] + [1.] * 5, ga_seed=1)
    assert s4.gain_key(a['x'])[0] == s4.gain_key(b['x'])[0] and a['x'][0] < b['x'][0]
    assert s4.select([a, b]) is b and s4.select([b, a]) is b
    assert s4.select([a, b], f32=True) is b
    names = s3.FACTORS['PID']
    nodes = {n: [v] for n, v in zip(names, b['x'])}        # one node per axis: no neighbour, the start stays
    trace = []
    chosen = s4.hill_climb(GridEvaluator(lambda g: .05), DOM_PID7, nodes,
                           [P(.02, 1., a['x']), P(.02, 1., b['x'])], [], trace, 0)
    assert chosen['x'] == b['x']


@pytest.mark.parametrize('case', ['lf_checkout', 'no_hash'])
def test_x5s13_random_control_uses_the_two_form_hash_check(tmp_path, monkeypatch, case):
    """X5S-13 (S04 v6.11 7, 13.1): post hashed the CRLF bytes; the checkout has LF. gain_send accepts it
    through selected_sha256_lf, so §13 must too. A post record without the hashes is refused."""
    import s03_sangloc as sl
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, dll=dll)
    out = tmp_path / 'run'
    lock = _c3_lock(out, s03, True, dll=dll)
    lock['common']['T_S3'] = 1
    (out / 'lock.yaml').write_text(json.dumps(lock))
    first = dict(kind='send_to_HIL', controller='PID', feasible=True, lan_thu=1, **G_PID)
    s4.write_rows(out / 'selected.csv', [first])
    lf = (out / 'selected.csv').read_bytes().replace(b'\r\n', b'\n')
    (out / 'selected.csv').write_bytes(lf)
    crlf = lf.replace(b'\n', b'\r\n')
    s4.write_rows(out / 'pareto.csv', [dict(controller='PID', feasible=True, f1=.03, f2=1., ga_seed=1,
                                           gains=json.dumps(list(G_PID.values())))])
    s4.write_rows(out / 'leo_doi.csv', [_t_ga_step('PID', G_PID.values())])
    (out / 'post_checks').mkdir()
    hashes = (dict(selected_sha256=hashlib.sha256(crlf).hexdigest(), selected_sha256_lf=hashlib.sha256(lf).hexdigest())
              if case == 'lf_checkout' else {})
    (out / 'post_checks' / 'notes.json').write_text(json.dumps(dict(post_trang_thai=s4.POST_DONE, **hashes)))
    def blob(args, **kwargs):
        return 'abc' if args[-1] == 'HEAD' else (out / args[-1].split(':./')[1]).read_bytes()
    monkeypatch.setattr(s4, 'subprocess', types.SimpleNamespace(check_output=blob))
    monkeypatch.setattr(sl, 'parse_screen_u', lambda text: {'S3': []})
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: None)
    if case == 'lf_checkout':
        assert s4.random_control(types.SimpleNamespace(out=str(out), dll=str(dll))) == 0
    else:
        with pytest.raises(SystemExit, match='differs from post checks'):
            s4.random_control(types.SimpleNamespace(out=str(out), dll=str(dll)))


def _post_rec(raw, **kw):
    return dict(post_trang_thai=s4.POST_DONE, selected_sha256=hashlib.sha256(raw).hexdigest(),
                selected_sha256_lf=hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest(), **kw)


@pytest.mark.parametrize('case', ['two_reads', 'retry_no_first_post', 'retry_first_post'])
def test_x5v2_5_random_control_checks_one_byte_set_and_the_first_post(tmp_path, monkeypatch, case):
    """X5V2-5 (S04 v6.11 13.1). two_reads: the selected.csv read for the commit check (A) and a later read
    (B, signed by post) differ: refused, the post hash is compared on the bytes replayed. retry_*: PID retried
    (lan_thu 2 appended); the latest post signs the whole file; §13 replays lan_thu 1, so a finished post of
    PID lan_thu 1 must sign the first part: refused without it, accepted with the snapshot."""
    import s03_sangloc as sl
    dll = _fake_dll(tmp_path)
    s03 = _s03_dir(tmp_path, trial=True, dll=dll)
    out = tmp_path / 'run'
    lock = _c3_lock(out, s03, True, dll=dll)
    lock['common']['T_S3'] = 1
    (out / 'lock.yaml').write_text(json.dumps(lock))
    first = dict(kind='send_to_HIL', controller='PID', feasible=True, lan_thu=1, **G_PID)
    rows = [first] if case == 'two_reads' else [first, dict(first, lan_thu=2, kp_xy=2.)]
    s4.write_rows(out / 'selected.csv', rows)
    raw_a = (out / 'selected.csv').read_bytes()
    s4.write_rows(out / 'pareto.csv', [dict(controller='PID', feasible=True, f1=.03, f2=1., ga_seed=1,
                                           gains=json.dumps(list(G_PID.values())))])
    s4.write_rows(out / 'leo_doi.csv', [_t_ga_step('PID', G_PID.values())])
    (out / 'post_checks').mkdir()
    if case == 'two_reads':
        raw_b = raw_a.replace(b'\r\n', b'\n') + b'\n'
        (out / 'post_checks' / 'notes.json').write_text(json.dumps(_post_rec(raw_b)))
        real, seen = s4.s03_read, []

        def read(d, rel, **kw):
            if rel == 'selected.csv':
                seen.append(1)
                return raw_a if len(seen) == 1 else raw_b
            return real(d, rel, **kw)
        monkeypatch.setattr(s4, 's03_read', read)
    else:
        (out / 'post_checks' / 'notes.json').write_text(json.dumps(_post_rec(raw_a, lan_thu=dict(PID=2))))
        if case == 'retry_first_post':
            head = b''.join(raw_a.splitlines(keepends=True)[:2])
            (out / 'post_checks' / 'lan_thu_PID_1').mkdir()
            (out / 'post_checks' / 'lan_thu_PID_1' / 'notes.json').write_text(
                json.dumps(_post_rec(head, lan_thu=dict(PID=1))))

    def blob(args, **kwargs):
        return 'abc' if args[-1] == 'HEAD' else (out / args[-1].split(':./')[1]).read_bytes()
    monkeypatch.setattr(s4, 'subprocess', types.SimpleNamespace(check_output=blob))
    monkeypatch.setattr(sl, 'parse_screen_u', lambda text: {'S3': []})
    monkeypatch.setattr(fwsim, 'FirmwareSim', lambda dll: None)
    if case == 'retry_first_post':
        assert s4.random_control(types.SimpleNamespace(out=str(out), dll=str(dll))) == 0
    else:
        with pytest.raises(SystemExit, match='differs from post checks' if case == 'two_reads' else 'lan_thu 1'):
            s4.random_control(types.SimpleNamespace(out=str(out), dll=str(dll)))


@pytest.mark.parametrize('case', ['adrc_only_snapshot', 'old_record_whole_file', 'pid_first_snapshot'])
def test_x5v3_5_first_post_must_sign_the_lan_thu_1_row_of_the_controller(tmp_path, case):
    """X5V3-5 (Sol round 3): selected.csv rows ADRC 1, PID 1, PID 2. A snapshot of ADRC only whose hash matches
    the part before the PID row, or an old record without lan_thu that signs the whole file (PID 1 and 2),
    is no proof of PID's lan_thu 1 post; a record of PID 1 signing the part up to the PID 1 row is."""
    out = tmp_path / 'run'
    (out / 'post_checks').mkdir(parents=True)
    first = dict(kind='send_to_HIL', controller='PID', feasible=True, lan_thu=1, **G_PID)
    adrc = dict(kind='send_to_HIL', controller='ADRC', feasible=True, lan_thu=1)
    s4.write_rows(out / 'selected.csv', [adrc, first, dict(first, lan_thu=2, kp_xy=2.)])
    raw = (out / 'selected.csv').read_bytes()
    lines = raw.splitlines(keepends=True)
    latest = _post_rec(raw, lan_thu=dict(PID=2, ADRC=1))
    if case == 'old_record_whole_file':
        latest = _post_rec(raw)
    else:
        name, n, lt = (('lan_thu_ADRC_1', 2, dict(ADRC=1)) if case == 'adrc_only_snapshot'
                       else ('lan_thu_ADRC_1_PID_1', 3, dict(PID=1, ADRC=1)))
        (out / 'post_checks' / name).mkdir()
        (out / 'post_checks' / name / 'notes.json').write_text(json.dumps(_post_rec(b''.join(lines[:n]), lan_thu=lt)))
    assert s4.first_post_matches(str(out), raw, 'PID', latest) is (case == 'pid_first_snapshot')


def test_x5s14_same_dll_replay_compares_the_whole_log_with_kep():
    """X5S-14 (S04 v6.11 6, S03 v8.10 3.4): two logs that differ only in one kep tick have the same
    bit-exact-keys hash, so the replay on the same DLL compares the whole-log digest."""
    a = dict(_DIG, kep=['int8', [3], 'aa' * 32])
    b = dict(_DIG, kep=['int8', [3], 'bb' * 32])
    assert s4.digest_sha(a) == s4.digest_sha(b) and s4.digest_sha_full(a) != s4.digest_sha_full(b)
    jobs = [('PID', {}, 0.2, 0.5)]
    ga = [dict(controller='PID', v='0.2', mu='0.5', attempt='1', log_sha256=s4.digest_sha(a),
               log_sha256_full=s4.digest_sha_full(a))]
    rows, why = s4.determinism_rows('PID', False, jobs, [dict(key=('PID', 0.2, 0.5), digest=b)], ga)
    assert rows[0]['equal'] is False and why and rows[0]['so_sanh'] == 'toan_bo_log'
    rows, why = s4.determinism_rows('PID', False, jobs, [dict(key=('PID', 0.2, 0.5), digest=dict(a))], ga)
    assert rows[0]['equal'] is True and why == []


def test_x5s14_child_stderr_is_decoded_as_utf8(tmp_path, monkeypatch):
    """X5S-14: the child runs with bytes on the pipe; a UTF-8 stderr (byte 0x81 in 'Á') reaches the stop
    message intact instead of a cp1252 decode error, in S04 and in the S03 diagnosis process."""
    msg = 'lỗi Á ở tiến trình con'
    seen = []
    def fake_run(cmd, **kw):
        seen.append(kw)
        return subprocess.CompletedProcess(cmd, 1, stdout=b'', stderr=msg.encode('utf-8'))
    monkeypatch.setattr(s4.subprocess, 'run', fake_run)
    with pytest.raises(s3.S03Stop, match='Á'):
        s4.run_determinism('x.dll', [], str(tmp_path))
    with pytest.raises(s3.S03Stop, match='Á'):
        s3.run_in_new_process('x.dll', [], str(tmp_path))
    assert all(not kw.get('text') and kw['env'].get('PYTHONIOENCODING') == 'utf-8' for kw in seen)


@pytest.mark.parametrize('case', ['header_only', 'gap', 'no_stop', 'not_prefix', 'stop_mid'])
def test_x5s15_replay_refuses_a_broken_trace(case):
    """X5S-15 (S04 v6.11 13.1, 5b): a trace given from leo_doi.csv must hold the steps from 1, the
    declared stop on the last step only, and the neighbour prefix of the incumbent."""
    names = s3.FACTORS['PID']
    nodes = {n: [1., 2., 3.] for n in names}
    x = [2.] * 7
    p = P(.04, 1., x)
    one = dict(zip(names, [1., *x[1:]]), step=1, start=json.dumps(x), f1=.05, f2=2., ga_seed=2,
               chosen=False, feasible=True, stopped='T_GA', lan_thu=1, factor=names[0], n_scored=1)
    trace = {'header_only': [], 'gap': [dict(one, step=2)], 'no_stop': [dict(one, stopped='')],
             'not_prefix': [dict(one, factor=names[1])],
             'stop_mid': [dict(one, stopped=''), dict(one, step=2)]}[case]
    assert s4.replay_hill(nodes, [p], x, [one])[0]['x'] == x            # the valid one-step trace
    with pytest.raises(s3.S03Stop, match='hill replay'):
        s4.replay_hill(nodes, [p], x, trace)


def test_x5s5_edge_report_by_w_source_with_evidence():
    """X5S-5 (S04 v6.11 section 2): a flagged end reports the sentence of its W source, with the
    adjacent outer check of hoa_giai, the F result of noi and the witness position."""
    n0 = s3.FACTORS['PID'][0]
    grid = s3.w_nodes('PID', n0, G_PID[n0])
    i = len(grid) // 2
    lo, adj = grid[i], grid[i - 1]
    axis = dict(default=G_PID[n0],
                L=dict(value=lo, source='hoa_giai', witness={n0: lo * 1.001}, checks=[dict(node=adj, result=False)]),
                H=dict(value=grid[i + 1], source='noi', witness=None,
                       checks=[dict(node=grid[i + 1], result=False)]))
    note_l = s4._w_end_note('PID', n0, axis, 'L')
    assert note_l == ('đầu dời tới nút chứa chứng kiến của một đầu khác; nút kề ngoài: không tìm thấy bộ đạt; '
                      'chứng kiến trong ô nút')
    assert s4._w_end_note('PID', n0, axis, 'H') == ('đầu nới để hộp có bề rộng, không có bằng chứng khả thi ở '
                                                     'nút này; phép F ở nút nới không tìm thấy bộ đạt')
    axis['L']['checks'] = []
    axis['L']['adjacent_status'] = 'chưa kiểm nút kề ngoài'
    assert 'nút kề ngoài: chưa kiểm nút kề ngoài' in s4._w_end_note('PID', n0, axis, 'L')
    dom = [dict(d, L_src=src, H_src='can_bang', L_kiem='', H_kiem='', L_bao=bao, H_bao='', zero=None,
                integral_floor=False)
           for d, (src, bao) in zip(DOM_PID7, [('hoa_giai', note_l), ('noi', ''), ('phep_tim', ''),
                                                ('dung_T_W', ''), ('can_bang', ''), ('can_bang', ''),
                                                ('can_bang', '')])]
    lim = s4.edge_report(dom, [d['L'] for d in DOM_PID7])['edge_limit']
    names = s3.FACTORS['PID']
    assert f'{names[0]}:L {note_l}' in lim
    assert f'{names[1]}:L đầu nới để hộp có bề rộng, không có bằng chứng khả thi ở nút này' in lim
    assert f'{names[2]}:L ở nút kề ngoài, phép tìm cùng ngân sách không tìm thấy bộ đạt' in lim
    assert f'{names[3]}:L phép tìm W dừng vì hết T_W ở đầu này' in lim


def test_x5s5_can_bang_witness_and_rsm_zero_sentence():
    """X5S-5 (Sol round 2, S04 v6.11 section 2): a can_bang W end with a witness keeps its position in
    edge_limit; on the RSM path ('biên W' at L) the sentence about the point 0 is written only for the
    integral gains (table floor 0: ki_xy, ki_wz, pos_ki), never for kp_xy and the others."""
    names = s3.FACTORS['PID']
    dom = [dict(d, L_src='can_bang', H_src='can_bang', L_kiem='', H_kiem='', L_bao='', H_bao='',
                zero=None, integral_floor=False) for d in DOM_PID7]
    dom[4]['H_bao'] = 'chứng kiến tại nút'
    lim = s4.edge_report(dom, [d['H'] for d in DOM_PID7])['edge_limit']
    assert f'{names[4]}:H chứng kiến tại nút' in lim
    rsm = [dict(d, L_src='biên W', H_src='sàng lọc', L_kiem='', H_kiem='') for d in DOM_PID7]
    lim = s4.edge_report(rsm, [d['L'] for d in DOM_PID7])['edge_limit']
    part = next(p for p in lim.split(' | ') if p.startswith('0 và (0, a_i) không thuộc miền GA: '))
    assert sorted(part.split(': ', 1)[1].split()) == sorted(f'{n}:L' for n in ('ki_xy', 'ki_wz', 'pos_ki'))


def test_rx5_16_send_row_records_the_level_used():
    """RX5-16: a reused GA record of level 0 chosen at level 1 gives budget_level 1, its own level apart."""
    names = s3.FACTORS['PID']
    x = [d['L'] for d in DOM_PID7]
    chosen = dict(P(.03, 1., x), xga=x, budget_level=0, gen=4, cand_id=2,
                  **dict(zip(names, x)))
    row = s4.hill_selection(DOM_PID7, chosen, 1, 1)
    assert row['budget_level'] == 1 and row['budget_level_nguon'] == 0


@pytest.mark.parametrize('nguon', [True, False])
def test_x5v2_1_post_reads_the_evals_of_the_source_level(tmp_path, monkeypatch, nguon):
    """X5V2-1: a level-0 record chosen by the hill climb at level 1 (hill_selection) has its attempt-1
    evals at level 0; post finds them by budget_level_nguon (determinism clean, no cho_liam). An older
    selected.csv without budget_level_nguon falls back to budget_level."""
    names = s3.FACTORS['PID']
    x = [d['L'] for d in DOM_PID7]
    chosen = dict(P(.03, 1., x), xga=x, budget_level=0, gen=1, cand_id=0, **dict(zip(names, x)))
    hs = s4.hill_selection(DOM_PID7, chosen, 1, 1)
    extra = ({k: hs[k] for k in ('budget_level', 'budget_level_nguon')} if nguon
             else dict(budget_level=0))
    rc, notes, _, _ = _fake_post(tmp_path, monkeypatch, sel_extra=extra,
                                 evals_mod=lambda rows: [dict(r, budget_level=0) for r in rows])
    assert notes['notes']['PID determinism']['all_equal'] is True, notes['notes']['PID determinism']
    assert rc == 0 and notes['cho_liam'] == []


@pytest.mark.parametrize('ph', ('trial', 'main', 'post', 'retry_hil'))
def test_lan_thu_only_with_sens_after(tmp_path, monkeypatch, ph):
    """S04 section 6 (Liam 10/12 at CODE: x*, add a flag): --lan-thu belongs to --phase sens_after only."""
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', ph, '--out', str(tmp_path / 'o'), '--lan-thu', '1'])
    with pytest.raises(SystemExit):
        s4.main()


def test_lan_thu_must_be_positive(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['s04_ga.py', '--phase', 'sens_after', '--out', str(tmp_path / 'o'),
                                      '--lan-thu', '0'])
    with pytest.raises(SystemExit):
        s4.main()


def test_hil_rows_lan_thu_one_is_x_star_not_the_latest():
    """--lan-thu 1 picks x* (the GA send, lan_thu 1); without it the latest send of each controller (as before)."""
    rows = [dict(kind='send_to_HIL', controller='PID', lan_thu='1', f1='a'),
            dict(kind='send_to_HIL', controller='PID', lan_thu='3', f1='c'),
            dict(kind='send_to_HIL', controller='ADRC', lan_thu='1', f1='x'),
            dict(kind='send_to_HIL', controller='ADRC', lan_thu='2', f1='y'),
            dict(kind='pareto', controller='PID', lan_thu='', f1='p')]
    assert sorted(r['f1'] for r in s4.hil_rows(rows, 1)) == ['a', 'x']
    assert sorted(r['f1'] for r in s4.hil_rows(rows)) == ['c', 'y']


def test_sens_after_lan_thu_missing_controller_stops(tmp_path, monkeypatch):
    """--lan-thu N with no send row of that lan_thu for a locked controller stops before any simulation."""
    out = tmp_path / 'o'
    out.mkdir()
    (out / 'lock.yaml').write_text(json.dumps(dict(controllers={'PID': {}, 'ADRC': {}}, common={})), encoding='utf-8')
    with open(out / 'selected.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=['kind', 'controller', 'lan_thu'])
        w.writeheader()
        w.writerow(dict(kind='send_to_HIL', controller='PID', lan_thu='1'))
        w.writerow(dict(kind='send_to_HIL', controller='ADRC', lan_thu='2'))
    a = types.SimpleNamespace(out=str(out), lan_thu=1, dll='x', io_delay_ms=None)
    with pytest.raises(SystemExit, match='no send_to_HIL row with that lan_thu'):
        s4.sens_after(a)
