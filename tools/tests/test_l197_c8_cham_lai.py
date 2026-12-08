"""L197 (Liam 04/12 at CODE local_fcc9a7cb, "duyet ca 5"; O1 v11.48, S05 v3.61): regression on the real C8 data.

The 13 figure-8 runs of C8 (grid T13_8728575) are combined again with G2-G5 decided by the measured value (gate_c8
SO_DO_SAN) from the stored node files, without scoring the video again: q of each condition at a node is the largest
q on the DEFINED frames (q, lo, hi finite; c7_score.q_so_do_of) of the union and of the common domain, read from the
node gate block (the rows CSV column e_theta_cmd_deg is not the G5 quantity of the gate: checked 04/12). Expected (HIEUCHUAN 04/12 plan section 7, CODE_NHACTAM Phan_tich_G4_v1 column C, CODE from luoi.json):
G4 passes on 11 runs and fails on the two LADRC F08 runs L-F08-2 (0.1198 m) and L-F08-2_lai1 (0.1083 m); the run
gate passes on 6 runs (F02 4/4, F05 PID 2/2). Skipped when the thesis data folder is not on this machine.
"""
import csv
import glob
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import c8b_luoi as L          # noqa: E402
import gate_c8 as GC          # noqa: E402

C8 = os.environ.get('C8_DATA', 'D:/CLAUDE_THESIS/05_DATA/results/C8')
Q_COL = {'g2': 'e_perp', 'g3': 'e_trk', 'g4': 'e_bao', 'g5': 'e_theta_cmd_deg'}
G4_FAIL = {'C8-L-F08-2': 0.1198, 'C8-L-F08-2_lai1': 0.1083}
HONG = []
GATE_PASS = {'C8-P-F02-1_lai1', 'C8-P-F02-2', 'C8-L-F02-1', 'C8-L-F02-2_lai1', 'C8-P-F05-1_lai5', 'C8-P-F05-2_lai1'}


def _runs():
    out = {}
    for p in sorted(glob.glob(os.path.join(C8, '*', 'c8b', 'T13_8728575', 'C8-*-F0*', 'luoi', 'luoi.json'))):
        name = os.path.basename(os.path.dirname(os.path.dirname(p)))
        with open(p, encoding='utf-8') as f:
            if json.load(f).get('outcome') == 'hong_he_do':     # lost to the measurement system: no numbers, kept lost
                HONG.append(name)
                continue
        out[name] = os.path.dirname(p)
    return out


def _f(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return math.nan
    return v


def _truthy(x):
    return str(x).strip().lower() in ('1', 'true', 'yes')


def _q_sd(rows_path):
    """{c: (q of the defined frames of the union, of the common domain)} of a node."""
    with open(rows_path, encoding='utf-8', newline='') as f:
        rows = list(csv.DictReader(f))
    out = {}
    for c, qc in Q_COL.items():
        best_u = best_c = None
        for r in rows:
            q, lo, hi = _f(r.get(qc)), _f(r.get(f'lo_{c}')), _f(r.get(f'hi_{c}'))
            if not (math.isfinite(q) and math.isfinite(lo) and math.isfinite(hi)):
                continue
            if _truthy(r.get('mien_hop')):
                best_u = q if best_u is None else max(best_u, q)
            if _truthy(r.get('mien_chung')):
                best_c = q if best_c is None else max(best_c, q)
        out[c] = (math.nan if best_u is None else best_u, math.nan if best_c is None else best_c)
    return out


def _combine(d):
    nodes = []
    for k in range(10 ** 4):
        sp, rp = os.path.join(d, f'nut_{k:03d}.json'), os.path.join(d, f'nut_{k:03d}_rows.csv')
        if not os.path.exists(sp):
            break
        n = L.node_from_files(sp, rp)
        if n['ok']:
            # the scorer's own numbers of the node: with n_undef = 0 every frame of the domain is defined, so the
            # largest q of the gate block is q of the DEFINED frames (c7_score.q_so_do_of); otherwise left undefined
            # (the grid state is then chua_ket_luan unless q is above the threshold, as in combine)
            for c in Q_COL:
                nm = n['nums'][c]
                ok_u, ok_c = nm.get('n_undef') == 0, nm.get('n_undef_chung') == 0
                nm['q_sd'] = nm['q'] if ok_u else math.nan
                nm['q_sd_chung'] = nm['q_chung'] if ok_c else math.nan
        nodes.append(n)
    return L.combine(nodes, so_do=frozenset(GC.SO_DO_SAN))


RUNS = _runs()
pytestmark = pytest.mark.skipif(len(RUNS) != 13, reason=f'C8 data not found ({len(RUNS)} figure-8 runs at {C8})')


@pytest.mark.parametrize('name', sorted(RUNS) or ['none'])
def test_g4_by_q_on_c8(name):
    res = _combine(RUNS[name])
    st = res['states']
    assert res['so_do'] == list(GC.SO_DO_SAN)
    want = 'khong_dat' if name in G4_FAIL else 'dat'
    assert st['g4'] == want, (name, st, res.get('q_so_do', {}).get('g4'))
    if name in G4_FAIL:
        assert res['q_so_do']['g4']['q'] == pytest.approx(G4_FAIL[name], abs=6e-4)
    passed = res['outcome'] == 'dat'
    assert passed == (name in GATE_PASS), (name, res['outcome'], st)


def test_count():
    assert len(RUNS) == 13 and len(G4_FAIL) == 2 and len(GATE_PASS) == 6
    assert sorted(HONG) == ['C8-L-F02-2', 'C8-L-F08-1', 'C8-P-F05-1', 'C8-P-F05-2']   # the 4 lost runs stay lost
