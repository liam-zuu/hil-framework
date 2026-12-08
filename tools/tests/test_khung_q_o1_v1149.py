"""O1 v11.49 rule 2b step 1 (Liam 04/12 at THESIS "Duyệt, áp"; at CODE local_b9366f4d "Sửa code đi"): on the floor a
frame is DEFINED when its q_k is finite; lo_k, hi_k not finite are reported and do not make it undefined (L197: U
reported only). Tests of gate_c8.aggregate_q, c7_score (certain_violations, q_so_do_of, build_gate) and
c8b_mat_na_d2 (_top_defined, so_lieu, masked frames)."""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, '..'), os.path.join(HERE, '..', '..', 'fwsim')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import gate_c8  # noqa: E402
import o1_gate  # noqa: E402
import c7_score  # noqa: E402
import c8b_mat_na_d2 as d2  # noqa: E402
import rq3_log  # noqa: E402

THR = o1_gate.THRESHOLDS['g2']
INF = math.inf
NAN = math.nan


def test_q_finite_with_infinite_bound_is_defined():
    q = [0.02, 0.03, 0.04]
    lo = [0.0, 0.0, 0.0]
    hi = [0.05, INF, 0.06]                      # frame 1: U not finite
    old = o1_gate.aggregate(q, lo, hi, THR)
    new = gate_c8.aggregate_q(q, lo, hi, THR)
    assert old['n_undef'] == 1                   # v11.48 (o1_gate, S04 lock): undefined
    assert new['n_undef'] == 0                   # v11.49: defined
    assert new['q'] == pytest.approx(0.04) and new['lo'] == old['lo']
    assert math.isnan(new['hi'])                 # a bound not finite on a defined frame: hi reported NaN
    assert new['state'] == old['state'] == 'chua_ket_luan'
    # so_do decides by q: dat (q of the union finite, <= threshold, no undefined frame)
    assert gate_c8.so_do_state(new['q'], new['q'], new['n_undef'], THR) == 'dat'
    assert gate_c8.so_do_state(old['q'], old['q'], old['n_undef'], THR) == 'chua_ket_luan'


def test_q_not_finite_is_undefined():
    new = gate_c8.aggregate_q([0.02, NAN], [0.0, -INF], [0.05, INF], THR)
    assert new['n_undef'] == 1
    assert gate_c8.so_do_state(new['q'], new['q'], new['n_undef'], THR) == 'chua_ket_luan'


def test_lo_not_finite_on_defined_frame():
    q, lo, hi = [0.02, 0.03], [0.0, -INF], [0.05, 0.06]
    new = gate_c8.aggregate_q(q, lo, hi, THR)
    old = o1_gate.aggregate(q, lo, hi, THR)
    assert new['n_undef'] == 0 and math.isnan(new['hi'])
    assert new['state'] == old['state']


def test_all_defined_same_as_o1_gate():
    q, lo, hi = [0.02, 0.03], [0.01, 0.02], [0.05, 0.06]
    new = gate_c8.aggregate_q(q, lo, hi, THR)
    old = o1_gate.aggregate(q, lo, hi, THR)
    assert new == old


@pytest.mark.parametrize('seed', range(40))
def test_three_branch_state_unchanged(seed):
    """The three-branch state (state_ba_nhanh, reported) is the same as o1_gate.aggregate gives."""
    rng = np.random.default_rng(seed)
    n = 30
    q = rng.uniform(0.0, 2 * THR, n)
    lo = q - rng.uniform(0.0, THR, n)
    hi = q + rng.uniform(0.0, THR, n)
    for arr, val in ((q, NAN), (lo, -INF), (hi, INF), (lo, NAN), (hi, NAN)):
        k = rng.integers(0, 4)
        idx = rng.choice(n, size=k, replace=False)
        arr[idx] = val
    old = o1_gate.aggregate(q, lo, hi, THR)
    new = gate_c8.aggregate_q(q, lo, hi, THR)
    assert new['state'] == old['state']
    assert new['n_undef'] == int(np.count_nonzero(~np.isfinite(q)))
    assert (new['q'] == old['q']) or (math.isnan(new['q']) and math.isnan(old['q']))


def test_certain_violations_so_do_uses_q_only():
    mask = np.array([True, True])
    q = {c: np.array([0.0, 0.0]) for c in o1_gate.MEASURED}
    lo = {c: np.array([0.0, 0.0]) for c in o1_gate.MEASURED}
    hi = {c: np.array([0.0, 0.0]) for c in o1_gate.MEASURED}
    q['g2'] = np.array([0.0, 2 * THR])
    hi['g2'] = np.array([0.0, INF])              # U not finite on the frame above the threshold
    assert c7_score.certain_violations(lo, mask, frozenset({'g2'}), q, hi) == ['g2']
    assert c7_score.certain_violations(lo, mask, frozenset(), q, hi) == []     # three branches: lo not above


def test_q_so_do_of_defined_frames():
    q = np.array([0.02, 0.07, NAN])
    lo = np.array([0.0, 0.0, -INF])
    hi = np.array([0.03, INF, INF])
    per = {'g2': (q, lo, hi)}
    dom = np.array([True, True, True])
    x = c7_score.q_so_do_of(per, dom, dom, ['g2'])['g2']
    assert x == dict(nut=None, q=pytest.approx(0.07), q_chung=pytest.approx(0.07))


def _H(q, lo, hi):
    n = len(q)
    m = np.ones(n, bool)
    return dict(mc=m, mu=m, q={c: np.array(q, float) for c in d2.MEASURED},
                lo={c: np.array(lo, float) for c in d2.MEASURED}, hi={c: np.array(hi, float) for c in d2.MEASURED})


def test_mat_na_d2_so_lieu_matches_scorer():
    H = _H([0.02, 0.03], [0.0, 0.0], [0.05, INF])
    sd = frozenset({'g2', 'g3'})
    got = d2.so_lieu(H, sd)
    for c in d2.MEASURED:
        want = (gate_c8.aggregate_q if c in sd else o1_gate.aggregate)(H['q'][c], H['lo'][c], H['hi'][c],
                                                                       o1_gate.THRESHOLDS[c])
        assert got[c]['n_undef'] == want['n_undef']
    assert got['g2']['n_undef'] == 0 and got['g4']['n_undef'] == 1
    assert got['g2']['q_sd'] == pytest.approx(0.03)            # q finite: defined (v11.49)


def test_top_defined_q_finite():
    q = np.array([0.02, 0.09, NAN])
    lo = np.array([0.0, -INF, -INF])
    hi = np.array([0.03, INF, INF])
    assert d2._top_defined(q, lo, hi, np.ones(3, bool)) == pytest.approx(0.09)
    assert math.isnan(d2._top_defined(q, lo, hi, np.array([False, False, True])))

# ---- rq3_log (Liam 05/12 at CODE "Đổi sang (b)"): a so_do block with n_undef 0 and an unknown hi is a gate the log
# takes (KT4 of test_c7_score: the full tools run of 57d716c refused it)
def _blk(q_k, lo_k, hi_k):
    out = gate_c8.aggregate_q(q_k, lo_k, hi_k, THR)
    return rq3_log._plain({k: out[k] for k in rq3_log.DOMAIN_FIELDS})      # as the scorer writes it (NaN -> null)


@pytest.mark.parametrize('lo_k, hi_k', [([0.0, 0.0, 0.0], [0.05, INF, 0.06]),          # one frame unbounded
                                         ([NAN, NAN, NAN], [NAN, NAN, NAN]),          # every frame, lo unknown too
                                         ([0.0, NAN, 0.0], [0.05, NAN, 0.06])])
def test_rq3_log_takes_so_do_block_with_unknown_hi(lo_k, hi_k):
    blk = _blk([0.02, 0.03, 0.04], lo_k, hi_k)
    assert blk['n_undef'] == 0 and blk['hi'] is None
    q, lo, hi, nu = rq3_log._domain_nums(blk, 'g2', True)
    assert q == 0.04 and math.isnan(hi) and nu == 0
    with pytest.raises(rq3_log.LogError, match='must all be numbers'):          # not so_do: the rule of before
        rq3_log._domain_nums(blk, 'g2')


def test_rq3_log_so_do_block_still_checked():
    ok = dict(q=0.04, lo=0.01, hi=0.06, n_undef=0)
    assert rq3_log._domain_nums(ok, 'g2', True)[:3] == (0.04, 0.01, 0.06)
    for bad in (dict(q=None, lo=0.01, hi=None, n_undef=0),       # q unknown with a known lo
                dict(q=0.04, lo=0.05, hi=None, n_undef=0),       # lo above q
                dict(q=0.04, lo=None, hi=0.06, n_undef=0),       # known hi without lo
                dict(q=0.07, lo=0.01, hi=0.06, n_undef=0)):      # q above hi
        with pytest.raises(rq3_log.LogError, match='so_do with n_undef 0'):
            rq3_log._domain_nums(bad, 'g2', True)
    assert all(math.isnan(x) for x in rq3_log._domain_nums(dict(q=None, lo=None, hi=None, n_undef=0), 'g2', True)[:3])


def test_rq3_log_common_hi_known_union_hi_unknown():
    union = rq3_log._domain_nums(_blk([0.02, 0.03, 0.04], [0.0, 0.0, 0.0], [0.05, INF, 0.06]), 'g2', True)
    gate = {'g2': {'chung': _blk([0.02, 0.04], [0.0, 0.0], [0.05, 0.06])}}
    com = rq3_log._common_block(gate, 'g2', union, False, 'HW', True)
    assert com[2] == 0.06
    with pytest.raises(rq3_log.LogError, match='above that of the union'):
        rq3_log._common_block(gate, 'g2', union, False, 'HW')
    gate = {'g2': {'chung': dict(q=0.05, lo=0.0, hi=0.06, n_undef=0)}}       # q of the common above that of the union
    with pytest.raises(rq3_log.LogError, match='q of the common domain'):
        rq3_log._common_block(gate, 'g2', union, False, 'HW', True)
