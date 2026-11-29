"""tools/s06_z15_exti4.py (S06 Z15 (1), EXTI4 latency from a Logic 2 CSV) on BUILT captures.

Written by Claude (CODE_S06 29/11). No real Logic 2 export of CS + PG12 exists yet: the CSVs here are synthesised in
the documented Logic 2 digital format (Time [s] header, one row per change, X = no data, last row repeated): a host
CS transaction every 2 ms (low 40 us), PG12 toggling 0.4-1.6 us after each CS rise, edges on a 24 MS/s grid.
Run: python -m pytest tools/tests/test_s06_z15_exti4.py"""
import json
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
import s06_z15_exti4 as z  # noqa: E402

RATE = 24e6


def build(tmp, n=600, miss=(), extra=(), late=(), x_at=None, names=('CS', 'PG12')):
    rng = np.random.default_rng(3)
    ts = 1.0 / RATE
    q = lambda x: np.ceil(np.asarray(x) * RATE - 1e-6) / RATE   # noqa: E731
    falls = 0.001 + np.arange(n) * 0.002
    rises = falls + 40e-6
    lat = rng.uniform(0.4e-6, 1.6e-6, n)
    pin_t = [rises[i] + (1.5e-3 if i in late else lat[i]) for i in range(n) if i not in miss]
    pin_t += [rises[i] + 0.7e-3 for i in extra]
    ev = [(t, 'cs', 0) for t in q(falls)] + [(t, 'cs', 1) for t in q(rises)] + [(t, 'pin', None) for t in q(pin_t)]
    ev.sort(key=lambda e: e[0])
    rows, cs, pin = [(0.0, 1, 0)], 1, 0
    for t, k, v in ev:
        if k == 'cs':
            cs = v
        else:
            pin ^= 1
        rows.append((t, cs, pin))
    t_end = falls[-1] + 0.002
    path = os.path.join(tmp, 'la.csv')
    with open(path, 'w') as f:
        f.write(f'Time [s],{names[0]},{names[1]}\n')
        for t, c, p in rows:
            pv = 'X' if x_at is not None and x_at[0] <= t < x_at[1] else str(p)
            f.write(f'{t:.9f},{c},{pv}\n')
        f.write(f'{t_end:.9f},{rows[-1][1]},{rows[-1][2]}\n')
        f.write(f'{t_end:.9f},{rows[-1][1]},{rows[-1][2]}\n')
    return path, lat, ts


def run(tmp, *extra_args, **kw):
    path, lat, ts = build(tmp, **kw)
    out = os.path.join(tmp, 'out')
    code = z.main([path, '--out', out, '--min-n', '500', *extra_args])
    p = os.path.join(out, 'z15_exti4.json')
    return code, (json.load(open(p, encoding='utf-8')) if os.path.exists(p) else None), lat, ts


def test_clean_capture(tmp_path):
    code, s, lat, ts = run(tmp_path, '--missed-edge-delta', '0')
    assert code == 0, s['reasons'] + s['missing']
    assert s['n_pairs'] == 600 and s['unmatched'] == 0 and s['extra'] == 0
    assert s['sample_rate_hz'] == pytest.approx(RATE) and s['t_s_source'] == 'suy_tu_du_lieu'
    # edges land on the next sample: each measured latency is within one sample of the true one
    assert s['latency_us']['max'] == pytest.approx(lat.max() * 1e6, abs=ts * 1e6 + 1e-6)
    assert s['bound_us'] == pytest.approx(s['latency_us']['max'] + 2e6 * ts)


def test_missed_edges_must_match_h7_count(tmp_path):
    code, s, _, _ = run(tmp_path, '--missed-edge-delta', '2', miss=(10, 300))
    assert code == 0 and s['unmatched'] == 2
    (tmp_path / 'b').mkdir()
    code, s, _, _ = run(tmp_path / 'b', '--missed-edge-delta', '1', miss=(10, 300))
    assert code == 1 and s['unmatched'] == 2


def test_extra_pulse_fails(tmp_path):
    code, s, _, _ = run(tmp_path, '--missed-edge-delta', '0', extra=(50,))
    assert code == 1 and s['extra'] == 1


def test_late_mark_is_unmatched_and_extra(tmp_path):
    # a mark 1.5 ms after its CS rise: outside the 1 ms rule, so the rise is unmatched and the mark is extra
    code, s, _, _ = run(tmp_path, '--missed-edge-delta', '1', late=(100,))
    assert code == 1 and s['unmatched'] == 1 and s['extra'] == 1


def test_needs_missed_delta_and_enough_pairs(tmp_path):
    code, s, _, _ = run(tmp_path)
    assert code == 3 and any('missed-edge-delta' in m for m in s['missing'])
    (tmp_path / 'b').mkdir()
    path, _, _ = build(tmp_path / 'b', n=100)
    assert z.main([path, '--out', str(tmp_path / 'b' / 'o'), '--missed-edge-delta', '0']) == 3   # N < 10 000


def test_x_gap_and_window(tmp_path):
    # no data on PG12 for 10 ms: the CS rises there have no mark; scoring only after the gap passes clean
    code, s, _, _ = run(tmp_path, '--missed-edge-delta', '0', x_at=(0.101, 0.111))
    assert code == 1 and s['unmatched'] >= 4
    (tmp_path / 'b').mkdir()
    code, s, _, _ = run(tmp_path / 'b', '--missed-edge-delta', '0', '--t-from', '0.112', x_at=(0.101, 0.111))
    assert code == 0 and s['unmatched'] == 0


def test_wrong_rate_and_names(tmp_path):
    path, _, _ = build(tmp_path)
    assert z.main([path, '--out', str(tmp_path / 'o'), '--sample-rate-hz', '25e6', '--missed-edge-delta', '0']) == 2
    assert z.main([path, '--out', str(tmp_path / 'o'), '--pin', 'D7', '--missed-edge-delta', '0']) == 2
