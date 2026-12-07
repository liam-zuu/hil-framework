"""retry_hil after a HIL failure (Liam 07/12/2026, phuong an C): G5 margin, fixed hill band, source flag."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import s04_ga as s4  # noqa: E402


def rec(g5_deg, g=(-1, -1, -1, -1)):
    r = {f'g{k}': v for k, v in zip(range(1, 5), g)}
    r['g5'] = (g5_deg - s4.THETA_MAX_DEG) / s4.THETA_MAX_DEG
    return r


def test_feasible_margin():
    assert s4.feasible_margin(rec(7.4))                   # margin 0 = GA feasibility
    assert not s4.feasible_margin(rec(7.6))
    assert s4.feasible_margin(rec(5.4), 2.0)
    assert not s4.feasible_margin(rec(5.6), 2.0)
    assert not s4.feasible_margin(rec(3.0, (-1, 0.1, -1, -1)), 2.0)   # g2 > 0


def P(f1, f2, x):
    return dict(f1=f1, f2=f2, x=[float(x)], ga_seed=1)


def test_select_fixed_band():
    # Sol SOL-LE-7: start f1 0.033 -> fixed ceiling 0.043; incumbent (0.020, 80), neighbour (0.031, 60)
    inc, nb = P(0.020, 80.0, 1), P(0.031, 60.0, 2)
    assert s4.select([inc, nb], incumbent=inc) is inc                     # band from min f1 (lan_thu 1 rule)
    assert s4.select([inc, nb], incumbent=inc, band_max=0.033 + s4.F1_TOL) is nb
    assert s4.select([inc, nb], incumbent=inc, band_max=0.015) is None


def test_in_hill_band():
    assert s4.in_hill_band(0.025, 0.016)
    assert not s4.in_hill_band(0.0261, 0.016)


def test_margins_set():
    for c in ('PID', 'ADRC'):
        m = s4.RETRY_G5_MARGIN_DEG[c]
        assert m is not None and 0 < m < s4.THETA_MAX_DEG


def test_check_fingerprint_scripts_only(capsys):
    old = dict(dll_sha256='a', scripts={'fwsim/s04_ga.py': '1', 'fwsim/fwsim.py': '2'})
    new = dict(dll_sha256='a', scripts={'fwsim/s04_ga.py': '9', 'fwsim/fwsim.py': '2'})
    with pytest.raises(SystemExit):
        s4.check_fingerprint(dict(fingerprint=old), new, 'main')
    ch = s4.check_fingerprint(dict(fingerprint=old, s03_nguon_khac=True), new, 'main')
    assert ch == [('fwsim/s04_ga.py', '1', '9')]
    with pytest.raises(SystemExit):                       # a DLL change is never allowed
        s4.check_fingerprint(dict(fingerprint=old, s03_nguon_khac=True), dict(new, dll_sha256='b'), 'main')


def test_check_fingerprint_data_file_refused():
    old = dict(scripts={'fwsim/s04_ga.py': '1', 'rpi5/data/imu_noise_replay_20hz.csv': 'a'})
    new = dict(scripts={'fwsim/s04_ga.py': '1', 'rpi5/data/imu_noise_replay_20hz.csv': 'b'})
    with pytest.raises(SystemExit):
        s4.check_fingerprint(dict(fingerprint=old, s03_nguon_khac=True), new, 'main')
