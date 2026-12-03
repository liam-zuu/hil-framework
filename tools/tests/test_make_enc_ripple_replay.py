"""tools/make_enc_ripple_replay.py: estimator round trip on a synthetic record, the taper and grid,
and the replay file made from the S01 data (byte-identical reruns, committed file = fresh run)."""
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import make_enc_ripple_replay as m  # noqa: E402

SRC = 'D:/CLAUDE_THESIS/05_DATA/results/S01/2026-10-20_run01'
LABEL = '05_DATA/results/S01/2026-10-20_run01'
SRC_RR = 'D:/CLAUDE_THESIS/05_DATA/results/S01/2026-12-03_run02_RR_sau_boi_tron'   # L188: RR after lubrication
LABEL_RR = '05_DATA/results/S01/2026-12-03_run02_RR_sau_boi_tron'
COMMITTED = os.path.join(HERE, '..', '..', 'rpi5', 'data', 'enc_ripple_replay.csv')


@pytest.mark.parametrize('seed', range(5))
def test_estimator_recovers_known_ripple(seed):
    """7600 counts/s + 0.5 count at 6 Hz + 0.3 count at 11.7 Hz, floored with a random phase:
    steps 2-3 give the ripple back within 0.08 count RMS."""
    rng = np.random.default_rng(seed)
    t_us = np.arange(1950, dtype=np.int64) * 1000
    t = t_us * 1e-6
    rip = 0.5 * np.sin(2 * np.pi * 6.0 * t + rng.uniform(0, 2 * np.pi)) + \
        0.3 * np.sin(2 * np.pi * 11.7 * t + rng.uniform(0, 2 * np.pi))
    count = np.floor(7600.0 * t + rip + rng.random()).astype(np.int64)
    trend, r, e = m.estimate(t_us, count)
    k = int(round(m.EDGE_S * 1000))
    assert len(e) == len(r) == len(trend) == 1950 - 2 * k  # edges cut after the band filter
    rip = rip[k:-k]
    assert np.sqrt(np.mean((e - rip) ** 2)) < 0.05
    assert np.sqrt(np.mean((r - rip) ** 2)) > 0.2          # r still holds the quantization


@pytest.mark.parametrize('seed', range(3))
def test_slow_drift_not_replayed(seed):
    """Liam 03/12 (band 3-15 Hz): a slow wander of the wheel speed (1 count at 0.7 Hz, 0.8 at
    1.6 Hz) is not an encoder error and stays out of e; the 6 Hz ripple stays in."""
    rng = np.random.default_rng(seed)
    t_us = np.arange(1950, dtype=np.int64) * 1000
    t = t_us * 1e-6
    rip = 0.4 * np.sin(2 * np.pi * 6.0 * t + rng.uniform(0, 2 * np.pi))
    drift = 1.0 * np.sin(2 * np.pi * 0.7 * t + rng.uniform(0, 2 * np.pi)) + \
        0.8 * np.sin(2 * np.pi * 1.6 * t + rng.uniform(0, 2 * np.pi))
    count = np.floor(7600.0 * t + rip + drift + rng.random()).astype(np.int64)
    _, _, e = m.estimate(t_us, count)
    k = int(round(m.EDGE_S * 1000))
    assert np.sqrt(np.mean((e - rip[k:-k]) ** 2)) < 0.06


def test_whiteness_rule():
    """r above 100 Hz: white quantization ~0.28 (kept); 7004.7 counts/s (fraction 0.0047 per ms,
    a 4.7 Hz sawtooth, FR_step_pos1000 of S01) far below Q_WHITE_MIN (left out)."""
    t_us = np.arange(1950, dtype=np.int64) * 1000
    t = t_us * 1e-6
    good = m.estimate(t_us, np.floor(7633.0 * t + 0.3).astype(np.int64))[1]
    bad = m.estimate(t_us, np.floor(7004.7 * t + 0.3).astype(np.int64))[1]
    assert m.q_white(good) > m.Q_WHITE_MIN > m.q_white(bad)


def test_non_monotonic_trend_refused():
    t_us = np.arange(2000, dtype=np.int64) * 1000
    with pytest.raises(ValueError):
        m.estimate(t_us, np.floor(1000 * np.sin(np.pi * t_us * 1e-6 / 2)).astype(np.int64))


def test_window_and_segment():
    t_us = np.arange(5300, dtype=np.int64) * 1000 + 243
    pwm = np.where((t_us >= 300243) & (t_us <= 3299243), -1000, 0)
    msk = m.window(t_us, pwm)
    assert t_us[msk][0] == 1300243 and t_us[msk][-1] == 3249243
    trend = -7600.0 * np.arange(1950) * 1e-3                 # negative direction
    s = m.segment(trend, np.ones(1950))
    assert s[0] == 0.0 and abs(s[-1]) < 1e-3 and len(s) == int(7600 * 1.949 // 4) + 1
    assert np.allclose(s[200:-200], 1.0)


def _run(tmp_path, name):
    out = tmp_path / name
    m.main(['--src', SRC, '--src-label', LABEL, '--src-rr', SRC_RR, '--src-rr-label', LABEL_RR,
            '--out', str(out)])
    return out.read_bytes()


@pytest.mark.skipif(not (os.path.isdir(SRC) and os.path.isdir(SRC_RR)), reason='S01 data not on this machine')
def test_real_data_byte_identical_and_committed(tmp_path):
    a, b = _run(tmp_path, 'a.csv'), _run(tmp_path, 'b.csv')
    assert a == b and b'\r' not in a
    with open(COMMITTED, 'rb') as f:
        assert f.read().replace(b'\r\n', b'\n') == a
    head = {ln[2:].partition(':')[0]: ln[2:].partition(':')[2].strip()
            for ln in a.decode().splitlines() if ln.startswith('# ')}
    excl = {x.partition('(')[0] for x in head['excluded_runs'].split(',')}
    assert excl == {f'FR_step_pos1000_r{k}' for k in range(1, 6)} | \
        {f'RR_step_pos1000_r{k}' for k in (2, 3, 4)}           # RR: run02 (L188)
    assert head['source'] == LABEL and head['source_rr'] == LABEL_RR
    assert len(head['runs'].split(',')) == 40 - len(excl)
    assert not excl & set(head['runs'].split(','))
    assert head['grid_counts'] == '4' and head['band_hz'] == '3-15' and head['taper_counts'] == '264'


@pytest.mark.skipif(not os.path.isdir(SRC), reason='S01 data not on this machine')
def test_src_rr_takes_only_rr():
    """--src-rr (L188): RR from the other folder, FL/FR/RL from --src; with the same folder the
    record is the same."""
    info0, e0, _ = m.build(SRC)
    info1, e1, _ = m.build(SRC, src_rr=SRC)
    assert np.array_equal(e0, e1) and info0['runs'] == info1['runs']
