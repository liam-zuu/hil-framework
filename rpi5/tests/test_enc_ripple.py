"""Tests for enc_ripple.EncoderRipple (travel-indexed replay of the measured encoder
ripple, rpi5/data/enc_ripple_replay.csv of tools/make_enc_ripple_replay.py)."""
import hashlib
import json

import numpy as np
import pytest

from enc_ripple import (EncoderRipple, RippleReplay, load_ripple_replay, DEFAULT,
                        COUNTS_PER_REV)

W = np.arange(4)


class TestReplayFile:
    def test_default_file_loads(self):
        r = load_ripple_replay()
        assert r.e.ndim == 2 and r.e.shape[1] == 4 and r.e.shape[0] == int(r.header['n'])
        assert float(r.header['grid_counts']) == r.grid_counts
        raw = open(r.path, 'rb').read()
        assert r.sha256 == hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest()
        assert load_ripple_replay() is r            # cached per path
        assert load_ripple_replay(DEFAULT) is r

    def test_describe(self):
        r = load_ripple_replay()
        d = EncoderRipple(0).describe()
        for k in ('model', 'seed', 'start_rows', 'n_rows', 'grid_counts', 'file',
                  'file_sha256', 'source', 'source_sha256', 'band_hz', 'excluded_runs'):
            assert k in d
        assert d['model'] == 'enc_ripple_replay' and d['seed'] == 0
        assert d['file_sha256'] == r.sha256 and d['file'] == 'enc_ripple_replay.csv'
        assert d['n_rows'] == len(r.e) and d['source'] == r.header['source']
        json.dumps(d)                                # plain JSON-able types


class TestOffsets:
    def test_first_call_returns_zeros(self):
        th = np.array([3.0, -2.0, 0.5, 7.0])
        r = EncoderRipple(0)
        assert np.array_equal(r.offset_counts(th), np.zeros(4))
        assert np.array_equal(r.offset, np.zeros(4))
        assert np.array_equal(EncoderRipple(0).omega_out(th, 1e-3), th)

    def test_same_seed_same_run_other_seed_other_start(self):
        th = np.cumsum(np.random.default_rng(0).normal(1.0, 0.5, size=(300, 4)), axis=0)
        r1, r2 = EncoderRipple(3), EncoderRipple(3)
        o1 = [r1.offset_counts(t) for t in th]
        o2 = [r2.offset_counts(t) for t in th]
        assert all(np.array_equal(x, y) for x, y in zip(o1, o2))
        assert np.array_equal(r1.start, r2.start)
        starts = [EncoderRipple(s).start for s in range(6)]
        assert any(not np.array_equal(starts[0], s) for s in starts[1:])

    def test_standstill_offset_constant_omega_zero(self):
        r = EncoderRipple(1)
        th = np.array([5.0, 5.0, 5.0, 5.0])
        r.offset_counts(th)
        off = r.offset_counts(th)
        for _ in range(100):
            assert np.array_equal(r.offset_counts(th), off)
        r2 = EncoderRipple(1)
        for _ in range(100):                                  # moving, then still
            r2.omega_out(np.array([10.0, -10.0, 5.0, -5.0]), 1e-3)
        for _ in range(50):
            assert np.array_equal(r2.omega_out(np.zeros(4), 1e-3), np.zeros(4))

    def test_integrated_output_is_theta_plus_offset(self):
        """sum(omega_out*dt)*COUNTS_PER_REV/(2 pi) == theta + offset (telescoping)."""
        r = EncoderRipple(0)
        out = []
        for k in range(2000):
            t = k * 1e-3
            om = np.array([40 * np.sin(2 * np.pi * 1.3 * t),
                           -30 * np.sin(2 * np.pi * 1.3 * t + 1.0),
                           20 * np.sin(2 * np.pi * 0.7 * t + 2.0),
                           -10 * np.sin(2 * np.pi * 0.9 * t)])
            out.append(r.omega_out(om, 1e-3))
        s = np.sum(out, axis=0) * 1e-3 * COUNTS_PER_REV / (2 * np.pi)
        np.testing.assert_allclose(s, r.theta + r.offset, atol=1e-9)

    def test_travel_indexed_not_time_indexed(self):
        """Same monotone angle path sampled every step and every other step:
        equal travel -> equal offset (float accumulation may differ ~1e-16)."""
        ts = np.linspace(0.0, 30.0, 301)
        r1, r2 = EncoderRipple(3), EncoderRipple(3)
        o1 = [r1.offset_counts(np.full(4, t)) for t in ts]
        o2 = [r2.offset_counts(np.full(4, t)) for t in ts[::2]]
        for j, o in enumerate(o2):
            np.testing.assert_allclose(o, o1[2 * j], atol=1e-12)

    def test_reversals_advance_the_travel(self):
        """Theta 0 -> +6 -> +4: travel = 6 + |4-6| = 8 counts (two rows of the grid)."""
        rep = load_ripple_replay()
        r = EncoderRipple(2)
        r.offset_counts(np.zeros(4))
        r.offset_counts(np.full(4, 6.0))
        got = r.offset_counts(np.full(4, 4.0))
        np.testing.assert_allclose(r._travel, np.full(4, 8.0))
        want = rep.e[(r.start + 2) % len(rep.e), W] - rep.e[r.start, W]
        np.testing.assert_allclose(got, want, atol=1e-12)

    def test_synthetic_wrap(self):
        """N=5, grid 4: row position N-1+f interpolates e[N-1] -> e[0] (wrap), N+f -> e[0] -> e[1]."""
        n = 5
        e = np.arange(4 * n, dtype=float).reshape(n, 4) * 0.1
        rep = RippleReplay(e=e, grid_counts=4.0, path='<synthetic>', sha256='0' * 64, header={})
        for f in (0.25, 0.75):
            r = EncoderRipple(0, rep)
            r.offset_counts(np.zeros(4))                          # off0 = e[start]
            got = r.offset_counts((n - 1 + f - r.start) * 4.0)    # travel puts each wheel at N-1+f
            np.testing.assert_allclose(got, e[n - 1, W] * (1 - f) + e[0, W] * f - e[r.start, W],
                                       atol=1e-12)
            r = EncoderRipple(0, rep)
            r.offset_counts(np.zeros(4))
            got = r.offset_counts((n + f - r.start) * 4.0)        # N+f: ia wraps to row 0
            np.testing.assert_allclose(got, e[0, W] * (1 - f) + e[1, W] * f - e[r.start, W],
                                       atol=1e-12)

    def test_wrap_continuity_real_file(self):
        """Across the wrap of the record the offset never jumps more than the biggest
        row-to-row step of the data (linear interpolation between the rows)."""
        rep = load_ripple_replay()
        e = rep.e
        step = np.abs(np.diff(np.vstack([e, e[:1]]), axis=0)).max()
        r = EncoderRipple(0)
        th = np.zeros(4)
        prev = r.offset_counts(th)
        for _ in range(int(len(e) * rep.grid_counts * 1.3)):
            th += 1.0
            off = r.offset_counts(th)
            assert np.abs(off - prev).max() <= step + 1e-9
            prev = off


def _write(path, header, rows):
    lines = [f'# {k}: {v}' for k, v in header] + ['i,FL,FR,RL,RR']
    lines += [','.join(str(x) for x in row) for row in rows]
    path.write_text('\n'.join(lines) + '\n', encoding='ascii')
    return str(path)


class TestBadFiles:
    def test_row_out_of_order(self, tmp_path):
        p = _write(tmp_path / 'bad.csv', [('n', 2), ('grid_counts', 4)],
                   [(1, 0, 0, 0, 0), (0, 0, 0, 0, 0)])
        with pytest.raises(ValueError):
            load_ripple_replay(p)

    def test_n_mismatch(self, tmp_path):
        p = _write(tmp_path / 'bad.csv', [('n', 5), ('grid_counts', 4)],
                   [(0, 0, 0, 0, 0), (1, 0, 0, 0, 0)])
        with pytest.raises(ValueError):
            load_ripple_replay(p)

    def test_column_line(self, tmp_path):
        p = tmp_path / 'bad.csv'
        p.write_text('# n: 1\n# grid_counts: 4\ni,FL,FR,LR,RR\n0,0,0,0,0\n', encoding='ascii')
        with pytest.raises(ValueError):
            load_ripple_replay(str(p))
