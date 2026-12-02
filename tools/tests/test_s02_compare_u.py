"""s02_compare.py --u-c8 (request 2026-11-29_Yeu_cau_code_S02_chuoi_sau_buoi_v1, "Thuoc s02_compare"; spec S02 v1.20,
v1.21 P2-7 G-2): the U of C8 of the car's family R, the flags trong_U and ngoai_mien_C8, the direction of delta_REAL
only when the CI excludes 0 and |delta| > U, A-L and A-C without a direction, the older columns unchanged.
Every number here is made up (the U values too: the real ones are read by tools/s02_u_c8.py from the gate file)."""
import csv
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import s02_compare as C  # noqa: E402
import s02_metrics as M  # noqa: E402
from test_s02_compare import write  # noqa: E402

OLD = ['test_id', 'controller', 'metric', 'family', 'unit', 'platform_a', 'platform_b', 'mean_a', 'mean_b', 'n_a',
       'n_b', 'n_undef_a', 'n_undef_b', 'method', 'df', 'delta', 'ci_low', 'ci_high', 'ci_width', 'delta_pct', 'label']
NEW = ['U_c8', 'nguon_U', 'co_U', 'huong_delta', 'ly_do_huong']
U_COLS = ['test_id', 'controller', 'metric', 'U', 'don_vi', 'muc_o1', 'nguon_U', 'khoa_json', 'gate_sha256',
          'gate_file']
P, PSI, NGOAI = 'gate_c8_uhat_g2', 'gate_c8_u_psi', 'ngoai_mien_C8'
U_P = 0.07                                               # m, made up
LOW = [0.010, 0.012, 0.011, 0.013, 0.009]                # mean 0.011
HIGH = [0.110, 0.112, 0.108, 0.111, 0.109]               # mean 0.110: 0.099 above LOW, a tight CI
MID = [0.060, 0.062, 0.058, 0.061, 0.059]                # mean 0.060: 0.049 above LOW (inside U_P), a tight CI
WIDE = [0.01, 0.50, 0.02, 0.45, 0.03]                    # mean 0.202: 0.191 above LOW, a CI across 0
NEAR = [0.01, 0.05, 0.02, 0.06, 0.0]                     # mean 0.028: 0.017 above LOW, a CI across 0


def mk(platform, ctrl, test, **cols):
    n = len(next(iter(cols.values())))
    cut = {'r_t_cat_s': repr(M.R_T_CAT_S[test])} if test in M.R_T_CAT_S else {}   # S02 v1.23 window of A-L
    return [dict(run_id=f'{platform}_{ctrl}_{test}_{i}', platform=platform, controller=ctrl, test_id=test,
                 speed_mps='0.5', rep=str(i + 1), status='ok', status_reason='', **cut,
                 **{k: repr(v[i]) for k, v in cols.items()}) for i in range(n)]


def u_file(path, lines):
    """u_c8_o.csv with the lines (test, controller, metric, U or '', source flag)."""
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=U_COLS)
        w.writeheader()
        for t, c, m, u, src in lines:
            w.writerow(dict(test_id=t, controller=c, metric=m, U='' if u == '' else repr(u), nguon_U=src))
    return str(path)


def one(tmp_path, a, b, u_lines, metric='e_p_rms', test='A-F1', pa='sim', ctrl='PID'):
    """The line of (pa -> real, test, metric) of a comparison with the U table u_lines (None: no --u-c8)."""
    rows, info = C.load([write(str(tmp_path / 'a'), mk(pa, ctrl, test, **{metric: a})),
                         write(str(tmp_path / 'b'), mk('real', ctrl, test, **{metric: b}))])
    u = None if u_lines is None else C.load_u(u_file(tmp_path / 'u.csv', u_lines))
    return next(x for x in C.compare(rows, info, u) if x['metric'] == metric and x['platform_b'] == 'real')


def new(x):
    return tuple(x.get(k, '') for k in NEW)


AF1 = [('A-F1', 'PID', 'e_p_rms', U_P, P)]


def test_direction_only_when_ci_excludes_0_and_delta_above_u(tmp_path):
    x = one(tmp_path / '1', LOW, HIGH, AF1)
    assert x['delta'] == pytest.approx(0.099) and x['ci_low'] > 0
    assert new(x) == (repr(U_P), P, '', 'duong', '')
    x = one(tmp_path / '2', HIGH, LOW, AF1, pa='hil')
    assert x['delta'] == pytest.approx(-0.099) and x['ci_high'] < 0
    assert new(x) == (repr(U_P), P, '', 'am', '')


def test_delta_inside_u_has_no_direction_even_when_ci_excludes_0(tmp_path):
    x = one(tmp_path, LOW, MID, AF1)
    assert x['delta'] == pytest.approx(0.049) and x['ci_low'] > 0
    assert new(x) == (repr(U_P), P, 'trong_U', 'khong_ket_luan', 'trong_U')


def test_ci_across_0_has_no_direction_even_when_delta_above_u(tmp_path):
    x = one(tmp_path, LOW, WIDE, AF1)
    assert x['delta'] == pytest.approx(0.191) and x['ci_low'] < 0 < x['ci_high']
    assert new(x) == (repr(U_P), P, '', 'khong_ket_luan', 'ci_chua_0')


def test_both_reasons_are_written(tmp_path):
    x = one(tmp_path, LOW, NEAR, AF1)
    assert x['delta'] == pytest.approx(0.017) and x['ci_low'] < 0 < x['ci_high']
    assert new(x) == (repr(U_P), P, 'trong_U', 'khong_ket_luan', 'trong_U;ci_chua_0')


def _line(delta, lo, hi, test='A-F1', metric='e_p_rms', label='', pb='real'):
    return dict(test_id=test, controller='PID', metric=metric, platform_a='hil', platform_b=pb, label=label,
                delta=delta, ci_low=lo, ci_high=hi)


def test_boundaries_delta_equal_to_u_is_inside_and_a_ci_ending_at_0_holds_0():
    u = {('A-F1', 'PID', 'e_p_rms'): (0.0625, P)}
    x = _line(0.0625, 0.05, 0.075)
    C._huong(x, u)
    assert new(x) == (repr(0.0625), P, 'trong_U', 'khong_ket_luan', 'trong_U')
    x = _line(math.nextafter(0.0625, 1.0), 0.05, 0.075)
    C._huong(x, u)
    assert new(x) == (repr(0.0625), P, '', 'duong', '')
    x = _line(-0.0625, -0.075, -0.05)
    C._huong(x, u)
    assert x['co_U'] == 'trong_U' and x['huong_delta'] == 'khong_ket_luan'
    for lo, hi in ((0.0, 2.0), (-2.0, 0.0)):
        x = _line(1.0 if lo == 0.0 else -1.0, lo, hi)
        C._huong(x, u)
        assert new(x) == (repr(0.0625), P, '', 'khong_ket_luan', 'ci_chua_0')


@pytest.mark.parametrize('test', ['A-L2', 'A-C1'])
def test_line_and_circle_have_no_u_and_no_direction_but_delta_and_ci(tmp_path, test):
    x = one(tmp_path, LOW, HIGH, [(test, 'PID', 'e_p_rms', '', NGOAI)], test=test)
    assert x['delta'] == pytest.approx(0.099) and x['ci_low'] > 0 and x['ci_high'] > x['ci_low']
    assert new(x) == ('', NGOAI, NGOAI, 'khong_ket_luan', NGOAI)


def test_fewer_than_three_values(tmp_path):
    x = one(tmp_path / '1', LOW, HIGH[:2], AF1)
    assert x['label'] == 'insufficient' and 'delta' not in x
    assert new(x) == (repr(U_P), P, '', 'khong_ket_luan', 'khong_du_gia_tri')
    x = one(tmp_path / '2', LOW, HIGH[:2], [('A-L1', 'PID', 'e_p_rms', '', NGOAI)], test='A-L1')
    assert new(x) == ('', NGOAI, NGOAI, 'khong_ket_luan', 'ngoai_mien_C8;khong_du_gia_tri')


def test_without_a_u_table_or_a_cell_missing_in_it_no_direction(tmp_path):
    x = one(tmp_path / '1', LOW, HIGH, None)
    assert x['ci_low'] > 0 and new(x) == ('', '', '', 'khong_ket_luan', 'khong_co_U')
    x = one(tmp_path / '2', LOW, HIGH, [('A-F2', 'PID', 'e_p_rms', U_P, P), ('A-F1', 'LADRC', 'e_p_rms', U_P, P),
                                        ('A-F1', 'PID', 'e_p_max', U_P, P)])
    assert new(x) == ('', '', '', 'khong_ket_luan', 'khong_co_U')


def test_heading_metric_takes_u_psi_and_position_metric_u_p(tmp_path):
    cols = dict(e_p_rms=MID, e_psi_rms=MID, e_est_p_max=MID, e_est_psi_max=MID)
    rows, info = C.load([write(str(tmp_path / 's'), mk('sim', 'PID', 'A-F2', **{k: LOW for k in cols})),
                         write(str(tmp_path / 'r'), mk('real', 'PID', 'A-F2', **cols))])
    u = C.load_u(u_file(tmp_path / 'u.csv', [('A-F2', 'PID', 'e_p_rms', 0.5, P), ('A-F2', 'PID', 'e_est_p_max', 0.5, P),
                                             ('A-F2', 'PID', 'e_psi_rms', 0.01, PSI),
                                             ('A-F2', 'PID', 'e_est_psi_max', 0.01, PSI)]))
    by = {x['metric']: x for x in C.compare(rows, info, u)}
    for m in ('e_p_rms', 'e_est_p_max'):
        assert new(by[m]) == (repr(0.5), P, 'trong_U', 'khong_ket_luan', 'trong_U')
    for m in ('e_psi_rms', 'e_est_psi_max'):
        assert new(by[m]) == (repr(0.01), PSI, '', 'duong', '')


def test_rule_only_on_car_lines_of_family_r_and_older_columns_unchanged(tmp_path):
    cols = ('e_p_rms', 'e_vx', 'e_psi_max')
    s = mk('sim', 'ADRC', 'A-F1', **{k: LOW for k in cols}) + mk('sim', 'ADRC', 'A-L1', **{k: LOW for k in cols})
    h = mk('hil', 'LADRC', 'A-F1', **{k: MID for k in cols}) + mk('hil', 'LADRC', 'A-L1', **{k: MID for k in cols})
    r = mk('real', 'LADRC', 'A-F1', **{k: HIGH for k in cols}) + mk('real', 'LADRC', 'A-L1', **{k: HIGH for k in cols})
    rows, info = C.load([write(str(tmp_path / d), x) for d, x in (('s', s), ('h', h), ('r', r))])
    u = C.load_u(u_file(tmp_path / 'u.csv', [('A-F1', 'ADRC', 'e_p_rms', 0.01, P), ('A-F1', 'ADRC', 'e_psi_max', 0.01, PSI),
                                             ('A-L1', 'ADRC', 'e_p_rms', '', NGOAI),
                                             ('A-L1', 'ADRC', 'e_psi_max', '', NGOAI)]))
    without, with_u = C.compare(rows, info), C.compare(rows, info, u)
    assert C.OUT_COLUMNS == OLD + NEW and len(without) == len(with_u) == 3 * 2 * 3
    assert [repr([x.get(k, '') for k in OLD]) for x in without] == [repr([x.get(k, '') for k in OLD]) for x in with_u]
    for x in with_u:
        car_r = x['platform_b'] == 'real' and x['metric'] in ('e_p_rms', 'e_psi_max')
        if not car_r:                                     # SIM -> HIL, and family E on the car: nothing written
            assert not any(k in x for k in NEW)
        elif x['test_id'] == 'A-F1':                      # the ADRC lines of the table serve the LADRC rows
            assert new(x) == (repr(0.01), P if x['metric'] == 'e_p_rms' else PSI, '', 'duong', '')
        else:
            assert new(x) == ('', NGOAI, NGOAI, 'khong_ket_luan', NGOAI)


@pytest.mark.parametrize('lines, why', [
    ([('A-F1', 'PID', 'e_vx', 0.01, P)], 'has no U of C8'),
    ([('A-F1', 'PID', 'e_psi_rms', 0.01, P)], 'nguon_U'),                 # the source flag of the other metric kind
    ([('A-F1', 'PID', 'e_p_rms', 0.01, PSI)], 'nguon_U'),
    ([('A-F1', 'PID', 'e_p_rms', 0.01, 'tu_dat')], 'nguon_U'),
    ([('A-L1', 'PID', 'e_p_rms', 0.01, P)], 'nguon_U'),                   # a U on a test outside the C8 domain
    ([('A-C2', 'PID', 'e_psi_max', 0.01, PSI)], 'nguon_U'),
    ([('A-F2', 'PID', 'e_p_rms', '', NGOAI)], 'nguon_U'),                 # no U on a test that inherits it
    ([('A-L1', 'PID', 'e_p_rms', 0.01, NGOAI)], 'ngoai_mien_C8 with a U'),
    ([('A-F1', 'PID', 'e_p_rms', 0.0, P)], 'not a positive number'),
    ([('A-F1', 'PID', 'e_p_rms', -0.01, P)], 'not a positive number'),
    ([('A-F1', 'PID', 'e_p_rms', float('nan'), P)], 'not a positive number'),
    ([('A-F1', 'PID', 'e_p_rms', float('inf'), P)], 'not a positive number'),
    ([('A-F1', 'PID', 'e_p_rms', '', P)], 'not a positive number'),
    ([('A-F1', 'PID', 'e_p_rms', 0.01, P), ('A-F1', 'PID', 'e_p_rms', 0.02, P)], 'given twice'),
    ([('A-F1', 'ADRC', 'e_p_rms', 0.01, P), ('A-F1', 'LADRC', 'e_p_rms', 0.02, P)], 'given twice'),
])
def test_u_table_refused(tmp_path, lines, why):
    with pytest.raises(ValueError, match=why):
        C.load_u(u_file(tmp_path / 'u.csv', lines))


def test_u_table_without_a_column_or_a_line_refused_and_a_repeated_equal_line_accepted(tmp_path):
    (tmp_path / 'cot.csv').write_text('test_id,controller,metric,U\nA-F1,PID,e_p_rms,0.01\n', encoding='utf-8')
    with pytest.raises(ValueError, match="no column \\['nguon_U'\\]"):
        C.load_u(str(tmp_path / 'cot.csv'))
    (tmp_path / 'rong.csv').write_text(','.join(U_COLS) + '\n', encoding='utf-8')
    with pytest.raises(ValueError, match='no line'):
        C.load_u(str(tmp_path / 'rong.csv'))
    u = C.load_u(u_file(tmp_path / 'u.csv', [('A-F1', 'PID', 'e_p_rms', 0.01, P)] * 2))
    assert u == {('A-F1', 'PID', 'e_p_rms'): (0.01, P)}


def test_cli_with_and_without_u_c8(tmp_path, capsys):
    uh = 0.07647543945229134                               # written in full, not cut to 6 digits
    s = write(str(tmp_path / 's'), mk('sim', 'PID', 'A-F1', e_p_rms=LOW))
    r = write(str(tmp_path / 'r'), mk('real', 'PID', 'A-F1', e_p_rms=HIGH))
    u = u_file(tmp_path / 'u.csv', [('A-F1', 'PID', 'e_p_rms', uh, P)])
    assert C.main(['--out', str(tmp_path / 'o'), '--date', '2026-11-29', '--u-c8', u, s, r]) == 0
    assert 'direction stated on 1' in capsys.readouterr().out
    with open(tmp_path / 'o' / 'compare_2026-11-29.csv', newline='') as f:
        got = list(csv.DictReader(f))
    assert list(got[0]) == OLD + NEW and len(got) == 1
    assert [got[0][k] for k in NEW] == ['0.07647543945229134', P, '', 'duong', '']
    assert got[0]['delta'] == '0.099' and got[0]['label'] == ''
    assert C.main(['--out', str(tmp_path / 'o2'), '--date', '2026-11-29', s, r]) == 0
    assert 'no --u-c8' in capsys.readouterr().out
    with open(tmp_path / 'o2' / 'compare_2026-11-29.csv', newline='') as f:
        got2 = list(csv.DictReader(f))
    assert [got2[0][k] for k in NEW] == ['', '', '', 'khong_ket_luan', 'khong_co_U']
    assert [got2[0][k] for k in OLD] == [got[0][k] for k in OLD]
    bad = u_file(tmp_path / 'bad.csv', [('A-L1', 'PID', 'e_p_rms', 0.01, P)])
    assert C.main(['--out', str(tmp_path / 'o3'), '--date', '2026-11-29', '--u-c8', bad, s, r]) == 2
    assert not (tmp_path / 'o3').exists()
    assert C.main(['--out', str(tmp_path / 'o4'), '--u-c8', str(tmp_path / 'khong_co.csv'), s, r]) == 2
