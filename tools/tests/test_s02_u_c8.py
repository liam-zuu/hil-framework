"""tools/s02_u_c8.py (request 2026-11-29_Yeu_cau_code_S02_chuoi_sau_buoi_v1, step "U cua o"; spec S02 v1.20, v1.21 P2-7
G-2): the two numbers are read from the gate file, only A-F1 and A-F2 get a U, the conservative choices, the checks
of the S02 schedule against what the level covers, the output files.

Numbers: GATE_THAT holds the fields the tool reads, copied from CLAUDE_THESIS 05_DATA/results/C8_gate/
2026-11-26_21f05e2/gate_c8.json (SHA-256 030538133873b993108d72daf56ddea289d16c49bf943b4b37eb6744d383e7b2, lines
1657-1795); the expected 0.076475 / 0.080443 m, 3.6352 / 3.6535 deg and u_max 0.2922 / 0.7304 m/s are those of the
request and of 06_SPECS/2026-11-29_De_xuat_S02_v1.20_lam_ro_U_ho_R_v1.md section 6. Every other number (gate()) is
made up."""
import copy
import csv
import hashlib
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import s02_u_c8 as U  # noqa: E402

GATE_THAT = {'dieu_2b': {'per_level': {
    'O1-F02': {'a_m': 0.1445,
               'u_p': {'hang_m': 0.025581783760662363, 'he_so_r': 0.005865512961256427,
                       'u_phi_rad': 0.03343146561499994,
                       'hang_theo_u': [{'u_lo': 0.0, 'u_hi': 0.35825085677686236, 'gia_tri': 0.011592507269522464}]},
               'u_psi': {'hang_rad': 0.052441191840773435,
                         'hang_theo_u': [{'u_lo': 0.0, 'u_hi': 0.35825085677686236, 'gia_tri': 0.011005157551480238}]},
               'uhat': {'g2': {'uhat': 0.07647543945229134, 'uhat_duoi': 0.07646971274866753}}},
    'O1-F05': {'a_m': 0.1445,
               'u_p': {'hang_m': 0.025581783760662363, 'he_so_r': 0.005865512961256427,
                       'u_phi_rad': 0.03343146561499994,
                       'hang_theo_u': [{'u_lo': 0.0, 'u_hi': 0.35825085677686236, 'gia_tri': 0.011593242617543622},
                                       {'u_lo': 0.35825085677686236, 'u_hi': 0.8956271419421558,
                                        'gia_tri': 0.015551880728233818}]},
               'u_psi': {'hang_rad': 0.052441191840773435,
                         'hang_theo_u': [{'u_lo': 0.0, 'u_hi': 0.35825085677686236, 'gia_tri': 0.011324012646021231},
                                         {'u_lo': 0.35825085677686236, 'u_hi': 0.8956271419421558,
                                          'gia_tri': 0.011324012646021231}]},
               'uhat': {'g2': {'uhat': 0.08044340296643811, 'uhat_duoi': 0.08042908620737889}}}}}}


def gate(uhat=(0.09, 0.095), duoi=(0.08, 0.085)):
    """A made-up gate: two bands per table (the upper one is never met by A-F1, u_max 0.29 m/s), the upper band of
    u_psi the larger one."""
    def level(uh, lo):
        return {'a_m': 0.1445,
                'u_p': {'hang_m': 0.02, 'he_so_r': 0.005, 'u_phi_rad': 0.03,
                        'hang_theo_u': [{'u_lo': 0.0, 'u_hi': 0.4, 'gia_tri': 0.010},
                                        {'u_lo': 0.4, 'u_hi': 0.9, 'gia_tri': 0.012}]},
                'u_psi': {'hang_rad': 0.05,
                          'hang_theo_u': [{'u_lo': 0.0, 'u_hi': 0.4, 'gia_tri': 0.011},
                                          {'u_lo': 0.4, 'u_hi': 0.9, 'gia_tri': 0.013}]},
                'uhat': {'g2': {'uhat': uh, 'uhat_duoi': lo}, 'g3': {'uhat': 0.2}, 'g5': {'uhat': 9.0}}}
    return {'format': 'gate_c8_v2',
            'dieu_2b': {'per_level': {'O1-F02': level(uhat[0], duoi[0]), 'O1-F05': level(uhat[1], duoi[1])}}}


def _sha(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def _files(tmp_path, g, cells=(('real', 'PID', 'A-F1'), ('real', 'LADRC', 'A-F1'), ('real', 'PID', 'A-L2'))):
    gp, op = tmp_path / 'gate_c8.json', tmp_path / 'metrics.csv'
    gp.write_text(json.dumps(g), encoding='utf-8')
    with open(op, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['run_id', 'platform', 'controller', 'test_id'])
        w.writerows([f'r{i}', *c] for i, c in enumerate(cells))
    return str(gp), str(op)


def test_numbers_of_the_real_gate_file():
    f1, f2 = U.u_muc(GATE_THAT, 'A-F1'), U.u_muc(GATE_THAT, 'A-F2')
    assert f1['muc'] == 'O1-F02' and f2['muc'] == 'O1-F05'
    assert f1['U_p'] == 0.07647543945229134 and f2['U_p'] == 0.08044340296643811
    assert (round(f1['U_p'], 6), round(f2['U_p'], 6)) == (0.076475, 0.080443)
    assert f1['U_psi'] == 0.052441191840773435 + 0.011005157551480238
    assert f2['U_psi'] == 0.052441191840773435 + 0.011324012646021231
    assert (round(math.degrees(f1['U_psi']), 4), round(math.degrees(f2['U_psi']), 4)) == (3.6352, 3.6535)
    assert (round(f1['u_max'], 4), round(f2['u_max'], 4)) == (0.2922, 0.7304)
    assert f1['u_hi'] == 0.35825085677686236 and f2['u_hi'] == 0.8956271419421558
    # the S02 schedule runs the plateau of the C8 schedule: its G2 form reaches the lower bound of the gate's grid
    assert f1['can_g2'] == pytest.approx(0.07646971274866753, rel=1e-9) and f1['can_g2'] <= f1['U_p']
    assert f2['can_g2'] == pytest.approx(0.08042908620737889, rel=1e-9) and f2['can_g2'] <= f2['U_p']


def test_the_two_numbers_come_from_the_file_with_the_conservative_choices():
    m = U.u_muc(gate(uhat=(0.0912345678901234, 0.095)), 'A-F1')
    assert m['U_p'] == 0.0912345678901234                         # uhat, not uhat_duoi (0.08), not g3
    assert m['khoa_p'] == 'dieu_2b.per_level.O1-F02.uhat.g2.uhat'
    assert m['U_psi'] == 0.05 + 0.013                             # the largest of ALL bands (A-F1 only meets 0.011)
    assert 'dieu_2b.per_level.O1-F02.u_psi.hang_rad' in m['khoa_psi'] and 'hang_theo_u' in m['khoa_psi']
    assert U.u_muc(gate(uhat=(0.09, 0.0987654321)), 'A-F2')['U_p'] == 0.0987654321
    g = gate()
    g['dieu_2b']['per_level']['O1-F02']['u_psi']['hang_theo_u'] = []            # no speed term: hang_rad alone
    g['dieu_2b']['per_level']['O1-F02']['u_p']['hang_theo_u'] = []
    assert U.u_muc(g, 'A-F1')['U_psi'] == 0.05 and U.u_muc(g, 'A-F1')['u_hi'] is None


@pytest.mark.parametrize('path, why', [
    (('uhat', 'g2', 'uhat'), 'uhat.g2.uhat'),
    (('u_psi', 'hang_rad'), 'u_psi.hang_rad'),
    (('u_p', 'hang_m'), 'u_p.hang_m'),
])
def test_a_null_number_gives_no_u(path, why):
    g = gate()
    d = g['dieu_2b']['per_level']['O1-F02']
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = None
    with pytest.raises(ValueError, match=why):
        U.u_muc(g, 'A-F1')


def test_a_u_that_is_not_positive_gives_no_u():
    with pytest.raises(ValueError, match='must be positive'):
        U.u_muc(gate(uhat=(0.0, 0.095)), 'A-F1')
    g = gate()
    g['dieu_2b']['per_level']['O1-F02']['u_psi'] = {'hang_rad': 0.0, 'hang_theo_u': []}
    with pytest.raises(ValueError, match='must be positive'):
        U.u_muc(g, 'A-F1')


def test_a_null_band_gives_no_u_even_when_the_schedule_does_not_meet_it():
    for table in ('u_psi', 'u_p'):
        g = gate()
        g['dieu_2b']['per_level']['O1-F02'][table]['hang_theo_u'][1]['gia_tri'] = None      # band 0.4 .. 0.9 m/s
        with pytest.raises(ValueError, match=rf'{table}\.hang_theo_u\[1\]\.gia_tri'):
            U.u_muc(g, 'A-F1')


def test_missing_level_and_wrong_level_refused(monkeypatch):
    g = gate()
    del g['dieu_2b']['per_level']['O1-F02']
    with pytest.raises(ValueError, match='dieu_2b.per_level.O1-F02'):
        U.u_muc(g, 'A-F1')
    monkeypatch.setitem(U.MUC_O1, 'A-F1', 'O1-F05')              # 0.2 m/s against the 0.5 m/s level
    with pytest.raises(ValueError, match='is not the figure 8 of O1-F05'):
        U.u_muc(gate(), 'A-F1')
    monkeypatch.setitem(U.MUC_O1, 'A-L1', 'O1-F02')              # a line at 0.2 m/s is not a figure 8
    with pytest.raises(ValueError, match='is not the figure 8 of O1-F02'):
        U.u_muc(gate(), 'A-L1')


@pytest.mark.parametrize('table', ['u_p', 'u_psi'])
def test_schedule_above_the_top_of_a_table_refused(table):
    g = gate()
    g['dieu_2b']['per_level']['O1-F02'][table]['hang_theo_u'] = [{'u_lo': 0.0, 'u_hi': 0.25, 'gia_tri': 0.010}]
    with pytest.raises(ValueError, match='above the top 0.2500 m/s'):          # u_max of A-F1 is 0.2922 m/s
        U.u_muc(g, 'A-F1')


def test_g2_form_over_the_s02_schedule_above_uhat_refused():
    # hang_m 0.02 + band 0.010 + (0.005 + 2 sin 0.015) x r, r up to 1 m: about 0.065 m
    assert U.u_muc(gate(uhat=(0.0651, 0.095)), 'A-F1')['can_g2'] == pytest.approx(0.065, abs=2e-4)
    with pytest.raises(ValueError, match='above uhat'):
        U.u_muc(gate(uhat=(0.0649, 0.095)), 'A-F1')


def test_only_af1_af2_get_a_u_one_line_per_cell_and_metric():
    cells = [('A-C2', 'PID'), ('A-F1', 'LADRC'), ('A-F1', 'PID'), ('A-F2', 'PID'), ('A-L1', 'PID'), ('A-S1', 'PID')]
    lines, per = U.bang_u(gate(), 'G', 'S', cells)
    assert sorted(per) == ['A-F1', 'A-F2'] and len(lines) == len(cells) * 8
    by = {(x['test_id'], x['controller'], x['metric']): x for x in lines}
    for t in ('A-C2', 'A-L1', 'A-S1'):
        for m in U.METRIC_P + U.METRIC_PSI:
            x = by[(t, 'PID', m)]
            assert (x['U'], x['nguon_U'], x['muc_o1'], x['khoa_json']) == ('', 'ngoai_mien_C8', '', '')
            assert 'no U' in x['gioi_han'] and x['gate_sha256'] == 'S'
    for m in ('e_p_rms', 'e_p_max', 'e_est_p_rms', 'e_est_p_max'):
        x = by[('A-F1', 'PID', m)]
        assert (x['U'], x['don_vi'], x['nguon_U'], x['muc_o1']) == (repr(0.09), 'm', 'gate_c8_uhat_g2', 'O1-F02')
        assert x['khoa_json'] == 'dieu_2b.per_level.O1-F02.uhat.g2.uhat'
        assert by[('A-F1', 'LADRC', m)]['U'] == x['U'] and by[('A-F2', 'PID', m)]['U'] == repr(0.095)
    for m in ('e_psi_rms', 'e_psi_max', 'e_est_psi_rms', 'e_est_psi_max'):
        x = by[('A-F1', 'PID', m)]
        assert (x['U'], x['don_vi'], x['nguon_U']) == (repr(0.05 + 0.013), 'rad', 'gate_c8_u_psi')
        assert by[('A-F2', 'PID', m)]['muc_o1'] == 'O1-F05'
    x = by[('A-F1', 'PID', 'e_p_rms')]
    assert 'ramp' in x['gioi_han'] and float(x['u_max_lich_m_s']) < float(x['u_hi_bang_m_s']) == 0.9
    assert float(x['can_g2_lich_s02_m']) <= 0.09


def test_cells_are_the_floor_runs_of_the_car(tmp_path):
    _, op = _files(tmp_path, gate(), cells=(('real', 'PID', 'A-F1'), ('REAL ', 'PID', 'A-F1'), ('hil', 'LADRC', 'A-F2'),
                                            ('real', 'LADRC', 'A-K1'), ('real', 'LADRC', 'A-C1'), ('sim', 'PID', 'A-L1')))
    assert U.doc_o(op) == [('A-C1', 'LADRC'), ('A-F1', 'PID')]
    (tmp_path / 'hil.csv').write_text('platform,controller,test_id\nhil,PID,A-F1\nreal,PID,A-K2\n', encoding='utf-8')
    with pytest.raises(ValueError, match='no floor run of the car'):
        U.doc_o(str(tmp_path / 'hil.csv'))
    (tmp_path / 'cot.csv').write_text('platform,test_id\nreal,A-F1\n', encoding='utf-8')
    with pytest.raises(ValueError, match="no column \\['controller'\\]"):
        U.doc_o(str(tmp_path / 'cot.csv'))
    (tmp_path / 'la.csv').write_text('platform,controller,test_id\nreal,PID,A-X9\n', encoding='utf-8')
    with pytest.raises(ValueError, match='not a group A test'):
        U.doc_o(str(tmp_path / 'la.csv'))


def test_cli_writes_the_table_and_the_meta_block_and_never_overwrites(tmp_path, capsys):
    uh = 0.07647543945229134                                     # 17 digits: a cut to 6 digits would lower it
    gp, op = _files(tmp_path, gate(uhat=(uh, 0.095)))
    out = tmp_path / 'ra' / 'u_c8_o.csv'
    assert U.main(['--gate', gp, '--o', op, '--out', str(out)]) == 0
    assert capsys.readouterr().out.strip().splitlines()[-1] == '#ket_qua,ma=0'
    with open(out, newline='') as f:
        rows = list(csv.DictReader(f))
    assert list(rows[0]) == U.COLUMNS and len(rows) == 3 * 8
    x = next(r for r in rows if (r['test_id'], r['controller'], r['metric']) == ('A-F1', 'LADRC', 'e_est_p_max'))
    assert x['U'] == repr(uh) and float(x['U']) == uh
    assert x['gate_sha256'] == _sha(gp) and x['gate_file'] == os.path.abspath(gp).replace('\\', '/')
    assert all(r['nguon_U'] == 'ngoai_mien_C8' and r['U'] == '' for r in rows if r['test_id'] == 'A-L2')
    meta = (tmp_path / 'ra' / 'u_c8_o_meta.yaml').read_text(encoding='utf-8')
    for s in (f'gate_sha256: {_sha(gp)}', f'sha256: {_sha(out)}', 'file: u_c8_o.csv', f'U_p_m: {uh!r}',
              'U_p_khoa_json: "dieu_2b.per_level.O1-F02.uhat.g2.uhat"', 'muc_o1: O1-F02', 'ngoai_mien_C8: [A-L2]',
              os.path.abspath(gp).replace('\\', '/')):
        assert s in meta
    before = _sha(out)
    assert U.main(['--gate', gp, '--o', op, '--out', str(out)]) == 2
    assert _sha(out) == before and capsys.readouterr().out.strip().splitlines()[-1] == '#ket_qua,ma=2'


def test_cli_error_writes_nothing(tmp_path, capsys):
    g = gate()
    g['dieu_2b']['per_level']['O1-F02']['uhat']['g2']['uhat'] = None
    gp, op = _files(tmp_path, g)
    out = tmp_path / 'u.csv'
    assert U.main(['--gate', gp, '--o', op, '--out', str(out)]) == 2
    assert not out.exists() and not (tmp_path / 'u_meta.yaml').exists()
    assert capsys.readouterr().out.strip().splitlines()[-1] == '#ket_qua,ma=2'
    assert U.main(['--gate', str(tmp_path / 'khong_co.json'), '--o', op, '--out', str(out)]) == 2
    gp2, op2 = _files(tmp_path, copy.deepcopy(gate()), cells=(('hil', 'PID', 'A-F1'),))
    assert U.main(['--gate', gp2, '--o', op2, '--out', str(out)]) == 2 and not out.exists()
