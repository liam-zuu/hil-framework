"""O1 v11.33 on the tools side (CODE_GATE 17/11/2026, design CLAUDE_THESIS 03_CODE/docs/2026-11-17_Thiet_ke_CODE_GATE_v1.md
sections 2, 4, 6; Liam 17/11 at CODE_GATE "Duyệt, gửi CODE luôn (Recommended)", K1/K2 "Không áp, cả năm quyết
(Recommended)"): the C8 gate file (tools/gate_c8.py), the required set per run, rq3_log end / summary against the gate
file (OG2-7), hil_o1_score --gate-file. Every number is invented (FAKE)."""
import base64
import json
import math
import os
from pathlib import Path
import shutil
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import gate_c8 as GC          # noqa: E402
import c8b_luoi               # noqa: E402
from test_rq3_log import end_with_trial, gain_file
import rq3_log as rl          # noqa: E402
import hil_o1_score as H      # noqa: E402
import o1_gate                # noqa: E402

LEVELS = ('O1-F02', 'O1-F05', 'O1-F08')


def _good():
    return GC.fake_gate(LEVELS, u_p_m=0.002, u_psi_deg=2.0, u_t_s=0.014)     # G5 report only at F08 (4.10 > 3.75 deg)


def _write(tmp_path, d, name='gate_c8.json'):
    p = str(tmp_path / name)
    with open(p, 'w', encoding='utf-8') as f:
        json.dump(d, f)
    return p


# 6.4 (the gate file itself): tools/tests/test_gate_c8.py


# ── 6.5: rq3_log against the gate file ──

@pytest.fixture(autouse=True)
def fake_recount(monkeypatch):
    """M2 direction (i) (Liam 29/11): a kiem_gio_c8b run counts on its time file recomputed from a real capture
    (rq3_log._recount; the real recount is tested in test_x3_m2r). The FAKE captures of this module cannot be
    recomputed, so the rule tests here take the count the FAKE time file states: a lost D1 slip without operation."""
    def recount(clock, capture, rd, inputs, row):
        k1 = clock.get('kiem_gio_d1') if isinstance(clock.get('kiem_gio_d1'), dict) else {}
        ops = sorted((k1.get('truoc_boot') or {}).get('thao_tac') or [])
        dem = (clock.get('ok') is False and clock.get('ket_luan') == 'hong_he_do' and k1.get('trang_thai') == 'truot'
               and clock.get('dem_truot_kiem_gio') is True and not ops)
        return dict(dem=dem, trang_thai=k1.get('trang_thai'), thao_tac=ops, out=clock)
    monkeypatch.setattr(rl, '_recount', recount)


@pytest.fixture
def ds(tmp_path):
    d = str(tmp_path / 'ds')
    os.makedirs(d)
    rl.migrate(d)
    p = str(tmp_path / 'gate_c8.json')
    GC.write_gate(p, _good())
    return d, rl.read_gate_file(p, allow_fake=True), tmp_path


def _hil_b(d, task='O1-F08'):
    rl.begin(d, 'S', 'B-PID', 'HIL', 'PID', task, str(rl.FIG8[task]), 'hil_check', gain_set='B-PID/GA1')
    rl.step(d, 'run')


def _gate(gf=None, level='O1-F08', platform='HIL', stage='hil_check', campaign='B-PID', th=9.0, **kw):
    return rl.fake_gate(gate_file=gf, level=level, platform=platform, stage=stage, campaign=campaign, e_theta_deg=th,
                        **kw)


def test_end_hil_b_with_g5_so_do(ds):
    # CODE 23/11 (Liam "duyệt bảng luật mới"): G5 of the mask decides by q: 9 deg blocks (report only before: dat)
    d, gf, tmp = ds
    _hil_b(d)
    g = _gate(gf)
    assert g['g5']['state'] == 'khong_dat' and g['outcome_decide'] == 'khong_dat' and g['g5']['nhanh'] == 'so_do'
    row = end_with_trial(d, 'khong_dat', completed=1, results_dir=str(tmp), gate=g, gate_sha256='x', gate_file=gf)
    assert row['gate_version'] == 'gate_v3.4' and row['gate_so_do'] == 'g5'
    assert row['gate_file_sha256'] == gf.sha256 and row['gate_decide'] == 'g1,g2,g3,g4,g5'
    # 7.4 deg: hi above 7.5 (three branches chua_ket_luan), q below it: dat by q
    _hil_b(d)
    g = _gate(gf, th=7.4)
    assert g['g5']['state_ba_nhanh'] == 'chua_ket_luan' and g['g5']['state'] == 'dat' and g['outcome_decide'] == 'dat'
    end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=g, gate_sha256='y', gate_file=gf)
    rl.summary(d, gate_file=gf)                                               # the rows pass the summary checks


def test_end_refuses_dat_with_a_so_do_condition_above_the_threshold(ds):
    d, gf, tmp = ds
    _hil_b(d)
    with pytest.raises(rl.LogError, match='gate outcome khong_dat'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=_gate(gf), gate_file=gf)


def test_end_masked_gate_needs_the_gate_file(ds):
    d, gf, tmp = ds
    _hil_b(d)
    with pytest.raises(rl.LogError, match='not given here'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=_gate(gf))


def test_end_refuses_another_gate_file(ds):
    d, gf, tmp = ds
    p2 = str(tmp / 'other.json')
    GC.write_gate(p2, GC.fake_gate(LEVELS, u_psi_deg=1.0, u_t_s=0.014))
    _hil_b(d)
    with pytest.raises(rl.LogError, match='scored with the gate file'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=_gate(gf), gate_file=rl.read_gate_file(p2, allow_fake=True))


def test_end_refuses_a_self_declared_exemption(ds):
    # OG2-7: the run says G5 is so_do at F05, the gate file says it takes the three branches there
    d, gf, tmp = ds
    _hil_b(d, 'O1-F05')
    n = 20
    frames = {'e_perp': [0.02] * n, 'e_trk': [0.03] * n, 'e_bao': [0.04] * n, 'e_theta_cmd_deg': [7.4] * n}
    g = rl._plain(GC.apply_so_do(rl._plain(o1_gate.gate(frames, 'true', v_cmd_max=0.729, wz_cmd_max=1.634,
                                                        u_t=0.0015)), ['g5'], 'O1-F05', gf.sha256))
    with pytest.raises(rl.LogError, match='gate file gives'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=g, gate_file=gf)


def test_end_refuses_an_exemption_without_any_gate_file(ds):
    d, gf, tmp = ds
    _hil_b(d)
    g = _gate(gf)
    g['gate_file_sha256'] = None
    with pytest.raises(rl.LogError, match='source of so_do'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=g)


def test_end_final_hil_cannot_carry_the_mask(ds):
    d, gf, tmp = ds
    rl.freeze(d, 'A-PID', 'het_ung_vien', 'A-PID/G00', gain_file(d), at='2026-11-19T08:00:00')
    rl.begin(d, 'S', 'RQ2', 'HIL', 'PID', 'O1-F08', '0.8', 'final_hil', gain_set='A-PID/G00')
    rl.step(d, 'run')
    g = _gate(gf)                                                             # masked as for a B candidate check
    with pytest.raises(rl.LogError, match='gate file gives'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=g, gate_file=gf,
               queries=rl.fake_queries())


def test_end_unmapped_hil_b_still_a_lost_run(ds):
    d, gf, tmp = ds
    _hil_b(d)
    g = _gate(gf, mapped=False)
    assert g['decide'] == ['g1', 'g2'] and g['complete'] is False
    with pytest.raises(rl.LogError, match='lost run'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=g, gate_file=gf)
    row = rl.end(d, 'hong_he_do', completed=1, fail_cause=rl.MAP_REFUSED, results_dir=str(tmp), gate=g,
                 gate_file=gf)
    assert row['gate_decide'] == 'g1,g2'


def test_summary_refuses_a_floor_campaign_run_scored_without_the_gate_file(ds):
    d, gf, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    end_with_trial(d, 'khong_dat', completed=1, e_perp_max=0.2, results_dir=str(tmp),
           gate=rl.floor_gate(rl.fake_gate(e_trk=0.5)), queries=rl.fake_queries())       # v3.2, no gate file
    rl.summary(d)                                                             # without the gate file: as before
    with pytest.raises(rl.LogError, match='scored without the C8 gate file'):
        rl.summary(d, gate_file=gf)


def test_summary_refuses_a_row_whose_so_do_was_edited(ds):
    d, gf, tmp = ds
    _hil_b(d)
    end_with_trial(d, 'khong_dat', completed=1, results_dir=str(tmp), gate=_gate(gf), gate_file=gf)
    p = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(p)
    rows[-1]['gate_so_do'] = 'g3,g5'
    # L197 report columns (REPORT_U_COLS): the edit makes g3 so_do without its q cells, so its cach_nguong cell is
    # emptied too (as on a row before L197), else gate_from_row refuses that cell before the so_do check tested here
    rows[-1]['g3_dat_khi_xet_U'] = rows[-1]['g3_cach_nguong'] = ''
    rl._write_all(p, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='gate file gives'):
        rl.summary(d, gate_file=gf)


def test_floor_run_masked_at_f08(ds):
    d, gf, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F08', '0.8', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    g = rl.floor_gate(_gate(gf, platform='HW', stage='screen', campaign='A-PID', th=7.4))
    assert g['outcome_decide'] == 'dat' and g['g5']['state'] == 'dat' and g['g5']['state_ba_nhanh'] == 'chua_ket_luan'
    row = end_with_trial(d, 'dat', completed=1, e_perp_max=0.02, results_dir=str(tmp), gate=g, gate_file=gf,
                 queries=rl.fake_queries())
    assert row['gate_so_do'] == 'g2,g3,g4,g5'    # L197 (Liam 04/12, O1 v11.48 2b): floor figure 8 G2-G5 by q; was 'g5'
    rl.summary(d, gate_file=gf)


# ── 6.6: hil_o1_score --gate-file ──

def _f08_log(tmp_path, monkeypatch):
    sys.path.insert(0, HERE)
    import test_hil_o1_score as TH
    p = str(tmp_path / 'run.npz')
    TH.write_frame_log(p, 'O1-F08')
    monkeypatch.setattr(H.hil_edge_map, 'read_esp_log', lambda path: {})
    monkeypatch.setattr(H.hil_edge_map, 'load_frames', lambda path: {})
    monkeypatch.setattr(H.hil_edge_map, 'map_edge',
                        lambda *a, **k: dict(ok=True, edge_step=400.0, u_t_s=0.008, offset_ms=0.0, reason=''))
    return p


def test_gc6_14_hil_scorer_refuses_fake_marks(tmp_path, monkeypatch):
    """GC6-14 (round 4): hil_o1_score reads the gate as rq3_log does: a FAKE gate only with the flag, FAKE marks never."""
    p = _f08_log(tmp_path, monkeypatch)
    g = _good()
    gp = _write(tmp_path, g)
    with pytest.raises(ValueError, match='FAKE'):
        H.score(p, 'O1-F08', esp_log='esp.csv', gate_file=gp, stage='hil_check', campaign='B-PID')
    g['c8_dir'] = 'C8'
    gp2 = str(tmp_path / 'g2.json')
    with open(gp2, 'w', encoding='utf-8') as f:
        json.dump(g, f)
    with pytest.raises(ValueError, match='FAKE'):
        H.score(p, 'O1-F08', esp_log='esp.csv', gate_file=gp2, gate_file_fake=True, stage='hil_check', campaign='B-PID')


def test_hil_score_with_and_without_the_gate_file(tmp_path, monkeypatch):
    p = _f08_log(tmp_path, monkeypatch)
    gp = _write(tmp_path, _good())
    plain = H.score(p, 'O1-F08', esp_log='esp.csv')['gate_v3']
    b = H.score(p, 'O1-F08', esp_log='esp.csv', gate_file=gp, gate_file_fake=True, stage='hil_check', campaign='B-PID')['gate_v3']
    fin = H.score(p, 'O1-F08', esp_log='esp.csv', gate_file=gp, gate_file_fake=True, stage='final_hil', campaign='RQ2')['gate_v3']
    assert plain['version'] == 'gate_v3.3' and b['version'] == fin['version'] == 'gate_v3.4'   # per-frame U
    assert plain['u_mode'] == b['u_mode'] == 'khung' and plain['gate_file_sha256'] is None
    assert plain['report_only'] == []
    assert b['so_do'] == ['g5'] and b['decide'] == list(o1_gate.CONDS) and b['complete'] is True
    assert b['gate_file_sha256'] == GC.sha256_file(gp) and b['level'] == 'O1-F08' and b['g5']['nhanh'] == 'so_do'
    assert fin['so_do'] == [] and fin['decide'] == list(o1_gate.CONDS) and 'nhanh' not in fin['g5']
    for c in o1_gate.MEASURED:                                                # every condition still computed, same
        for k in ('q', 'lo', 'hi', 'n_undef', 'state'):
            kb = 'state_ba_nhanh' if (k == 'state' and c == 'g5') else k
            assert plain[c][k] == b[c][kb] == fin[c][k] or all(
                isinstance(x, float) and math.isnan(x) for x in (plain[c][k], b[c][kb], fin[c][k]))
    assert b['g5']['state'] == GC.so_do_state(b['g5']['chung']['q'], b['g5']['q'], b['g5']['n_undef'], 7.5)
    # the per-frame U is not above the constant one, and below it somewhere (frames near t = 0)
    v, wz = o1_gate.fig8_cmd_max(H.Schedule(H.FIG8['O1-F08']))
    assert plain['g3']['u'] <= v * 0.008 * (1 + 1e-9) and plain['g5']['u'] <= math.degrees(wz * 0.008) * (1 + 1e-9)


def test_hil_score_gate_accepted_by_rq3_log(tmp_path, monkeypatch):
    p = _f08_log(tmp_path, monkeypatch)
    gp = _write(tmp_path, _good())
    g = rl._plain(H._json_safe(H.score(p, 'O1-F08', esp_log='esp.csv', gate_file=gp, gate_file_fake=True, stage='hil_check',
                                       campaign='B-PID')['gate_v3']))
    req = rl.read_gate_file(gp, allow_fake=True).run_so_do('O1-F08', 'HIL', 'hil_check', 'B-PID')
    ev = rl.validate_gate(g, 'HIL', req)
    assert ev['complete'] is True


def test_hil_score_cli_stage_without_gate_file(tmp_path):
    out = H.main(['--frame-log', str(tmp_path / 'x.npz'), '--task', 'O1-F08', '--stage', 'hil_check'])
    assert out == 2


# ── design v2: the C8b time grid block 'luoi' (Liam 17/11 at CODE_GATE "Duyệt, code luôn (Recommended)"; the exception
# before t1 "Khi mọi nút đều có (Recommended)") ──

def _grid_gate(gf, g1_nut, hong=None, cat=None, nut_tam=None, base=None):
    """A FAKE floor gate on a grid of len(g1_nut) nodes; the G1 fields of the gate are those of node nut_tam."""
    g = base if base is not None else rl.floor_gate(_gate(gf, level='O1-F05', platform='HW', stage='screen', campaign='A-PID', th=3.0))
    n = len(g1_nut)
    k = n // 2 if nut_tam is None else nut_tam
    g['luoi'] = dict(format='luoi_v1', gio_sha256='cd' * 32, n_nut=n, d_dau_s=0.010,
                     d_cuoi_s=0.010 + 0.001 * (n - 1), buoc_max_s=0.001 if n > 1 else 0.0, nut_tam=k,
                     g1_nut=list(g1_nut), hong_nut=list(hong or [False] * n), cat_nut=list(cat or [False] * n),
                     g1_state=rl.luoi_g1(g1_nut))
    # L197 (Liam 04/12, O1 v11.48 2b): the floor F05 run now has so_do g2-g5 (was none at F05 in the FAKE gate file);
    # on a C8b grid the q of a so_do condition is the one of the scored node nearest the middle (c8b_luoi.nut_giua;
    # none scored: nut, q null and chua_ket_luan, as c8b_luoi.combine)
    m = c8b_luoi.nut_giua(None, [not h for h in g['luoi']['hong_nut']])
    for c in g.get('so_do') or ():
        if m is None:
            g[c]['q_so_do'] = dict(nut=None, q=None, q_chung=None)
            g[c]['state'] = 'chua_ket_luan'
        else:
            g[c]['q_so_do']['nut'] = m
    st = g['luoi']['g1_state']
    g['g1'].update(state=st, q={'dat': 'true', 'khong_dat': 'false'}.get(st, 'inconclusive'))
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], g.get('required')))
    return g


def _floor_run(d, task='O1-F05'):
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', task, str(rl.FIG8[task]), 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')


@pytest.mark.parametrize('nodes, want', [(['dat'], 'dat'), (['chua_ket_luan'], 'chua_ket_luan'),
                                         (['dat'] * 3, 'dat'), (['khong_dat'] * 3, 'khong_dat'),
                                         (['dat', 'dat', 'khong_dat'], 'chua_ket_luan'),
                                         (['khong_dat', 'chua_ket_luan', 'khong_dat'], 'chua_ket_luan')])
def test_luoi_g1_rule(nodes, want):
    assert rl.luoi_g1(nodes) == want


def test_grid_run_g1_from_the_nodes_end_and_summary(ds):
    d, gf, tmp = ds
    _floor_run(d)
    g = _grid_gate(gf, ['dat', 'dat', 'khong_dat'])                         # centre node dat, one node not
    assert g['g1']['state'] == 'chua_ket_luan' and g['outcome_decide'] == 'chua_ket_luan'
    with pytest.raises(rl.LogError, match='gate outcome chua_ket_luan'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=g, gate_file=gf, queries=rl.fake_queries())
    row = end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=str(tmp), gate=g, gate_file=gf,
                 queries=rl.fake_queries())
    assert (row['luoi_g1_nut'], row['luoi_g1_state'], row['luoi_n_nut']) == ('ddk', 'chua_ket_luan', '3')
    rl.summary(d, gate_file=gf)                                               # the row read back and recomputed


def test_grid_g1_state_must_be_the_grid_one(ds):
    d, gf, tmp = ds
    _floor_run(d)
    g = _grid_gate(gf, ['dat', 'dat', 'khong_dat'])
    g['g1'].update(state='dat', q='true')
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], g.get('required')))
    with pytest.raises(rl.LogError, match='grid gives'):
        end_with_trial(d, 'dat', completed=1, results_dir=str(tmp), gate=g, gate_file=gf, queries=rl.fake_queries())


def test_grid_centre_fields_must_match_their_node(ds):
    d, gf, tmp = ds
    _floor_run(d)
    g = _grid_gate(gf, ['dat', 'khong_dat', 'dat'])                         # centre khong_dat, its fields say dat
    with pytest.raises(rl.LogError, match='grid node nut_tam'):
        end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=str(tmp), gate=g, gate_file=gf,
               queries=rl.fake_queries())


def test_grid_every_node_lost_is_a_lost_run(ds):
    d, gf, tmp = ds
    _floor_run(d)
    base = _undef(_t1_base(gf, t_done=(None, None)))                         # GT1-1: the centre lost by its t1
    g = _grid_gate(gf, ['chua_ket_luan'] * 3, hong=[True] * 3, base=base)
    with pytest.raises(rl.LogError, match='every grid node lost'):
        end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=str(tmp), gate=g, gate_file=gf, queries=rl.fake_queries())
    row = rl.end(d, 'hong_he_do', completed=1, fail_cause='mat_khung_FAKE', results_dir=str(tmp), gate=g,
                 gate_file=gf, queries=rl.fake_queries())
    assert row['luoi_hong_nut'] == '111'


def _cat_base(gf):
    g = rl.floor_gate(_gate(gf, level='O1-F05', platform='HW', stage='screen', campaign='A-PID', th=3.0, e_trk=0.5),
                      t_done=(None, None))
    g['g1'].update(t1=6.0, cat_t1=True, state='chua_ket_luan', q='inconclusive')
    return g


def test_grid_exception_before_t1_only_when_every_node_has_it(ds):
    d, gf, tmp = ds
    _floor_run(d)
    part = _grid_gate(gf, ['chua_ket_luan'] * 3, cat=[True, True, False], nut_tam=0, base=_cat_base(gf))
    assert part['outcome_decide'] == 'khong_dat'                              # G3 certainly above D
    with pytest.raises(rl.LogError, match='every node has it'):
        end_with_trial(d, 'khong_dat', completed=1, fail_cause=rl.VIOL_BEFORE, results_dir=str(tmp), gate=part,
               gate_file=gf, queries=rl.fake_queries())
    full = _grid_gate(gf, ['chua_ket_luan'] * 3, cat=[True] * 3, base=_cat_base(gf))
    row = end_with_trial(d, 'khong_dat', completed=1, fail_cause=rl.VIOL_BEFORE, results_dir=str(tmp), gate=full,
                 gate_file=gf, queries=rl.fake_queries())
    assert row['luoi_cat_nut'] == '111'
    rl.summary(d, gate_file=gf)


def test_grid_skips_the_one_domain_equality(ds):
    d, gf, tmp = ds
    g = rl.floor_gate(_gate(gf, level='O1-F05', platform='HW', stage='screen', campaign='A-PID', th=3.0))
    g['g3']['chung']['lo'] = g['g3']['lo'] - 0.001                            # grid numbers: common below union
    g['g3']['chung']['q'] = g['g3']['q'] - 0.001
    g['g3']['q_so_do']['q_chung'] = g['g3']['chung']['q']   # L197: g3 so_do, its common-domain q of the defined frames
    # L197 (Liam 04/12, O1 v11.48 2b): the floor F05 run has so_do g2-g5 from the gate file, given to validate_gate
    # (was none at F05 in the FAKE gate file, so the call had no so_do)
    with pytest.raises(rl.LogError, match='one frame domain'):
        rl.validate_gate(g, 'HW', _req(gf))
    rl.validate_gate(_grid_gate(gf, ['dat'] * 2, base=g), 'HW', _req(gf))


@pytest.mark.parametrize('edit, msg', [
    (lambda lb: lb.update(buoc_max_s=0.0015), 'buoc_max_s'),
    (lambda lb: lb.update(d_cuoi_s=lb['d_dau_s'] + 0.005), 'buoc_max_s'),     # 3 nodes cannot cover 5 ms at 1 ms
    (lambda lb: lb.update(n_nut=1, g1_nut=['dat'], hong_nut=[False], cat_nut=[False], nut_tam=0), 'd_dau_s'),
    (lambda lb: lb.update(nut_tam=3), 'nut_tam'),
    (lambda lb: lb.update(g1_nut=['dat', 'dat']), 'g1_nut'),
    (lambda lb: lb.update(hong_nut=[0, 0, 0]), 'hong_nut'),
    (lambda lb: lb.update(hong_nut=[True, False, False], cat_nut=[True, False, False]), 'both lost'),
    (lambda lb: lb.update(hong_nut=[True, False, False]), 'not chua_ket_luan'),   # a lost node with G1 dat
    (lambda lb: lb.update(cat_nut=[False, False, True]), 'not chua_ket_luan'),
    (lambda lb: lb.update(gio_sha256='x'), 'gio_sha256'),
    (lambda lb: lb.update(format='luoi_v0'), 'format'),
    (lambda lb: lb.update(extra=1), 'exactly'),
])
def test_grid_block_refusals(ds, edit, msg):
    d, gf, tmp = ds
    g = _grid_gate(gf, ['dat'] * 3)
    edit(g['luoi'])
    with pytest.raises(rl.LogError, match=msg):
        rl.validate_gate(g, 'HW', _req(gf))      # L197: the so_do g2-g5 of the floor F05 run (was no so_do)


def test_grid_only_on_the_floor(ds):
    d, gf, tmp = ds
    g = _grid_gate(gf, ['dat'] * 3)
    with pytest.raises(rl.LogError, match='floor gate|2 way'):          # refused either way
        rl.validate_gate(g, 'HIL', _req(gf))     # L197: the so_do g2-g5 of the floor F05 run (was no so_do)


# ── design v2 section 6: reruns after the C8b time check (O1 v11.37 D1, S05 v3.43 D2, D3; Liam 17/11 THESIS "Chỉ lượt
# trượt kiểm giờ", "Tổng", "Bắt buộc file", "Luật §4.6: 3 hỏng liên tiếp"; the code: Liam 17/11 at CODE_GATE) ──

def _gio(tmp, name, ok=False, fmt='c8b_gio_v1', task='O1-F05', inputs_in=None, **extra):
    """A FAKE C8b time file (c8b_gio_v1: task, sha256 {esp32, frames}) and the two FAKE inputs it names, written in
    `inputs_in` (default: next to it); its name goes into every file, so no two share a sha256 (GT1-8)."""
    folder = str(tmp if inputs_in is None else inputs_in)
    sha = {}
    for k in ('esp32', 'frames'):
        q = os.path.join(folder, f'{name}_{k}.csv')
        with open(q, 'w', encoding='utf-8', newline='\n') as f:
            f.write(f'FAKE,{k},{name}\n')
        sha[k] = rl.sha256_file(q)
    p = os.path.join(str(tmp), f'{name}.json')
    score = os.path.join(str(tmp), f'{name}_score.json')
    with open(score, 'w', encoding='utf-8') as f:
        json.dump(dict(esp32_sha256=sha['esp32'], thao_tac=[]), f)
    extra.setdefault('thao_tac_nguon', dict(file=os.path.basename(score), sha256=rl.sha256_file(score)))
    extra.setdefault('ket_luan', 'ok' if ok else 'hong_he_do')       # c8b_gio.py 659: the verdict of the file
    extra.setdefault('kiem_gio_d1', dict(trang_thai='dat' if ok else 'truot', L_le_U=ok, ghep_ok=True,
                                         trong_dai_c8=None, ly_do=[]))  # F11 (CODE_C8B design v6 7a)
    extra.setdefault('dem_truot_kiem_gio', not ok)                  # M2 (CODE_C8B design v7 7a)
    d = dict(format=fmt, ok=ok, nodes_s=[0.01, 0.011], FAKE=True, name=name, sha256=sha, **extra)
    if task is not None:
        d['task'] = task
    with open(p, 'w', encoding='utf-8') as f:
        json.dump(d, f)
    return p


def _lost_gio(d, tmp, name, task='O1-F05', stage='screen', gs='A-PID/G01', gains=''):
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', task, str(rl.FIG8[task]), stage, gain_set=gs, gains=gains)
    rl.step(d, 'run')
    return rl.end(d, 'hong_he_do', completed=1, fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, name, task=task),
                  results_dir=str(tmp), queries=rl.fake_queries())


def test_c8b_check_needs_its_file_ok_false(ds):
    d, gf, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, results_dir=str(tmp), queries=rl.fake_queries())
    with pytest.raises(rl.LogError, match='go together'):
        rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, **kw)
    with pytest.raises(rl.LogError, match='not a counted slip'):                 # M2: the count is that of the run recomputed
        rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, 'okt', ok=True), **kw)
    with pytest.raises(rl.LogError, match='ok false'):
        rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, 'fmt', fmt='x'), **kw)
    with pytest.raises(rl.LogError, match='go together'):
        rl.end(d, 'hong_he_do', fail_cause='mat_khung_FAKE', c8b_gio=_gio(tmp, 'g0'), **kw)
    p = _gio(tmp, 'g1')
    row = rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=p, **kw)
    assert row['c8b_gio_sha256'] == rl.sha256_file(p)


def test_c8b_check_counts_only_a_lost_verdict(ds):
    # CODE_GATE 19/11, bug of e66ecd1 (CODE's order of 19/11): c8b_gio.py writes ok false with ket_luan hong_he_do
    # (lost: run again, counted) or ket_luan chua_ket_luan (no finite clock bound: not lost, not counted,
    # c8b_gio.py 585, 659). A file of the second kind, or one without ket_luan, is refused as a kiem_gio_c8b run, and
    # nothing is logged: the open run stays open and the count of the level does not move.
    d, gf, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, results_dir=str(tmp), queries=rl.fake_queries())
    path = os.path.join(d, rl.TUNING)
    before = open(path, encoding='utf-8').read() if os.path.isfile(path) else ''
    for name, kl in (('chua', 'chua_ket_luan'), ('none', None), ('okv', 'ok')):
        g = _gio(tmp, name, ket_luan=kl)                                 # None: written as null
        with pytest.raises(rl.LogError, match='not a counted slip'):
            rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=g, **kw)
    after = open(path, encoding='utf-8').read() if os.path.isfile(path) else ''
    assert after == before
    assert not rl.c8b_refusals(rl.live_rows(rl.read_rows(path)))
    row = rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, 'lost'), **kw)
    assert rl.c8b_refusals(rl.live_rows(rl.read_rows(path)))[rl.map_key(row)] == 1


def test_f11_only_a_d1_slip_is_a_kiem_gio_c8b_run(ds):
    """F11 (KG-1; GATE accepted 19/11): a time file lost (ket_luan hong_he_do) by the pair count or a log hole while
    the D1 check passed or could not run (kiem_gio_d1 dat / khong_kiem) is not a kiem_gio_c8b run; a file without
    the kiem_gio_d1 block (before F11) is refused; a D1 slip with a cap_dem fault too still counts."""
    d, gf, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, results_dir=str(tmp), queries=rl.fake_queries())
    for name, st in (('d1dat', 'dat'), ('d1kk', 'khong_kiem')):
        g = _gio(tmp, name, kiem_gio_d1=dict(trang_thai=st), cap_dem=dict(truot=True))
        with pytest.raises(rl.LogError, match='not a counted slip'):
            rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=g, **kw)
    with pytest.raises(rl.LogError, match='not a counted slip'):
        rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, 'old', kiem_gio_d1=None), **kw)
    with pytest.raises(rl.LogError, match='not a counted slip'):                     # M2: a boot slip
        rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, 'boot', dem_truot_kiem_gio=False), **kw)
    with pytest.raises(rl.LogError, match='no dem_truot_kiem_gio'):
        rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, 'nodem', dem_truot_kiem_gio=None), **kw)
    row = rl.end(d, 'hong_he_do', fail_cause=rl.C8B_GIO_FAIL,
                 c8b_gio=_gio(tmp, 'both', cap_dem=dict(truot=True)), **kw)
    assert rl.c8b_refusals(rl.live_rows(rl.read_rows(os.path.join(d, rl.TUNING))))[rl.map_key(row)] == 1


def _boot_gio(tmp, name, times=range(1000000, 2000001, 50000), l_le_u=False, fit=True):
    from agv_logger import COLUMNS
    from c8b_gio import LOWER, kenh_theo_bai
    tb = dict(co_boot=True, du_cua_so=True, t_boot_log_s=3.0, trang_thai='truot', thao_tac=['boot'])
    lower, upper = (0.02 if l_le_u else 0.04), 0.03
    channels = {k: dict(ok=True, D_s=lower if k in LOWER else upper, window_log_s=[1.0, 2.0])
                for k in kenh_theo_bai('O1-F05')}
    channels['speed_cnt']['ok'] = fit
    gio = _gio(tmp, name, kiem_gio_d1=dict(trang_thai='truot', truoc_boot=tb, L_le_U=l_le_u, ghep_ok=fit),
               L_s=lower, U_s=upper, kenh=channels, cua_so_ghep_log_s=[1.0, 2.0], kiem=dict(t_boot_log_s=3.0))
    log = tmp / f'{name}_esp32.csv'
    lines = []
    for i, stamp in enumerate([*times, 3000000]):
        values = dict.fromkeys(COLUMNS, '0')
        values.update(timestamp_us=str(stamp), log_seq=str(i))
        lines.append(','.join(values.values()))
    log.write_text('\n'.join([','.join(COLUMNS), *lines]) + '\n', encoding='utf-8')
    raw = tmp / (log.name + '.raw.jsonl')
    packets = ['#gain,boot=4753dc47', *lines, '#gain,boot=12345678']
    raw.write_text(''.join(json.dumps(dict(b64=base64.b64encode(p.encode()).decode())) + '\n' for p in packets),
                   encoding='utf-8')
    with open(gio, encoding='utf-8') as f:
        data = json.load(f)
    data['sha256']['esp32'] = rl.sha256_file(log)
    data['sha256']['boot_raw'] = rl.sha256_file(raw)
    score = tmp / f'{name}_score.json'
    score.write_text(json.dumps(dict(esp32_sha256=data['sha256']['esp32'], frames_sha256=data['sha256']['frames'],
                                     thao_tac=['boot'])), encoding='utf-8')
    data['thao_tac_nguon'] = dict(file=score.name, sha256=rl.sha256_file(score))
    with open(gio, 'w', encoding='utf-8') as f:
        json.dump(data, f)
    return gio, log


@pytest.fixture(scope='module')
def matched_boot(tmp_path_factory):
    from test_c8b import make_run
    import c8b_gio as G
    folder = tmp_path_factory.mktemp('matched_boot')

    def noisy_speed(frames):
        for f in frames:
            if float(f['speed']) > 0.1:
                f['speed'] = float(f['speed']) + 0.28 * math.sin(8 * float(f['t_s']))

    frames, log_name = make_run(str(folder), lam_g=.12, lam_r=.14, frames_mutate=noisy_speed)
    log = Path(log_name)
    packets = ['#gain,boot=4753dc47', *log.read_text().splitlines()[1:], '#gain,boot=12345678']
    with open(log_name + '.raw.jsonl', 'w', encoding='utf-8') as f:
        for p in packets:
            f.write(json.dumps(dict(b64=base64.b64encode(p.encode()).decode())) + '\n')
    score = folder / 'score.json'
    score.write_text(json.dumps(dict(esp32_sha256=rl.sha256_file(log), frames_sha256=rl.sha256_file(frames),
                                     thao_tac=['boot'])))
    path = folder / 'clock.json'
    assert G.main(['--frames', frames, '--esp32', log_name, '--task', 'O1-F05', '--score', str(score),
                   '--out', str(path)]) == 0
    d = json.loads(path.read_bytes())
    assert not d['dem_truot_kiem_gio'] and d['kiem_gio_d1']['L_le_U'] and not d['kiem_gio_d1']['ghep_ok']   # P-A
    return folder


def _copy_matched_boot(src, tmp, name):
    dest = tmp / name
    shutil.copytree(src, dest)
    clock = dest / 'clock.json'
    d = json.loads(clock.read_bytes())
    d['thao_tac_nguon']['file'] = str(dest / 'score.json')
    clock.write_text(json.dumps(d), encoding='utf-8')
    return str(clock), dest / 'run.csv'


@pytest.mark.parametrize('consumer', ['end', 'recount', 'gate_without_raw_sha'])
def test_x3v2_3_covered_idle_log_cannot_prove_d1(ds, consumer):
    import c8b_gio as G
    d, _, tmp = ds
    gio, log = _boot_gio(tmp, 'idle', range(1000000, 3000000, 50000))
    clock = json.loads(Path(gio).read_bytes())
    frames = tmp / 'idle_frames.csv'
    frames.write_text('t_s,valid,x,y,psi,speed,wz,row_px\n0,1,0,0,0,0,0,1\n', encoding='utf-8')
    clock['sha256']['frames'] = rl.sha256_file(frames)
    score = tmp / 'idle_score.json'
    score.write_text(json.dumps(dict(esp32_sha256=clock['sha256']['esp32'], frames_sha256=clock['sha256']['frames'],
                                     thao_tac=['boot'])), encoding='utf-8')
    clock['thao_tac_nguon']['sha256'] = rl.sha256_file(score)
    measured, _, _ = G.analyse(str(frames), str(log), 'O1-F05', thao_tac=['boot'])
    assert measured['kiem_gio_d1']['trang_thai'] == 'khong_kiem'
    assert measured['kiem']['t_boot_log_s'] is None and not measured['dem_truot_kiem_gio']
    if consumer == 'gate_without_raw_sha':
        del clock['sha256']['boot_raw']
        with pytest.raises(GC.GateFileError, match='M2'):
            GC._m2(clock, ['boot'], 'file_gio')
        with pytest.raises(GC.GateFileError, match='M2R-4'):            # recomputed: the capture has no events file
            GC._m2(clock, ['boot'], 'file_gio', root=str(tmp), log_path=str(log))
        return
    with open(gio, 'w', encoding='utf-8') as f:
        json.dump(clock, f)
    if consumer == 'recount':
        row = dict(run_uid='S:1', trajectory='O1-F05', platform='HW', run_outcome='hong_he_do',
                   fail_cause=rl.BOOT_FAIL, results_dir=str(tmp), esp32_log=log.name, gain_set_id='G01',
                   c8b_gio_sha256=rl.sha256_file(gio), dem_truot_kiem_gio='true')
        with pytest.raises(rl.LogError, match='P-A'):
            rl.check_c8b_rows([row], d)
        return
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    with pytest.raises(rl.LogError, match='P-A'):
        rl.end(d, 'hong_he_do', fail_cause=rl.BOOT_FAIL, c8b_gio=gio, results_dir=str(tmp), esp32_log=log.name)
    assert not rl.read_rows(os.path.join(d, rl.TUNING))


def test_x3v2_3_k_boot_run_is_never_counted(ds, matched_boot):
    import c8b_gio as G
    from test_c8b_gio_k import _f_file
    d, _, tmp = ds
    _, log = _copy_matched_boot(matched_boot, tmp, 'k')
    folder = log.parent
    f_clock = Path(_f_file(tmp, 'F', 0.025, ctrl=None))
    path = folder / 'K.json'
    assert G.main(['--frames', str(folder / 'frames.csv'), '--esp32', str(log), '--task', 'O1-K1', '--score',
                   str(folder / 'score.json'), '--u-tu-luot-F', str(f_clock), '--out', str(path)]) == 0
    clock = json.loads(path.read_bytes())
    assert clock['dem_truot_kiem_gio'] is False and clock['kenh_xet'] == ['speed_cnt']          # P-A
    row = dict(run_uid='S:1', trajectory='O1-K1', platform='HW', run_outcome='hong_he_do', gain_set_id='G01',
               fail_cause=rl.BOOT_FAIL, results_dir=str(folder), esp32_log=log.name,
               c8b_gio_sha256=rl.sha256_file(path), dem_truot_kiem_gio='false')
    assert rl.check_c8b_rows([row], d).get(rl.map_key(row), 0) == 0
    with pytest.raises(rl.LogError, match='P-A'):
        rl.check_c8b_rows([dict(row, dem_truot_kiem_gio='true')], d)


@pytest.mark.parametrize('defect', ['review', 'components', 'empty', 'hole', 'short', 'reset', 'another_log', 'bounds',
                                    'channels', 'missing_offset', 'offset_bounds', 'wrong_channels', 'channel_window', 'boot_time',
                                    'wrong_cause', 'boot_in_operations'])
def test_x3cd_5_refuses_unproven_preboot_slip(ds, defect):
    d, _, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    full = range(1000000, 2000001, 50000)
    times = {'review': [], 'empty': [], 'hole': [1000000, 2000000], 'short': [1500000, 1550000],
             'reset': [*full[:4], 0, *full]}.get(defect, full)
    gio, log = _boot_gio(tmp, 'bad', times, l_le_u=defect in ('review', 'components'))
    if defect in ('bounds', 'channels', 'missing_offset', 'offset_bounds', 'wrong_channels', 'channel_window',
                  'boot_time', 'boot_in_operations'):
        with open(gio, encoding='utf-8') as f:
            data = json.load(f)
        if defect == 'bounds':
            data.update(L_s=0.0, U_s=0.01)
        elif defect == 'boot_time':
            data['kiem'] = dict(t_boot_log_s=None)
        elif defect == 'boot_in_operations':
            data['kiem_gio_d1']['truoc_boot']['co_boot'] = False
        else:
            if defect == 'channels':
                data['kenh']['speed_cnt']['ok'] = False
            if defect == 'channel_window':
                data['kenh']['speed_cnt']['window_log_s'] = [1, 4]
            if defect == 'missing_offset':
                data['kenh']['speed_cnt']['D_s'] = None
            if defect == 'offset_bounds':
                data['kenh']['speed_cnt']['D_s'] = 0.5
            if defect == 'wrong_channels':
                data['kenh_xet'] = ['speed_cnt']
        with open(gio, 'w', encoding='utf-8') as f:
            json.dump(data, f)
    if defect == 'another_log':
        log = tmp / 'run.csv'
        log.write_text('timestamp_us\n0\n', encoding='utf-8')
    before, _ = rl.fake_queries()
    _, after = rl.fake_queries(boot='12345678')
    cause = rl.BOOT_FAIL
    if defect in ('wrong_cause', 'boot_in_operations'):
        cause = rl.C8B_GIO_FAIL
        before, after = rl.fake_queries()
    with pytest.raises(rl.LogError):
        rl.end(d, 'hong_he_do', completed=1, results_dir=str(tmp), queries=(before, after),
               fail_cause=cause, c8b_gio=gio, esp32_log=log.name)
    assert not rl.read_rows(os.path.join(d, rl.TUNING))


def test_x3cd_5_a_matched_boot_slip_is_never_counted(ds, matched_boot):
    # P-A (Liam 29/11): was test_x3cd_5_rechecks_measurements_before_counting (the J5-9 pre-boot replay); a boot run
    # with a slip on its old rows is not counted, and a row or file saying it is, is refused
    d, _, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    before, _ = rl.fake_queries()
    _, after = rl.fake_queries(boot='12345678')
    gio, log = _copy_matched_boot(matched_boot, tmp, 'fit_slip')
    row = rl.end(d, 'hong_he_do', completed=1, results_dir=str(log.parent), queries=(before, after),
                 fail_cause=rl.BOOT_FAIL, c8b_gio=gio, esp32_log=log.name)
    assert row['dem_truot_kiem_gio'] == 'false' and rl.c8b_refusals([row], d).get(rl.map_key(row), 0) == 0
    with pytest.raises(rl.LogError, match='P-A'):
        rl.c8b_refusals([dict(row, dem_truot_kiem_gio='true')], d)
    with open(gio, encoding='utf-8') as f:
        clock = json.load(f)
    clock['dem_truot_kiem_gio'] = True
    with open(gio, 'w', encoding='utf-8') as f:
        json.dump(clock, f)
    with pytest.raises(rl.LogError, match='P-A'):
        rl.c8b_refusals([dict(row, c8b_gio_sha256=rl.sha256_file(gio))], d)


def test_x3_16_cd_boot_with_independent_clock_slip(ds, matched_boot):
    d, _, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    before, _ = rl.fake_queries()
    _, after = rl.fake_queries(boot='12345678')
    gio, log = _copy_matched_boot(matched_boot, tmp, 'boot_slip')
    row = rl.end(d, 'hong_he_do', completed=1, results_dir=str(log.parent), queries=(before, after),
                 fail_cause=rl.BOOT_FAIL, c8b_gio=gio, esp32_log=log.name)
    assert row['fail_cause'] == rl.BOOT_FAIL and row['c8b_gio_sha256'] == rl.sha256_file(gio)
    assert row['dem_truot_kiem_gio'] == 'false'                                # P-A: never counted
    rows = rl.read_rows(os.path.join(d, rl.TUNING))
    assert rl.c8b_refusals(rows).get(rl.map_key(row), 0) == 0
    assert 'san_gio_c8b_n' not in next(r for r in rl.summary(d) if r['campaign'] == 'A-PID')
    for i in range(4):                                                          # four plain slips stop the level
        _lost_gio(d, tmp, f'plain_slip_{i}')
    with pytest.raises(rl.LogError, match='stopped after 3 reruns'):
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    with open(gio, 'a') as f:
        f.write(' ')
    with pytest.raises(rl.LogError, match='time file'):
        rl.summary(d)


def test_x3_16_cd_no_independent_slip_or_boot_outside_window(ds):
    d, _, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    before, _ = rl.fake_queries()
    _, after = rl.fake_queries(boot='12345678')
    kw = dict(completed=1, results_dir=str(tmp), queries=(before, after), fail_cause=rl.BOOT_FAIL)
    tb = dict(co_boot=True, du_cua_so=True, t_boot_log_s=1.5, trang_thai='truot', thao_tac=['boot'])
    slip = dict(trang_thai='truot', truoc_boot=tb)
    with pytest.raises(rl.LogError, match='P-A'):                                 # a boot run never counts
        rl.end(d, 'hong_he_do', c8b_gio=_gio(tmp, 'short', kiem_gio_d1=slip, cua_so_ghep_log_s=[1, 2]), **kw)
    no_boot = dict(trang_thai='truot', truoc_boot=dict(tb, thao_tac=[], t_boot_log_s=3.0))
    with pytest.raises(rl.LogError, match='P-A'):
        rl.end(d, 'hong_he_do', c8b_gio=_gio(tmp, 'conflict', kiem_gio_d1=no_boot, cua_so_ghep_log_s=[1, 2]), **kw)
    tb.update(du_cua_so=False, trang_thai='khong_kiem')
    path = _gio(tmp, 'short2', kiem_gio_d1=slip, cua_so_ghep_log_s=[1, 2], dem_truot_kiem_gio=False)
    row = rl.end(d, 'hong_he_do', c8b_gio=path, **kw)
    assert row['dem_truot_kiem_gio'] == 'false' and row['c8b_gio_sha256'] == rl.sha256_file(path)
    assert rl.c8b_refusals([row], d).get(rl.map_key(row), 0) == 0
    with pytest.raises(rl.LogError, match='dem_truot_kiem_gio'):
        rl.c8b_refusals([dict(row, dem_truot_kiem_gio='true')], d)


def test_x3_16_cd_final_counts_three_boot_losses(ds, matched_boot):
    d, _, tmp = ds
    rl.freeze(d, 'A-PID', 'het_ung_vien', 'A-PID/G00', gain_file(d), at='2026-11-19T08:00:00')
    begin = ('S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'final')
    for i in range(3):
        rl.begin(d, *begin, gain_set='A-PID/G00')
        before, _ = rl.fake_queries()
        _, after = rl.fake_queries(boot='12345678')
        path, log = _copy_matched_boot(matched_boot, tmp, f'final_{i}')
        row = rl.end(d, 'hong_he_do', completed=1, results_dir=str(log.parent), queries=(before, after),
                     fail_cause=rl.BOOT_FAIL, c8b_gio=path, esp32_log=log.name)
        rows = rl.read_rows(os.path.join(d, rl.TUNING))
        assert rl.final_lost_streak(rows, rl.final_key(row)) == i + 1 and not rl.c8b_refusals(rows, d)
    with pytest.raises(rl.LogError, match='3 lost runs'):
        rl.begin(d, *begin, gain_set='A-PID/G00')


def test_x3_16_cd_migrate_previous_header_leaves_old_boot_uncounted(ds):
    d, _, _ = ds
    path = os.path.join(d, rl.TUNING)
    cols = [c for c in rl.TUNING_COLS if c != 'dem_truot_kiem_gio']
    rl._write_all(path, cols, [dict(run_uid='S:1', platform='HW', run_outcome='hong_he_do', fail_cause=rl.BOOT_FAIL)])
    assert rl.migrate(d)[rl.TUNING] == 'migrated'
    row, = rl.read_rows(path)
    assert row['dem_truot_kiem_gio'] == row['c8b_gio_sha256'] == ''
    assert row['fail_cause'] == rl.BOOT_FAIL
    assert rl.c8b_refusals([row], d).get(rl.map_key(row), 0) == 0


def _luoi(tmp, name, st='chua_ket_luan_khong_nut', n=0, gate=None, gio=None):
    """A FAKE c8b_luoi file (F11; GC6-12: every key, the outcome of its state, the gio_sha256 of the time file gio)."""
    p = os.path.join(str(tmp), f'{name}.json')
    out = {'cham': 'dat', 'hong_he_do': 'hong_he_do'}.get(st, 'chua_ket_luan')
    with open(p, 'w', encoding='utf-8') as f:
        json.dump(dict(FAKE=True, name=name, trang_thai_luot=st, n_nut_cham=n, task='O1-F05',
                       gio_sha256=rl.sha256_file(gio) if gio else 'c' * 64, gate_v3=gate, outcome=out,
                       ly_do=['khong_cham_duoc']), f)
    return p


def test_f11_no_scored_node_closes_the_run_chua_ket_luan(ds):
    """F11 (KG-2): a c8b_luoi file where no node could be scored logs the floor run chua_ket_luan with fail cause
    KHONG_NUT, kept by the summary; declaring it lost (or judged otherwise) with that file is refused."""
    d, gf, tmp = ds
    g = _gio(tmp, 'kn_gio', ok=True)
    p = _luoi(tmp, 'kn', gio=g)
    assert rl.read_luoi_khong_nut(p) is True
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, results_dir=str(tmp), queries=rl.fake_queries(), gate_sha256=rl.sha256_file(p),
              gate_khong_nut=True, c8b_gio=g, gate_path=p)
    for o, fc in (('hong_he_do', 'mat_khung_FAKE'), ('khong_dat', ''), ('dat', '')):
        with pytest.raises(rl.LogError, match='no node could be scored'):
            end_with_trial(d, o, fail_cause=fc, **kw)
    row = end_with_trial(d, 'chua_ket_luan', **kw)
    assert row['fail_cause'] == rl.KHONG_NUT and row['gate_json_sha256'] == rl.sha256_file(p)
    rl.summary(d)
    for bad in (dict(n=1), dict(gate={'version': 'gate_v3.3'}), dict(st='x')):
        with pytest.raises(rl.LogError, match='F11'):
            rl.read_luoi_khong_nut(_luoi(tmp, 'bad', **bad))
    assert rl.read_luoi_khong_nut(_luoi(tmp, 'ch', st='cham', n=2, gate={'version': 'gate_v3.3'})) is False
    assert rl.read_luoi_khong_nut(_luoi(tmp, 'lost', st='hong_he_do')) is False     # every node lost (CODE_C8B 9890e41)
    with pytest.raises(rl.LogError, match='hong_he_do needs'):
        rl.read_luoi_khong_nut(_luoi(tmp, 'lost2', st='hong_he_do', n=1))


def test_c8b_check_only_on_the_floor_lost(ds):
    d, gf, tmp = ds
    _hil_b(d)
    with pytest.raises(rl.LogError, match='floor run lost'):
        rl.end(d, 'hong_he_do', completed=1, fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, 'h'),
               gate=_gate(gf), gate_file=gf, results_dir=str(tmp))


def test_c8b_fourth_failure_stops_the_level_in_total_not_in_a_row(ds):
    d, gf, tmp = ds
    for i in range(2):
        _lost_gio(d, tmp, f'a{i}', gains='kp_xy=1.0')                         # gains logged (GT1-7 round 3)
    _lost_gio(d, tmp, 'other_gain', gs='A-PID/G02')                          # another gain: its own count
    _lost_gio(d, tmp, 'other_level', task='O1-F08')                           # another level: its own count
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')   # a run that passes
    rl.step(d, 'run')
    rl.end(d, 'hong_he_do', completed=1, fail_cause='mat_khung_FAKE', queries=rl.fake_queries())   # other cause
    for i in range(2, 4):                                                     # total 4 (not reset by the runs between)
        row = _lost_gio(d, tmp, f'a{i}', gains='kp_xy=1.0')
    assert 'chua ket luan' in rl.refusal_note(d, row)
    with pytest.raises(rl.LogError, match='stopped after 3 reruns for the C8b time check'):
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'confirm', gain_set='A-PID/G01')
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G02',
             gains='kp_xy=2.0')                                               # other gain still runs (its gains given:
    rl.cancel(d)                                                              # GT1-7 round 2)
    s = {r['campaign']: r for r in rl.summary(d)}['A-PID']
    assert s['san_gio_c8b_n'] == '6' and s['san_gio_c8b_dung'] == 'A-PID/G01 O1-F05@0.5'


def test_c8b_final_follows_the_lost_in_a_row_rule(ds):
    d, gf, tmp = ds
    rl.freeze(d, 'A-PID', 'het_ung_vien', 'A-PID/G00', gain_file(d), at='2026-11-19T08:00:00')
    for i in range(5):                                                        # final: no limit of 3 reruns here
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'final', gain_set='A-PID/G00')
        rl.step(d, 'run')
        if i < 2:
            rl.end(d, 'hong_he_do', completed=1, fail_cause=rl.C8B_GIO_FAIL, c8b_gio=_gio(tmp, f'f{i}'),
                   results_dir=str(tmp), queries=rl.fake_queries())
        else:
            # X3V5-2: one saved ACK per judged final run, so each such run has its own results_dir
            end_with_trial(d, 'dat', completed=1, e_perp_max=0.02, results_dir=os.path.join(str(tmp), f'r{i}'),
                   gate=rl.floor_gate(rl.fake_gate(gate_file=gf)), gate_file=gf, queries=rl.fake_queries())
    assert rl.c8b_refusals(rl.read_rows(os.path.join(d, rl.TUNING))) == {}


def test_c8b_summary_refuses_an_edited_row(ds):
    d, gf, tmp = ds
    _lost_gio(d, tmp, 'x')
    p = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(p)
    rows[-1]['c8b_gio_sha256'] = ''
    rl._write_all(p, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='sha256 of its C8b time file'):
        rl.summary(d)
    rows[-1].update(c8b_gio_sha256='ab' * 32, fail_cause='mat_khung_FAKE')
    rl._write_all(p, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='without fail cause'):
        rl.summary(d)


# ── CC1-2 (Codex round 1 of CODE_CAM c7_calib_drift; Liam 17/11 at CODE_GATE "Sửa, gộp nhánh này (Recommended)"): a floor
# run lost to the measurement whose scorer file has gate_v3 null is logged with the file's sha256, so so-h finds it ──

def _lost_score(d, tmp, name):
    import s05_fake_runs as fr
    folder = str(tmp / name)
    fr.write_final_run(folder, 'HW', dict(ctrl='PID', id=1, gains=dict(kp_xy=1.0, ki_xy=0.5, kp_wz=1.0, ki_wz=0.2, pos_kp=6.0, pos_ki=3.0, k_psi=1.0)),
                       score_extra=dict(outcome='hong_he_do', gate_v3=None))
    return folder, os.path.join(folder, 'score.json')


def test_cc1_2_lost_run_without_gate_through_end_and_so_h(ds):
    d, gf, tmp = ds
    folder, sp = _lost_score(d, tmp, 'lost1')
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    assert rl.main(['--dataset', d, 'end', '--outcome', 'hong_he_do', '--fail-cause', 'mat_khung_FAKE',
                    '--results-dir', folder, '--gate-json', sp]) == 0      # GT2-1: no gate file, as CC1-2
    row = rl.read_rows(os.path.join(d, rl.TUNING))[-1]
    assert row['gate_json_sha256'] == rl.sha256_file(sp) and not rl.has_gate(row)
    assert (row['gate_file_sha256'], row['gate_so_do']) == ('', '')
    r = rl.so_h(d, row['run_uid'], rl.fake_score_final(folder, 0.8))
    assert r['outcome_sau'] == 'hong_he_do'
    rl.summary(d)


def test_cc1_2_gate_null_only_for_a_lost_run(ds):
    d, gf, tmp = ds
    folder, sp = _lost_score(d, tmp, 'lost2')
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    with pytest.raises(rl.LogError, match='no gate_v3 block'):
        rl.read_gate_json(sp)                                                 # judged outcomes: as before
    with pytest.raises(rl.LogError, match='only for a run lost'):
        end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=folder, gate=None, gate_sha256=rl.sha256_file(sp),
               queries=rl.fake_queries())
    with pytest.raises(rl.LogError, match='results-dir'):
        rl.end(d, 'hong_he_do', completed=1, fail_cause='mat_khung_FAKE', gate=None, gate_sha256=rl.sha256_file(sp))
    rl.end(d, 'hong_he_do', completed=1, fail_cause='mat_khung_FAKE', results_dir=folder, gate=None,
           gate_sha256=rl.sha256_file(sp))
    p = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(p)
    rows[-1].update(run_outcome='khong_dat', campaign='')                    # edited by hand: refused
    rl._write_all(p, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='lost to the measurement only'):
        rl.summary(d)


# ── Codex round 1 of CODE_GATE (GT1-1, -4, -5, -6, -7, -8; Liam 17/11 at CODE_GATE "Sửa theo bảng (Recommended)"). Each
# test fails on 9f27de8 (the branch before the fixes) ──

def _f05(gf, **kw):
    return _gate(gf, level='O1-F05', platform='HW', stage='screen', campaign='A-PID', th=3.0, **kw)


def _req(gf, level='O1-F05'):
    return gf.run_so_do(level, 'HW', 'screen', 'A-PID')


def _t1_base(gf, t_done=(10.0, 10.0), cat=False):
    """A FAKE floor gate whose G1 fields carry t1 (a tracking error or a gap above t_trong) and cat_t1."""
    g = rl.floor_gate(_f05(gf), t_done=t_done)
    g['g1'].update(t1=6.0, cat_t1=cat)
    st = rl.gate_g1_state(rl.gate_g1_fields(g['g1'], 'HW'))
    g['g1'].update(state=st, q={'dat': 'true', 'khong_dat': 'false'}.get(st, 'inconclusive'))
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], g.get('required')))
    return g


def _undef(g):
    """Every measured condition given one undefined frame of the union (what a lost grid node brings, O1 L1); states
    and outcomes recomputed."""
    for c, thr in o1_gate.THRESHOLDS.items():
        g[c]['n_undef'] = 1
        com = g[c].get('chung') or g[c]
        ba = rl.cond_state2(com['lo'], g[c]['lo'], g[c]['hi'], 1, thr)
        if g[c].get('nhanh') == GC.NHANH_SO_DO:
            # L197 (Liam 04/12, O1 v11.48 2b): the floor F05 run has so_do g2-g5 now; a so_do condition keeps its
            # three-branch state in state_ba_nhanh and takes the so_do state from q with n_undef 1 (was: every
            # condition three-branch, none so_do at F05 in the FAKE gate file)
            x = g[c]['q_so_do']
            g[c]['state_ba_nhanh'] = ba
            g[c]['state'] = GC.so_do_state(x['q_chung'], x['q'], 1, thr)
        else:
            g[c]['state'] = ba
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], g.get('required')))
    return g


def test_gt1_1_a_grid_of_one_node_keeps_the_rule_of_t1(ds):
    d, gf, tmp = ds
    plain = _t1_base(gf)                                                     # t1 without the exception, no grid
    with pytest.raises(rl.LogError, match='hong_he_do'):
        rl.check_outcome_vs_gate('dat', plain, 'HW', '', _req(gf))
    rl.check_outcome_vs_gate('hong_he_do', plain, 'HW', 'mat_khung_FAKE', _req(gf))
    one = _grid_gate(gf, ['dat'], base=_t1_base(gf))                         # Codex GT1-1: the node not marked lost
    with pytest.raises(rl.LogError, match='nut_tam'):
        rl.check_outcome_vs_gate('dat', one, 'HW', '', _req(gf))
    lost = _grid_gate(gf, ['chua_ket_luan'], hong=[True], base=_undef(_t1_base(gf)))
    with pytest.raises(rl.LogError, match='hong_he_do'):
        rl.check_outcome_vs_gate('chua_ket_luan', lost, 'HW', '', _req(gf))
    rl.check_outcome_vs_gate('hong_he_do', lost, 'HW', 'mat_khung_FAKE', _req(gf))


def test_gt1_1_a_lost_centre_node_is_lost_by_its_t1(ds):
    d, gf, tmp = ds
    nodes, hong = ['dat', 'chua_ket_luan', 'dat'], [False, True, False]
    g = _grid_gate(gf, nodes, hong=hong, nut_tam=1, base=_undef(_t1_base(gf, t_done=(None, None))))
    assert g['outcome_decide'] == 'chua_ket_luan'
    rl.check_outcome_vs_gate('chua_ket_luan', g, 'HW', '', _req(gf))         # the fields alone would say khong_dat
    no_t1 = _grid_gate(gf, nodes, hong=hong, nut_tam=1, base=_undef(rl.floor_gate(_f05(gf), t_done=(10.0, None))))
    with pytest.raises(rl.LogError, match='nut_tam'):                       # lost, but its fields have no t1
        rl.check_outcome_vs_gate('chua_ket_luan', no_t1, 'HW', '', _req(gf))
    cat = _grid_gate(gf, nodes, cat=[False, True, False], nut_tam=1, base=rl.floor_gate(_f05(gf), t_done=(10.0, None)))
    with pytest.raises(rl.LogError, match='nut_tam'):                       # the exception, but no cat_t1 in the fields
        rl.check_outcome_vs_gate('chua_ket_luan', cat, 'HW', '', _req(gf))


def test_gt1_4_a_lost_node_leaves_every_measured_condition_undefined(ds):
    d, gf, tmp = ds
    nodes, hong = ['dat', 'chua_ket_luan', 'dat'], [False, True, False]
    g = _grid_gate(gf, nodes, hong=hong, nut_tam=0, base=rl.floor_gate(_f05(gf)))
    assert all(g[c]['state'] == 'dat' for c in o1_gate.MEASURED)
    with pytest.raises(rl.LogError, match='n_undef'):
        rl.check_outcome_vs_gate('chua_ket_luan', g, 'HW', '', _req(gf))
    g = _grid_gate(gf, nodes, hong=hong, nut_tam=0, base=_undef(rl.floor_gate(_f05(gf))))
    rl.check_outcome_vs_gate('chua_ket_luan', g, 'HW', '', _req(gf))


def _judged(d, tmp, name, gate, outcome, gf, task='O1-F05'):
    """A FAKE floor run logged with its scorer file (outcome, gate_v3) in its own folder."""
    folder = os.path.join(str(tmp), name)
    os.makedirs(folder)
    sp = os.path.join(folder, 'score.json')
    with open(sp, 'w', encoding='utf-8') as f:
        json.dump(dict(FAKE=True, outcome=outcome, gate_v3=gate), f)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', task, str(rl.FIG8[task]), 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    row = end_with_trial(d, outcome, completed=1, results_dir=folder, gate=rl.read_gate_json(sp),
                 gate_sha256=rl.sha256_file(sp), gate_file=gf, queries=rl.fake_queries())
    return row, folder


def test_gt1_5_so_h_reads_the_exception_from_every_node(ds):
    d, gf, tmp = ds
    row, folder = _judged(d, tmp, 'h5', rl.floor_gate(_f05(gf), t_done=(10.0, None)), 'chua_ket_luan', gf)
    base = rl.floor_gate(_f05(gf), t_done=(None, None))
    base['g1'].update(t1=6.0, cat_t1=True)                                   # the centre node has the exception
    h1 = _grid_gate(gf, ['dat', 'chua_ket_luan', 'dat'], cat=[False, True, False], nut_tam=1, base=base)
    assert h1['outcome_decide'] == 'chua_ket_luan'
    rl.check_outcome_vs_gate('chua_ket_luan', h1, 'HW', '', _req(gf))        # 'end' takes it without a fail cause
    sf = rl.fake_score_final(folder, 3.0, h1=dict(FAKE=True, outcome='chua_ket_luan', gate_v3=h1))
    assert rl.so_h(d, row['run_uid'], sf)['outcome_sau'] == 'chua_ket_luan'


def test_gt1_5_one_rule_for_the_exception(ds):
    d, gf, tmp = ds
    base = rl.floor_gate(_f05(gf), t_done=(None, None))
    base['g1'].update(t1=6.0, cat_t1=True)
    part = _grid_gate(gf, ['dat', 'chua_ket_luan', 'dat'], cat=[False, True, False], nut_tam=1, base=base)
    assert not rl.viol_before_exception(part)
    assert rl.viol_before_exception(_grid_gate(gf, ['chua_ket_luan'] * 3, cat=[True] * 3, base=_cat_base(gf)))
    assert rl.viol_before_exception(_cat_base(gf)) and not rl.viol_before_exception(rl.floor_gate(_f05(gf)))


def test_gt1_6_a_lost_run_without_gate_keeps_its_gate_file_for_so_h(ds):
    d, gf, tmp = ds
    folder, sp = _lost_score(d, tmp, 'lost6')
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F08', str(rl.FIG8['O1-F08']), 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    assert rl.main(['--dataset', d, 'end', '--outcome', 'hong_he_do', '--fail-cause', 'mat_khung_FAKE',
                    '--results-dir', folder, '--gate-json', sp, '--gate-file', str(tmp / 'gate_c8.json'), '--gate-file-fake']) == 0
    row = rl.read_rows(os.path.join(d, rl.TUNING))[-1]
    # L197 (Liam 04/12, O1 v11.48 2b): floor figure 8 G2-G5 by q (was 'g5', ['g5'] at F08)
    assert (row['gate_file_sha256'], row['gate_so_do']) == (gf.sha256, 'g2,g3,g4,g5') and not rl.has_gate(row)
    h1 = rl.floor_gate(rl.fake_gate(gate_file=gf, level='O1-F08', platform='HW', stage='screen', campaign='A-PID'))
    assert h1['so_do'] == ['g2', 'g3', 'g4', 'g5'] and h1['outcome_decide'] == 'dat'
    sf = rl.fake_score_final(folder, 3.0, h1=dict(FAKE=True, outcome='dat', gate_v3=h1))   # above eps_H
    assert rl.so_h(d, row['run_uid'], sf)['outcome_sau'] == 'hong_he_do'
    rl.summary(d, gate_file=gf)
    p = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(p)
    rows[-1]['gate_so_do'] = ''                                              # edited by hand: refused (by the
    rl._write_all(p, rl.TUNING_COLS, rows)                                   # so-h check again, or the row check)
    with pytest.raises(rl.LogError, match='GT1-6|so_do'):
        rl.summary(d, gate_file=gf)
    rows[-1]['gate_file_sha256'] = 'ab' * 32
    rows[-1]['gate_so_do'] = 'g5'
    rl._write_all(p, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='GT1-6|gate file SHA'):
        rl.summary(d, gate_file=gf)


G01 = 'kp_xy=1.0,ki_xy=0.5,kp_wz=1.0'


def test_gt1_7_a_floor_campaign_run_carries_its_gain_set(ds):
    d, gf, tmp = ds
    with pytest.raises(rl.LogError, match='--gain-set'):
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'confirm')
    p = os.path.join(d, rl.TUNING)                                           # and in the summary
    _lost_gio(d, tmp, 'x')
    rows = rl.read_rows(p)
    rows[-1]['gain_set_id'] = ''
    rl._write_all(p, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='gain set id'):
        rl.summary(d)


def test_gt1_7_another_name_or_other_values_do_not_reopen_a_stopped_level(ds):
    d, gf, tmp = ds
    for i in range(4):
        _lost_gio(d, tmp, f'r{i}', gains=G01)
    with pytest.raises(rl.LogError, match='stopped'):                        # the same gains under another name
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'confirm', gain_set='A-PID/G09', gains=G01)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F08', str(rl.FIG8['O1-F08']), 'confirm', gain_set='A-PID/G09',
             gains=G01)                                                      # another level: still runs
    rl.cancel(d)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'confirm', gain_set='A-PID/G09',
             gains='kp_xy=1.1,ki_xy=0.5,kp_wz=1.0')                          # other gains: another candidate
    rl.cancel(d)
    _lost_gio(d, tmp, 'g2', gs='A-PID/G02', gains='kp_xy=2.0,ki_xy=0.5,kp_wz=1.0')
    with pytest.raises(rl.LogError, match='other values'):                   # one gain set, one gain
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G02', gains=G01)


def test_gt1_8_the_time_file_belongs_to_the_run(ds):
    d, gf, tmp = ds
    run1, run2 = (os.path.join(str(tmp), n) for n in ('run1', 'run2'))
    os.makedirs(run1)
    os.makedirs(run2)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, fail_cause=rl.C8B_GIO_FAIL, queries=rl.fake_queries())
    with pytest.raises(rl.LogError, match='results-dir'):
        rl.end(d, 'hong_he_do', c8b_gio=_gio(tmp, 'outside'), results_dir=run1, **kw)   # not under the run folder
    with pytest.raises(rl.LogError, match='results-dir'):
        rl.end(d, 'hong_he_do', c8b_gio=_gio(run1, 'nodir'), **kw)
    with pytest.raises(rl.LogError, match='task'):
        rl.end(d, 'hong_he_do', c8b_gio=_gio(run1, 'f08', task='O1-F08'), results_dir=run1, **kw)
    p = _gio(run1, 'own', task='O1-F05')
    rl.end(d, 'hong_he_do', c8b_gio=p, results_dir=run1, **kw)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    q = os.path.join(run2, 'copy.json')
    shutil.copyfile(os.path.join(run1, 'own_score.json'), os.path.join(run2, 'own_score.json'))
    for src, dst in ((p, q),) + tuple((os.path.join(run1, f'own_{k}.csv'), os.path.join(run2, f'own_{k}.csv'))
                                      for k in ('esp32', 'frames')):
        with open(src, 'rb') as a, open(dst, 'wb') as b:                     # the file and its inputs copied
            b.write(a.read())
    with pytest.raises(rl.LogError, match='another run'):                    # the same file again
        rl.end(d, 'hong_he_do', c8b_gio=q, results_dir=run2, **kw)
    rl.end(d, 'hong_he_do', c8b_gio=_gio(run2, 'own2'), results_dir=run2, **kw)
    path = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(path)
    rows[-1]['c8b_gio_sha256'] = rows[-2]['c8b_gio_sha256']                  # edited by hand: refused
    rl._write_all(path, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='another run'):
        rl.summary(d)


def test_g8_1_a_link_to_a_clip_is_left_out(tmp_path, monkeypatch):
    # G8-1 (Codex round 1 of the GT1-8 branch): a file named .csv that resolves to a clip is not hashed. The link is
    # simulated (os.path.realpath), so the test runs where links cannot be made; fails on aed821f
    clip = tmp_path / 'clip.mp4'
    clip.write_bytes(b'FAKE clip')
    alias = tmp_path / 'esp32_alias.csv'
    alias.write_bytes(b'FAKE clip')                                          # what reading through the link gives
    real = os.path.realpath
    monkeypatch.setattr(rl.os.path, 'realpath',
                        lambda p: str(clip) if os.path.basename(str(p)) == 'esp32_alias.csv' else real(p))
    assert rl.sha256_file(str(alias)) not in rl._hashes_under(str(tmp_path))
    (tmp_path / 'plain.csv').write_bytes(b'FAKE log')
    assert rl.sha256_file(str(tmp_path / 'plain.csv')) in rl._hashes_under(str(tmp_path))


def test_gt1_8_the_time_file_was_made_from_the_inputs_of_the_run(ds):
    # GT1-8, the part deferred until CODE_C8B fixed c8b_gio_v1 (Liam 17/11 at CODE_GATE "Làm, nhánh nhỏ + Codex
    # (Recommended)"): 'task' required, and sha256 {esp32, frames} are files under the run folder. Fails on 3f07c2a
    d, gf, tmp = ds
    run, other = (os.path.join(str(tmp), n) for n in ('run', 'other'))
    os.makedirs(run)
    os.makedirs(other)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, fail_cause=rl.C8B_GIO_FAIL, results_dir=run, queries=rl.fake_queries())
    with pytest.raises(rl.LogError, match='input'):                          # made from the log of another run
        rl.end(d, 'hong_he_do', c8b_gio=_gio(run, 'foreign', inputs_in=other), **kw)
    for k in ('esp32', 'frames'):                                            # G8-2: only one of the two outside
        p = _gio(run, f'half_{k}')
        os.replace(os.path.join(run, f'half_{k}_{k}.csv'), os.path.join(other, f'half_{k}_{k}.csv'))
        with pytest.raises(rl.LogError, match=f'the {k} input'):
            rl.end(d, 'hong_he_do', c8b_gio=p, **kw)
    with pytest.raises(rl.LogError, match='task'):                           # no task in the file
        rl.end(d, 'hong_he_do', c8b_gio=_gio(run, 'notask', task=None), **kw)
    p = _gio(run, 'nosha')
    with open(p, encoding='utf-8') as f:
        g = json.load(f)
    for bad in ({}, {'esp32': g['sha256']['esp32']}, {'esp32': 'AB' * 32, 'frames': g['sha256']['frames']}):
        g['sha256'] = bad
        with open(p, 'w', encoding='utf-8') as f:
            json.dump(g, f)
        with pytest.raises(rl.LogError, match='sha256'):                     # missing, half, upper case
            rl.end(d, 'hong_he_do', c8b_gio=p, **kw)
    clip = _gio(run, 'clip')
    os.replace(os.path.join(run, 'clip_esp32.csv'), os.path.join(run, 'clip_esp32.mp4'))
    with pytest.raises(rl.LogError, match='esp32'):                          # a clip is never a scored input
        rl.end(d, 'hong_he_do', c8b_gio=clip, **kw)
    try:                                                                     # G8-1: nor through a link named .csv
        os.symlink(os.path.join(run, 'clip_esp32.mp4'), os.path.join(run, 'esp32_alias.csv'))
        linked = True
    except (OSError, NotImplementedError):
        linked = False                                                       # no link rights on this machine
    if linked:
        with pytest.raises(rl.LogError, match='esp32'):
            rl.end(d, 'hong_he_do', c8b_gio=clip, **kw)
        os.remove(os.path.join(run, 'esp32_alias.csv'))
    sub = os.path.join(run, 'sub')
    os.makedirs(sub)
    row = rl.end(d, 'hong_he_do', c8b_gio=_gio(run, 'mine', inputs_in=sub), **kw)   # inputs in a sub folder: fine
    assert row['c8b_gio_sha256']


# ── Codex round 2 of CODE_GATE (GT1-7 rest, GT2-1, GT2-3; Liam 17/11 at CODE_GATE "Sửa 4 + Codex vòng 3
# (Recommended)"). Each test fails on 7623570 ──

def _lost_plain(d, gs, gains='', task='O1-F05'):
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', task, str(rl.FIG8[task]), 'screen', gain_set=gs, gains=gains)
    rl.step(d, 'run')
    return rl.end(d, 'hong_he_do', completed=1, fail_cause='mat_khung_FAKE', queries=rl.fake_queries())


def test_gt1_7_round2_a_known_name_without_its_gains_does_not_reopen_a_stopped_level(ds):
    d, gf, tmp = ds
    _lost_plain(d, 'A-PID/G09', gains=G01)                                   # G09 known with the gains G01
    for i in range(4):
        _lost_gio(d, tmp, f'r{i}', gains=G01)                                # G01 (same gains) stops at F05
    with pytest.raises(rl.LogError, match='stopped'):                        # Codex round 2: --gains left out
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G09')
    with pytest.raises(rl.LogError, match='cannot be told'):                 # a new name with no gains at all
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G10')
    with pytest.raises(rl.LogError, match='cannot be told'):                 # part of the gains, all equal
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G10', gains='kp_xy=1.0')
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G10',
             gains='kp_xy=1.0,ki_xy=0.7,kp_wz=1.0')                          # another candidate
    rl.cancel(d)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F08', str(rl.FIG8['O1-F08']), 'screen', gain_set='A-PID/G10')
    rl.cancel(d)                                                             # no stop at F08: no gains needed


def test_gt1_7_round3_no_gain_name_in_common_is_no_evidence(ds):
    # GT1-7 (Codex round 3; Liam 17/11 at CODE_GATE "Sửa + Codex vòng 4 (Recommended)"): fails on 1d32334
    d, gf, tmp = ds
    for i in range(4):
        _lost_gio(d, tmp, f'k{i}', gains='kp_xy=1.0')                         # G01 stops with kp_xy only
    with pytest.raises(rl.LogError, match='cannot be told'):                 # names apart: no evidence
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G09', gains='ki_xy=0.5')
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G09',
             gains='kp_xy=1.5,ki_xy=0.5')                                    # kp_xy in common, another value
    rl.cancel(d)
    for i in range(4):                                                       # G03 stops at F08 with no gains logged
        _lost_gio(d, tmp, f'e{i}', task='O1-F08', gs='A-PID/G03')
    with pytest.raises(rl.LogError, match='cannot be told'):                 # nothing can tell another set from it
        rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F08', str(rl.FIG8['O1-F08']), 'screen', gain_set='A-PID/G04',
                 gains='kp_xy=9.0')


def test_gt2_1_a_lost_run_without_gate_needs_no_gate_file(ds):
    d, gf, tmp = ds
    folder, sp = _lost_score(d, tmp, 'lost21')
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F08', str(rl.FIG8['O1-F08']), 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    row = rl.end(d, 'hong_he_do', completed=1, fail_cause='mat_khung_FAKE', results_dir=folder, gate=None,
                 gate_sha256=rl.sha256_file(sp))                             # CC1-2 without the gate file
    assert (row.get('gate_file_sha256', ''), row.get('gate_so_do', '')) == ('', '')
    rl.summary(d)
    rl.summary(d, gate_file=gf)


def test_gt2_3_rows_without_campaign_are_not_checked_for_one_gain(ds):
    d, gf, tmp = ds
    _lost_plain(d, 'A-PID/G01', gains='kp_xy=1.0')
    _lost_plain(d, 'A-PID/G02', gains='kp_xy=2.0')
    p = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(p)
    for r in rows:                                                           # historic rows: no campaign, no gain set
        r.update(campaign='', gain_set_id='')
    rl._write_all(p, rl.TUNING_COLS, rows)
    rl.summary(d)


# ── J v6 section 5, the t_som case (CODE 19/11 from CODE_CAM; names fixed by GATE with CAM) ──────────────────

def _t_som_gate(t_som=8.0, g5_common_deg=9.0, g5_union_deg=9.0):
    """A floor gate of the t_som case: no position basis (G2-G4 undefined frames), G5 on [0, t_som] / [0, t_deadline]."""
    g = rl.floor_gate(rl.fake_gate(e_theta_deg=2.0))
    for c in ('g2', 'g3', 'g4'):
        blk = dict(q=None, lo=None, hi=None, n_undef=20)
        g[c].update(blk, state='chua_ket_luan')
        g[c]['chung'] = dict(blk)
    lo_c, lo_u = g5_common_deg - 1.0, g5_union_deg - 1.0
    g['g5']['chung'] = dict(q=g5_common_deg, lo=lo_c, hi=g5_common_deg + 1.0, n_undef=0)
    g['g5'].update(q=g5_union_deg, lo=lo_u, hi=g5_union_deg + 1.0, n_undef=0)
    g['g5']['state'] = rl.cond_state2(lo_c, lo_u, g5_union_deg + 1.0, 0, o1_gate.THRESHOLDS['g5'])
    g['g1'].update(t_done=[None, None], ca_t_som=True, t_som_s=t_som, state='chua_ket_luan', q='inconclusive')
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], g.get('required')))
    return g


def test_t_som_case_g1_chua_ket_luan_g5_on_its_common_domain():
    g = _t_som_gate()
    ev = rl.validate_gate(g, 'HW')
    assert g['g1']['state'] == 'chua_ket_luan' and g['g5']['state'] == 'khong_dat' and ev['outcome'] == 'khong_dat'
    g = _t_som_gate(g5_common_deg=5.0, g5_union_deg=9.0)        # a violation after t_som only: chua_ket_luan
    assert g['g5']['state'] == 'chua_ket_luan'
    rl.validate_gate(g, 'HW')
    cols = rl.gate_columns(g, 'a' * 64)
    assert cols['g1_ca_t_som'] == 'true' and cols['g1_t_som_s'] == repr(8.0)
    back = rl.gate_from_row(dict(cols, run_uid='X'))
    rl._recompute(back, 'HW')                                   # the logged row recomputes the same states


@pytest.mark.parametrize('edit, msg', [
    (lambda g: g['g1'].update(state='khong_dat', q='false'), 'state'),
    (lambda g: g['g1'].update(t_som_s=None), 't_som_s'),
    (lambda g: g['g1'].update(t_som_s=25.0), 't_som_s'),
    (lambda g: g['g1'].update(t_done=[10.0, None]), 't_done'),
    (lambda g: g['g1'].update(ca_t_som=False), 'only with ca_t_som'),
    (lambda g: g['g2'].update(q=0.02, lo=0.01, hi=0.03, n_undef=0, state='dat', chung=dict(q=0.02, lo=0.01, hi=0.03,
                                                                                       n_undef=0)), 'no position basis'),
])
def test_t_som_case_refusals(edit, msg):
    g = _t_som_gate()
    edit(g)
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], g.get('required')))
    with pytest.raises(rl.LogError, match=msg):
        rl.validate_gate(g, 'HW')


def test_t_som_s_without_the_case_refused():
    g = rl.floor_gate(rl.fake_gate())
    g['g1']['t_som_s'] = 5.0
    with pytest.raises(rl.LogError, match='only with ca_t_som'):
        rl.validate_gate(g, 'HW')


# ── Codex round 1 of code v6_C8 (GC6-8, GC6-12, GC6-13, GC6-15, GC6-16) ──────────────────────────────────────

def test_gc6_12_the_time_file_of_a_run_without_a_scored_node(ds):
    d, gf, tmp = ds
    g = _gio(tmp, 'kn12_gio', ok=True)
    p = _luoi(tmp, 'kn12', gio=g)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, results_dir=str(tmp), queries=rl.fake_queries(), gate_sha256=rl.sha256_file(p),
              gate_khong_nut=True, gate_path=p)
    with pytest.raises(rl.LogError, match='GC6-12'):
        end_with_trial(d, 'chua_ket_luan', **kw)                                 # no time file
    with pytest.raises(rl.LogError, match='GC6-12'):
        end_with_trial(d, 'chua_ket_luan', c8b_gio=_gio(tmp, 'other_gio', ok=True), **kw)
    row = end_with_trial(d, 'chua_ket_luan', c8b_gio=g, **kw)
    assert row['c8b_gio_sha256'] == rl.sha256_file(g)
    rl.summary(d)
    path = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(path)
    rows[-1]['gate_json_sha256'] = 'x'
    rl._write_all(path, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='KHONG_NUT|chua_ket_luan_khong_nut'):
        rl.summary(d)


@pytest.mark.parametrize('edit, msg', [
    (lambda x: x.pop('gate_v3'), 'has'),                                 # absent is not null
    (lambda x: x.update(outcome='hong_he_do'), 'outcome'),
    (lambda x: x.pop('outcome'), 'has'),
])
def test_gc6_12_one_validator_of_the_luoi_file(ds, edit, msg):
    d, gf, tmp = ds
    p = _luoi(tmp, 'v')
    with open(p, encoding='utf-8') as f:
        x = json.load(f)
    edit(x)
    with open(p, 'w', encoding='utf-8') as f:
        json.dump(x, f)
    with pytest.raises(rl.LogError, match=msg):
        rl.read_luoi_khong_nut(p)


def test_gc6_13_end_so_h_summary_for_a_run_without_a_scored_node(ds):
    d, gf, tmp = ds
    folder = str(tmp / 'kn13')
    os.makedirs(folder)
    g = _gio(folder, 'gio_a', ok=True)
    p = _luoi(folder, 'score', gio=g)                                   # the H0 scorer file of the run
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    row = end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=folder, queries=rl.fake_queries(),
                 gate_sha256=rl.sha256_file(p), gate_khong_nut=True, c8b_gio=g, gate_path=p)
    r = rl.so_h(d, row['run_uid'], rl.fake_score_final(folder, 0.8))      # below eps_H: outcome kept
    assert r['outcome_sau'] == 'chua_ket_luan'
    folder2 = str(tmp / 'kn13b')
    os.makedirs(folder2)
    g2 = _gio(folder2, 'gio_b', ok=True)
    p2 = _luoi(folder2, 'score', gio=g2)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    row2 = end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=folder2, queries=rl.fake_queries(),
                  gate_sha256=rl.sha256_file(p2), gate_khong_nut=True, c8b_gio=g2, gate_path=p2)
    # GC7-3: an H1 scoring without a node whose time file is another run's (not under the run folder) is refused
    h1_other = dict(json.load(open(p, encoding='utf-8')))
    with pytest.raises(rl.LogError, match='no time file'):
        rl.so_h(d, row2['run_uid'], rl.fake_score_final(folder2, 3.0, h1=h1_other, name='sf_x.json'))
    # ... and one whose time file reads another ESP32 log
    gx = json.load(open(g2, encoding='utf-8'))
    gx.update(name='gio_b_h1_other', sha256=dict(gx['sha256'], esp32='9' * 64))
    gpx = os.path.join(folder2, 'gio_b_h1_other.json')
    json.dump(gx, open(gpx, 'w', encoding='utf-8'))
    h1x = dict(json.load(open(p2, encoding='utf-8')), gio_sha256=rl.sha256_file(gpx))
    with pytest.raises(rl.LogError, match='another ESP32 log'):
        rl.so_h(d, row2['run_uid'], rl.fake_score_final(folder2, 3.0, h1=h1x, name='sf_y.json'))
    # the H1 time file of the same run (same ESP32 log)
    gh = json.load(open(g2, encoding='utf-8'))
    gh.update(name='gio_b_h1')
    gph = os.path.join(folder2, 'gio_b_h1.json')
    json.dump(gh, open(gph, 'w', encoding='utf-8'))
    h1 = dict(json.load(open(p2, encoding='utf-8')), gio_sha256=rl.sha256_file(gph))
    r2 = rl.so_h(d, row2['run_uid'], rl.fake_score_final(folder2, 3.0, h1=h1))   # above eps_H, H1 without a node
    assert r2['outcome_sau'] == 'chua_ket_luan'
    rl.summary(d)
    # GC6-12: the summary reads the c8b_luoi file again: another valid sha256 in c8b_gio_sha256 is refused
    path = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(path)
    rows[-1]['c8b_gio_sha256'] = 'a' * 64
    rl._write_all(path, rl.TUNING_COLS, rows)
    with pytest.raises(rl.LogError, match='GC6-12'):
        rl.summary(d)
    # GC7-4: a row of the writer before GC6-12 (no c8b_gio_sha256) is read again from its sources
    rows[-1]['c8b_gio_sha256'] = ''
    rl._write_all(path, rl.TUNING_COLS, rows)
    rl.summary(d)


def test_gc6_15_ca_t_som_null_refused():
    g = _t_som_gate()
    g['g1']['ca_t_som'] = None
    with pytest.raises(rl.LogError, match='true or false'):
        rl.validate_gate(g, 'HW')


def test_gc6_8_one_g5_domain_when_t_som_is_the_deadline():
    t_dl = _t_som_gate()['g1']['t_deadline']
    g = _t_som_gate(t_som=t_dl, g5_common_deg=5.0, g5_union_deg=9.0)   # the same domain [0, t_deadline], two numbers
    with pytest.raises(rl.LogError, match='differ'):
        rl.validate_gate(g, 'HW')
    rl.validate_gate(_t_som_gate(t_som=t_dl, g5_common_deg=9.0, g5_union_deg=9.0), 'HW')
    rl.validate_gate(_t_som_gate(t_som=t_dl - 1.0, g5_common_deg=5.0, g5_union_deg=9.0), 'HW')


def _t_som_grid(g1_nut, cat=None, g5_common_deg=5.0, t_som=8.0):
    g = _t_som_gate(t_som=t_som, g5_common_deg=g5_common_deg)
    g.update(version=o1_gate.GATE_VERSION_V1133, report_only=[], required=list(o1_gate.CONDS))  # grid: gate_v3.3, no mask
    n = len(g1_nut)
    g['luoi'] = dict(format='luoi_v1', gio_sha256='cd' * 32, n_nut=n, d_dau_s=0.010, d_cuoi_s=0.010 + 0.001 * (n - 1),
                     buoc_max_s=0.001 if n > 1 else 0.0, nut_tam=n // 2, g1_nut=list(g1_nut), hong_nut=[False] * n,
                     cat_nut=list(cat or [False] * n), g1_state=rl.luoi_g1(g1_nut))
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], g.get('required')))
    return g


def test_gc6_8_t_som_on_a_grid():
    rl.validate_gate(_t_som_grid(['chua_ket_luan'] * 3), 'HW')         # G5 chua_ket_luan: the gate holds
    with pytest.raises(rl.LogError, match='by node'):                   # every node G1 chua_ket_luan (GC6-16)
        rl.validate_gate(_t_som_grid(['chua_ket_luan', 'dat', 'chua_ket_luan']), 'HW')
    with pytest.raises(rl.LogError, match='F18 \\(5\\)'):                # G5 khong_dat needs the node evidence
        rl.validate_gate(_t_som_grid(['chua_ket_luan'] * 3, g5_common_deg=9.0), 'HW')
    with pytest.raises(rl.LogError, match='F18 \(5\)'):                # one node read as several (CODE 19/11)
        rl.validate_gate(_t_som_grid(['chua_ket_luan'], g5_common_deg=9.0), 'HW')
    g = _t_som_gate(g5_common_deg=5.0)                                 # no grid, an exception before t1: no evidence
    g['g1'].update(cat_t1=True, t1=1.0)
    with pytest.raises(rl.LogError, match='F18 \(5\)'):
        rl.validate_gate(g, 'HW')
    t_dl = _t_som_gate()['g1']['t_deadline']
    with pytest.raises(rl.LogError, match='differ'):                    # one node, t_som = t_deadline: one domain
        rl.validate_gate(_t_som_grid(['chua_ket_luan'], g5_common_deg=5.0, t_som=t_dl), 'HW')


def test_gc6_16_an_old_log_read_after_migrate(ds):
    """A log written before the two t_som columns: migrate adds them empty; the old floor rows read as before."""
    d, gf, tmp = ds
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F08', '0.8', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    g = rl.floor_gate(_gate(gf, platform='HW', stage='screen', campaign='A-PID', th=7.4))   # G5 so_do dat by q
    end_with_trial(d, 'dat', completed=1, e_perp_max=0.02, results_dir=str(tmp), gate=g, gate_file=gf,
           queries=rl.fake_queries())
    path = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(path)
    old = [c for c in rl.TUNING_COLS if c not in ('g1_ca_t_som', 'g1_t_som_s')]
    rl._write_all(path, old, [{k: v for k, v in r.items() if k in old} for r in rows])
    with pytest.raises(rl.LogError):
        rl.summary(d)                                                   # the old header is not the current one
    assert rl.migrate(d)[rl.TUNING] == 'migrated'
    back = rl.read_rows(path)
    assert back[-1]['g1_ca_t_som'] == '' and back[-1]['g1_t_som_s'] == ''
    rl.summary(d, gate_file=gf)


def test_gc6_15_ca_t_som_checked_in_a_block_without_t_done():
    with pytest.raises(rl.LogError, match='true or false'):
        rl.gate_g1_fields({'ca_t_som': None}, 'HIL')


def test_gc6_12_end_reads_the_luoi_file_itself(ds):
    d, gf, tmp = ds
    g = _gio(tmp, 'kn_r3_gio', ok=True)
    p = _luoi(tmp, 'kn_r3', gio=g)
    other = _luoi(tmp, 'kn_r3_other', gio=g, st='cham', n=1, gate={'version': 'gate_v3.3'})
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    kw = dict(completed=1, results_dir=str(tmp), queries=rl.fake_queries(), gate_sha256=rl.sha256_file(p),
              gate_khong_nut=True, c8b_gio=g)
    for path in (other, ''):                                            # a judged grid file / no file: the flag alone
        with pytest.raises(rl.LogError, match='GC6-12'):
            end_with_trial(d, 'chua_ket_luan', gate_path=path, **kw)


def test_gc8_1_end_needs_the_h0_file_under_results_dir(ds, tmp_path_factory):
    """GC8-1 (Codex round 3): the luoi file outside --results-dir (time file inside): refused before the row is
    written (the summary would not find it)."""
    d, gf, tmp = ds
    g = _gio(tmp, 'kn81_gio', ok=True)
    out = tmp_path_factory.mktemp('outside')
    p = _luoi(out, 'kn81', gio=g)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    with pytest.raises(rl.LogError, match='GC8-1'):
        end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=str(tmp), queries=rl.fake_queries(),
               gate_sha256=rl.sha256_file(p), gate_khong_nut=True, c8b_gio=g, gate_path=p)


def test_gc8_2_one_time_file_one_run_checked_on_the_sources(ds):
    """GC8-2 (Codex round 3): two rows on one H0 file and one time file, both c8b_gio_sha256 cells empty (rows of the
    writer before GC6-12): the summary compares the SHA read back from the sources."""
    d, gf, tmp = ds
    g = _gio(tmp, 'kn82_gio', ok=True)
    p = _luoi(tmp, 'kn82', gio=g)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=str(tmp), queries=rl.fake_queries(),
           gate_sha256=rl.sha256_file(p), gate_khong_nut=True, c8b_gio=g, gate_path=p)
    path = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(path)
    rows[-1]['c8b_gio_sha256'] = ''
    rl._write_all(path, rl.TUNING_COLS, rows + [dict(rows[-1], run_uid=rows[-1]['run_uid'] + '_dup')])
    with pytest.raises(rl.LogError, match='GC8-2'):
        rl.summary(d)


def test_gc9_10_end_applies_the_summary_rule(ds):
    """GC9-10 (Codex round 4): an old F11 row with an empty c8b_gio_sha256 cell; end of a new run on the same H0 file
    and time file is refused (the summary would refuse the log just written)."""
    d, gf, tmp = ds
    g = _gio(tmp, 'kn910_gio', ok=True)
    p = _luoi(tmp, 'kn910', gio=g)
    kw = dict(completed=1, results_dir=str(tmp), queries=rl.fake_queries(), gate_sha256=rl.sha256_file(p),
              gate_khong_nut=True, c8b_gio=g, gate_path=p)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    end_with_trial(d, 'chua_ket_luan', **kw)
    path = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(path)
    rows[-1]['c8b_gio_sha256'] = ''
    rl._write_all(path, rl.TUNING_COLS, rows)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    with pytest.raises(rl.LogError, match='GC8-2'):
        end_with_trial(d, 'chua_ket_luan', **kw)


def test_gc9_10_end_applies_the_summary_rule_the_other_way(ds):
    """GC9-10 (Codex lượt chung 2): an old F11 row with an empty c8b_gio_sha256 cell names (through its H0 file) a
    time file; a new kiem_gio_c8b row on that very file is refused by end, as the summary would."""
    d, gf, tmp = ds
    g = _gio(tmp, 'kn911_gio', ok=False)
    p = _luoi(tmp, 'kn911', gio=g)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=str(tmp), queries=rl.fake_queries(),
           gate_sha256=rl.sha256_file(p), gate_khong_nut=True, c8b_gio=g, gate_path=p)
    path = os.path.join(d, rl.TUNING)
    rows = rl.read_rows(path)
    rows[-1]['c8b_gio_sha256'] = ''
    rl._write_all(path, rl.TUNING_COLS, rows)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    with pytest.raises(rl.LogError, match='GC8-2'):
        rl.end(d, 'hong_he_do', completed=1, fail_cause=rl.C8B_GIO_FAIL, c8b_gio=g, results_dir=str(tmp),
               queries=rl.fake_queries(), esp32_log='kn911_gio_esp32.csv')


def test_gc7_3_h1_of_its_own_task_and_time_file(ds):
    """GC7-3 (Codex round 3): an H1 c8b_luoi file of another task, or naming the H0 time file, is refused."""
    d, gf, tmp = ds
    folder = str(tmp / 'kn73')
    os.makedirs(folder)
    g = _gio(folder, 'gio_a', ok=True)
    p = _luoi(folder, 'score', gio=g)
    rl.begin(d, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G01')
    rl.step(d, 'run')
    row = end_with_trial(d, 'chua_ket_luan', completed=1, results_dir=folder, queries=rl.fake_queries(),
                 gate_sha256=rl.sha256_file(p), gate_khong_nut=True, c8b_gio=g, gate_path=p)
    h1_same = dict(json.load(open(p, encoding='utf-8')))                  # the H0 time file
    with pytest.raises(rl.LogError, match='GC7-3'):
        rl.so_h(d, row['run_uid'], rl.fake_score_final(folder, 3.0, h1=h1_same, name='sf_a.json'))
    gh = dict(json.load(open(g, encoding='utf-8')), name='gio_a_h1')
    gph = os.path.join(folder, 'gio_a_h1.json')
    json.dump(gh, open(gph, 'w', encoding='utf-8'))
    h1_task = dict(json.load(open(p, encoding='utf-8')), gio_sha256=rl.sha256_file(gph), task='O1-F08')
    with pytest.raises(rl.LogError, match='GC7-3'):
        rl.so_h(d, row['run_uid'], rl.fake_score_final(folder, 3.0, h1=h1_task, name='sf_b.json'))


def test_gc6_14_a_fake_gate_is_no_c8_gate(ds):
    d, gf, tmp = ds
    with pytest.raises(rl.LogError, match='FAKE'):
        rl.read_gate_file(str(tmp / 'gate_c8.json'))
    assert rl.read_gate_file(str(tmp / 'gate_c8.json'), allow_fake=True).fake


def test_code_23_11_grid_so_do_at_the_middle_node_through_rq3_log(ds):
    """CODE 23/11 (2): a grid gate whose so_do G5 is decided at the middle node (q_so_do): validated, its row columns
    read back and recomputed; a node out of the grid, a lost node, a q above the grid maximum are refused."""
    d, gf, tmp = ds
    base = rl.floor_gate(_gate(gf, platform='HW', stage='screen', campaign='A-PID', th=7.4))
    g = _grid_gate(gf, ['dat'] * 3, base=base)
    # L197 (Liam 04/12, O1 v11.48 2b): the floor figure 8 has so_do G2-G5 (was ['g5'] at F08); G5 is the one edited
    sd = ('g2', 'g3', 'g4', 'g5')
    assert g['version'] == 'gate_v3.4' and g['so_do'] == list(sd)
    g['g5']['q'] = g['g5']['chung']['q'] = 7.4                  # the grid maxima
    g['g5']['q_so_do'] = dict(nut=1, q=7.2, q_chung=7.2)
    g['g5']['state'] = 'dat'
    g.update(o1_gate.evaluate_outcomes(g, g['decide'], None))
    rl.validate_gate(g, 'HW', sd)
    cols = rl.gate_columns(g, 'a' * 64)
    # L197: g2 is so_do too, so its node column is filled (was '')
    assert (cols['g5_so_do_nut'], cols['g5_so_do_q']) == ('1', repr(7.2)) and cols['g2_so_do_nut'] == '1'
    back = rl.gate_from_row(dict(cols, run_uid='X', trajectory='O1-F08'))
    assert back['g5']['q_so_do'] == dict(nut=1, q=7.2, q_chung=7.2)
    rl._recompute(back, 'HW', sd)
    for edit, msg in [(lambda x: x['g5']['q_so_do'].update(nut=3), 'q_so_do'),
                      (lambda x: x['luoi']['hong_nut'].__setitem__(1, True), 'q_so_do|lost|n_undef'),
                      (lambda x: x['g5']['q_so_do'].update(q=7.6), 'above q of the block'),      # SD1-3
                      (lambda x: x['g5']['q_so_do'].update(q=7.4 * (1 + 5e-10)), 'above q of the block'),   # SD2-2
                      (lambda x: x['g5'].update(state='chua_ket_luan'), 'so_do'),
                      # L197 04/12: a null node (no node scored) only when every grid node is lost
                      (lambda x: x['g5']['q_so_do'].update(nut=None, q=None, q_chung=None),
                       'null only when every grid node is lost')]:
        y = json.loads(json.dumps(g))
        edit(y)
        y.update(o1_gate.evaluate_outcomes(y, y['decide'], None))
        with pytest.raises(rl.LogError, match=msg):
            rl.validate_gate(y, 'HW', sd)
    # L197: g2-g5 are all so_do here, so the row is made to say so_do g5 only: the filled g2-g4 node columns are then
    # on conditions that are not so_do (was g3_so_do_nut='1' with so_do g5)
    with pytest.raises(rl.LogError, match='not so_do'):
        rl.gate_from_row(dict(cols, run_uid='X', trajectory='O1-F08', gate_so_do='g5'))
