"""S05 v3.48 regressions from the X3 review."""
import csv
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rq3_log as rl
import s05_final_table as table
from test_s05_final_table import GAIN7_FILE, LR, _table_ds, write_gain_file, write_run


def test_x3_1_subsecond_split_and_source_total(tmp_path):
    ds = str(tmp_path)
    start, end = '2026-11-20T09:00:00', '2026-11-20T09:00:01'
    row = rl.machine(ds, 'B-chung', 'PID', 'X', 'r', 100, .5, start, end, script_kind='S04')
    assert float(row['t_machine_s']) == .5
    rl.machine(ds, 'B-chung', 'LADRC', 'X', 'r', 200, .5, start, end, script_kind='S04')
    with pytest.raises(rl.LogError, match='controller/account'):
        rl.machine(ds, 'B-chung', '', 'X', 'r', 300, 1, start, end, script_kind='S04')
    with pytest.raises(rl.LogError, match='duplicate'):
        rl.machine(ds, 'B-chung', 'PID', 'X', 'r', 100, .5, start, end, script_kind='S04')
    rl.append_row(str(tmp_path / rl.TUNING), rl.TUNING_COLS, dict(row, run_uid='source:1', controller=''))
    with pytest.raises(rl.LogError, match='controller/account'):
        rl.summary(ds)


def test_x3_1_c9h_phase_totals_and_s3(tmp_path):
    ds = str(tmp_path / 'demo')
    summary = {r['campaign']: r for r in rl.demo(ds)}
    rows = rl.read_rows(str(Path(ds) / rl.TUNING))
    grouped = {(r['script_run_id'], r['campaign'], r['controller']): r for r in rows if r['script_run_id']}
    assert len(grouped) == 14                     # S03 4, S3 2, S04 8 (C9 (i))
    assert sum(float(r['t_machine_s']) for k, r in grouped.items() if k[0] == 'FAKE-S03') == pytest.approx(11221)
    assert sum(float(r['t_machine_s']) for k, r in grouped.items() if k[0] == 'FAKE-S3') == 1800
    assert all(k[1] == 'RQ2' for k in grouped if k[0] == 'FAKE-S3')
    assert summary['B-chung']['N_SIM_diagnostic'] == '7'
    with pytest.raises(rl.LogError, match='controller/account'):
        rl.machine_phases(ds, 'S3', 'bad-S3', 'r', [P1])


def test_c9_i_v3_51_phases_levels_hill_each_once(tmp_path):
    """S05 v3.51 8.1 C9 (i): the demo has the new S03 phases (sweep, W, screening into B; main design into
    RQ2), two GA budget levels and one hill climb; the summary adds every phase exactly once."""
    ds = str(tmp_path / 'demo')
    summary = {r['campaign']: r for r in rl.demo(ds)}
    rows = [r for r in rl.read_rows(str(Path(ds) / rl.TUNING)) if r['script_run_id']]
    s03 = {(r['campaign'], r['controller']): r for r in rows if r['script_run_id'] == 'FAKE-S03'}
    w = '2026-11-20T09:26:37..2026-11-20T09:31:37 PID 60/0 LADRC 60/0'          # the W phase
    design = '2026-11-20T10:22:38..2026-11-20T11:52:38 PID 2313/0 LADRC 2313/0'  # centre and two boxes
    for ctrl in ('PID', 'LADRC'):
        assert w in s03['B-chung', ctrl]['notes'] and w not in s03['RQ2', ctrl]['notes']
        assert design in s03['RQ2', ctrl]['notes'] and design not in s03['B-chung', ctrl]['notes']
    s04 = [r for r in rows if r['script_kind'] == 'S04']
    assert sorted((r['campaign'], r['script_run_id']) for r in s04) == sorted(
        (f'B-{c}', f'FAKE-S04:{p}') for c in ('PID', 'LADRC') for p in ('trial', 'muc1', 'muc2', 'leo_doi'))
    n = {(r['campaign'], r['script_run_id']): int(r['n_sim_evals']) for r in s04}
    assert all(n[f'B-{c}', 'FAKE-S04:muc2'] == 2 * n[f'B-{c}', 'FAKE-S04:muc1'] for c in ('PID', 'LADRC'))
    # each phase once: the machine seconds of every account add up to the whole fake machine time
    total = sum(float(summary[c]['T_machine_h']) for c in ('B-PID', 'B-LADRC', 'RQ2')) * 3600
    assert total == pytest.approx(23221, abs=2)
    for c in ('PID', 'LADRC'):
        mine = [r for r in rows if r['controller'] == c and r['campaign'] in ('B-chung', f'B-{c}')]
        assert int(summary[f'B-{c}']['N_SIM']) == sum(int(r['n_sim_evals']) for r in mine)
    assert int(summary['B-chung']['N_SIM']) == sum(int(r['n_sim_evals']) for r in s03.values()
                                                   if r['campaign'] == 'B-chung')
    rq2 = [r for r in rows if r['campaign'] == 'RQ2']
    assert int(summary['RQ2']['N_SIM']) == sum(int(r['n_sim_evals']) for r in rq2) == 7498


P1 = ('B-chung', '2026-11-20T09:00:00', '2026-11-20T09:10:00', '100', '200', '1', '2',
      'S03/run/console.txt:12-40', 'S03/run/sealed/notes.json:7')
P2 = ('RQ2', '2026-11-20T09:10:00', '2026-11-20T09:20:00', '50', '50', '0', '0',
      'S03/run/console.txt:41-60', 'S03/run/sealed/notes.json:9')


def test_x3_1_machine_phases_sources_in_every_row(tmp_path):
    # CODE 26/11: every typed number of machine-phases carries its source in the row
    rows = rl.machine_phases(str(tmp_path), 'S03', 'S03-R1', 'results/S03/R1', [P1, P2], 'quet')
    assert len(rows) == 4
    for r in rows:
        own = P1 if r['campaign'] == 'B-chung' else P2
        assert r['notes'].startswith(f'quet {rl.MANUAL} nguon pha {own[0]}: ')
        assert f'{own[1]}..{own[2]} PID {own[3]}/{own[5]} LADRC {own[4]}/{own[6]}' in r['notes']
        assert f'gio: {own[7]}; so: {own[8]}' in r['notes']
        other = P2 if own is P1 else P1
        assert other[7] not in r['notes'] and other[8] not in r['notes']
    on_disk = rl.read_rows(str(tmp_path / rl.TUNING))
    assert [r['notes'] for r in on_disk] == [r['notes'] for r in rows]


@pytest.mark.parametrize('i', [7, 8])
@pytest.mark.parametrize('bad', ['', '   ', 'a\nb', 'a\rb', None])
def test_x3_1_machine_phases_refuses_a_missing_source(tmp_path, i, bad):
    ph = list(P1)
    ph[i] = bad
    with pytest.raises(rl.LogError, match='source of the phase'):
        rl.machine_phases(str(tmp_path), 'S03', 'S03-R1', 'results/S03/R1', [tuple(ph)])
    assert not (tmp_path / rl.TUNING).exists()


def test_x3_1_machine_phases_refuses_a_second_import(tmp_path):
    ds = str(tmp_path)
    rl.machine_phases(ds, 'S03', 'S03-R1', 'results/S03/R1', [P1])
    before = (tmp_path / rl.TUNING).read_bytes()
    with pytest.raises(rl.LogError, match='duplicate script import'):
        rl.machine_phases(ds, 'S03', 'S03-R1', 'results/S03/R1', [P2])     # other phase, same script run
    assert (tmp_path / rl.TUNING).read_bytes() == before


def test_x3_1_machine_phases_needs_nine_fields(tmp_path):
    with pytest.raises(rl.LogError, match='9 fields'):
        rl.machine_phases(str(tmp_path), 'S03', 'S03-R1', 'results/S03/R1', [P1[:7]])


def test_x3_1_machine_phases_cli_takes_the_sources(tmp_path):
    ds = str(tmp_path)
    args = ['--dataset', ds, 'machine-phases', '--script-kind', 'S03', '--script-run-id', 'S03-R1',
            '--results-dir', 'results/S03/R1', '--phase', *P1]
    assert rl.main(args) == 0
    (row_pid, row_ladrc) = rl.read_rows(str(tmp_path / rl.TUNING))
    assert 'gio: S03/run/console.txt:12-40; so: S03/run/sealed/notes.json:7' in row_pid['notes']
    with pytest.raises(SystemExit):
        rl.main(['--dataset', str(tmp_path / 'x'), 'machine-phases', '--script-kind', 'S03', '--script-run-id', 'R',
                 '--results-dir', 'r', '--phase', *P1[:7]])


def test_x3_2_12b_is_budgeted_effort(tmp_path):
    ds = str(tmp_path)
    effort = ('2026-11-20', '09:00', '10:00')
    with pytest.raises(rl.LogError, match='12b.*hoc'):
        rl.effort(ds, *effort, campaign='A-PID', nhan='hoc', ghi_chu='12b lai')
    with pytest.raises(rl.LogError, match='12b'):
        rl.begin(ds, 'S', 'A-PID', 'HW', 'PID', '12b', '0.5', 'screen', gain_set='A-PID/G')
    rl.effort(ds, *effort, campaign='A-PID', ghi_chu='12b lai')
    a = rl.summary(ds)[0]
    assert (a['T_operator_h'], a['T_tune_no_hoc_h'], a['T_12b_h'], a['T_operator_no_12b_h'], a['N_HW_tune']) == (
        '1.000', '1.000', '1.000', '0.000', '0')


def test_x3_5_camera_score_schema_and_sha(tmp_path, monkeypatch):
    monkeypatch.setattr(rl, 'apply_moc', lambda rows, ds: rows)
    r = write_run(tmp_path, 'cam', 'HW', 'final', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .05)
    path = Path(r['results_dir']) / 'score.json'
    score = json.loads(path.read_text(encoding='utf-8'))
    score.pop('t_end', None)
    score.update(t_end_union=10.0, t0_log_us=score.get('t0_log_us', 300000))
    path.write_text(json.dumps(score), encoding='utf-8')
    r['gate_json_sha256'] = rl.sha256_file(str(path))
    ds = _table_ds(tmp_path, [r])
    runs, _ = LR(ds)
    assert runs[0]['values']['tv_duty'] == pytest.approx(4.0)
    with pytest.raises(ValueError, match='SHA-256'):
        table.read_run_score(dict(r, gate_json_sha256='0' * 64), ds, 'score.json')


def test_x3_5_real_c7_score_under_c8():
    root = Path('D:/CLAUDE_THESIS/05_DATA/results/C8')
    p = root / '2026-11-24_run06/c8b/T13_8728575/C8-L-F02-2_lai1/mot_nut/nut_012.json'
    if not p.is_file():
        pytest.skip('C8 camera score unavailable')
    row = dict(platform='HW', results_dir=str(p.parent), gate_json_sha256=rl.sha256_file(str(p)))
    score = table.read_run_score(row, str(p.parent), p.name)
    assert 't_end' not in score
    assert table.score_window(score, 'HW') == (score['t0_log_us'], score['t_end_union'], '')


def test_x3_6_envelope_and_gate_appendix(tmp_path):
    values, missing = table.run_values({'e_bao_max': -.08}, 'O1-K1', {})
    assert (values.get('e_bao_max'), values.get('e_bao_phys_max')) == (-.08, 0)
    r = dict(run_uid='r1', platform='HIL', controller='PID', condition='O1-K1', gain_set='A', outcome='dat',
             results_dir='', values=values, missing=missing, g4_q='.08', g4_lo='.07', g4_hi='.09', g4_state='dat')
    cells = table.write_table([r], str(tmp_path))
    e = next(c for c in cells if c['quantity'] == 'e_bao_max' and c['n_valid'])
    assert (e['n_planned'], e['n_g4_dat'], e['median']) == (5, 1, -.08)
    with (tmp_path / 'S05_final_runs.csv').open(encoding='utf-8', newline='') as f:
        appendix = next(csv.DictReader(f))
    assert [appendix[f'g4_{k}'] for k in ('q', 'lo', 'hi', 'state')] == ['.08', '.07', '.09', 'dat']
    assert 'r1: khong ap dung' in (tmp_path / 'S05_final_table.md').read_text(encoding='utf-8')


@pytest.mark.parametrize('bad', ['90', '100.5'])
def test_x3_7_duty_counts_interior_reset_or_fraction(bad):
    from test_s05_final_table import Log, zigzag

    log = Log()
    log.off(10)
    log.on(5, zigzag)
    active = [r for r in log.rows if r['run_active'] == '1']
    for r in active:
        r['dpwm_fl'] = '100'
    active[1]['dpwm_fl'] = bad
    tv = table.tv_duty_esp32(log.rows, .025, check_boot=False, check_gain_line=False)
    assert tv['tv_duty'] is None and 'dpwm_fl' in tv['reason']


def test_x3_8_table_reads_the_logged_queries(tmp_path):
    r = write_run(tmp_path, 'queries', 'HIL', 'final_hil', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    d = Path(r['results_dir'])
    for cf, cs, when in ((*rl.QUERY_FILE_COLS[:2], 'before'), (*rl.QUERY_FILE_COLS[2:], 'after')):
        p = (d / f'gain_query_{when}.txt').rename(d / f'archived_{when}.txt')
        r[cf], r[cs] = str(p), rl.sha256_file(str(p))
    ds = _table_ds(tmp_path, [r])
    assert len(LR(ds)[0]) == 1
    p.write_text('tampered', encoding='utf-8')
    with pytest.raises(ValueError, match='changed after'):
        LR(ds)


def test_x3_9_end_requires_trial_gain(tmp_path):
    ds = str(tmp_path)
    rl.begin(ds, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G')
    with pytest.raises(rl.LogError, match='judged tune run needs --gain-file'):
        rl.end(ds, 'dat', results_dir='missing', gate=rl.floor_gate(rl.fake_gate()), queries=rl.fake_queries())


def test_x3_9_summary_rechecks_trial_gain_and_legacy_firmware(tmp_path):
    ds = str(tmp_path / 'demo')
    rl.demo(ds)
    row = next(r for r in rl.read_rows(str(Path(ds) / rl.TUNING)) if r['run_uid'] == 'FAKE-A1:2')
    events = Path(row['results_dir']) / 'esp32.csv.events.txt'
    gf = rl.read_gate_file(str(Path(ds) / 'FAKE_gate_c8.json'), allow_fake=True)
    source = events.read_text(encoding='utf-8')
    events.write_text(source.replace('kp_xy=1.0', 'kp_xy=1.000001'), encoding='utf-8')
    with pytest.raises(rl.LogError, match='kp_xy'):
        rl.summary(ds, gate_file=gf)
    events.write_text('\n'.join(line.replace(',boot=4753dc47', '') if '#gain,' in line else line
                                for line in source.splitlines()), encoding='utf-8')
    with pytest.raises(rl.LogError, match='known legacy build'):
        rl.summary(ds, gate_file=gf)
    events.write_text(events.read_text(encoding='utf-8').replace('5bde4c55bf3a', '16702ff0e688'), encoding='utf-8')
    assert rl.summary(ds, gate_file=gf)


@pytest.mark.parametrize('replacement', [False, True])
def test_x3_10_table_checks_replacements_and_five_run_limit(tmp_path, replacement):
    rows = [write_run(tmp_path, f'r{i}', 'HIL', 'final_hil', 'PID', 'O1-K1', 'A-PID/G07', 'dat', .03)
            for i in range(2 if replacement else 6)]
    if replacement:
        rows[1]['replaces_run_uid'] = rows[0]['run_uid']
    with pytest.raises(ValueError, match='not a hong_he_do' if replacement else 'more than 5 valid'):
        LR(_table_ds(tmp_path, rows))


def test_x3_11_k_speed_and_n3_share_condition_key(tmp_path):
    with pytest.raises(rl.LogError, match='level 0.5'):
        rl.check_task('O1-K1', '0.2')
    rows = [dict(stage='final_hil', campaign='RQ2', gain_set_id='A-PID/G07', platform='HIL',
                 trajectory='O1-K1', speed_mps='0.5' if i < 3 else '0.50', run_uid=f'S:{i}',
                 run_outcome='hong_he_do') for i in range(4)]
    with pytest.raises(rl.LogError, match='stopped after 3'):
        rl._final_stops(rows)
    rl._check_replacements([rows[0], dict(rows[3], replaces_run_uid=rows[0]['run_uid'])])


def _old_slip(tmp_path, uid):
    """The clock columns of a counted kiem_gio_c8b row. M2 direction (i) (Liam 29/11): a count is recomputed from a
    real capture (test_x3_m2r); these tests check the rerun-stop rule only, with the count stubbed (_stub_count)."""
    return dict(fail_cause=rl.C8B_GIO_FAIL, dem_truot_kiem_gio='true', c8b_gio_sha256='3' * 64)


def _stub_count(monkeypatch):
    monkeypatch.setattr(rl, '_clock_slip', lambda r, ds: r.get('fail_cause') == rl.C8B_GIO_FAIL)


def test_x3_13_over_the_rerun_limit_only_post_freeze_or_explore(tmp_path, monkeypatch):
    _stub_count(monkeypatch)
    # enough kiem_gio_c8b refusals to stop the level (> C8B_RERUNS_MAX), but each set only after frozen_at (screen)
    # or in explore: neither is history of the block; the same refusals before frozen_at in screen do stop it
    ds = str(tmp_path)
    n = rl.C8B_RERUNS_MAX + 1
    common = dict(campaign='A-PID', platform='HW', trajectory='O1-F05', speed_mps='0.5', gain_set_id='A-PID/G')
    block = [dict(common, stage='confirm', block_id='B', run_uid=f'B:{i}', run_outcome='dat',
                  wall_end='2026-11-20T09:00:00') for i in range(2)]
    for r in block:
        rl.append_row(str(tmp_path / rl.SO_H), rl.SO_H_COLS, dict(run_uid=r['run_uid'], ghi_luc='2026-11-20T09:10:00'))

    def refused(stage, hour, tag):
        return [dict(common, stage=stage, run_uid=f'{tag}:{i}', run_outcome='hong_he_do',
                     wall_end=f'2026-11-20T{hour:02d}:{i:02d}:00', **_old_slip(tmp_path, f'{tag}:{i}')) for i in range(n)]

    frz = '2026-11-20T10:00:00'
    for extra in (refused('screen', 11, 'S'), refused('explore', 8, 'E')):
        assert rl.confirm_block_problem(block + extra, ds, 'A-PID', 'A-PID/G', frz, ['O1-F05']) is None
    why = rl.confirm_block_problem(block + refused('screen', 8, 'P'), ds, 'A-PID', 'A-PID/G', frz, ['O1-F05'])
    assert why and 'stopped after' in why


def test_x3_13_confirm_ignores_post_freeze_and_explore(tmp_path, monkeypatch):
    _stub_count(monkeypatch)
    ds = str(tmp_path)
    common = dict(campaign='A-PID', platform='HW', trajectory='O1-F05', speed_mps='0.5', gain_set_id='A-PID/G')
    runs = [dict(common, stage='confirm', block_id='B', run_uid=f'B:{i}', run_outcome='dat',
                 wall_end='2026-11-20T09:00:00') for i in range(2)]
    for r in runs:
        rl.append_row(str(tmp_path / rl.SO_H), rl.SO_H_COLS, dict(run_uid=r['run_uid'], ghi_luc='2026-11-20T09:10:00'))
    runs += [dict(common, stage='explore' if i < 2 else 'screen', run_uid=f'E:{i}', run_outcome='hong_he_do',
                  wall_end=f'2026-11-20T{9 if i < 2 else 11:02d}:00:00', **_old_slip(tmp_path, f'E:{i}')) for i in range(4)]
    assert rl.confirm_block_problem(runs, ds, 'A-PID', 'A-PID/G', '2026-11-20T10:00:00', ['O1-F05']) is None


def test_x3_14_final_requires_an_earlier_unique_freeze(tmp_path, monkeypatch):
    ds = str(tmp_path)
    import datetime as dt
    monkeypatch.setattr(rl, 'now', lambda: dt.datetime.fromisoformat('2026-11-20T09:00:00'))
    args = (ds, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'final')
    with pytest.raises(rl.LogError, match='needs a row'):
        rl.begin(*args, gain_set='A-PID/G')
    f = tmp_path / 'gain_X.json'
    f.write_text(json.dumps(GAIN7_FILE), encoding='utf-8')
    fr = rl.freeze(ds, 'A-PID', 'cham_tran_gio',
                   'A-PID/G', str(f), at='2026-11-20T09:01:00')
    with pytest.raises(rl.LogError, match='after frozen_at'):
        rl.begin(*args, gain_set='A-PID/G')
    rl.append_row(str(tmp_path / rl.FREEZE), rl.FREEZE_COLS, fr)
    with pytest.raises(rl.LogError, match='frozen twice'):
        rl.summary(ds)


def test_x3_15_same_account_and_numeric_checks_on_write_and_replay(tmp_path):
    ds = str(tmp_path)
    args = ('B-chung', 'PDI', 'X', 'r', 100, float('inf'), '2026-11-20', '2026-11-21')
    with pytest.raises(rl.LogError, match='controller'):
        rl.machine(ds, *args, script_kind='S04')
    with pytest.raises(rl.LogError, match='finite number'):
        rl.machine(ds, args[0], 'PID', *args[2:], script_kind='S04')
    p = str(tmp_path / rl.EFFORT)
    rl.append_row(p, rl.EFFORT_COLS, dict(chien_dich='A-PID', khoan='T_H', gio='1'))
    with pytest.raises(rl.LogError, match='exactly one'):
        rl.summary(ds)
    rl._write_all(p, rl.EFFORT_COLS, [dict(chien_dich='A-PID', gio='abc')])
    with pytest.raises(rl.LogError, match='gio.*finite'):
        rl.summary(ds)


@pytest.mark.parametrize('heading,missing', [(2., False), (None, True)])
def test_x3_18_so_h_requires_h1_for_heading_or_missing_quantity(tmp_path, heading, missing):
    ds = str(tmp_path / 'demo')
    rl.demo(ds)
    uid = 'FAKE-A1:3'
    original = next(r for r in rl.read_rows(str(Path(ds) / rl.SO_H)) if r['run_uid'] == uid)
    path = Path(original['score_final_file'])
    d = json.loads(path.read_text(encoding='utf-8'))
    cd = d['calib_drift']
    del cd['version']  # historical gop omitted both version and heading evidence
    cd['D_H_mm'] = .5
    path.write_text(json.dumps(d), encoding='utf-8')
    drift = {k: cd[k] for k in ('s0_session_sha256', 's1_session_sha256', 'D_H_mm', 'eps_H_mm', 'thieu_H1', 'vuot')}
    drift.update(kind='c7_calib_drift', version='c7_calib_drift_v2', tasks=['O1-F08'], tag_offset=[0, 0, 0],
                 k_start=None, D_H_vi_tri_mm=.5, D_H_huong_deg=heading, eps_H_huong_deg=1.,
                 trang_thai_vi_tri='so', trang_thai_huong='thieu' if missing else 'so', vuot_do_thieu=missing)
    run = next(r for r in rl.read_rows(str(Path(ds) / rl.TUNING)) if r['run_uid'] == uid)
    path.write_text(json.dumps(dict(d, calib_drift={**cd, **drift})), encoding='utf-8')
    assert rl.check_score_final(run, str(path), ds)[0] == 'chua_ket_luan'
    path.write_text(json.dumps(d), encoding='utf-8')
    drift_path = tmp_path / 'drift.json'
    drift_path.write_text(json.dumps(drift), encoding='utf-8')
    so = str(Path(ds) / rl.SO_H)
    rl._write_all(so, rl.SO_H_COLS, [r for r in rl.read_rows(so) if r['run_uid'] != uid])
    assert rl.main(['--dataset', ds, 'so-h', '--run-uid', uid, '--score-final', str(path),
                    '--drift', str(drift_path)]) == 0
    row = next(r for r in rl.read_rows(so) if r['run_uid'] == uid)
    assert (row['vuot'], row['vuot_do_thieu'], row['outcome_sau']) == (
        'true', str(missing).lower(), 'chua_ket_luan')
    assert row['D_H_huong_deg'] == ('' if missing else '2.0')
    assert rl.apply_so_h(rl.read_rows(str(Path(ds) / rl.TUNING)), ds)


@pytest.mark.parametrize('kind', ['S03', 'S3'])
def test_x3_1_round3_machine_requires_phases(tmp_path, kind):
    args = ('RQ2', 'PID', 'X', 'r', 1, 1, P1[1], P1[2])
    with pytest.raises(rl.LogError, match='machine-phases'):
        rl.machine(str(tmp_path), *args, script_kind=kind)
    flags = ('campaign', 'controller', 'script-run-id', 'results-dir', 'n-sim-evals', 't-machine-s',
             'wall-start', 'wall-end')
    cli = [x for k, v in zip(flags, args) for x in ('--' + k, str(v))]
    assert rl.main(['--dataset', str(tmp_path), 'machine', *cli, '--script-kind', kind]) != 0
    assert not (tmp_path / rl.TUNING).exists()


@pytest.mark.parametrize('ph,match', [(P1[:7] + ('x', P1[8]), 'source'), (P1, 'duplicate'),
                                    (P1[:8] + ('sealed/*.json:3',), 'source'),
                                    (P1[:8] + ('notes.json:9-4',), 'source')])
def test_x3_1_round3_phase_source_and_duplicate(tmp_path, ph, match):
    with pytest.raises(rl.LogError, match=match):
        rl.machine_phases(str(tmp_path), 'S03', 'X', 'r', [P1, ph])
    assert not (tmp_path / rl.TUNING).exists()


def test_x3_6_round3_hil_appendix_preserves_scorer_fields(tmp_path):
    r = write_run(tmp_path, 'r', 'HIL', 'final_hil', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    path = Path(r['results_dir']) / 'score.json'
    score = json.loads(path.read_text(encoding='utf-8'))
    gate = score['gate_v3']
    gate['g1'].update(t_done=[9.5], t_deadline=12., t1=None,
                      prog_before_t1=None, cond25_before_deadline=None)
    metrics = dict(e_trk_rms=.03, stop_dist_origin=.04, ds_min=-.01, n_upper_frames=3,
                   tv_duty_h7_1khz=8., sat_any_frac=.1)
    blocks = dict(start_pose=[.1, .2, .3], pi_period_steps=[2, 42], edge_map={'esp_pi_ppm': -2.1},
                  imu_noise={'seed': 17}, gate_v3=gate)
    path.write_text(json.dumps(dict(score, **metrics, **blocks)), encoding='utf-8')
    r.update(rl.gate_columns(gate, rl.sha256_file(str(path))))
    ds = _table_ds(tmp_path, [r])
    table.write_table(LR(ds)[0], str(tmp_path))
    with (tmp_path / 'S05_final_runs.csv').open(encoding='utf-8', newline='') as f:
        saved = next(csv.DictReader(f))
    assert {k: float(saved[k]) for k in metrics} == metrics
    assert {k: json.loads(saved[k]) for k in blocks} == blocks
    assert (saved['g1_t_done_1'], saved['g1_t_deadline']) == (r['g1_t_done_1'], r['g1_t_deadline'])
    assert float(saved['tv_duty']) == pytest.approx(4.)
    ds = _table_ds(tmp_path, [dict(r, g1_t_done_1='9.6')])
    with pytest.raises(ValueError, match='g1_t_done_1'):
        LR(ds)


@pytest.mark.parametrize('task', ['O1-F05', 'O1-K1'])
def test_x3_6_round3_appendix_covers_actual_hil_schema(tmp_path, task):
    from test_gate_v3_tools import H, write_frame_log, write_k_frame_log
    # No ESP32 edge mapping: this is a scored, lost HIL run. Its numbers still belong in the appendix.
    row = write_run(tmp_path, 'run', 'HIL', 'final_hil', 'PID', task, 'A-PID/G07', 'hong_he_do', .03)
    frames = str(tmp_path / 'frames.npz')
    if task == 'O1-F05':
        write_frame_log(frames, task)
    else:
        write_k_frame_log(frames, task, .02)
    score = H._json_safe(H.score(frames, task, allow_final_set=True))
    path = Path(row['results_dir']) / 'score.json'
    path.write_text(json.dumps(score), encoding='utf-8')
    row.update(rl.gate_columns(score['gate_v3'], rl.sha256_file(str(path))), fail_cause=rl.MAP_REFUSED)
    ds = _table_ds(tmp_path, [row])
    table.write_table(LR(ds)[0], str(tmp_path))
    with (tmp_path / 'S05_final_runs.csv').open(encoding='utf-8', newline='') as f:
        saved = next(csv.DictReader(f))
    for name, value in score.items():
        if type(value) in (float, int):
            assert float(saved[name]) == value, name
    assert json.loads(saved['gate_v3']) == score['gate_v3']


def test_x3_8_round3_end_and_summary_check_final_hil_boot(tmp_path):
    import s05_fake_runs as fr
    ds = str(tmp_path)
    d = tmp_path / 'run'
    fr.write_trial_gain(str(d), boot='abcd')
    rl.begin(ds, 'S', 'RQ2', 'HIL', 'PID', 'O1-F05', '.5', 'final_hil', gain_set='RQ2-INIT-PID/G1')
    kw = dict(results_dir=str(d), gate=rl.fake_gate())
    with pytest.raises(rl.LogError, match='boot'):
        rl.end(ds, 'dat', queries=rl.fake_queries('dcba', folder=ds), **kw)
    ep = d / 'esp32.csv.events.txt'
    events = ep.read_text(encoding='utf-8')
    ep.write_text('\n'.join(line.replace('boot=abcd', 'boot=dcba') if '#gain,' in line else line
                            for line in events.splitlines()), encoding='utf-8')
    with pytest.raises(rl.LogError, match='boot'):
        rl.end(ds, 'dat', queries=rl.fake_queries('abcd', folder=ds), **kw)
    ep.write_text(events, encoding='utf-8')
    rl.end(ds, 'dat', queries=rl.fake_queries('abcd', folder=ds), **kw)
    ep.write_text(events.replace('boot=abcd', 'boot=dcba'), encoding='utf-8')
    with pytest.raises(rl.LogError, match='boot'):
        rl.summary(ds)


def test_x3_8_round3_gain_send_saves_query_tx(monkeypatch, capsys, tmp_path):
    import gain_line_check as glc
    import gain_send
    import s05_fake_runs as fr
    gain = fr.sample_gain()
    ack = dict(gain['gains'], ctrl='PID', id='1', applied_n='1', mac='aa:bb', boot='ab', sha='123abc',
               env='pid', ok='1', tx='472')
    monkeypatch.setattr(gain_send, 'exchange', lambda *a: (ack, 1))
    assert gain_send.main(['--query', '--ip', 'localhost']) == 0
    reply = capsys.readouterr().out
    queries = []
    for i in (1, 2):
        path = tmp_path / f'query{i}.txt'
        path.write_text(glc.query_pc_line(i, i + .1) + reply, encoding='utf-8')
        queries.append(glc.read_query(str(path)))
    assert queries[0]['tx'] == '472'
    assert 'cung tx' in glc.query_problem(*queries, check_run_boot=False)


def test_x3_9_round3_trial_gain_write_and_replay(tmp_path):
    import s05_fake_runs as fr
    ds = str(tmp_path)
    d = tmp_path / 'run'
    path = fr.write_trial_gain(str(d), 'LADRC')
    args = (ds, 'S', 'B-LADRC', 'HIL', 'LADRC', 'O1-F05', '.5', 'hil_check')
    rl.begin(*args, gain_set='B-LADRC/G1', gains='wc_xy=9999')
    kw = dict(results_dir=str(d), gate=rl.fake_gate(), gain_file=path)
    with pytest.raises(rl.LogError, match='g_wc_xy'):
        rl.end(ds, 'dat', **kw)
    rl.cancel(ds)
    rl.begin(*args, gain_set='B-LADRC/G1', gains='wc_xy=2.00000001')
    r = rl.end(ds, 'dat', **kw)
    assert float(r['g_wo_xy']) == 6 and not r.get('g_kp_xy')
    assert rl.summary(ds)
    rl._write_all(str(tmp_path / rl.TUNING), rl.TUNING_COLS, [dict(r, g_wc_xy='9999')])
    with pytest.raises(rl.LogError, match='g_wc_xy'):
        rl.summary(ds)


@pytest.mark.parametrize('bad,match', [(dict(gain_file='missing.json'), 'not found'),
                                      (dict(gain_sha256='0' * 64), 'gain_sha256'),
                                      (dict(frozen_at='bad'), 'frozen_at'),
                                      (dict(frozen_at='2026-11-19'), 'frozen_at')])
def test_x3_14_round3_replay_each_freeze(tmp_path, bad, match):
    from test_s05_final_table import write_gains
    ds = str(tmp_path)
    rl.migrate(ds)
    write_gains(ds)
    p = str(tmp_path / rl.FREEZE)
    rl._write_all(p, rl.FREEZE_COLS, [dict(rl.read_rows(p)[0], **bad)])
    with pytest.raises(rl.LogError, match=match):
        rl.summary(ds)
    if 'frozen_at' in bad:
        with pytest.raises(ValueError, match=match):
            LR(ds)
    else:
        assert LR(ds)[0] == []


def test_x3_14_round3_begin_final_hil_requires_its_freeze(tmp_path):
    from test_s05_final_table import write_gains
    ds = str(tmp_path)
    args = (ds, 'S', 'RQ2', 'HIL', 'PID', 'O1-F05', '.5', 'final_hil')
    with pytest.raises(rl.LogError, match='needs a row'):
        rl.begin(*args, gain_set='A-PID/G07')
    write_gains(ds)
    with pytest.raises(rl.LogError, match='frozen'):
        rl.begin(*args, gain_set='A-PID/G999')
    assert not (tmp_path / rl.OPEN_RUN).exists()


def test_x3v2_1_round3_legacy_hours_are_reported_apart(tmp_path, capsys):
    ds = str(tmp_path)
    rl.append_row(str(tmp_path / rl.EFFORT), rl.EFFORT_COLS, dict(chien_dich='chua_biet', gio='1.17'))
    rl.effort(ds, '2026-11-20', '10:00', '11:00', khoan='C_chung')
    totals = {r['campaign']: float(r['T_operator_h']) for r in rl.summary(ds)}
    assert sum(totals.values()) == totals['C_chung'] == 1
    assert '1.17' in capsys.readouterr().err
    with pytest.raises(rl.LogError):
        rl.effort(ds, '2026-11-20', '10:00', '11:00', campaign='chua_biet')


@pytest.mark.parametrize('platform,stage', [('HIL', 'final_hil'), ('HW', 'final')])
@pytest.mark.parametrize('outcome,n,match', [('dat', 6, 'more than 5 valid'), ('hong_he_do', 4, 'stopped after 3')])
def test_x3v2_3_round3_initial_gain_one_cell(tmp_path, outcome, n, match, platform, stage):
    rows = [write_run(tmp_path, f'r{i}', platform, stage, 'PID', 'O1-F05', f'RQ2-INIT-PID/G{i % 2 + 1}',
                      outcome, .03) for i in range(n)]
    ds = _table_ds(tmp_path, rows[:-1])
    summary = {r['campaign']: r for r in rl.summary(ds)}
    field = 'n_valid' if outcome == 'dat' else 'stopped_n3'
    assert summary['RQ2-INIT-PID'][stage + '_O1-F05@0.5_' + field] == ('5' if outcome == 'dat' else '1')
    _table_ds(tmp_path, rows)
    with pytest.raises(rl.LogError, match=match):
        rl.summary(ds)
    with pytest.raises(ValueError, match=match):
        LR(ds)


def test_x3v2_3_round3_initial_cell_requires_the_run_account(tmp_path):
    row = write_run(tmp_path, 'run', 'HIL', 'final_hil', 'PID', 'O1-F05', 'RQ2-INIT-PID/G1', 'hong_he_do', .03)
    ds = _table_ds(tmp_path, [dict(row, campaign='A-PID')])
    with pytest.raises(ValueError, match='account RQ2'):
        LR(ds)
    row.update(stage='final', platform='HW', campaign='RQ2-INIT-PID', gain_set_id='RQ2-INIT-LADRC/G1')
    ds = _table_ds(tmp_path, [row])
    with pytest.raises(rl.LogError, match='does not belong'):
        rl.summary(ds)


@pytest.mark.parametrize('second_edge', [False, True])
def test_x3v2_4_round3_t0_must_match_unique_edge(second_edge):
    from test_s05_final_table import Log, zigzag
    log = Log()
    log.off(10)
    log.on(15, zigzag)
    active = [r for r in log.rows if r['run_active'] == '1']
    if second_edge:
        active[10]['run_active'] = '0'
    t0 = int(active[0 if second_edge else 1]['timestamp_us'])
    tv = table.tv_duty_esp32(log.rows, .05, t0_us=t0, check_gain_line=False, check_boot=False)
    assert tv['tv_duty'] is None
    assert ('run_active' if second_edge else 't0_log_us') in tv['reason']


def test_x3v2_4_round3_t0_needs_a_recorded_zero():
    from test_s05_final_table import Log, zigzag
    log = Log()
    log.off(10)
    log.on(15, zigzag)
    i = next(i for i, r in enumerate(log.rows) if r['run_active'] == '1')
    log.rows[i - 1]['run_active'] = ''
    tv = table.tv_duty_esp32(log.rows, .05, t0_us=int(log.rows[i]['timestamp_us']),
                             check_gain_line=False, check_boot=False)
    assert tv['tv_duty'] is None and 'run_active' in tv['reason']
    log.rows[i - 1].update(run_active='0', _segment='earlier boot')
    tv = table.tv_duty_esp32(log.rows, .05, t0_us=int(log.rows[i]['timestamp_us']),
                             check_gain_line=False, check_boot=False)
    assert tv['tv_duty'] is None and 'doan logger' in tv['reason']
    del log.rows[i - 1]['_segment']
    t0 = int(log.rows[i]['timestamp_us'])
    log.rows[i]['timestamp_us'] = f'{t0}.5'
    tv = table.tv_duty_esp32(log.rows, .05, t0_us=t0, check_gain_line=False, check_boot=False)
    assert tv['tv_duty'] is None and 'timestamp_us' in tv['reason']


def test_x3v2_7_round3_query_names_check_logged_pair(tmp_path):
    r = write_run(tmp_path, 'r', 'HIL', 'final_hil', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    ds = _table_ds(tmp_path, [r])
    args = ['table', '--dataset', ds, '--out', str(tmp_path / 'out'),
            '--query-before-name', 'gain_query_before.txt', '--query-after-name', 'gain_query_after.txt']
    assert table.main(args) == 0
    assert table.main(args[:-1] + ['gain_query_before.txt']) == 2
    other = Path(r['results_dir']) / 'copy'
    other.mkdir()
    (other / 'gain_query_before.txt').write_bytes(Path(r['query_before_file']).read_bytes())
    assert table.main(args[:5] + ['--query-before-name', 'copy/gain_query_before.txt']) == 2
    # A failed run can still name both answers. An explicit name must agree with any bound answer.
    r.update(run_outcome='hong_he_do', fail_cause='loi_ban')
    r.update({k: '' for k in rl.GATE_COLS})
    rl._write_all(str(Path(ds) / rl.TUNING), rl.TUNING_COLS, [r])
    assert table.main(args) == 0
    assert table.main(args[:-1] + ['gain_query_before.txt']) == 2


def test_x3v2_8_round3_bench_log_end_migrate_summary_table(tmp_path):
    import s05_fake_runs as fr
    ds = str(tmp_path)
    old_cols = [c for c in rl.TUNING_COLS if c != 'esp32_log']
    old = dict(session_id='EXAMPLE', notes='old results')
    rl._write_all(str(tmp_path / rl.TUNING), old_cols, [old])
    assert rl.migrate(ds)[rl.TUNING] == 'migrated'
    migrated, = rl.read_rows(str(tmp_path / rl.TUNING))
    assert (migrated['esp32_log'], migrated['notes']) == ('', 'old results')
    for stage, campaign, gs in [('hil_check', 'B-PID', 'B-PID/G1'), ('final_hil', 'RQ2', 'RQ2-INIT-PID/G1')]:
        d = tmp_path / stage
        d.mkdir()
        gain = fr.sample_gain()
        before, after = fr.write_final_run(str(d), 'HIL', gain, score_extra=dict(outcome='dat', gate_v3=rl.fake_gate()))
        gf = fr.write_gain_file(str(d / 'gain_trial.json'), gain)
        (d / 'pi').mkdir()
        for suffix in ['', '.events.txt']:
            (d / ('esp32.csv' + suffix)).rename(d / ('pi/F05-PID.csv' + suffix))
        rl.begin(ds, 'S', campaign, 'HIL', 'PID', 'O1-F05', '.5', stage, gain_set=gs)
        args = ['--dataset', ds, 'end', '--outcome', 'dat', '--gate-json', str(d / 'score.json'),
                '--results-dir', str(d), '--esp32-log', 'pi/F05-PID.csv', '--gain-file', gf]
        if stage == 'final_hil':
            args += ['--query-before', before, '--query-after', after]
        assert rl.main(args) == 0
    rows = rl.live_rows(rl.read_rows(str(tmp_path / rl.TUNING)))
    assert all(r['esp32_log'].replace('\\', '/').endswith('pi/F05-PID.csv') for r in rows)
    assert rl.summary(ds)
    assert LR(ds, init_gain={'PID': gf})[0][0]['values']['tv_duty'] is not None
    # A default-named copy cannot stand in for the logged events, on either reader.
    d = tmp_path / 'final_hil'
    for suffix in ('', '.events.txt'):
        (d / ('esp32.csv' + suffix)).write_bytes((d / ('pi/F05-PID.csv' + suffix)).read_bytes())
    (d / 'pi/F05-PID.csv.events.txt').unlink()
    with pytest.raises(rl.LogError, match='events'):
        rl.summary(ds)
    with pytest.raises(ValueError, match='events'):
        LR(ds, init_gain={'PID': gf})
    (tmp_path / 'hil_check/pi/F05-PID.csv.events.txt').unlink()
    with pytest.raises(rl.LogError, match='events'):
        rl.check_trial_gain(rows[0], ds)


def test_x3v2_9_round3_freeze_and_final_same_second(tmp_path, monkeypatch):
    import datetime as dt
    ds = str(tmp_path)
    t = dt.datetime(2026, 11, 20, 9, 0, 0, 123456)
    clock = iter([t, t + dt.timedelta(microseconds=1)])
    monkeypatch.setattr(rl, 'now', lambda: next(clock))
    p = tmp_path / 'gain_PID.json'
    p.write_text(json.dumps(GAIN7_FILE), encoding='utf-8')
    frozen = rl.freeze(ds, 'A-PID', 'het_ung_vien', 'A-PID/G1', str(p))
    run = rl.begin(ds, 'S', 'A-PID', 'HW', 'PID', 'O1-F05', '.5', 'final', gain_set='A-PID/G1')
    assert (frozen['frozen_at'], run['row']['wall_start']) == (t.isoformat(), t.replace(microsecond=123457).isoformat())


@pytest.mark.parametrize('run_id,folder,spec', [('R1', 'results/S03/R1', 'S03'), ('R1', 'results/S3/R1', 'S3'),
                                                ('S03X', 'r', 'S03')])
def test_x3_1_round4_machine_without_kind(tmp_path, run_id, folder, spec):
    result = tmp_path / folder
    result.mkdir(parents=True)
    (result / 'meta.yaml').write_text(f'spec: {spec} v8\n', encoding='utf-8')
    args = ['--dataset', str(tmp_path), 'machine', '--campaign', 'RQ2', '--controller', 'PID',
            '--script-run-id', run_id, '--results-dir', folder, '--n-sim-evals', '300',
            '--t-machine-s', '600', '--wall-start', P1[1], '--wall-end', P1[2]]
    assert rl.main(args) != 0
    assert not (tmp_path / rl.TUNING).exists()


@pytest.mark.parametrize('previous', [False, True])
def test_x3_1_round4_phase_cannot_be_charged_twice(tmp_path, previous):
    ds = str(tmp_path)
    phases = [('RQ2', *P1[1:])]
    if previous:
        rl.machine_phases(ds, 'S03', 'R1', 'results/S03/R1', [P1, P2])
    else:
        phases.insert(0, P1)
    rows = rl.read_rows(str(tmp_path / rl.TUNING))
    with pytest.raises(rl.LogError, match='duplicate phase'):
        rl.machine_phases(ds, 'S03', 'R2', 'results/S03/R2', phases)
    assert rl.read_rows(str(tmp_path / rl.TUNING)) == rows


def test_x3_1_round5_machine_reads_run_spec(tmp_path):
    folder = tmp_path / 'results/S03Run01'
    folder.mkdir(parents=True)
    (folder / 'meta.yaml').write_text('spec: S03 v8 (S03 DOE)\n', encoding='utf-8')
    with pytest.raises(rl.LogError, match='machine-phases'):
        rl.machine(str(tmp_path), 'RQ2', 'PID', 'R1', 'results/S03Run01', 300, 600, *P1[1:3])
    assert not (tmp_path / rl.TUNING).exists()


@pytest.mark.parametrize('layout', ['missing', 'sealed'])
def test_x3_1_round6_machine_results_dir(tmp_path, layout):
    run = tmp_path / 'results' / 'R1'
    folder = run / 'sealed'
    match = '--script-kind'
    if layout == 'sealed':
        folder.mkdir(parents=True)
        (run / 'meta.yaml').write_text('spec: S03 v8\n', encoding='utf-8')
        match = 'machine-phases'
    args = (str(tmp_path), 'RQ2', 'PID', 'R1', str(folder), 300, 600, *P1[1:3])
    with pytest.raises(rl.LogError, match=match):
        rl.machine(*args)
    assert not (tmp_path / rl.TUNING).exists()
    if layout == 'sealed':
        with pytest.raises(rl.LogError, match=match):
            rl.machine(*args, script_kind='S04')
    else:
        assert rl.machine(*args, script_kind='S04')['script_kind'] == 'S04'


@pytest.mark.parametrize('metadata', [b'# notes only\n', b'- old\n- format\n', b'\xff\xfe\xff'])
def test_x3v5_1_round6_machine_s04_metadata(tmp_path, metadata):
    folder = tmp_path / 'R1'
    folder.mkdir()
    (folder / 'meta.yaml').write_bytes(metadata)
    args = ['--dataset', str(tmp_path), 'machine', '--campaign', 'RQ2', '--controller', 'PID',
            '--script-run-id', 'R1', '--results-dir', 'R1', '--n-sim-evals', '300', '--t-machine-s', '600',
            '--wall-start', P1[1], '--wall-end', P1[2]]
    with pytest.raises(rl.LogError, match='--script-kind'):
        rl.machine(str(tmp_path), 'RQ2', 'PID', 'R1', 'R1', 300, 600, *P1[1:3])
    assert not (tmp_path / rl.TUNING).exists()
    assert rl.main(args + ['--script-kind', 'S04']) == 0
    row, = rl.read_rows(str(tmp_path / rl.TUNING))
    assert (row['script_kind'], row['t_machine_s'], row['n_sim_evals']) == ('S04', '600.0', '300')
    assert rl.summary(str(tmp_path))


def test_x3v4_1_round5_s04_under_s3(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    ds = tmp_path / 'dataset'
    ds.mkdir()
    folder = Path('results/cache/S3/S04/R1')
    folder.mkdir(parents=True)
    (folder / 'meta.yaml').write_text('spec: "S04 v6"\ns03_run: results/S03/R1\n', encoding='utf-8')
    for run_id in ('S04-R1', 'S03X'):
        row = rl.machine(str(ds), 'RQ2', 'PID', run_id, str(folder), 300, 600, *P1[1:3])
        assert row['script_run_id'] == run_id


@pytest.mark.parametrize('previous', [False, True])
@pytest.mark.parametrize('alias', ['dot', 'absolute', 'locator'])
def test_x3_1_round5_same_phase_citations(tmp_path, monkeypatch, previous, alias):
    monkeypatch.chdir(tmp_path)
    ds = tmp_path / 'dataset'
    ds.mkdir()
    (ds / 'console.txt').touch()
    (ds / 'counts.txt').touch()
    refs = ('./console.txt@09:00:00.100', './counts.txt:7-7')
    if alias == 'dot':
        other = (refs[0][2:], refs[1])
    elif alias == 'absolute':
        other = (f'{ds / "console.txt"}@09:00:00.100', 'dataset/counts.txt:7-7')
    else:
        other = ('./console.txt:09:00:00.1', './counts.txt:7')
    original = (*P1[:7], *refs)
    duplicate = ('RQ2', *P1[1:7], *other)
    phases = [duplicate]
    if previous:
        rl.machine_phases(str(ds), 'S03', 'first', 'r', [original, P2])
    else:
        phases.insert(0, original)
    before = rl.read_rows(ds / rl.TUNING)
    with pytest.raises(rl.LogError, match='duplicate phase'):
        rl.machine_phases(str(ds), 'S03', 'second', 'r', phases)
    assert rl.read_rows(ds / rl.TUNING) == before
    different = (*duplicate[:8], './counts.txt:7-8')
    assert rl.machine_phases(str(ds), 'S03', 'distinct', 'r', [different] if previous else [original, different])


def _begin_final(ds, row):
    rl.begin(ds, 'S', row['campaign'], row['platform'], row['controller'], row['trajectory'],
             row['speed_mps'], row['stage'], gain_set=row['gain_set_id'])


def _final_evidence(row):
    import gain_line_check as glc
    d = Path(row['results_dir'])
    return dict(results_dir=str(d), gate=rl.read_gate_json(str(d / 'score.json')),
                gate_sha256=row['gate_json_sha256'],
                queries=tuple(glc.read_query(row[k]) for k in rl.QUERY_FILE_COLS[::2]))


@pytest.mark.parametrize('plat,stage,file', [('HW', 'final', 'esp32.csv.events.txt'),
                                            ('HIL', 'final_hil', 'gain_ack.txt')])
def test_x3_8_round4_boot_agrees_on_write_and_replay(tmp_path, plat, stage, file):
    row = write_run(tmp_path, 'r', plat, stage, 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    ds = _table_ds(tmp_path, [row])
    p = Path(row['results_dir']) / file
    p.write_text(p.read_text().replace('boot=4753dc47', 'boot=abcd'), encoding='utf-8')
    _begin_final(ds, row)
    before = (Path(ds) / rl.TUNING).read_bytes()
    with pytest.raises(rl.LogError, match='boot'):
        rl.end(ds, 'dat', **_final_evidence(row))
    assert (Path(ds) / rl.TUNING).read_bytes() == before and rl._load_open(ds)
    with pytest.raises(rl.LogError, match='boot'):
        rl.summary(ds)
    with pytest.raises(ValueError, match='boot'):
        LR(ds)


@pytest.mark.parametrize('ref', ['absolute', 'relative'])
def test_x3v3_1_round4_log_must_belong_to_run(tmp_path, ref):
    row = write_run(tmp_path, 'first', 'HIL', 'hil_check', 'PID', 'O1-F05', 'B-PID/G1', 'dat', .03)
    d = tmp_path / 'second'
    d.mkdir()
    from test_s05_final_table import write_gain_file
    gf = write_gain_file(tmp_path / 'gain.json')
    log = str(tmp_path / 'first/esp32.csv') if ref == 'absolute' else '../first/esp32.csv'
    ds = str(tmp_path)
    _begin_final(ds, row)
    kw = dict(gate=rl.fake_gate(), results_dir=str(d), gain_file=gf)
    with pytest.raises(rl.LogError, match='results_dir'):
        rl.end(ds, 'dat', esp32_log=log, **kw)
    (d / 'pi').mkdir()
    for suffix in ('', '.events.txt'):
        (d / ('pi/capture.csv' + suffix)).write_bytes((tmp_path / ('first/esp32.csv' + suffix)).read_bytes())
    inside = str(d / 'pi/capture.csv') if ref == 'absolute' else 'pi/capture.csv'
    saved = rl.end(ds, 'dat', esp32_log=inside, **kw)
    assert rl.summary(ds)
    rl._write_all(str(tmp_path / rl.TUNING), rl.TUNING_COLS, [dict(saved, esp32_log=log)])
    with pytest.raises(rl.LogError, match='results_dir'):
        rl.summary(ds)


@pytest.mark.parametrize('plat,stage', [('HW', 'final'), ('HIL', 'final_hil')])
def test_x3_14_round4_reject_wrong_account_at_each_entry(tmp_path, plat, stage):
    row = write_run(tmp_path, 'r', plat, stage, 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    wrong = dict(row, campaign='RQ2' if plat == 'HW' else 'B-PID', wall_start='2026-11-18T09:00:00')
    ds = _table_ds(tmp_path, [wrong])
    for read, error in ((rl.summary, rl.LogError), (LR, ValueError)):
        with pytest.raises(error, match='(belong|account RQ2)'):
            read(ds)
    with pytest.raises(rl.LogError, match='(belong|account RQ2)'):
        _begin_final(ds, wrong)
    _begin_final(ds, row)
    opened = rl._load_open(ds)
    opened['row']['campaign'] = wrong['campaign']
    rl._save_open(ds, opened)
    with pytest.raises(rl.LogError, match='(belong|account RQ2)'):
        rl.end(ds, 'dat', **_final_evidence(row))


@pytest.mark.parametrize('plat,stage', [('HW', 'final'), ('HIL', 'final_hil')])
@pytest.mark.parametrize('prior,n,reason', [('dat', 5, 'more than 5'), ('hong_he_do', 3, 'stopped after 3')])
def test_x3v2_3_round4_end_checks_projected_log(tmp_path, plat, stage, prior, n, reason):
    ds = str(tmp_path)
    row = write_run(tmp_path, 'r', plat, stage, 'PID', 'O1-F05', 'RQ2-INIT-PID/G3', 'dat', .03)
    history = [write_run(tmp_path, f'past{i}', plat, stage, 'PID', 'O1-F05', f'RQ2-INIT-PID/G{i % 2 + 1}',
                         prior, .03) for i in range(n)]
    if prior == 'hong_he_do':
        _begin_final(ds, row)  # A stop revealed while the run is open must still block end.
    p = tmp_path / rl.TUNING
    rl._write_all(str(p), rl.TUNING_COLS, history)
    if prior == 'dat':
        _begin_final(ds, row)  # Five valid runs already in the cell when the operator starts /G3.
    before = p.read_bytes()
    with pytest.raises(rl.LogError, match=reason):
        rl.end(ds, 'dat', **_final_evidence(row))
    assert p.read_bytes() == before and rl._load_open(ds)


@pytest.mark.parametrize('platform,stage', [('SIM', 'final_hil'), ('HW', 'final_hil'),
                                            ('SIM', 'final'), ('HIL', 'final')])
def test_x3v2_3_round5_begin_platform(tmp_path, platform, stage):
    campaign = 'RQ2' if stage == 'final_hil' else 'RQ2-INIT-PID'
    assert rl.main(['--dataset', str(tmp_path), 'begin', '--session', 'S', '--platform', platform,
                    '--stage', stage, '--campaign', campaign, '--controller', 'PID', '--task', 'O1-F05',
                    '--speed', '.5', '--gain-set', 'RQ2-INIT-PID/G0']) != 0
    assert not rl._load_open(str(tmp_path))


@pytest.mark.parametrize('prior,n', [('dat', 5), ('hong_he_do', 3)])
def test_x3v2_3_round5_sim_cannot_extend_hil_cell(tmp_path, prior, n):
    args = ('HIL', 'final_hil', 'PID', 'O1-F05', 'RQ2-INIT-PID/G0')
    row = write_run(tmp_path, 'new', *args, 'dat', .03)
    history = [write_run(tmp_path, f'past{i}', *args, prior, .03) for i in range(n)]
    ds = _table_ds(tmp_path, history)
    wrong = dict(row, platform='SIM')
    rl._save_open(ds, dict(row=wrong, segments=[], current=None, paused_from=None))
    path = Path(ds) / rl.TUNING
    before = path.read_bytes()
    with pytest.raises(rl.LogError, match='platform'):
        rl.end(ds, 'dat', **_final_evidence(row))
    assert path.read_bytes() == before and rl._load_open(ds)
    rl.append_row(str(path), rl.TUNING_COLS, wrong)
    for read, error in ((rl.summary, rl.LogError), (LR, ValueError)):
        with pytest.raises(error, match='platform'):
            read(ds)


def test_x3v3_2_round4_unused_freeze_file_only_blocks_summary(tmp_path):
    row = write_run(tmp_path, 'a', 'HW', 'final', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    ds = _table_ds(tmp_path, [row], frozen=(('A-PID', 'A-PID/G07'), ('B-PID', 'B-PID/G1')))
    (Path(ds) / 'gain_B-PID_G1.json').unlink()
    assert [r['run_uid'] for r in LR(ds)[0]] == ['a']
    with pytest.raises(rl.LogError, match='B-PID/G1.*not found'):
        rl.summary(ds)


def test_x3v3_3_round4_only_lock_a_checked_or_requested_log(tmp_path):
    row = write_run(tmp_path, 'r', 'HW', 'final', 'PID', 'O1-F05', 'RQ2-INIT-PID/G1', 'dat', .03)
    ds = str(tmp_path)
    _begin_final(ds, row)
    lost = rl.end(ds, 'hong_he_do', fail_cause='mat_khung', results_dir=row['results_dir'])
    assert not lost.get('esp32_log')
    # Old end recorded the default even for a lost run without a delivered capture.
    old = dict(lost, results_dir='lost_capture', esp32_log='esp32.csv')
    rl._write_all(str(tmp_path / rl.TUNING), rl.TUNING_COLS, [old])
    assert rl.summary(ds)
    d = Path(row['results_dir'])
    _begin_final(ds, row)
    (d / 'esp32.csv').rename(d / 'capture.csv')
    # The floor logger hasn't delivered a complete pair. Keep the run open for the retry.
    with pytest.raises(rl.LogError, match='esp32.csv'):
        rl.end(ds, 'dat', **_final_evidence(row))
    assert rl._load_open(ds)
    (d / 'esp32.csv.events.txt').rename(d / 'capture.csv.events.txt')
    saved = rl.end(ds, 'dat', **_final_evidence(row))
    assert saved.get('esp32_log') in (None, '', 'capture.csv')
    ds = _table_ds(tmp_path, [dict(row, esp32_log='')])
    runs, _ = table.load_runs(ds, 'score.json', 'capture.csv', init_gain={'PID': str(Path(ds) / 'gain_init_PID.json')})
    assert runs[0]['values']['tv_duty'] is not None


def test_x3v3_4_round4_lost_hil_score_found_by_sha(tmp_path):
    row = write_run(tmp_path, 'lost', 'HIL', 'final_hil', 'PID', 'O1-F05', 'A-PID/G07', 'hong_he_do', .03)
    d = Path(row['results_dir'])
    score = d / 'mapping_refused.json'
    score.write_text(json.dumps(dict(outcome='hong_he_do', gate_v3=None)), encoding='utf-8')
    row['gate_json_sha256'] = rl.sha256_file(str(score))
    ds = _table_ds(tmp_path, [row])
    for exists in (True, False):
        if not exists:
            (d / 'score.json').unlink()
        run, = LR(ds)[0]
        assert (run['run_uid'], run['outcome']) == ('lost', 'hong_he_do')
    score.unlink()
    with pytest.raises(ValueError, match='(SHA|sha256)'):
        LR(ds)


def test_x3v3_6_round4_manual_minutes_and_exact_freeze(tmp_path):
    ds = str(tmp_path)
    p = tmp_path / 'gain_PID.json'
    p.write_text(json.dumps(GAIN7_FILE), encoding='utf-8')
    rl.freeze(ds, 'A-PID', 'het_ung_vien', 'A-PID/G1', str(p), at='2026-11-20T09:00:00.123456')
    rl.effort(ds, '2026-11-20', '09:00', '09:01', campaign='A-PID')
    a = next(r for r in rl.summary(ds) if r['campaign'] == 'A-PID')
    assert a['T_tune_no_hoc_h'] == '0.000' and float(a['T_operator_h']) > 0
    rl.effort(ds, '2026-11-20', '08:59', '09:01', campaign='A-PID')
    with pytest.raises(rl.LogError, match='across the freeze'):
        rl.summary(ds)


@pytest.mark.parametrize('layout,name,task', [('floor', 'C8-P-F05-1_lai5', 'O1-F05'),
                                              ('lifted', 'pid_k1a', 'O1-K1'),
                                              ('bench', 'F05-PID', 'O1-F05')])
def test_x3v4_2_round5_session_paths(tmp_path, layout, name, task):
    ds = str(tmp_path)
    plat, stage = ('HIL', 'final_hil') if layout == 'bench' else ('HW', 'final')
    row = write_run(tmp_path, 'FAKE_session', plat, stage, 'PID', task, 'RQ2-INIT-PID/G1', 'dat', .03)
    d = Path(row['results_dir'])
    capture = Path('pi') / name if layout == 'floor' else Path('pi')
    (d / capture).mkdir(parents=True)
    csv_name = (capture / f'{name}.csv').as_posix()
    for suffix in ('', '.events.txt'):
        (d / ('esp32.csv' + suffix)).rename(d / (csv_name + suffix))
    sidecars = d / capture if layout == 'floor' else d
    (sidecars / f'{name}_sender.txt').write_text('FAKE sender')
    (d / capture / f'{name}_logger.txt').write_text('FAKE logger')
    if layout == 'lifted':
        (sidecars / f'{name}_gain_check.txt').write_text('{"ok":true}\n#ket_qua,ma=0\n')
    ack_name = (capture / f'{name}_gain_ack.txt').as_posix()
    (d / 'gain_ack.txt').rename(d / ack_name)
    write_gain_file(tmp_path / 'gain_init_PID.json')
    _begin_final(ds, row)
    gf, gate_kw = None, {}
    args = ['--dataset', ds, 'end', '--outcome', 'dat', '--gate-json', str(d / 'score.json'),
            '--results-dir', str(d), '--esp32-log', csv_name, '--query-before', row['query_before_file'],
            '--query-after', row['query_after_file']]
    if plat == 'HW':
        import s05_kiem_cuoi_plan as kc
        import gate_c8
        from test_s05_final_floor import fast_nut, so_file, so_inputs
        owner = row['campaign']
        sets = {o: dict(gain_set_id=o + '/G1', gain_file='gain_init_PID.json', gain_sha256='')
                for o in kc.OWNERS}
        seed = next(n for n in range(1000) if kc.order_cells(n, 'khoi_con')[0][2:] == (owner, task))
        kc.write_plan(ds, 'real', sets, seed, {}, 'khoi_con', True)
        # The route record is checked against real-like files (KC1-6/7/9): a campaign run scored with the C8
        # gate file, and a fast route output (the node its ket_luan names) under the run's results_dir.
        gp = str(d / 'gate_c8.json')
        gate_c8.write_gate(gp, gate_c8.fake_gate(tuple(rl.FIG8)))
        gf = rl.read_gate_file(gp, allow_fake=True)
        gate_kw = dict(gate_file=gp, gate_file_fake=True)
        score = d / 'score.json'
        score.write_text(json.dumps(dict(json.loads(score.read_text()),
                                         gate_v3=rl.floor_gate(rl.fake_gate(gate_file=gf, level=task)))))
        nut = fast_nut(d, task)
        args += ['--gate-file', gp, '--gate-file-fake', '--plan-dir', ds]
        if layout == 'floor':
            args += ['--duong-cham', 'nhanh', '--ly-do', 'F']
            args[args.index('--gate-json') + 1] = str(nut)
        else:
            # A K run of block 1 judged doi_chung_K: the full chain, its fast node and the comparison file.
            pair = d / 'so.json'
            so_file(pair, dau_vao=so_inputs(d))
            args += ['--duong-cham', 'day_du', '--ly-do', 'doi_chung_K', '--file-so', str(pair),
                     '--diem-nhanh', str(nut)]
    assert rl.main(args) == 2
    assert rl.main(args + ['--gain-ack', ack_name]) == 0
    saved, = rl.read_rows(str(tmp_path / rl.TUNING))
    assert (saved['esp32_log'], saved['gain_ack_file']) == (csv_name, ack_name)
    if plat == 'HW':
        rl.so_h(ds, saved['run_uid'], rl.fake_score_final(str(d), .5, h0_name=(
            'nhanh/cham/mot_nut/nut.json' if layout == 'floor' else 'score.json')))
    assert rl.summary(ds, gate_file=gf)
    assert LR(ds, score_name='nhanh/cham/mot_nut/nut.json' if layout == 'floor' else 'score.json',
              **gate_kw)[0][0]['values']['tv_duty'] is not None
    # The successful default copy cannot replace the missing ACK actually logged for the run.
    (d / ack_name).rename(d / 'gain_ack.txt')
    with pytest.raises(rl.LogError, match=name + '_gain_ack'):
        rl.summary(ds, gate_file=gf)
    with pytest.raises(ValueError, match=name + '_gain_ack'):
        LR(ds, score_name='nhanh/cham/mot_nut/nut.json' if layout == 'floor' else 'score.json', **gate_kw)


def test_x3v4_2_round5_legacy_names(tmp_path):
    row = write_run(tmp_path, 'r', 'HW', 'final', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    row.pop('gain_ack_file', None)  # Original header, before ACK paths were recorded.
    ds = _table_ds(tmp_path, [row])
    d = Path(row['results_dir'])
    (d / 'pi').mkdir()
    for suffix in ('', '.events.txt'):
        (d / ('esp32.csv' + suffix)).rename(d / ('pi/capture.csv' + suffix))
    (d / 'gain_ack.txt').rename(d / 'ack_pid.txt')
    assert rl.main(['--dataset', ds, 'summary', '--esp32-name', 'pi/capture.csv',
                    '--gain-ack-name', 'ack_pid.txt']) == 0
    assert table.load_runs(ds, 'score.json', 'pi/capture.csv', 'ack_pid.txt')[0][0]['values']['tv_duty'] is not None


def test_x3v4_2_round5_ack_must_belong_to_run(tmp_path):
    row = write_run(tmp_path, 'r', 'HIL', 'final_hil', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
    outside = '../other_ack.txt'
    (Path(row['results_dir']) / 'gain_ack.txt').rename(tmp_path / 'other_ack.txt')
    ds = _table_ds(tmp_path, [row])
    _begin_final(ds, row)
    with pytest.raises(rl.LogError, match='results_dir'):
        rl.end(ds, 'dat', gain_ack=outside, **_final_evidence(row))
    rl._write_all(str(Path(ds) / rl.TUNING), rl.TUNING_COLS, [dict(row, gain_ack_file=outside)])
    with pytest.raises(rl.LogError, match='results_dir'):
        rl.summary(ds)
    with pytest.raises(ValueError, match='results_dir'):
        LR(ds)


@pytest.mark.parametrize('borrow', ['applied_n', 'same_path', 'copy'])
def test_x3v5_2_round6_session_ack(tmp_path, borrow):
    session = tmp_path / 'session'
    pi = session / 'pi'
    pi.mkdir(parents=True)
    rows = []
    for name in ('A', 'B'):
        row = write_run(session, name, 'HIL', 'final_hil', 'PID', 'O1-F05', 'A-PID/G07', 'dat', .03)
        source = Path(row['results_dir'])
        for suffix in ('.csv', '.csv.events.txt'):
            (source / ('esp32' + suffix)).rename(pi / (name + suffix))
        (source / 'gain_ack.txt').rename(pi / (name + '_gain_ack.txt'))
        (session / 'score.json').write_bytes((source / 'score.json').read_bytes())
        row.update(results_dir=str(session), esp32_log=f'pi/{name}.csv', gain_ack_file=f'pi/{name}_gain_ack.txt')
        rows.append(row)
    a, b = rows
    if borrow == 'copy':
        (pi / 'B_gain_ack.txt').write_bytes((pi / 'A_gain_ack.txt').read_bytes())
    else:
        b['gain_ack_file'] = 'pi/./A_gain_ack.txt'
    if borrow == 'applied_n':
        q = Path(b['query_before_file'])
        q.write_text(q.read_text().replace('applied_n=1', 'applied_n=2'))
        b['query_before_sha256'] = rl.sha256_file(str(q))
    ds = _table_ds(tmp_path, [a])
    _begin_final(ds, b)
    log = Path(ds) / rl.TUNING
    before = log.read_bytes()
    match = 'applied_n' if borrow == 'applied_n' else 'ACK'
    with pytest.raises(rl.LogError, match=match):
        rl.end(ds, 'dat', **_final_evidence(b), esp32_log=b['esp32_log'], gain_ack=b['gain_ack_file'])
    assert log.read_bytes() == before and rl._load_open(ds)
    # A mismatched counter alone must also fail replay, even if A was never logged.
    rl._write_all(str(log), rl.TUNING_COLS, [b] if borrow == 'applied_n' else rows)
    for read, error in ((rl.summary, rl.LogError), (LR, ValueError)):
        with pytest.raises(error, match=match):
            read(ds)


def test_x3v4_3_round5_lost_after_so_h(tmp_path):
    ds = str(tmp_path)
    row = write_run(tmp_path, 'r', 'HW', 'final', 'PID', 'O1-F05', 'RQ2-INIT-PID/G1', 'dat', .03)
    d = Path(row['results_dir'])
    score = d / 'score.json'
    h0 = json.loads(score.read_bytes())
    h0['khung_tuong_doi_v1'] = rl.fake_h_score_block(d, 'H0', row['trajectory'])
    score.write_text(json.dumps(h0), encoding='utf-8')
    row['gate_json_sha256'] = rl.sha256_file(score)
    rl._write_all(str(tmp_path / rl.TUNING), rl.TUNING_COLS, [row])
    h1 = dict(outcome='hong_he_do', khung_tuong_doi_v1=rl.fake_h_score_block(d, 'H1', row['trajectory']))
    rl.so_h(ds, 'r', rl.fake_score_final(str(d), 3., h1=h1))
    for name in ('gain_ack.txt', 'esp32.csv', 'esp32.csv.events.txt'):
        (d / name).unlink()
    assert LR(ds, init_gain={})[0][0]['outcome'] == 'hong_he_do'
    a = next(r for r in rl.summary(ds) if r['campaign'] == row['campaign'])
    assert a['final_O1-F05@0.5_invalid'] == '1' and int(a.get('final_O1-F05@0.5_n_valid', 0)) == 0
    Path(row['query_after_file']).write_text('changed')
    with pytest.raises(rl.LogError, match='sha256'):
        rl.summary(ds)


@pytest.mark.parametrize('end,hours', [('09:00:20', '0.006'), ('09:00:30.123456', '0.008')])
def test_x3v4_4_round5_effort_ends_by_freeze(tmp_path, end, hours):
    ds = str(tmp_path)
    gain = write_gain_file(tmp_path / 'gain_PID.json')
    rl.freeze(ds, 'A-PID', 'het_ung_vien', 'A-PID/G1', gain, at='2026-11-20T09:00:30.123456')
    rl.effort(ds, '2026-11-20', '09:00', end, campaign='A-PID')
    a = next(r for r in rl.summary(ds) if r['campaign'] == 'A-PID')
    assert a['T_operator_h'] == a['T_tune_no_hoc_h'] == hours
