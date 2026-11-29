"""X3 M2, direction (i) + P-A (Liam 29/11 at CODE, docs/archive/history_CODE.md line 3295; plan CLAUDE_THESIS
03_CODE/docs/2026-11-29_Ke_hoach_sua_X3_M2_huong_i_v1.md, items M2R-1 ... M2R-9). Each test fails on hil 78ce6d5 and
passes after the fix. Scope (Liam 29/11): the D1 slip counter guards against a wrong file and tool faults (a thesis tool run by its author). The
time files here are made by the c8b_gio CLI on a capture; a file of another run, version or frames is stood in for by
changing a field, to show what the old reader took without recomputing."""
import argparse
import glob
import hashlib
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import c8b_gio as G             # noqa: E402
import c8b_luoi                 # noqa: E402
import gate_c8 as GC            # noqa: E402
import rq3_log as rl            # noqa: E402
import test_x3_boot as TB       # noqa: E402
import test_x3cd_1_campaign as X                                   # noqa: E402
from test_x3cd_1_campaign import campaign, h0, td                  # noqa: E402,F401  (module fixtures)

requires_c8 = TB.requires_c8
OLD_BOOT = 'a8b0e9d6'          # the boot ID of the real capture C8-L-F02-1 (test_x3_boot.OLD)
NEW_BOOT = 'eb77128d'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(path, obj):
    Path(path).write_text(json.dumps(obj), encoding='utf-8')


def plain(tmp_path, *, slip=True, ops=()):
    """The whole real capture C8-L-F02-1 (no boot change, no operation) and its time file made by the CLI."""
    log = TB.copied(tmp_path)
    if slip:
        frames = TB.slipped_frames(tmp_path)
    else:
        frames = tmp_path / 'frames.csv'
        frames.write_bytes(TB.FRAMES.read_bytes())
    clock, g = TB.clock_file(log, frames, ops=ops)
    return log, frames, clock, g


def ledger(tmp_path):
    ds = tmp_path / 'ds'
    ds.mkdir()
    rl.migrate(str(ds))
    rl.begin(str(ds), 'S', 'A-LADRC', 'HW', 'LADRC', 'O1-F02', '0.2', 'screen', gain_set='A-LADRC/G01')
    return str(ds)


def end_slip(ds, tmp_path, clock, log, queries=True):
    qb, qa = rl.fake_queries(boot=OLD_BOOT)
    return rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), fail_cause=rl.C8B_GIO_FAIL,
                  c8b_gio=str(clock), esp32_log=log.name, queries=(qb, qa) if queries else None)


def counted(ds):
    # the column is written only for a campaign with a counted slip (O1 v11.37)
    return next(r for r in rl.summary(ds) if r['campaign'] == 'A-LADRC').get('san_gio_c8b_n', '0')


# ── M2R-1: P-A, a run with a boot ID change never counts ───────────────────────────────────────────────────────────

@requires_c8
def test_m2r1_boot_never_counts(tmp_path):
    log, _, _ = TB.joined(tmp_path, 100)
    clock, g = TB.clock_file(log, TB.slipped_frames(tmp_path))          # score.json: boot
    assert g['kiem_gio_d1']['trang_thai'] == 'truot'                    # a slip on the old-boot rows alone
    tb = g['kiem_gio_d1']['truoc_boot']
    assert g['dem_truot_kiem_gio'] is False and tb['co_boot'] and tb['t_boot_log_s'] is None
    ds = ledger(tmp_path)
    before, _ = rl.fake_queries(boot=OLD_BOOT)
    _, after = rl.fake_queries(boot=NEW_BOOT)
    row = rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), queries=(before, after),
                 fail_cause=rl.BOOT_FAIL, c8b_gio=str(clock), esp32_log=log.name)
    assert row['dem_truot_kiem_gio'] == 'false' and counted(ds) == '0'


@requires_c8
def test_m2r1_counted_file_with_boot_refused(tmp_path):
    log, _, _ = TB.joined(tmp_path, 100)
    clock, g = TB.clock_file(log, TB.slipped_frames(tmp_path))
    g['dem_truot_kiem_gio'] = True                                       # what the J5-9 writer wrote for this run
    write(clock, g)
    ds = ledger(tmp_path)
    before, _ = rl.fake_queries(boot=OLD_BOOT)
    _, after = rl.fake_queries(boot=NEW_BOOT)
    with pytest.raises(rl.LogError, match='P-A'):
        rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), queries=(before, after),
               fail_cause=rl.BOOT_FAIL, c8b_gio=str(clock), esp32_log=log.name)


# ── M2R-2: the count comes from the run recomputed, the time file is only compared ───────────────────────────────

def _faked_slip(g):
    """A time file of a passing run edited so that every self-declared field agrees with a D1 slip."""
    assert g['kiem_gio_d1']['trang_thai'] == 'dat' and not g['dem_truot_kiem_gio']
    g['kenh'][g['kenh_xet'][0]]['ok'] = False
    g['kiem_gio_d1'].update(trang_thai='truot', ghep_ok=False)
    g.update(ok=False, ket_luan='hong_he_do', dem_truot_kiem_gio=True)
    return g


@requires_c8
def test_m2r2_plain_slip_recomputed(tmp_path):
    log, _, clock, g = plain(tmp_path, slip=False)
    write(clock, _faked_slip(g))
    ds = ledger(tmp_path)
    with pytest.raises(rl.LogError, match='M2R-2'):
        end_slip(ds, tmp_path, clock, log)
    assert not rl.read_rows(str(Path(ds) / rl.TUNING))


@requires_c8
def test_m2r2_gate_same(tmp_path):
    log, _, clock, g = plain(tmp_path, slip=False)
    with pytest.raises(GC.GateFileError, match='M2R-2'):
        GC._m2(_faked_slip(g), [], 'file_gio', root=str(tmp_path), log_path=str(log))


# ── M2R-3: the operations come from the capture ─────────────────────────────────────────────────────────────────────

@requires_c8
def test_m2r3_ops_from_capture(tmp_path):
    log = TB.copied(tmp_path)
    clock, g = TB.clock_file(log, TB.slipped_frames(tmp_path), ops=())   # score.json states no operation
    assert g['dem_truot_kiem_gio'] is True
    # the capture of the run has an ultrasonic change line the time file (of another capture version) did not see
    events = TB.sidecar(log, '.events.txt')
    events.write_text(events.read_text(encoding='utf-8')
                      + f'2026-11-20T21:02:00.000000 #us,ev=change,boot={OLD_BOOT},on=1\n', encoding='utf-8')
    ds = ledger(tmp_path)
    with pytest.raises(rl.LogError, match='M2R-3'):
        end_slip(ds, tmp_path, clock, log)
    assert G.thao_tac_capture(str(log))[0] == ['khoa_sieu_am']


@requires_c8
def test_m2r3_score_ops_disagree_refused(tmp_path):
    log, _, _, g = plain(tmp_path)
    assert g['dem_truot_kiem_gio'] is True
    with pytest.raises(GC.GateFileError, match='M2R-3'):
        GC._m2(g, ['khoa_sieu_am'], 'file_gio', root=str(tmp_path), log_path=str(log))


# ── M2R-4: both sidecars of the capture are required ────────────────────────────────────────────────────────────────

@requires_c8
@pytest.mark.parametrize('suffix', ['.raw.jsonl', '.events.txt'])
def test_m2r4_missing_sidecar_refused(tmp_path, suffix):
    log, _, clock, g = plain(tmp_path)
    assert g['dem_truot_kiem_gio'] is True
    TB.sidecar(log, suffix).unlink()
    ds = ledger(tmp_path)
    with pytest.raises(rl.LogError, match='M2R-4'):
        end_slip(ds, tmp_path, clock, log)


# ── M2R-5: a counted slip needs the two boot queries ────────────────────────────────────────────────────────────────

@requires_c8
def test_m2r5_counted_slip_needs_queries(tmp_path):
    log, _, clock, _ = plain(tmp_path)
    ds = ledger(tmp_path)
    with pytest.raises(rl.LogError, match='M2R-5'):
        end_slip(ds, tmp_path, clock, log, queries=False)
    row = end_slip(ds, tmp_path, clock, log)
    assert row['dem_truot_kiem_gio'] == 'true' and counted(ds) == '1'


# ── M2R-6: an H1 lost to its clock check is a counted kiem_gio_c8b run, its loss recomputed ──────────────────────────

def _h1_lost(d, name, edit=None):
    h = d / name
    args = X.camera_inputs(h, d, d / 'H_z.json')
    clock = h / 'lost.json'
    assert X.cli(G, '--frames', h / 'frames.csv', '--esp32', d / 'esp32.csv', '--task', X.TASK, '--out', clock) == 0
    g = X.read(clock)
    if edit is not None:
        edit(g)
        X.put(clock, g)
    args += ['--lan-cham', 'H1', '--cung-buoi-12b', 'true', '--u-so', d / 'u_so.json',
             '--doan-buoi', d / 'kiem_cheo.json', d / 'tung_khung.json']
    rc = X.cli(c8b_luoi, '--gio', clock, '--frames', h / 'frames.csv', '--esp32', d / 'esp32.csv',
               '--sender', d / 'esp32.csv_sender.txt', '--hang-so', h / 'hang_so.json', '--gate-file', d / 'gate.json',
               '--out-dir', h / 'grid', *(f'--scorer-arg={v}' for v in args))
    return h, g, rc


@requires_c8
def test_m2r6_h1_clock_loss_counts(tmp_path):
    """The H1 time file the lost H1 grid names (gio_sha256) is a slip of the D1 check on the run's capture: so-h keeps
    kiem_gio_c8b and counts it, on the file recomputed. (The synthetic campaign of test_x3cd_1_campaign gives an H1
    loss that is no D1 slip, khong_kiem: that path keeps so_clip_h, test_x3v3_1_cli_h1_clock_loss.)"""
    log, _, clock, g = plain(tmp_path)
    assert g['kiem_gio_d1']['trang_thai'] == 'truot' and g['dem_truot_kiem_gio'] is True
    qb, qa = rl.fake_queries(boot=OLD_BOOT)
    r = dict(run_uid='S:1', trajectory='O1-F02', platform='HW', results_dir=str(tmp_path), esp32_log=log.name,
             boot_before=qb['boot'], boot_after=qa['boot'])
    cd = dict(h1_score=dict(trang_thai_luot='hong_he_do', nguon_nut=[], gio_sha256=sha(clock)))
    assert rl._h1_clock_count(r, cd, str(tmp_path)) is True
    assert rl._clock_slip(dict(r, fail_cause=rl.C8B_GIO_FAIL, **{rl.SO_H_GIO: True}), str(tmp_path)) is True
    # the H1 time file is compared with the run recomputed, never taken
    write(clock, dict(g, U_s=g['U_s'] + 0.01))
    cd['h1_score']['gio_sha256'] = sha(clock)
    with pytest.raises(rl.LogError, match='M2R-2'):
        rl._h1_clock_count(r, cd, str(tmp_path))


def test_m2r6_h1_loss_recomputed(campaign, h0, td):
    # the lost H1 time file edited to report a counted D1 slip: the old c8b_luoi built the lost grid from it
    def edit(g):
        assert g['kiem_gio_d1']['trang_thai'] != 'truot'
        g['kiem_gio_d1']['trang_thai'] = 'truot'
        g['dem_truot_kiem_gio'] = True

    _, _, rc = _h1_lost(campaign, 'm2r6_edit', edit=edit)
    assert rc == 2


@requires_c8
def test_m2r6_h1_ok_flipped_refused():
    out, _, _ = G.analyse(str(TB.FRAMES), str(TB.OLD), 'O1-F02')
    g = G._clean(out)
    assert g['ok'] is True and g['ket_luan'] == 'ok'
    g.update(ok=False, ket_luan='hong_he_do', sha256=dict(esp32=sha(TB.OLD), frames=sha(TB.FRAMES)))
    a = argparse.Namespace(task='O1-F02', lan_cham='H1', cung_buoi_12b='true', luot_id='R1', doan_buoi=('k', 't'),
                           u_so='u', frames=str(TB.FRAMES), esp32=str(TB.OLD))
    with pytest.raises(ValueError, match='recomputed'):
        c8b_luoi.clock_loss_identity(a, g, 'f' * 64)


# ── M2R-7: a start-up estimate that does not meet the scoring interval is a D1 slip ────────────────────────────────

@requires_c8
def test_m2r7_startup_mismatch_is_d1_slip(monkeypatch):
    real = G.startup

    def far(*a, **k):
        st = real(*a, **k)
        st.update(lo_s=1e9, hi_s=1e9)                                    # an estimate far from any offset
        return st

    monkeypatch.setattr(G, 'startup', far)
    out, _, _ = G.analyse(str(TB.FRAMES), str(TB.OLD), 'O1-F02')
    assert out['khoi_dong']['ket_qua'] == 'khong_nhat_quan'
    assert out['kiem_gio_d1']['trang_thai'] == 'truot' and out['dem_truot_kiem_gio'] is True
    assert out['ly_do_theo_loai']['kiem_gio_d1'] and not out['ly_do_theo_loai']['khac']


# ── M2R-8: no lich_su row; migrate only adds empty columns ──────────────────────────────────────────────────────────

def test_m2r8_lich_su_refused(tmp_path):
    ds = tmp_path / 'ds'
    ds.mkdir()
    path = str(ds / rl.TUNING)
    folder = tmp_path / 'luot_cu'
    folder.mkdir()
    clock = folder / 'c8b_gio.json'
    write(clock, dict(format=rl.C8B_GIO_FORMAT, task='O1-F02', ok=False, ket_luan='hong_he_do',
                      kiem_gio_d1=dict(trang_thai='truot'), dem_truot_kiem_gio=True,
                      sha256=dict(esp32='1' * 64, frames='2' * 64), FAKE=True))
    row = dict(session_id='CU', date='2026-11-20', platform='HW', controller='LADRC', trajectory='O1-F02', iter_no='1',
               run_uid='CU:1', campaign='A-LADRC', gain_set_id='A-LADRC/G01', speed_mps='0.2', stage='screen',
               results_dir=str(folder), completed='1', run_outcome='hong_he_do', fail_cause=rl.C8B_GIO_FAIL,
               wall_start='2026-11-20T09:00:00', wall_end='2026-11-20T09:05:00', c8b_gio_sha256=sha(clock))
    rl._write_all(path, [c for c in rl.TUNING_COLS if c != 'dem_truot_kiem_gio'], [row])
    assert rl.migrate(str(ds))[rl.TUNING] == 'migrated'
    row, = rl.read_rows(path)
    assert row['dem_truot_kiem_gio'] == ''
    for flag in ('', 'lich_su'):
        with pytest.raises(rl.LogError, match='M2R-8'):
            rl.check_c8b_rows([dict(row, dem_truot_kiem_gio=flag)], str(ds))


# ── M2R-9: no lock in the count; K is never a counted run ───────────────────────────────────────────────────────────

@requires_c8
def test_m2r9_lock_not_used_for_count(tmp_path):
    log = TB.copied(tmp_path)
    frames = tmp_path / 'frames.csv'
    frames.write_bytes(TB.FRAMES.read_bytes())
    lock = tmp_path / 'khoa.json'
    write(lock, dict(dai={'O1-F02': dict(width_s=[0.0, 0.0], gyro_minus_rv_s=[0.0, 0.0])}))
    score = tmp_path / 'score.json'
    write(score, dict(esp32_sha256=sha(log), frames_sha256=sha(frames), thao_tac=[]))
    clock = tmp_path / 'gio.json'
    assert G.main(['--frames', str(frames), '--esp32', str(log), '--score', str(score), '--task', 'O1-F02',
                   '--khoa', str(lock), '--out', str(clock)]) == 0
    g = json.loads(clock.read_bytes())
    assert g['kiem_gio_d1']['trong_dai_c8'] is False and g['dem_truot_kiem_gio'] is True
    with pytest.raises(GC.GateFileError, match='M2R-2'):
        GC._m2(g, [], 'file_gio', root=str(tmp_path), log_path=str(log))


@requires_c8
def test_m2r9_k_task_not_counted(tmp_path):
    _, _, clock, g = plain(tmp_path)
    write(clock, dict(g, task='O1-K1'))
    with pytest.raises(rl.LogError, match='M2R-9'):
        rl.read_c8b_gio(str(clock))


# ── R1 on the real C8 data (expected before the run: D1 dat, flag false, agrees with the stored gio.json) ───────────

REAL = Path('D:/CLAUDE_THESIS/05_DATA/results/C8/2026-11-20_run02')


@pytest.mark.skipif(not (REAL / 'c8b/T13/C8-L-F02-1/gio.json').exists(), reason='C8 run02 unavailable')
def test_m2r_r1_real_c8_run():
    clock = json.loads((REAL / 'c8b/T13/C8-L-F02-1/gio.json').read_bytes())
    found = {sha(p): p for p in glob.glob(str(REAL / '**/C8-L-F02-1/frames.csv'), recursive=True)}
    res = G.kiem_lai_luot(clock, str(REAL / 'pi/C8-L-F02-1.csv'), str(REAL), lambda s: found[s])
    G.doi_chieu(clock, res)
    assert (res['trang_thai'], res['dem'], res['thao_tac']) == ('dat', False, [])


def test_m2r_limit_sentence():
    assert 'chong nham file va loi cong cu' in G.GIOI_HAN_M2 and 'co y' not in G.GIOI_HAN_M2
    assert 'wrong file and tool faults' in rl._clock_slip.__doc__ and 'wrong file and tool faults' in GC._m2.__doc__



# ── Sol round 5 (X3V5-n), narrow fixes (CODE 30/11: fix narrow, stop) ────────────────────────────────────────────────

@requires_c8
def test_x3v5_1_cli_without_score_takes_the_boot_of_the_capture(tmp_path):
    log, _, _ = TB.joined(tmp_path, 100)
    clock = tmp_path / 'no_score.json'
    assert G.main(['--frames', str(TB.slipped_frames(tmp_path)), '--esp32', str(log), '--task', 'O1-F02',
                   '--out', str(clock)]) == 0
    g = json.loads(clock.read_bytes())
    assert g['kiem_gio_d1']['trang_thai'] == 'truot' and g['dem_truot_kiem_gio'] is False
    assert 'boot' in g['kiem_gio_d1']['truoc_boot']['thao_tac']


@requires_c8
def test_x3v5_2_gate_recomputes_a_startup_mismatch_kept_dat(tmp_path, monkeypatch):
    log, _, clock, g = plain(tmp_path, slip=False)
    real = G.startup

    def far(*a, **k):
        st = real(*a, **k)
        st.update(lo_s=1e9, hi_s=1e9)
        return st

    monkeypatch.setattr(G, 'startup', far)
    # the file of an older writer: the start-up mismatch recorded, the run kept dat / false
    old = dict(g, khoi_dong=dict(g['khoi_dong'], ket_qua='khong_nhat_quan'))
    with pytest.raises(GC.GateFileError, match='M2R-2'):
        GC._m2(old, [], 'file_gio', root=str(tmp_path), log_path=str(log))


@requires_c8
def test_x3v5_3_score_without_frames_sha_refused(tmp_path):
    log, _, clock, g = plain(tmp_path)
    score = tmp_path / 'score.json'
    body = json.loads(score.read_bytes())
    del body['frames_sha256']
    write(score, body)
    write(clock, dict(g, thao_tac_nguon=dict(g['thao_tac_nguon'], sha256=sha(score))))
    ds = ledger(tmp_path)
    with pytest.raises(rl.LogError, match='X3V5-3'):
        end_slip(ds, tmp_path, clock, log)
    with pytest.raises(GC.GateFileError, match='X3V5-3'):
        GC._m2(g, [], 'file_gio', root=str(tmp_path), log_path=str(log), score=body)


@requires_c8
def test_x3v5_4_raw_of_another_run_refused(tmp_path):
    log, _, clock, g = plain(tmp_path)
    TB.sidecar(log, '.raw.jsonl').write_bytes(TB.sidecar(TB.NEW, '.raw.jsonl').read_bytes())
    with pytest.raises(GC.GateFileError, match='X3V5-4'):
        GC._m2(g, [], 'file_gio', root=str(tmp_path), log_path=str(log))


@requires_c8
def test_x3v5_5_queries_of_another_boot_not_counted(tmp_path):
    log, _, clock, _ = plain(tmp_path)
    ds = ledger(tmp_path)
    qb, qa = rl.fake_queries(boot=NEW_BOOT)                              # one boot, but not the capture's
    # read as a boot: the score.json (no operation) then differs from the capture (M2R-3): refused, not counted
    with pytest.raises(rl.LogError, match="M2R-3.*capture gives \['boot'\]"):
        rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), fail_cause=rl.C8B_GIO_FAIL,
               c8b_gio=str(clock), esp32_log=log.name, queries=(qb, qa))


@requires_c8
def test_x3v5_6_h1_count_finds_the_capture_of_a_row_without_its_name(tmp_path):
    log, _, clock, g = plain(tmp_path)
    for suffix in ('', '.events.txt', '.raw.jsonl', '.segments.csv'):
        src = TB.sidecar(log, suffix)
        if src.exists():
            src.rename(tmp_path / ('C8-L-F02-1.csv' + suffix))
    qb, qa = rl.fake_queries(boot=OLD_BOOT)
    r = dict(run_uid='S:1', trajectory='O1-F02', platform='HW', results_dir=str(tmp_path),
             boot_before=qb['boot'], boot_after=qa['boot'])
    cd = dict(h1_score=dict(trang_thai_luot='hong_he_do', nguon_nut=[], gio_sha256=sha(clock)))
    assert rl._h1_clock_count(r, cd, str(tmp_path)) is True
