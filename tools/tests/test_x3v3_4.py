"""X3V3-4 (Codex Sol, round 3 of the X3 campaign review, 29/11/2026), after the M2 fix of direction (i) (Liam 29/11,
M2R-8, X3V4-3, X3V4-5): no kiem_gio_c8b row of an older writer counts. migrate only adds empty columns (no lich_su
mark); an empty or other flag on a kiem_gio_c8b row is refused (the log m7_tuning_log.csv holds 3 example rows only).
gate_c8: the copies of a capture are not read any more (M2R-4): a reported slip is recomputed from the log named by
thu_tu_clip.csv with its own sidecars."""
import json
import os
import sys
from pathlib import Path

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import gate_c8 as GC            # noqa: E402
import rq3_log as rl            # noqa: E402
import test_gate_c8 as TG       # noqa: E402

NO_FILE = 'ab' * 32                                                    # the sha256 of no file
OLD_COLS = [c for c in rl.TUNING_COLS if c != 'dem_truot_kiem_gio']    # the header of before the column (X3-16)
MARK = 'lich_su'                  # the mark of the X3V3-4 writer (78ce6d5), refused since M2R-8


def _ds(tmp_path):
    ds = tmp_path / 'ds'
    ds.mkdir()
    return str(ds), str(ds / rl.TUNING)


def _typed_row(tmp_path):
    """The counterexample of the review: a floor run lost to another cause as end writes it, then the fail cause
    kiem_gio_c8b and the SHA of no file typed into its row; the flag cell stays empty."""
    ds, path = _ds(tmp_path)
    rl.migrate(ds)
    rl.begin(ds, 'S', 'A-LADRC', 'HW', 'LADRC', 'O1-F02', '0.2', 'screen', gain_set='A-LADRC/G01')
    row = rl.end(ds, 'hong_he_do', completed=1, fail_cause='mat_khung_FAKE', results_dir=str(tmp_path))
    return ds, path, dict(row, fail_cause=rl.C8B_GIO_FAIL, c8b_gio_sha256=NO_FILE)


def test_x3v3_4_empty_flag_is_no_old_row(tmp_path):
    ds, path, bad = _typed_row(tmp_path)
    rl._write_all(path, rl.TUNING_COLS, [bad])
    assert rl.read_rows(path)[0]['dem_truot_kiem_gio'] == ''
    with pytest.raises(rl.LogError, match='M2R-8'):
        rl.summary(ds)
    with pytest.raises(rl.LogError, match='M2R-8'):
        rl.check_c8b_rows(rl.read_rows(path), ds)
    # migrate marks nothing in a log that has the column
    assert rl.migrate(ds)[rl.TUNING] == 'ok' and rl.read_rows(path)[0]['dem_truot_kiem_gio'] == ''
    with pytest.raises(rl.LogError, match='M2R-8'):
        rl.summary(ds)


@pytest.mark.parametrize('how', ['typed', 'column_cut'])
def test_x3v3_4_the_mark_is_refused(tmp_path, how):
    ds, path, bad = _typed_row(tmp_path)
    if how == 'typed':
        rl._write_all(path, rl.TUNING_COLS, [dict(bad, dem_truot_kiem_gio=MARK)])
    else:
        rl._write_all(path, OLD_COLS, [bad])                           # the column cut from the header, then migrate
        assert rl.migrate(ds)[rl.TUNING] == 'migrated'
    with pytest.raises(rl.LogError, match='M2R-8'):
        rl.summary(ds)
    assert rl.read_rows(path)[0]['dem_truot_kiem_gio'] == (MARK if how == 'typed' else '')


def _old_log(tmp_path, **clock_kw):
    """A log as the writer of before the dem_truot_kiem_gio column left it: the header of then, one kiem_gio_c8b row
    typed here field by field (no row of today's end with its flag removed) and the time file of that row under its
    run folder, with the fields end required then; no score.json, which end requires of a counted slip today."""
    ds, path = _ds(tmp_path)
    folder = tmp_path / 'luot_cu'
    folder.mkdir()
    clock = folder / 'c8b_gio.json'
    body = dict(format=rl.C8B_GIO_FORMAT, task='O1-F02', ok=False, ket_luan='hong_he_do',
                kiem_gio_d1=dict(trang_thai='truot'), dem_truot_kiem_gio=True,
                sha256=dict(esp32='1' * 64, frames='2' * 64), FAKE=True)
    body.update(clock_kw)
    clock.write_text(json.dumps(body), encoding='utf-8')
    row = dict(session_id='CU', date='2026-11-20', platform='HW', controller='LADRC', trajectory='O1-F02', iter_no='1',
               run_uid='CU:1', campaign='A-LADRC', gain_set_id='A-LADRC/G01', speed_mps='0.2', stage='screen',
               results_dir=str(folder), completed='1', run_outcome='hong_he_do', fail_cause=rl.C8B_GIO_FAIL,
               wall_start='2026-11-20T09:00:00', wall_end='2026-11-20T09:05:00',
               c8b_gio_sha256=rl.sha256_file(str(clock)))
    rl._write_all(path, OLD_COLS, [row])
    return ds, path, clock


def test_x3v3_4_old_row_is_not_counted(tmp_path):
    ds, path, clock = _old_log(tmp_path)
    assert 'dem_truot_kiem_gio' not in rl.read_rows(path)[0]
    assert rl.migrate(ds)[rl.TUNING] == 'migrated'
    row, = rl.read_rows(path)
    assert row['dem_truot_kiem_gio'] == ''                             # M2R-8: an empty column, no mark
    assert not hasattr(rl, 'C8B_LICH_SU')
    for flag in ('', MARK):
        with pytest.raises(rl.LogError, match='M2R-8'):
            rl.check_c8b_rows([dict(row, dem_truot_kiem_gio=flag)], ds)
    with pytest.raises(rl.LogError, match='M2R-8'):
        rl.summary(ds)
    assert rl.migrate(ds)[rl.TUNING] == 'ok' and rl.read_rows(path) == [row]
    with pytest.raises(rl.LogError, match='unexpected dem_truot_kiem_gio'):
        rl.check_c8b_rows([dict(row, fail_cause='mat_khung_FAKE', c8b_gio_sha256='', dem_truot_kiem_gio=MARK)], ds)


def test_x3v3_4_gate_recomputes_a_reported_slip_from_the_named_capture(tmp_path):
    d, goc = TG.build_c8(tmp_path)
    tb = dict(co_boot=False, t_boot_log_s=None, du_cua_so=False, trang_thai=None, thao_tac=[])
    TG._add_lost(goc, d, 0, 1, ['he_do'], d1='truot', dem=True,
                 gio_kw=dict(ok=False, ket_luan='hong_he_do', dem_truot_kiem_gio=True,
                             kiem_gio_d1=dict(trang_thai='truot', truoc_boot=tb)))
    # a FAKE time file next to a FAKE log without the sidecars of a capture: never counted on its fields
    with pytest.raises(GC.GateFileError, match='M2R-4'):
        GC.check_nguon(d, goc)
