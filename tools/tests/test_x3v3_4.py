"""X3V3-4 (Codex Sol, round 3 of the X3 campaign review, 29/11/2026).
rq3_log: an empty dem_truot_kiem_gio cell on a kiem_gio_c8b row does not make it a row older than that column. Such
rows are marked by migrate from the header of the log (C8B_LICH_SU) and still count only on their time file.
gate_c8: the plain D1 count reads the sidecars of every copy of the capture under the C8 folder."""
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
MARK = 'lich_su'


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
    with pytest.raises(rl.LogError, match='count flag'):
        rl.summary(ds)
    with pytest.raises(rl.LogError, match='count flag'):
        rl.check_c8b_rows(rl.read_rows(path), ds)
    # migrate marks nothing in a log that has the column
    assert rl.migrate(ds)[rl.TUNING] == 'ok' and rl.read_rows(path)[0]['dem_truot_kiem_gio'] == ''
    with pytest.raises(rl.LogError, match='count flag'):
        rl.summary(ds)


@pytest.mark.parametrize('how', ['typed', 'column_cut'])
def test_x3v3_4_the_mark_does_not_count_without_the_time_file(tmp_path, how):
    ds, path, bad = _typed_row(tmp_path)
    if how == 'typed':
        rl._write_all(path, rl.TUNING_COLS, [dict(bad, dem_truot_kiem_gio=MARK)])
    else:
        rl._write_all(path, OLD_COLS, [bad])                           # the column cut from the header, then migrate
        assert rl.migrate(ds)[rl.TUNING] == 'migrated'
    with pytest.raises(rl.LogError, match='no time file'):
        rl.summary(ds)
    assert rl.read_rows(path)[0]['dem_truot_kiem_gio'] == MARK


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


def test_x3v3_4_old_row_is_marked_by_migrate_and_counts(tmp_path):
    ds, path, clock = _old_log(tmp_path)
    assert 'dem_truot_kiem_gio' not in rl.read_rows(path)[0]
    assert rl.migrate(ds)[rl.TUNING] == 'migrated'
    row, = rl.read_rows(path)
    assert row['dem_truot_kiem_gio'] == MARK == rl.C8B_LICH_SU
    assert rl.check_c8b_rows([row], ds)[rl.map_key(row)] == 1
    assert next(r for r in rl.summary(ds) if r['campaign'] == 'A-LADRC')['san_gio_c8b_n'] == '1'
    assert rl.migrate(ds)[rl.TUNING] == 'ok' and rl.read_rows(path) == [row]
    # the mark is that of a kiem_gio_c8b row only
    with pytest.raises(rl.LogError, match='count flag'):
        rl.check_c8b_rows([dict(row, fail_cause=rl.BOOT_FAIL)], ds)
    with pytest.raises(rl.LogError, match='unexpected dem_truot_kiem_gio'):
        rl.check_c8b_rows([dict(row, fail_cause='mat_khung_FAKE', c8b_gio_sha256='')], ds)
    # the row counts on its time file: other bytes under the SHA of the row, and it does not
    clock.write_text(clock.read_text(encoding='utf-8') + ' ', encoding='utf-8')
    with pytest.raises(rl.LogError, match='no time file'):
        rl.summary(ds)


@pytest.mark.parametrize('field,value', [('ok', True), ('ket_luan', 'chua_ket_luan'),
                                         ('kiem_gio_d1', dict(trang_thai='dat')), ('dem_truot_kiem_gio', False)])
def test_x3v3_4_old_row_needs_a_counted_d1_slip(tmp_path, field, value):
    ds, path, _ = _old_log(tmp_path, **{field: value})
    assert rl.migrate(ds)[rl.TUNING] == 'migrated'
    with pytest.raises(rl.LogError, match='D1 time check'):
        rl.summary(ds)


def test_x3v3_4_gate_plain_d1_reads_every_copy_of_the_capture(tmp_path):
    d, goc = TG.build_c8(tmp_path)
    tb = dict(co_boot=False, t_boot_log_s=None, du_cua_so=False, trang_thai=None, thao_tac=[])
    x = TG._add_lost(goc, d, 0, 1, ['he_do'], d1='truot', dem=True,
                     gio_kw=dict(ok=False, ket_luan='hong_he_do', dem_truot_kiem_gio=True,
                                 kiem_gio_d1=dict(trang_thai='truot', truoc_boot=tb)))
    GC.check_nguon(d, goc)                                             # a counted plain slip, a capture without sidecar
    log = Path(goc, x['file_log']['duong_dan'])
    boot = '#gain,boot=a8b0e9d6\n#gain,boot=eb77128d\n'               # two boot IDs: the DUT restarted
    # 'sao': a copy of the capture (same name, same bytes) in another folder of the session, without sidecar.
    # 'khac': a file of that name and size with other bytes, its sidecar showing a restart: no copy of the capture.
    for sub, data in (('sao', log.read_bytes()), ('khac', b'x' * log.stat().st_size)):
        Path(goc, sub).mkdir()
        Path(goc, sub, log.name).write_bytes(data)
    Path(goc, 'khac', log.name + '.events.txt').write_text(boot, encoding='utf-8')
    x['file_log'] = dict(duong_dan=f'sao/{log.name}', sha256=x['file_log']['sha256'])
    GC.check_nguon(d, goc)
    Path(str(log) + '.events.txt').write_text(boot, encoding='utf-8')  # the restart, next to the logger's own capture
    with pytest.raises(GC.GateFileError, match='M2: changed boot ID'):
        GC.check_nguon(d, goc)
