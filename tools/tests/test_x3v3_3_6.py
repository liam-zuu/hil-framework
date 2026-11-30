"""X3V3-3 and X3V3-6 after the M2 fix of direction (i) + P-A (Liam 29/11; plan CLAUDE_THESIS
03_CODE/docs/2026-11-29_Ke_hoach_sua_X3_M2_huong_i_v1.md). The pre-boot replay these items guarded is gone (a run
with a boot ID change never counts, M2R-1). What stays:
X3V3-3: a counted slip is recomputed with the frames its time file names, and those must be the frames of the scoring
source of the run (score.json frames_sha256): a time file made from other frames is a wrong file, refused by end, the
recount and the gate.
X3V3-6: a time file made with --khoa is never counted by its lock (M2R-9): recomputed without a lock, it differs."""
import json
from pathlib import Path

import pytest

import c8b_gio as G
import gate_c8 as GC
import rq3_log as rl
import test_x3_boot as XB

OLD_BOOT = 'a8b0e9d6'
REFUSED = 'X3V3-3'


def _run(tmp_path, score_frames='real', lock=None):
    """The whole real C8 capture (no boot change, no operation), the frames of the run (D1 passes) and frames shifted in speed (a
    slip). The time file is made by the CLI from the shifted frames; score.json names the frames `score_frames`."""
    log = XB.copied(tmp_path)
    real = tmp_path / 'frames_that.csv'
    real.write_bytes(XB.FRAMES.read_bytes())
    shifted = XB.slipped_frames(tmp_path)
    named = real if score_frames == 'real' else shifted
    score = tmp_path / 'score.json'
    score.write_text(json.dumps(dict(esp32_sha256=XB.sha(log), frames_sha256=XB.sha(named), thao_tac=[])))
    clock = tmp_path / 'gio.json'
    args = ['--frames', str(real if lock else shifted), '--esp32', str(log), '--score', str(score),
            '--task', 'O1-F02', '--out', str(clock)]
    if lock:
        lock_path = tmp_path / 'khoa_gio.json'
        lock_path.write_text(json.dumps(lock), encoding='utf-8')
        args += ['--khoa', str(lock_path)]
    assert G.main(args) == 0
    return log, real, shifted, clock, json.loads(clock.read_bytes())


def _row(tmp_path, log, clock):
    qb, qa = rl.fake_queries(boot=OLD_BOOT)
    return dict(run_uid='S:1', trajectory='O1-F02', platform='HW', run_outcome='hong_he_do', fail_cause=rl.C8B_GIO_FAIL,
                results_dir=str(tmp_path), esp32_log=log.name, gain_set_id='G01', c8b_gio_sha256=XB.sha(clock),
                dem_truot_kiem_gio='true', boot_before=qb['boot'], boot_after=qa['boot'])


def _end(tmp_path, clock, log):
    ds = str(tmp_path / 'ds')
    Path(ds).mkdir()
    rl.migrate(ds)
    rl.begin(ds, 'S', 'A-LADRC', 'HW', 'LADRC', 'O1-F02', '0.2', 'screen', gain_set='A-LADRC/G01')
    qb, qa = rl.fake_queries(boot=OLD_BOOT)
    return ds, rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), queries=(qb, qa),
                      fail_cause=rl.C8B_GIO_FAIL, c8b_gio=str(clock), esp32_log=log.name)


@XB.requires_c8
@pytest.mark.parametrize('consumer', ['end', 'recount', 'gate'])
def test_x3v3_3_counted_slip_takes_the_frames_of_the_scoring_source(tmp_path, consumer):
    log, real, shifted, clock, g = _run(tmp_path)
    measured, _, _ = G.analyse(str(real), str(log), 'O1-F02')
    assert measured['kiem_gio_d1']['trang_thai'] == 'dat' and not measured['dem_truot_kiem_gio']
    assert g['dem_truot_kiem_gio'] and g['sha256']['frames'] == XB.sha(shifted) != XB.sha(real)
    if consumer == 'gate':
        score = json.loads((tmp_path / 'score.json').read_bytes())
        with pytest.raises(GC.GateFileError, match=REFUSED):
            GC._m2(g, [], 'file_gio', root=str(tmp_path), log_path=str(log), score=score)
    elif consumer == 'recount':
        with pytest.raises(rl.LogError, match=REFUSED):
            rl.check_c8b_rows([_row(tmp_path, log, clock)])
    else:
        with pytest.raises(rl.LogError, match=REFUSED):
            _end(tmp_path, clock, log)


@XB.requires_c8
def test_x3v3_3_control_score_names_the_frames_of_the_time_file(tmp_path):      # CONTROL
    log, _, _, clock, g = _run(tmp_path, score_frames='shifted')
    assert g['dem_truot_kiem_gio'] and g['kiem_gio_d1']['trong_dai_c8'] is None
    ds, row = _end(tmp_path, clock, log)
    assert row['dem_truot_kiem_gio'] == 'true' and rl.check_c8b_rows([row], ds)[rl.map_key(row)] == 1
    GC._m2(g, [], 'file_gio', root=str(tmp_path), log_path=str(log),
           score=json.loads((tmp_path / 'score.json').read_bytes()))


@XB.requires_c8
def test_x3v3_6_a_slip_by_the_lock_alone_is_not_counted(tmp_path):
    lock = dict(dai={'O1-F02': dict(width_s=[8, 9], gyro_minus_rv_s=[8, 9])})          # ranges no run meets
    log, _, _, clock, g = _run(tmp_path, score_frames='real', lock=lock)
    d1 = g['kiem_gio_d1']
    assert d1['L_le_U'] and d1['ghep_ok'] and d1['trong_dai_c8'] is False and g['dem_truot_kiem_gio']
    with pytest.raises(GC.GateFileError, match='M2R-2'):
        GC._m2(g, [], 'file_gio', root=str(tmp_path), log_path=str(log))
    with pytest.raises(rl.LogError, match='M2R-2'):
        rl.check_c8b_rows([_row(tmp_path, log, clock)])
