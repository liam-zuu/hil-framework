"""X3V3-3 and X3V3-6 (Codex Sol, round 3 of the X3 campaign review, 29/11/2026): the M2 replay of a counted pre-boot
slip in rq3_log and gate_c8. X3V3-3: the frames replayed are those the scoring source of the run names (score.json
frames_sha256), not those the time file names for itself. X3V3-6: a time file made with --khoa is replayed with that
lock, found among the sources the time file names, not with the c8b_khoa_v5 lock of the gate."""
import base64
import json
import math
import os
import shutil
import sys
from pathlib import Path

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import c8b_gio as G             # noqa: E402
import gate_c8 as GC            # noqa: E402
import rq3_log as rl            # noqa: E402
import test_gate_c8 as TG       # noqa: E402
import test_x3_boot as XB       # noqa: E402
from test_c8b import make_run   # noqa: E402

TASK = 'O1-F05'
OLD_BOOT, NEW_BOOT = '4753dc47', '12345678'
# Ranges no run meets: with this lock the time check fails by the range alone.
LOCK = dict(U_p_m=0.2, U_psi_deg=4, dai={TASK: dict(width_s=[8, 9], gyro_minus_rv_s=[8, 9])})
REFUSED = 'M2.*frames of the scoring source'


def _noisy_speed(frames):
    for f in frames:
        if float(f['speed']) > 0.1:
            f['speed'] = float(f['speed']) + 0.28 * math.sin(8 * float(f['t_s']))


def _capture(log, frames_dir, scratch, controller=None):
    """A synthetic run whose firmware restarts after the last data line: the log with its raw packets (and an events
    file naming `controller`), the frames of the run (frames.csv: D1 passes) and frames with a disturbed speed
    (frames_slip.csv: the speed channel fails) in frames_dir."""
    for sub in ('that', 'nhieu'):
        (scratch / sub).mkdir(parents=True)
    frames, made = make_run(str(scratch / 'that'))
    slip, _ = make_run(str(scratch / 'nhieu'), frames_mutate=_noisy_speed)
    for folder in (log.parent, frames_dir):
        folder.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(made, log)
    shutil.copyfile(frames, frames_dir / 'frames.csv')
    shutil.copyfile(slip, frames_dir / 'frames_slip.csv')
    packets = [f'#gain,boot={OLD_BOOT}', *log.read_text().splitlines()[1:], f'#gain,boot={NEW_BOOT}']
    XB.sidecar(log, '.raw.jsonl').write_text(
        ''.join(json.dumps(dict(b64=base64.b64encode(p.encode()).decode())) + '\n' for p in packets), encoding='utf-8')
    if controller:
        XB.sidecar(log, '.events.txt').write_text(f'#gain,ctrl={controller}\n', encoding='utf-8')


def _clock(out, log, frames, score, score_frames, lock=None):
    """The time file `out` of the capture, made by the CLI from `frames` and the operations of `score`, a score.json
    written here that names the frames file `score_frames` (None: no frames_sha256)."""
    body = dict(task=TASK, outcome='hong_he_do', thao_tac=['boot'], esp32_sha256=rl.sha256_file(log))
    if score_frames is not None:
        body['frames_sha256'] = rl.sha256_file(score_frames)
    score.write_text(json.dumps(body), encoding='utf-8')
    args = ['--frames', str(frames), '--esp32', str(log), '--task', TASK, '--score', str(score), '--out', str(out)]
    assert G.main(args + (['--khoa', str(lock)] if lock else [])) == 0
    return json.loads(out.read_bytes())


def _run(tmp_path, frames='frames_slip.csv', score_frames='frames_slip.csv', lock=None):
    """(run folder, log, time file path, time file) of the capture in a run folder of its own."""
    folder = tmp_path / 'luot'
    log = folder / 'run.csv'
    _capture(log, folder, tmp_path / 'tam')
    lock_path = None
    if lock:
        lock_path = folder / 'khoa_gio.json'
        lock_path.write_text(json.dumps(lock), encoding='utf-8')
    clock = folder / 'gio.json'
    g = _clock(clock, log, folder / frames, folder / 'score.json', score_frames and folder / score_frames, lock_path)
    return folder, log, clock, g


def _row(folder, log, clock):
    return dict(run_uid='S:1', trajectory=TASK, platform='HW', run_outcome='hong_he_do', fail_cause=rl.BOOT_FAIL,
                results_dir=str(folder), esp32_log=log.name, gain_set_id='G01', c8b_gio_sha256=rl.sha256_file(clock),
                dem_truot_kiem_gio='true')


@pytest.mark.parametrize('consumer', ['end', 'recount', 'gate'])
@pytest.mark.parametrize('score_frames', ['frames.csv', None], ids=['other-frames', 'no-frames'])
def test_x3v3_3_replay_takes_the_frames_of_the_scoring_source(tmp_path, consumer, score_frames):
    folder, log, clock, g = _run(tmp_path, score_frames=score_frames)
    # The frames of the run pass D1 on this capture; only the disturbed frames, which the score does not name, slip.
    real, _, _ = G.analyse(str(folder / 'frames.csv'), str(log), TASK, thao_tac=['boot'])
    assert real['kiem_gio_d1']['trang_thai'] == 'dat' and not real['dem_truot_kiem_gio']
    assert g['dem_truot_kiem_gio'] and g['sha256']['frames'] == rl.sha256_file(folder / 'frames_slip.csv')
    if consumer == 'gate':
        with pytest.raises(GC.GateFileError, match=REFUSED):
            GC._m2(g, ['boot'], 'file_gio', root=str(folder), log_path=str(log))
    elif consumer == 'recount':
        with pytest.raises(rl.LogError, match=REFUSED):
            rl.check_c8b_rows([_row(folder, log, clock)])
    else:
        ds = str(tmp_path / 'ds')
        Path(ds).mkdir()
        rl.migrate(ds)
        rl.begin(ds, 'S', 'A-PID', 'HW', 'PID', TASK, '0.5', 'screen', gain_set='A-PID/G01')
        before, _ = rl.fake_queries(boot=OLD_BOOT)
        _, after = rl.fake_queries(boot=NEW_BOOT)
        with pytest.raises(rl.LogError, match=REFUSED):
            rl.end(ds, 'hong_he_do', completed=1, results_dir=str(folder), queries=(before, after),
                   fail_cause=rl.BOOT_FAIL, c8b_gio=str(clock), esp32_log=log.name)
        assert not rl.read_rows(os.path.join(ds, rl.TUNING))


def test_x3v3_3_default_replay_still_counts_with_the_frames_of_the_score(tmp_path):      # CONTROL
    """A campaign time file (no --khoa, S05 C15) whose score names its frames: counted once, replayed by the gate."""
    folder, log, clock, g = _run(tmp_path)
    assert g['dem_truot_kiem_gio'] and g['kiem_gio_d1']['trong_dai_c8'] is None
    row = _row(folder, log, clock)
    assert rl.check_c8b_rows([row])[rl.map_key(row)] == 1
    GC._m2(g, ['boot'], 'file_gio', root=str(folder), log_path=str(log))


@XB.requires_c8
@pytest.mark.parametrize('consumer', ['recount', 'gate'])
def test_x3v3_3_c8_capture_with_frames_shifted_in_speed(tmp_path, consumer):
    """The case of the review: the joined C8 capture with a boot; the score keeps the frames of the run (D1 passes),
    the time file was made from frames shifted in speed."""
    log, _, _ = XB.joined(tmp_path, 100)
    real = tmp_path / 'frames_that.csv'
    real.write_bytes(XB.FRAMES.read_bytes())
    measured, _, _ = G.analyse(str(real), str(log), 'O1-F02', thao_tac=['boot'])
    assert measured['kiem_gio_d1']['trang_thai'] == 'dat' and not measured['dem_truot_kiem_gio']
    shifted = XB.slipped_frames(tmp_path)
    score = tmp_path / 'score.json'
    score.write_text(json.dumps(dict(esp32_sha256=XB.sha(log), frames_sha256=XB.sha(real), thao_tac=['boot'])))
    clock = tmp_path / 'gio.json'
    assert G.main(['--frames', str(shifted), '--esp32', str(log), '--score', str(score), '--task', 'O1-F02',
                   '--out', str(clock)]) == 0
    g = json.loads(clock.read_bytes())
    assert g['dem_truot_kiem_gio'] and g['sha256']['frames'] == XB.sha(shifted) != XB.sha(real)
    if consumer == 'gate':
        with pytest.raises(GC.GateFileError, match=REFUSED):
            GC._m2(g, ['boot'], 'file_gio', root=str(tmp_path), log_path=str(log))
    else:
        row = dict(run_uid='S:1', trajectory='O1-F02', platform='HW', run_outcome='hong_he_do',
                   fail_cause=rl.BOOT_FAIL, results_dir=str(tmp_path), esp32_log=log.name, gain_set_id='G01',
                   c8b_gio_sha256=XB.sha(clock), dem_truot_kiem_gio='true')
        with pytest.raises(rl.LogError, match=REFUSED):
            rl.check_c8b_rows([row])


def test_x3v3_6_gate_replays_with_the_lock_of_the_time_file(tmp_path):
    folder, log, clock, g = _run(tmp_path, frames='frames.csv', score_frames='frames.csv', lock=LOCK)
    d1 = g['kiem_gio_d1']
    # Only the range check of the lock fails, on a window that lies before the boot.
    assert d1['L_le_U'] and d1['ghep_ok'] and d1['trong_dai_c8'] is False and g['dem_truot_kiem_gio']
    # The C8b lock of a gate (c8b_khoa_v5, no ranges) beside it is not the lock of the clock match.
    (folder / 'c8b_khoa_v5.json').write_text(json.dumps(dict(version=GC.KHOA_FORMAT, trang_thai='khoa')))
    GC._m2(g, ['boot'], 'file_gio', root=str(folder), log_path=str(log))
    # The campaign reading keeps its check without a lock (S05 C15): a slip by the range alone is none there.
    with pytest.raises(rl.LogError, match='D1: trang_thai disagrees'):
        rl.check_c8b_rows([_row(folder, log, clock)])
    # Other ranges written into the lock file: the lock the time file names is no longer under the folder ...
    lock = folder / 'khoa_gio.json'
    lock.write_text(json.dumps(dict(LOCK, dai={TASK: dict(width_s=[-9, 9], gyro_minus_rv_s=[-9, 9])})))
    with pytest.raises(GC.GateFileError, match='no file with sha256'):
        GC._m2(g, ['boot'], 'file_gio', root=str(folder), log_path=str(log))
    # ... and a time file that names those ranges has no slip to count.
    for src in g['nguon']:
        if src['file'] == lock.name:
            src['sha256'] = rl.sha256_file(lock)
    with pytest.raises(GC.GateFileError, match='D1 slip'):
        GC._m2(g, ['boot'], 'file_gio', root=str(folder), log_path=str(log))


def _gate_with_boot_run(tmp_path, frames, score_frames, lock=None):
    """A C8 folder that passes check_nguon (test_gate_c8.build_c8), then a run of the F05 PID cell lost to a boot
    before the run of the cell: its log with the raw packets, its score.json and its time file (made by the CLI, a
    counted slip) are real files under the folder. Returns (gate content, C8 folder, time file)."""
    d, goc = TG.build_c8(tmp_path / 'cong')
    ci = next(i for i, c in enumerate(d['o_c8']) if c['o'] == f'{TASK}_PID')
    x = TG._add_lost(goc, d, ci, 1, ['thao_tac', 'he_do'], d1='truot', dem=True, ops=('boot',),
                     luoi_kw=dict(loai_hong=['thao_tac']))
    run = Path(goc, x['file_gio']['duong_dan']).parent
    log = Path(goc, x['file_log']['duong_dan'])
    _capture(log, run, tmp_path / 'tam', controller='PID')
    lock_path = None
    if lock:
        lock_path = run / 'khoa_gio.json'
        lock_path.write_text(json.dumps(lock), encoding='utf-8')
    g = _clock(tmp_path / 'gio_cli.json', log, run / frames, Path(goc, x['file_thao_tac']['duong_dan']),
               run / score_frames, lock_path)
    assert g['dem_truot_kiem_gio'] and g['controller'] == 'PID'
    g['script'] = dict(commit='5' * 40, dirty=False, luc_chay=TG.LUC_CHAM)       # the scoring commit of the fixture
    Path(goc, x['file_gio']['duong_dan']).write_text(json.dumps(g), encoding='utf-8')
    for k in ('file_log', 'file_thao_tac', 'file_gio'):
        x[k]['sha256'] = GC.sha256_file(os.path.join(goc, x[k]['duong_dan']))
    # The grid of a time file without a bound has no node score and repeats the nodes of the time file (c8b_luoi).
    TG._rewrite(goc, x['file_cham'], lambda y: y.update(gio_sha256=x['file_gio']['sha256'], nodes_s=g['nodes_s'],
                                                        nguon_nut=[], hong_nut=[], nodes_ok=[], u_t_nodes=[]))
    TG._fix_ho_so(goc, d)
    TG._d2_all(goc, d)
    return d, goc, g


def test_x3v3_6_check_nguon_replays_with_the_lock_of_the_time_file(tmp_path):
    d, goc, g = _gate_with_boot_run(tmp_path, 'frames.csv', 'frames.csv', lock=LOCK)
    assert g['kiem_gio_d1']['trong_dai_c8'] is False and g['kiem_gio_d1']['L_le_U'] and g['kiem_gio_d1']['ghep_ok']
    GC.check_nguon(d, goc)


@pytest.mark.parametrize('score_frames', ['frames_slip.csv', 'frames.csv'], ids=['frames-of-the-score', 'other-frames'])
def test_x3v3_3_check_nguon_takes_the_frames_of_the_score(tmp_path, score_frames):
    d, goc, g = _gate_with_boot_run(tmp_path, 'frames_slip.csv', score_frames)
    assert g['kiem_gio_d1']['trong_dai_c8'] is None
    if score_frames == 'frames_slip.csv':
        GC.check_nguon(d, goc)                                                   # CONTROL: counted, as before
    else:
        with pytest.raises(GC.GateFileError, match=REFUSED):
            GC.check_nguon(d, goc)
