"""s05_cau_hinh_nhanh (T1 of the campaign A guide): the cham config of one campaign tune run.

Real data (skipped when 05_DATA is not beside the worktree): the locked C8 gate 2026-11-26_21f05e2 and the C8 run06
run C8-L-F02-2_lai1 copied as a campaign run. The fast scoring itself on this config (track of the fast-path
validation, node 12) was run by hand on 141ed84: same outcome and G1-G5 as the validation (CODE_NHACTAM 01/12).
"""
import hashlib
import json
import os
import shutil
import sys
from pathlib import Path

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import gate_c8  # noqa: E402
import s05_cau_hinh_nhanh as t1  # noqa: E402

D = Path('D:/CLAUDE_THESIS/05_DATA/results')
GATE = D / 'C8_gate/2026-11-26_21f05e2/gate_c8.json'
HS = D / 'C8/c7_hang_so_khoa_c8_v1.json'
R6 = D / 'C8/2026-11-24_run06'
SRC = R6 / 'pi/C8-L-F02-2_lai1/C8-L-F02-2_lai1'
CLIP = R6 / 'video/C8-L-F02-2_lai1_05_PNML9732.MOV'
H_A, SES_A = R6 / 'video/H7a_01_DYYP6008.MOV', R6 / 'H7a/calib33_v2/session.json'
SES_B = R6 / 'H7b/calib33_v2/session.json'
ID = 'A-LADRC_G01_O1-F02_1'
# sha256 prefixes of the locked C8 inputs (khoa_gop 819af77c; A6 5f6a1fdd, xoay 959e89ad, F7 goc a9bdee9a:
# Quy_trinh C8 section 2) and of the constants (7fcb1624)
LOCKED = dict(khoa_gop='819af77c', a6='5f6a1fdd', xoay='959e89ad', truc_xe='a9bdee9a', hang_so='7fcb1624')

real = pytest.mark.skipif(not all(p.is_file() for p in (GATE, HS, CLIP, H_A, SES_A, SES_B, SRC.with_suffix('.csv'))),
                          reason='real C8 data not on this machine')


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def run_dir(tmp_path, rid=ID, sender=True):
    d = tmp_path / 'luot' / rid
    d.mkdir(parents=True)
    shutil.copy(f'{SRC}.csv', d / f'{rid}.csv')
    shutil.copy(f'{SRC}.csv.events.txt', d / f'{rid}.csv.events.txt')
    if sender:
        shutil.copy(f'{SRC}_sender.txt', d / f'{rid}_sender.txt')
    return d


def args(d, task='O1-F02', clip=CLIP, session=SES_A, mau=H_A, gate=GATE, extra=()):
    return ['--gate-file', str(gate), '--hang-so', str(HS), '--luot-dir', str(d), '--task', task, '--clip', str(clip),
            '--session', str(session), '--mau-clip', str(mau), *extra]


@pytest.mark.parametrize('rid,ok', [
    ('A-PID_G03_O1-F05_1', True), ('A-LADRC_G12_O1-F08_2_lai1', True), ('B-PID_G01_O1-F02_3', True),
    ('C8-L-F02-2_lai1', False), ('A-PID_G3_O1-F05_1', False), ('B-chung_G01_O1-F05_1', False),
    ('A-PID_G03_O1-F05', False), ('A-PID_G03_O1-F05_1_lai', False)])
def test_run_id_form(rid, ok):
    m = t1.RUN_ID.match(rid)
    assert bool(m and m['cd'] in t1.CAMPAIGNS) is ok


def test_id_task_mismatch_refused_before_any_file(tmp_path, capsys):
    d = tmp_path / ID
    assert t1.main(args(d, task='O1-F05')) == 2
    assert 'names task O1-F02' in capsys.readouterr().err
    assert not d.exists()


@real
def test_builds_config_on_real_run(tmp_path):
    d = run_dir(tmp_path)
    assert t1.main(args(d)) == 0
    cfg = json.loads((d / 'cau_hinh.json').read_text(encoding='utf-8'))
    assert (cfg['task'], cfg['luot_id']) == ('O1-F02', ID)
    assert Path(cfg['esp32']) == (d / f'{ID}.csv').resolve() and Path(cfg['sender']) == (d / f'{ID}_sender.txt').resolve()
    for key, prefix in LOCKED.items():
        assert sha(cfg[key]).startswith(prefix), key
    assert cfg['f8'] == dict(neo=t1.NEO_RONG, mau_n=500, tam_id='tam_c8_1', mau_clip=str(H_A.resolve()))
    assert cfg['nguon']['cong']['sha256'] == sha(GATE)
    # 01/12: the so_do of the level from the gate (floor: g2, g3, g5 at every level of 21f05e2) and the gate SHA, so
    # the scored node carries them (rq3_log end, gate_file_problem)
    g = gate_c8.read_gate_c8(str(GATE))
    assert cfg['so_do'] == dict(dieu=list(g.run_so_do('O1-F02', 'HW', 'screen', 'A-LADRC')), sha256=sha(GATE))
    # L197 (Liam 04/12, O1 v11.48 2b): G2-G5 by q on the floor at every figure-8 level, whatever the gate file;
    # was ['g2', 'g3', 'g5'] (the mask of 21f05e2)
    assert cfg['so_do']['dieu'] == ['g2', 'g3', 'g4', 'g5']
    import c7_nhanh
    c7_nhanh.load_config(str(d / 'cau_hinh.json'))
    assert not list(d.glob('*.tmp'))


@real
@pytest.mark.parametrize('task', ['O1-F05', 'O1-K1', 'O1-K2'])
def test_h4_final_k2_takes_the_locked_k2_axis(tmp_path, task):
    """H4 (CODE_KIEMCUOI 08/12): a final O1-K2 run gets the lock's 'truc_xe K2' source (F7 K2 be0cf5ab, as the full
    chain's truc_xe_K2) as truc_xe_K2, hashed in nguon; other tasks do not get it. c7_nhanh reads the config back."""
    rid = f'RQ2-INIT-LADRC_o001_{task}_1'
    d = run_dir(tmp_path, rid)
    assert t1.main(args(d, task=task, extra=('--final',))) == 0
    cfg = json.loads((d / 'cau_hinh.json').read_text(encoding='utf-8'))
    assert sha(cfg['truc_xe']).startswith(LOCKED['truc_xe'])
    if task == 'O1-K2':
        assert sha(cfg['truc_xe_K2']).startswith('be0cf5ab')
        assert cfg['nguon']['sha256']['truc_xe_K2'] == sha(cfg['truc_xe_K2'])
    else:
        assert 'truc_xe_K2' not in cfg and 'truc_xe_K2' not in cfg['nguon']['sha256']
    import c7_nhanh
    c7_nhanh.load_config(str(d / 'cau_hinh.json'))


@real
@pytest.mark.parametrize('sua', ['khoa_doi', 'khoa_mat_nguon'])
def test_lock_must_be_the_gate_one(tmp_path, capsys, sua):
    """The lock is found from the gate (results/<c8_dir>/<khoa_c8b>) and must have the gate's sha256; its a6, xoay,
    truc_xe sources are taken from it. A changed copy of the lock is refused."""
    g = json.loads(GATE.read_text(encoding='utf-8'))
    gate = tmp_path / 'r/C8_gate/x/gate_c8.json'
    gate.parent.mkdir(parents=True)
    shutil.copy(GATE, gate)
    khoa = tmp_path / 'r' / g['c8_dir'] / g['khoa_c8b']['duong_dan']
    khoa.parent.mkdir(parents=True)
    k = json.loads((D / g['c8_dir'] / g['khoa_c8b']['duong_dan']).read_text(encoding='utf-8'))
    if sua == 'khoa_doi':
        k['khoa_truoc']['nguon'] = [e for e in k['khoa_truoc']['nguon'] if e.get('vai') != 'xoay']
        k['khoa_truoc']['nguon'].append(dict(vai='xoay', duong_dan=str(SES_B), sha256=sha(SES_B)))
        khoa.write_text(json.dumps(k), encoding='utf-8')
        assert t1.main(args(run_dir(tmp_path), gate=gate)) == 2
        assert 'sha256 differs from the gate' in capsys.readouterr().err
    else:
        shutil.copy(D / g['c8_dir'] / g['khoa_c8b']['duong_dan'], khoa)
        levels, _, locked = t1.locked_inputs(gate)
        assert levels == g['levels'] and sha(locked['xoay']).startswith(LOCKED['xoay'])
        # same lock bytes: the sources are those of the real lock; a lock naming two xoay sources is refused
        nguon = k['khoa_truoc']['nguon'] + [e for e in k['khoa_truoc']['nguon'] if e.get('vai') == 'xoay']
        with pytest.raises(t1.Refused, match="expected one source 'xoay'"):
            t1.check_sources(nguon, 'test')
        sai = [dict(e, sha256='0' * 64) if e.get('vai') == 'a6' else e for e in k['khoa_truoc']['nguon']]
        with pytest.raises(t1.Refused, match='a6 of the lock'):
            t1.check_sources(sai, 'test')


@real
@pytest.mark.parametrize('case,needle', [
    ('session_khac', 'not the calibration of --mau-clip'),
    ('clip_la_mau', 'clip H of the template'),
    ('khong_sender', 'sender output'),
    ('muc_ngoai_cong', 'not a level of the C8 gate'),
    ('cong_fake', 'FAKE gate'),
    ('da_co', 'exists: not overwritten')])
def test_refusals_write_nothing(tmp_path, capsys, case, needle):
    rid = 'A-LADRC_G01_O1-F03_1' if case == 'muc_ngoai_cong' else ID
    d = run_dir(tmp_path, rid, sender=case != 'khong_sender')
    kw = {}
    if case == 'session_khac':
        kw['session'] = SES_B
    elif case == 'clip_la_mau':
        kw['clip'] = H_A
    elif case == 'muc_ngoai_cong':
        kw['task'] = 'O1-F03'
    elif case == 'cong_fake':
        fake = tmp_path / 'gate_c8.json'
        fake.write_text(json.dumps(gate_c8.fake_gate(levels=('O1-F02',))), encoding='utf-8')
        kw['gate'] = fake
    before = None
    if case == 'da_co':
        (d / 'cau_hinh.json').write_text('{}', encoding='utf-8')
        before = sha(d / 'cau_hinh.json')
    assert t1.main(args(d, **kw)) == 2
    assert needle in capsys.readouterr().err
    if before:
        assert sha(d / 'cau_hinh.json') == before
    else:
        assert not (d / 'cau_hinh.json').exists()
    assert not list(d.glob('*.tmp'))
