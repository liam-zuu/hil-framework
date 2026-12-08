"""C8b v3 §5 in rq3_log: session premise and shifted-anchor bound of campaign car runs (CODE_GATE 18/11/2026).

Design CLAUDE_THESIS 03_CODE/docs/2026-11-18_Thiet_ke_rq3_u_moc_v4.md (Liam 18/11 at CODE_GATE, hop chon, nguyen van:
"Duyệt, code luôn (Recommended)"); the numbers in the original test names refer to its section 8. Every file here is FAKE
(made-up content, no measured number): the U files (u_moc_luot_v2, CODE_CAM), the premise files (tien_de_buoi_v1,
CODE_KIEMCHEO) and the four locked bounds of gate_c8_v2 follow relative-scoring design v4 §3.2 and v6_C8 §10.
"""
import csv
import hashlib
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import gate_c8  # noqa: E402
import rq3_log as rl  # noqa: E402
import s05_fake_runs as fr  # noqa: E402

LOCK_XY, LOCK_PSI = 0.010, 0.50          # FAKE moving-anchor limits in m and degrees
CP = dict(tag_offset=None, side_m=0.1445, h_m=0.20, kappa=0.0, phien_ban='FAKE')


def sha(p) -> str:
    with open(p, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def wt(p, text: str) -> str:
    os.makedirs(os.path.dirname(str(p)), exist_ok=True)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    return str(p)


def wj(p, d) -> str:
    return wt(p, json.dumps(d))


def scoring_inputs(block):
    return {key: block['luot'][key] for key in ('task', 't0_log_us', 'esp32_sha256', 'video_sha256', 'frames_sha256')}


class World:
    """A FAKE dataset: car runs of A-PID written straight into the tuning log, their H0 scorings, a C8 gate file."""

    def __init__(self, tmp, lock=None):
        self.tmp = tmp
        self.ds = str(tmp / 'ds')
        os.makedirs(self.ds)
        c = tmp / 'common'
        self.tap = wt(c / 'tap_moc.json', 'FAKE tap_moc')
        self.u_so = wt(c / 'u_so.json', 'FAKE u_so')
        self.ses = wj(c / 'session_Ha.json', dict(video_sha256='a' * 64))
        self.ses1 = wj(c / 'session_Hz.json', dict(video_sha256='b' * 64))
        self.gate = self.gate_file(tmp / 'gate_c8.json', lock)
        self.rows, self.runs = [], {}

    def gate_file(self, p, lock=None, **md_over):
        g = gate_c8.fake_gate()
        md = g['camera']['c8b']['moc_dich']
        md.update(U_moc_dong_xy_m=LOCK_XY, U_moc_dong_psi_rad=math.radians(LOCK_PSI))
        md['nguon']['luat_lich']['version'] = gate_c8.LICH_VERSION
        md['nguon'].update(md_over.pop('nguon', {}))
        md.update(md_over)
        if lock is not None:
            g['camera']['c8b']['moc_dich'] = lock
        return wj(p, g)

    def save(self):
        rl._write_all(os.path.join(self.ds, rl.TUNING), rl.TUNING_COLS, self.rows)

    def run(self, it, session='S1', date='2026-11-20', outcome='dat', luoi=False, stage='final', block='',
            so_h=True):
        uid = f'{session}:{it}'
        rd = self.tmp / 'runs' / uid.replace(':', '_')
        frames = wt(rd / 'frames.csv', f'FAKE frames {uid}')
        self.common = dict(tap_moc=self.tap, u_so=self.u_so, session=self.ses)
        kt = rl.fake_moc_block(rd, frames, self.common)
        gio = None
        if luoi:                                       # RM2-5: the time file outside the results_dir
            hashes = dict(frames=sha(frames), esp32=kt['luot']['esp32_sha256'])
            gio = wj(self.tmp / 'gio' / f"{uid.replace(':', '_')}.json", dict(sha256=hashes, nodes_s=[0.0]))
            node = wj(rd / 'luoi' / 'nut_000.json', dict(task='O1-F05', outcome=outcome,
                      frames_sha256=hashes['frames'], esp32_sha256=hashes['esp32'],
                      khung_tuong_doi_v1=dict(kt, gio_sha256=sha(gio))))
            score = wj(rd / 'luoi' / 'luoi.json', dict(gio_sha256=sha(gio), outcome=outcome, khung_tuong_doi_v1=kt,
                       trang_thai_luot='cham', nodes_s=[0.0], nodes_ok=[True], hong_nut=[False],
                       nguon_nut=[dict(nut=0, duong_dan=node, sha256=sha(node))]))
        else:
            score = wj(rd / 'score.json', dict(scoring_inputs(kt), outcome=outcome, khung_tuong_doi_v1=kt))
        self.rows.append(dict(session_id=session, date=date, platform='HW', controller='PID', trajectory='O1-F05',
                              iter_no=str(it), run_uid=uid, campaign='A-PID', gain_set_id='A-PID/G1',
                              speed_mps='0.5', stage=stage, block_id=block, run_outcome=outcome, results_dir=str(rd),
                              gate_json_sha256=sha(score), gate_file_sha256=sha(self.gate),
                              wall_start=f'{date}T08:{it:02d}:00', wall_end=f'{date}T08:{it:02d}:30'))
        self.runs[uid] = dict(rd=rd, frames=frames, gio=gio, score=score)
        self.save()
        if so_h:                                       # RC1-2: a run is judged after its clip H comparison
            rl.append_row(os.path.join(self.ds, rl.SO_H), rl.SO_H_COLS,
                          dict(run_uid=uid, outcome_tam=outcome, outcome_sau=outcome, flags='', vuot='false',
                               D_H_mm='0.5', ghi_luc='2026-01-01T00:00:00'))
        return uid

    def u(self, uid, lan='H0', ok=True, xy=0.005, psi=0.20, frames=None, name=None, drop=(), **over):
        """A U file of scoring lan of run uid, under its results_dir."""
        run = self.runs[uid]
        rd = run['rd']
        fr = frames or run['frames']
        score_sha = sha(run['score']) if lan == 'H0' else sha(rd / 'score_H1.json')
        up = rl.fake_u_moc(rd, 'O1-F05', self.sources(lan), lan, fr, xy, psi, name or f'u_moc_{lan}.json', score_sha,
                           over.pop('tham_xy', 0.0), over.pop('tham_psi', 0.0))
        d = json.loads(open(up).read())
        if run['gio']:
            d['nguon'].append(dict(vai_tro='gio', duong_dan=run['gio'], sha256=sha(run['gio'])))
        d['nguon'] = [e for e in d['nguon'] if e['vai_tro'] not in drop]
        if not ok:
            d.update(ok=False, ly_do=['khop thu loi (FAKE)'], **dict.fromkeys(rl.U_FIELDS))
        d.update(over)
        return wj(rd / (name or f'u_moc_{lan}.json'), d)

    def sources(self, lan):
        return dict(self.common, session=self.ses1 if lan == 'H1' else self.ses)

    def record(self, path, lan='H0'):
        folder = os.path.dirname(path)
        if os.path.basename(folder) == 'h1':
            folder = os.path.dirname(folder)
        kt = rl.fake_moc_block(folder, path, self.sources(lan), lan)
        return dict(frames=sha(path), lan_cham=lan, lan_cham_id=kt['lan_cham_id'])

    def td(self, session='S1', ngay='2026-11-20', kq='dat', luot=None, thieu=(), name=None, h1=False, **over):
        """A premise file of a session; luot: {id: frames path}, by default every run of the session."""
        if luot is None:
            luot = {f'L{k}': self.runs[uid]['frames'] for k, uid in enumerate(self.runs) if uid.startswith(session)}
        d = dict(format='tien_de_buoi_v1', session_id=session, buoi=session, ngay=ngay, ket_qua=kq, ly_do=[],
                 nguon=[dict(vai_tro='u_so', duong_dan=self.u_so, sha256=sha(self.u_so)),
                        dict(vai_tro='session_H_a', duong_dan=self.ses, sha256=sha(self.ses)),
                        dict(vai_tro='session_H_z', duong_dan=self.ses1, sha256=sha(self.ses1))],
                 sha256=dict(u_so=sha(self.u_so), sessions={'H_a': sha(self.ses), 'H_z': sha(self.ses1)},
                             luot={k: self.record(p) if isinstance(p, str) else self.record(*p)
                                   for k, p in luot.items()}),
                 luot=list(luot), luot_thieu_kiem=list(thieu), mau_thuan=[], tap_neo={}, h1_ho_tro=h1)
        d.update(over)
        return wj(self.tmp / 'td' / (name or f'{session}_{kq}.json'), d)

    def after(self):
        return {r['run_uid']: r for r in rl.apply_moc(rl.live_rows(rl.read_rows(os.path.join(self.ds, rl.TUNING))),
                                                        self.ds)}

    def moc(self):
        return {r['run_uid']: r for r in rl.apply_moc(rl.live_rows(rl.read_rows(os.path.join(self.ds, rl.TUNING))),
                                                      self.ds)}

    def drop_row(self, name, keep):
        p = os.path.join(self.ds, name)
        rows = [r for r in rl.read_rows(p) if keep(r)]
        rl._write_all(p, rl.U_MOC_COLS if name == rl.U_MOC else rl.TIEN_DE_COLS, rows)


@pytest.fixture
def w(tmp_path):
    return World(tmp_path)


def full(w, *uids, session='S1', **td):
    for uid in uids:
        rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    rl.tien_de(w.ds, session, w.td(session, **td))


# ── 1, 2: every condition, missing files ────────────────────────────────────────────────────────────────────────

def test_x3_3_cd_complete_runs_keep_dat_and_khong_dat(w):
    a, b = w.run(1), w.run(2, outcome='khong_dat')
    full(w, a, b)
    got = w.after()
    assert (got[a]['run_outcome'], got[a]['moc_flags']) == ('dat', '')
    assert (got[b]['run_outcome'], got[b]['moc_flags']) == ('khong_dat', '')
    assert got[a]['U_moc_xy_m'] == '0.005'


def test_2_missing_files_never_keep_the_outcome(w):
    a = w.run(1)
    assert w.after()[a]['run_outcome'] == 'chua_ket_luan'
    assert w.after()[a]['moc_flags'] == 'cho_tien_de,cho_u_moc'
    full(w, a)
    assert w.after()[a]['run_outcome'] == 'dat'
    w.drop_row(rl.U_MOC, lambda r: False)                                  # RM1-1: deleting a row cannot raise it
    assert (w.after()[a]['run_outcome'], w.after()[a]['moc_flags']) == ('chua_ket_luan', 'cho_u_moc')
    w.drop_row(rl.TIEN_DE, lambda r: False)
    assert w.after()[a]['moc_flags'] == 'cho_tien_de,cho_u_moc'


# ── Liam 01/12 at CODE local_fe7756a8 ("Bỏ hai điều kiện này cho lượt tune"): _moc_mien ────────────────────────────

@pytest.mark.parametrize('stage', ['screen', 'confirm'])
def test_mien_tune_run_keeps_outcome_without_u_or_premise(w, stage):
    a, b = w.run(1, stage=stage), w.run(2, stage=stage, outcome='khong_dat')
    f = w.run(3)                                                          # final run (World default)
    got = w.after()
    assert (got[a]['run_outcome'], got[a]['moc_flags'], got[a]['U_moc_xy_m']) == ('dat', '', '')
    assert (got[b]['run_outcome'], got[b]['moc_flags']) == ('khong_dat', '')
    assert (got[f]['run_outcome'], got[f]['moc_flags']) == ('chua_ket_luan', 'cho_tien_de,cho_u_moc')


def test_mien_premise_and_u_never_lower_a_tune_run(w):
    a = w.run(1, stage='screen')
    rl.u_moc(w.ds, a, 'H0', w.u(a, xy=0.02, ok=True), w.gate)           # above the lock
    rl.tien_de(w.ds, 'S1', w.td(kq='khong_dat'))
    assert (w.after()[a]['run_outcome'], w.after()[a]['moc_flags']) == ('dat', '')


def test_mien_tune_runs_do_not_enter_a_final_session_scope(w):
    """RM2-2 scope of a premise: taken over the ruled runs only; a tune run of the same session id is not in it."""
    t, f = w.run(1, stage='screen'), w.run(2)
    rl.u_moc(w.ds, f, 'H0', w.u(f), w.gate)
    rl.tien_de(w.ds, 'S1', w.td(luot={'L1': w.runs[f]['frames']}))
    got = w.after()
    assert (got[f]['run_outcome'], got[f]['moc_flags']) == ('dat', '')
    assert (got[t]['run_outcome'], got[t]['moc_flags']) == ('dat', '')


def test_mien_clip_h_comparison_kept_for_tune_runs(w):
    """S05 4.3: the clip H comparison is still made for every run: a tune run without its so-h row waits."""
    a = w.run(1, stage='screen', so_h=False)
    assert (w.after()[a]['run_outcome'], w.after()[a]['moc_flags']) == ('chua_ket_luan', 'cho_so_h')
    # h1_khac_doan_buoi of so-h on a tune run: test_x3cd_2_so_h_checks_h1_run_and_closing_clip[screen-missing_*]


def test_mien_scope_is_stage_not_campaign():
    base = dict(platform='HW', campaign='A-PID')
    assert [rl._moc_mien(dict(base, stage=s)) for s in rl.STAGES] == [s in ('screen', 'confirm') for s in rl.STAGES]
    assert not rl._moc_mien(dict(base, platform='HIL', stage='screen'))
    assert not rl._moc_mien(dict(platform='HW', campaign='RQ2', stage='final'))


def test_2_lost_and_inconclusive_runs_are_kept(w):
    a, b = w.run(1, outcome='hong_he_do'), w.run(2, outcome='chua_ket_luan')
    got = w.after()
    assert got[a]['run_outcome'] == 'hong_he_do' and got[b]['run_outcome'] == 'chua_ket_luan'
    assert 'moc_flags' not in got[a]


# ── session premise ─────────────────────────────────────────────────────────────────────────────────────────────

def test_premise_not_dat_lowers_every_run_null_schema_accepted(w):
    a, b = w.run(1), w.run(2)
    for uid in (a, b):
        rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    # RM2-3: the missing-data schema of S6 (sha256.luot, sha256.u_so null, no tung_khung)
    rl.tien_de(w.ds, 'S1', w.td(kq='thieu_du_lieu', sha256=dict(u_so=None, luot=None, sessions=None)))
    got = w.after()
    assert {got[a]['moc_flags'], got[b]['moc_flags']} == {'tien_de_thieu'}


def test_premise_khong_dat(w):
    a = w.run(1)
    full(w, a, kq='khong_dat')
    assert w.after()[a]['moc_flags'] == 'tien_de_khong_dat'


def test_5_premise_of_another_day(w):
    a = w.run(1, date='2026-11-21')
    full(w, a)                                           # premise ngay 2026-11-20
    assert w.after()[a]['moc_flags'] == 'tien_de_khac_ngay'


def test_5_a_run_outside_the_scope_lowers_the_whole_session(w):
    a = w.run(1)
    b = w.run(2)
    for uid in (a, b):
        rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    rl.tien_de(w.ds, 'S1', w.td(luot={'L0': w.runs[a]['frames']}))
    got = w.after()
    assert got[a]['moc_flags'] == got[b]['moc_flags'] == 'tien_de_pham_vi_thieu'


def test_5_luot_thieu_kiem_lowers_that_run_only(w):
    a, b = w.run(1), w.run(2)
    full(w, a, b, thieu=('L1',))
    got = w.after()
    assert (got[a]['run_outcome'], got[b]['moc_flags']) == ('dat', 'tien_de_luot_thieu')


def test_5_a_lost_run_with_a_scoring_counts_in_the_scope(w):
    a, c = w.run(1), w.run(2, outcome='hong_he_do')
    rl.u_moc(w.ds, a, 'H0', w.u(a), w.gate)
    rl.tien_de(w.ds, 'S1', w.td(luot={'L0': w.runs[a]['frames']}))
    assert w.after()[a]['moc_flags'] == 'tien_de_pham_vi_thieu'


def test_x3_3_cd_frames_alone_do_not_identify_a_scoring_in_the_session(w):
    a, b = w.run(1), w.run(2, outcome='hong_he_do')
    path = w.runs[b]['score']
    score = json.loads(open(path).read())
    del score['khung_tuong_doi_v1']
    w.rows[1]['gate_json_sha256'] = sha(wj(path, score))
    w.save()
    td_path = w.td()
    td = json.loads(open(td_path).read())
    del td['sha256']['luot']['L1']['lan_cham_id']
    rl.tien_de(w.ds, 'S1', wj(td_path, td))
    rl.u_moc(w.ds, a, 'H0', w.u(a), w.gate)
    row = w.after()[a]
    assert (row['run_outcome'], row['moc_flags']) == ('chua_ket_luan', 'tien_de_pham_vi_thieu')


def test_8d_scope_taken_from_the_log_deleting_a_u_row_does_not_shrink_it(w):
    a, b = w.run(1), w.run(2, luoi=True)
    for uid in (a, b):
        rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    rl.tien_de(w.ds, 'S1', w.td(luot={'L0': w.runs[a]['frames']}))
    assert w.after()[a]['moc_flags'] == 'tien_de_pham_vi_thieu'
    w.drop_row(rl.U_MOC, lambda r: r['run_uid'] != b)                    # RM3-1
    got = w.after()
    assert got[a]['moc_flags'] == 'tien_de_pham_vi_thieu'                # b cannot be resolved: still in the scope
    assert got[b]['moc_flags'] == 'khong_gan_duoc_lan_cham,tien_de_pham_vi_thieu,cho_u_moc'


def test_4_luoi_scoring_through_the_time_file_outside_the_results_dir(w):
    a, b = w.run(1), w.run(2, luoi=True)
    full(w, a, b)
    got = w.after()
    assert got[a]['run_outcome'] == got[b]['run_outcome'] == 'dat'


@pytest.mark.parametrize('cover_all', [True, False])
def test_x3_3_cd_grid_manifest_covers_every_kept_node(w, cover_all):
    a = w.run(1, luoi=True)
    run = w.runs[a]
    clock = json.loads(open(run['gio']).read())
    clock['nodes_s'] = [0.0, 0.001]
    wj(run['gio'], clock)
    grid = json.loads(open(run['score']).read())
    kt = grid['khung_tuong_doi_v1']
    domains, refs = [], []
    for i, offset in enumerate(clock['nodes_s']):
        dom = dict(kt['mien_phai_phu'], nut=i, D_s=offset)
        block = dict(kt, mien_phai_phu=dom, gio_sha256=sha(run['gio']))
        node = wj(run['rd'] / f'node{i}.json', dict(task='O1-F05', outcome='dat', frames_sha256=sha(run['frames']),
                  esp32_sha256=clock['sha256']['esp32'], khung_tuong_doi_v1=block))
        domains.append(dom)
        refs.append(dict(nut=i, duong_dan=node, sha256=sha(node)))
    grid.update(nguon_nut=refs, nodes_ok=[True, True], hong_nut=[False, False], nodes_s=clock['nodes_s'],
                gio_sha256=sha(run['gio']))
    w.rows[0]['gate_json_sha256'] = sha(wj(run['score'], grid))
    w.save()
    path = w.u(a)
    u = json.loads(open(path).read())
    ref = next(x for x in u['nguon'] if x['vai_tro'] == 'manifest')
    mf = json.loads(open(ref['duong_dan']).read())
    mf['mien_da_tinh'] = domains if cover_all else domains[:1]
    u['manifest_sha256'] = ref['sha256'] = sha(wj(ref['duong_dan'], mf))
    rl.u_moc(w.ds, a, 'H0', wj(path, u), w.gate)
    rl.tien_de(w.ds, 'S1', w.td())
    assert w.after()[a]['run_outcome'] == ('dat' if cover_all else 'chua_ket_luan')
    assert w.after()[a]['moc_flags'] == ('' if cover_all else 'u_moc_khac_khung')


def test_4_luoi_scoring_needs_the_gio_source(w):
    b = w.run(1, luoi=True)
    with pytest.raises(rl.LogError, match='gio'):
        rl.u_moc(w.ds, b, 'H0', w.u(b, drop=('gio',)), w.gate)
    other = wj(w.tmp / 'gio' / 'other.json', {'sha256': {'frames': 'c' * 64}})
    with pytest.raises(rl.LogError, match='gio_sha256 differs'):
        ng = json.load(open(w.u(b)))['nguon']
        ng = [e if e['vai_tro'] != 'gio' else dict(e, duong_dan=other, sha256=sha(other)) for e in ng]
        rl.u_moc(w.ds, b, 'H0', w.u(b, name='u2.json', nguon=ng), w.gate)


def test_x3_3_cd_grid_cannot_replace_missing_nodes_with_a_single_domain(w):
    uid = w.run(1, luoi=True)
    path = w.runs[uid]['score']
    grid = json.loads(open(path).read())
    del grid['nguon_nut']
    w.rows[0]['gate_json_sha256'] = sha(wj(path, grid))
    w.save()
    with pytest.raises(rl.LogError, match='missing scored nodes'):
        rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)


def test_4_frames_sha256_and_time_file_must_agree(w):
    b = w.run(1, luoi=True)
    sc = json.load(open(w.runs[b]['score']))
    sc['frames_sha256'] = 'd' * 64
    with pytest.raises(rl.LogError, match='differ'):
        rl.frames_of(sc, ('gio', w.runs[b]['gio'], sha(w.runs[b]['gio'])), 'x')


# ── U of the run ────────────────────────────────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize('xy, psi, want', [(LOCK_XY, LOCK_PSI, ''), (0.0101, 0.2, 'u_moc_vuot'),
                                           (0.005, 0.51, 'u_moc_vuot'), (0.0, 0.0, '')])
def test_7_each_component_against_the_lock(w, xy, psi, want):
    a = w.run(1)
    rl.u_moc(w.ds, a, 'H0', w.u(a, xy=xy, psi=psi), w.gate)
    rl.tien_de(w.ds, 'S1', w.td())
    assert w.after()[a]['moc_flags'] == want


@pytest.mark.parametrize('field,value', [('xy', 0.011), ('tham_xy', 0.006), ('psi', 0.51), ('tham_psi', 0.24)])
def test_x3_3_cd_one_endpoint_exceeds_while_total_is_smaller(w, field, value):
    a = w.run(1)
    values = dict(xy=0.0, psi=0.0, tham_xy=0.0, tham_psi=0.0)
    values[field] = value
    row = rl.u_moc(w.ds, a, 'H0', w.u(a, **values), w.gate)
    assert row['u_moc_vuot'] == 'true'
    rl.tien_de(w.ds, 'S1', w.td())
    assert (w.after()[a]['run_outcome'], w.after()[a]['moc_flags']) == ('chua_ket_luan', 'u_moc_vuot')
    rows = [dict(row, u_moc_vuot='false')]
    rl._write_all(os.path.join(w.ds, rl.U_MOC), rl.U_MOC_COLS, rows)
    with pytest.raises(rl.LogError, match='comparison'):
        w.after()


@pytest.mark.parametrize('bad', [float('nan'), -0.001, True, '0.005', None])
def test_7_invalid_u_numbers_refused(w, bad):
    a = w.run(1)
    with pytest.raises(rl.LogError):
        rl.u_moc(w.ds, a, 'H0', w.u(a, U_moc_dong_xy_m=bad), w.gate)


def test_8_ok_false_null_branch(w):
    a = w.run(1)
    rl.u_moc(w.ds, a, 'H0', w.u(a, ok=False, drop=('u_so', 'session', 'dets')), w.gate)
    rl.tien_de(w.ds, 'S1', w.td())
    assert w.after()[a]['moc_flags'] == 'u_moc_khong_tinh'
    with pytest.raises(rl.LogError, match='ly_do'):
        rl.u_moc(w.ds, w.run(2), 'H0', w.u('S1:2', ok=False, ly_do=[]), w.gate)
    with pytest.raises(rl.LogError, match='sha256.frames'):
        rl.u_moc(w.ds, 'S1:2', 'H0', w.u('S1:2', ok=False, sha256={}), w.gate)
    with pytest.raises(rl.LogError, match='task'):
        rl.u_moc(w.ds, 'S1:2', 'H0', w.u('S1:2', ok=False, task=None), w.gate)


def test_8_ok_true_needs_every_source(w):
    a = w.run(1)
    with pytest.raises(rl.LogError, match='missing'):
        rl.u_moc(w.ds, a, 'H0', w.u(a, drop=('dets',)), w.gate)


@pytest.mark.parametrize('over, want', [
    (dict(car_pose=dict(CP, side_m=0.145)), 'u_moc_nguon_khac_khoa'),
    (dict(car_pose=dict(CP, tag_offset=[0.0, 0.0, 0.0])), ''),            # null = [0, 0, 0] (C8B 18/11)
    (dict(car_pose=dict(CP, h_m=0.22)), 'u_moc_nguon_khac_khoa'),
    (dict(bo_lay_mau='blm_FAKE_v2'), 'u_moc_nguon_khac_khoa')])
def test_7_sources_against_the_lock(w, over, want):
    a = w.run(1)
    rl.u_moc(w.ds, a, 'H0', w.u(a, **over), w.gate)
    rl.tien_de(w.ds, 'S1', w.td())
    assert w.after()[a]['moc_flags'] == want


@pytest.mark.parametrize('change', [dict(manifest_sha256='0' * 64), dict(U_moc_hieu_xy_m=0.001),
                                    dict(U_moc_hieu_psi_rad=1)])
def test_x3_3_cd_manifest_and_both_totals_verified(w, change):
    a = w.run(1)
    with pytest.raises(rl.LogError, match='manifest_sha256|U_moc_hieu'):
        rl.u_moc(w.ds, a, 'H0', w.u(a, **change), w.gate)


@pytest.mark.parametrize('missing', ['video_sha256', 'mien_phai_phu'])
def test_x3_3_cd_partial_run_identity_cannot_keep_the_verdict(w, missing):
    uid = w.run(1)
    path = w.runs[uid]['score']
    with open(path, encoding='utf-8') as f:
        sc = json.load(f)
    block = sc['khung_tuong_doi_v1']
    del block['lan_cham_id']
    if missing == 'video_sha256':
        del block['luot'][missing]
    else:
        del block[missing]
    assert rl._scoring_id(block) is None
    w.rows[0]['gate_json_sha256'] = sha(wj(path, sc))
    w.save()
    rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    rl.tien_de(w.ds, 'S1', w.td())
    run = w.after()[uid]
    assert run['run_outcome'] == 'chua_ket_luan' and 'u_moc_khac_khung' in run['moc_flags']


@pytest.mark.parametrize('field', rl.U_COMPONENTS)
def test_x3cd_umf_endpoint_differs_with_valid_total(w, field):
    uid = w.run(1)
    path = w.u(uid)
    data = json.load(open(path))
    data[field] += 0.001
    total = 'U_moc_hieu_xy_m' if field.endswith('_m') else 'U_moc_hieu_psi_rad'
    data[total] += 0.001
    with pytest.raises(rl.LogError, match='U numbers differ'):
        rl.u_moc(w.ds, uid, 'H0', wj(path, data), w.gate)


@pytest.mark.parametrize('reader', ['tien_de', 'apply_moc'])
@pytest.mark.parametrize('fault', ['other_session', 'wrong_role', 'ambiguous_role', 'missing_second_role'])
def test_x3cd_4_session_must_match_its_rehashed_role(w, reader, fault):
    uid = w.run(1)
    rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    path = w.td()
    premise = json.load(open(path))
    if reader == 'apply_moc':
        receipt = rl.tien_de(w.ds, 'S1', path)
        assert w.moc()[uid]['run_outcome'] == 'dat'
    premise['sha256']['sessions'] = {'H_a': sha(w.ses)}
    premise['nguon'] = [r for r in premise['nguon'] if r['vai_tro'] != 'session_H_z']
    if fault == 'missing_second_role':
        premise['sha256']['sessions']['H_z'] = sha(w.ses1)
    else:
        ref = next(r for r in premise['nguon'] if r['vai_tro'] == 'session_H_a')
        if fault in ('wrong_role', 'ambiguous_role'):
            premise['nguon'].append(dict(ref, vai_tro='session_H_b' if fault == 'wrong_role' else 'session_H_a'))
        ref.update(duong_dan=w.ses1, sha256=sha(w.ses1))
    wj(path, premise)
    ledger = os.path.join(w.ds, rl.TIEN_DE)
    if reader == 'apply_moc':
        # A historical receipt can have the correct hash of the inconsistent premise.
        rl._write_all(ledger, rl.TIEN_DE_COLS, [dict(receipt, sha256=sha(path))])
        with pytest.raises(rl.LogError, match='sha256.sessions'):
            w.moc()
    else:
        with pytest.raises(rl.LogError, match='sha256.sessions'):
            rl.tien_de(w.ds, 'S1', path)
        assert not rl.read_rows(ledger)


def test_x3cd_4_receipt_hashes_the_premise_whose_sources_were_verified(w, monkeypatch):
    w.run(1)
    path = w.td()
    checked_sha = sha(path)
    replacement = json.load(open(path))
    del replacement['sha256']['sessions']['H_z']
    verify_sources = rl._nguon

    def replace_after_verification(premise, *args, **kwargs):
        sources = verify_sources(premise, *args, **kwargs)
        wj(path, replacement)
        return sources

    with monkeypatch.context() as patch:
        patch.setattr(rl, '_nguon', replace_after_verification)
        receipt = rl.tien_de(w.ds, 'S1', path)
    assert receipt['sha256'] == checked_sha != sha(path)
    with pytest.raises(rl.LogError, match='changed since tien-de'):
        w.moc()


def _v4_grid_nodes(run, score, kept):
    clock = json.load(open(run['gio']))
    indices = range(kept[-1] + 1)
    clock['nodes_s'] = list(indices)
    clock_sha = sha(wj(run['gio'], clock))
    refs = score['khung_tuong_doi_v1']['nguon']
    tc = next(r for r in refs if r['vai_tro'] == 'tham_chieu')
    tc['sha256'] = sha(wj(tc['duong_dan'], dict(ids=[99], ids_sha256=gate_c8.sha256_ids([99]))))
    template = json.load(open(score['nguon_nut'][0]['duong_dan']))
    node_block = template['khung_tuong_doi_v1']
    del node_block['lan_cham_id']
    score.update(gio_sha256=clock_sha, nodes_s=clock['nodes_s'], nodes_ok=[k in kept for k in indices],
                 hong_nut=[False] * len(clock['nodes_s']), nguon_nut=[])
    domains = []
    for k in kept:
        domain = dict(nut=k, D_s=clock['nodes_s'][k], id_khung=[k + 1], id_khung_sha256=gate_c8.sha256_ids([k + 1]))
        block = dict(node_block, nguon_chien_dich=refs, gio_sha256=clock_sha, mien_phai_phu=domain)
        path = wj(run['rd'] / 'luoi' / f'nut_{k:03d}.json', dict(template, khung_tuong_doi_v1=block))
        score['nguon_nut'].append(dict(nut=k, duong_dan=path, sha256=sha(path)))
        domains.append(domain)
    return domains


@pytest.mark.parametrize('kept, frame_ids, declared, per_node, valid', [
    pytest.param(None, '1,2,3', {}, False, True, id='standalone'),
    pytest.param([0], '[99]', {}, False, False, id='missing-node-frame'),
    pytest.param([0], '[1,99]', dict(nut=[False]), False, False, id='boolean-node-index'),
    pytest.param([0], '[1,99]', dict(o_luoi=[[0, 1]]), False, False, id='extra-cell'),
    pytest.param([0], '[1,99]', {}, False, True, id='single-node-and-W'),
    pytest.param([0], '[1]', {}, False, False, id='missing-W'),
    pytest.param([0, 1, 3], '[1,2,4,99]', dict(o_luoi=[[0, 1]]), False, True, id='adjacent-cell-and-gap'),
    pytest.param([0, 1, 3], '[1,2,4,99]', {}, False, False, id='missing-adjacent-cell'),
    pytest.param([0, 1, 3], '[1,2,4,99]', dict(o_luoi=[[0, 1], [1, 3]]), False, False, id='cell-across-gap'),
    pytest.param([0], '[1,99]', {}, True, True, id='v6-with-v4-grid'),
    pytest.param([0], '[99]', {}, True, False, id='v6-with-incomplete-v4-grid'),
])
def test_x3cd_3_v4_domain_rechecks_nodes_cells_and_reference(w, kept, frame_ids, declared, per_node, valid):
    uid = w.run(1, luoi=kept is not None)
    run = w.runs[uid]
    ids = wt(run['rd'] / 'frame_ids.txt', frame_ids)
    score = json.loads(open(run['score']).read())
    block = score['khung_tuong_doi_v1']
    domains = _v4_grid_nodes(run, score, kept) if kept is not None else []
    domain = dict(nut=kept if kept is not None else [0], o_luoi=[], id_khung=sha(ids))
    domain.update(declared)
    block['mien_phai_phu'] = domain
    block['nguon'].append(dict(vai_tro='id_khung', duong_dan=ids, pham_vi='luot', sha256=sha(ids)))
    identity = dict(luot=block['luot'], cau_hinh_cham_sha256=block['cau_hinh_cham_sha256'], mien_phai_phu=domain,
                    nguon=sorted((s['vai_tro'], s['sha256']) for s in block['nguon']))
    sid = hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    block['lan_cham_id'] = sid
    w.rows[0]['gate_json_sha256'] = sha(wj(run['score'], score))
    w.save()
    path = w.u(uid)
    u = json.loads(open(path).read())
    ref = next(s for s in u['nguon'] if s['vai_tro'] == 'manifest')
    manifest = json.loads(open(ref['duong_dan']).read())
    manifest.update(mien_da_tinh=domains if per_node else domain, lan_cham_id=sid)
    u['manifest_sha256'] = ref['sha256'] = sha(wj(ref['duong_dan'], manifest))
    rl.u_moc(w.ds, uid, 'H0', wj(path, u), w.gate)
    td_path = w.td()
    td = json.loads(open(td_path).read())
    td['sha256']['luot']['L0']['lan_cham_id'] = sid
    rl.tien_de(w.ds, 'S1', wj(td_path, td))
    if not valid:
        row = w.after()[uid]
        assert (row['run_outcome'], row['moc_flags']) == ('chua_ket_luan', 'u_moc_khac_khung')
        return
    assert w.after()[uid]['run_outcome'] == 'dat'
    wt(ids, ' ' + frame_ids)  # Same frame IDs, different file bytes (§8.4).
    row = w.after()[uid]
    assert (row['run_outcome'], row['moc_flags']) == ('chua_ket_luan', 'u_moc_khac_khung')


def test_x3_3_cd_nonzero_tag_offset_refused(w):
    a = w.run(1)
    with pytest.raises(rl.LogError, match='tag_offset'):
        rl.u_moc(w.ds, a, 'H0', w.u(a, car_pose=dict(CP, tag_offset=[0, 0.001, 0])), w.gate)


def test_x3_3_cd_run_pose_at_domain_edge_can_differ_from_lock_pose(w):
    a = w.run(1)
    score_path = w.runs[a]['score']
    score = json.loads(open(score_path).read())
    cp = dict(CP, h_m=0.21)  # C8 lock pose 0.20 m, valid domain [0.19, 0.21] m
    score['khung_tuong_doi_v1']['car_pose'] = cp
    w.rows[0]['gate_json_sha256'] = sha(wj(score_path, score))
    w.save()
    path = w.u(a, car_pose=cp)
    u = json.loads(open(path).read())
    ref = next(x for x in u['nguon'] if x['vai_tro'] == 'manifest')
    mf = json.loads(open(ref['duong_dan']).read())
    mf['nguon']['car_pose'] = cp
    u['manifest_sha256'] = ref['sha256'] = sha(wj(ref['duong_dan'], mf))
    rl.u_moc(w.ds, a, 'H0', wj(path, u), w.gate)
    rl.tien_de(w.ds, 'S1', w.td())
    assert w.after()[a]['run_outcome'] == 'dat'


def test_7_another_tap_moc_file(w):
    a = w.run(1)
    tap2 = wt(w.tmp / 'common' / 'tap_moc_2.json', 'FAKE other tap_moc')
    ng = [e if e['vai_tro'] != 'tap_moc' else dict(e, duong_dan=tap2, sha256=sha(tap2))
          for e in json.load(open(w.u(a)))['nguon']]
    rl.u_moc(w.ds, a, 'H0', w.u(a, name='u2.json', nguon=ng), w.gate)
    rl.tien_de(w.ds, 'S1', w.td())
    assert w.after()[a]['moc_flags'] == 'u_moc_nguon_khac_khoa'


def test_8c_u_so_and_session_of_another_session(w):
    a, b = w.run(1), w.run(2)
    u2 = wt(w.tmp / 'common' / 'u_so_2.json', 'FAKE other u_so')
    ng = [e if e['vai_tro'] != 'u_so' else dict(e, duong_dan=u2, sha256=sha(u2)) for e in json.load(open(w.u(a)))['nguon']]
    rl.u_moc(w.ds, a, 'H0', w.u(a, name='u2.json', nguon=ng), w.gate)
    rl.u_moc(w.ds, b, 'H0', w.u(b), w.gate)
    # RM2-4: the session sha256 of b is a KEY of the mapping, not a value
    path = w.td()
    premise = json.load(open(path))
    premise['sha256']['sessions'] = {sha(w.ses): sha(w.ses1)}
    premise['nguon'][2]['vai_tro'] = 'session_' + sha(w.ses)
    rl.tien_de(w.ds, 'S1', wj(path, premise))
    got = w.after()
    assert got[b]['moc_flags'] == 'u_moc_khac_buoi'
    assert set(got[a]['moc_flags'].split(',')) == {'u_moc_khac_buoi', 'u_moc_khac_khung'}


def test_8c_sessions_must_be_a_mapping(w):
    w.run(1)
    with pytest.raises(rl.LogError, match='mapping'):
        rl.tien_de(w.ds, 'S1', w.td(sha256=dict(u_so=sha(w.u_so), sessions=[sha(w.ses)], luot={})))


# ── binding (RM1-2, RM1-4, RM1-5) ──────────────────────────────────────────────────────────────────────────────

def test_3_u_file_of_another_run_refused(w):
    a, b = w.run(1), w.run(2)
    # every source of the file exists and is unchanged, but its frames are those of run b (same task, same session)
    with pytest.raises(rl.LogError, match='not the frames of scoring H0'):
        rl.u_moc(w.ds, a, 'H0', w.u(a, frames=w.runs[b]['frames'], name='u_of_b.json'), w.gate)


def test_3_refusals_at_the_command(w):
    a = w.run(1)
    with pytest.raises(rl.LogError, match='results_dir'):
        rl.u_moc(w.ds, a, 'H0', wj(w.tmp / 'elsewhere.json', json.load(open(w.u(a)))), w.gate)
    with pytest.raises(rl.LogError, match='task'):
        rl.u_moc(w.ds, a, 'H0', w.u(a, task='O1-F02'), w.gate)
    with pytest.raises(rl.LogError, match='format'):
        rl.u_moc(w.ds, a, 'H0', w.u(a, format='u_moc_luot_v1'), w.gate)
    g2 = w.gate_file(w.tmp / 'gate2.json', U_moc_dong_xy_m=0.02)
    with pytest.raises(rl.LogError, match='not the one of the run'):
        rl.u_moc(w.ds, a, 'H0', w.u(a), g2)
    with pytest.raises(rl.LogError, match='H1'):
        rl.u_moc(w.ds, a, 'H1', w.u(a), w.gate)
    rl.u_moc(w.ds, a, 'H0', w.u(a), w.gate)
    with pytest.raises(rl.LogError, match='already'):
        rl.u_moc(w.ds, a, 'H0', w.u(a), w.gate)


@pytest.mark.parametrize('missing', [True, False])
def test_3_gate_file_without_the_lock_refused(tmp_path, missing):
    w = World(tmp_path, lock='x')
    if missing:
        gate = json.loads(open(w.gate).read())
        del gate['camera']['c8b']['moc_dich']
        wj(w.gate, gate)
    a = w.run(1)
    with pytest.raises(rl.LogError, match='moc_dich'):
        rl.u_moc(w.ds, a, 'H0', w.u(a), w.gate)


@pytest.mark.parametrize('what', ['lich', 'dets', 'tap_moc', 'u_so_td', 'u_file', 'td_file', 'gate'])
def test_6_a_changed_source_stops_the_apply(w, what):
    a = w.run(1)
    full(w, a)
    p = dict(lich=w.runs[a]['rd'] / 'lich.json', dets=w.runs[a]['rd'] / 'dets.npz', tap_moc=w.tap, u_so_td=w.u_so,
             u_file=w.runs[a]['rd'] / 'u_moc_H0.json', td_file=w.tmp / 'td' / 'S1_dat.json', gate=w.gate)[what]
    with open(p, 'a', encoding='utf-8') as f:
        f.write(' ')
    with pytest.raises(rl.LogError):
        w.after()


def test_lock_numbers_read_again(w):
    a = w.run(1)
    full(w, a)
    p = os.path.join(w.ds, rl.U_MOC)
    rows = rl.read_rows(p)
    rows[0]['khoa_U_moc_dong_xy_m'] = '0.5'
    rl._write_all(p, rl.U_MOC_COLS, rows)
    with pytest.raises(rl.LogError, match='lock numbers'):
        w.after()


@pytest.mark.parametrize('md_over', [
    dict(U_moc_dong_xy_m=True), dict(U_moc_tham_psi_rad=float('inf')), dict(U_moc_tham_xy_m=-1.0),
    dict(nguon=dict(bo_lay_mau='')), dict(nguon=dict(car_pose=dict(CP, tag_offset=[0, 0]))),
    dict(nguon=dict(car_pose=dict(CP, side_m=0)))])
def test_moc_dich_of_refuses_bad_locks(w, md_over):
    path = w.gate_file(w.tmp / 'gbad.json', **md_over)
    with pytest.raises(gate_c8.GateFileError):
        gate_c8.read_gate_c8(path)


# ── H1 (RM2-1, RM3-2, RM4-1) ───────────────────────────────────────────────────────────────────────────────────

def h1_setup(w, uid, h1_in_luot=True, thieu=(), xy_h1=0.005):
    """so-h above eps_H, H0 and H1 judged dat (so-h row written directly: apply_moc is tested alone here)."""
    rd = w.runs[uid]['rd']
    f1 = wt(rd / 'h1' / 'frames.csv', f'FAKE frames H1 {uid}')
    block = rl.fake_moc_block(rd, f1, w.sources('H1'), 'H1')
    h1 = dict(scoring_inputs(block), khung_tuong_doi_v1=block)
    h1_sha = sha(wt(rd / 'score_H1.json', json.dumps(h1, sort_keys=True, separators=(',', ':'), ensure_ascii=False)))
    sf = wj(rd / 'score_final.json', {'outcome': 'dat', 'calib_drift': {'h1_score': h1, 'h1_score_sha256': h1_sha,
                                                                         's0_session_sha256': sha(w.ses),
                                                                         's1_session_sha256': sha(w.ses1),
                                                                         'vuot': True, 'thieu_H1': False}})
    rl.append_row(os.path.join(w.ds, rl.SO_H), rl.SO_H_COLS,
                  dict(run_uid=uid, outcome_tam='dat', outcome_sau='dat', flags='calib_drift', vuot='true',
                       D_H_mm='3', score_final_file=sf, score_final_sha256=sha(sf), ghi_luc='2026-11-20T10:00:00'))
    w.runs[uid]['f1'] = f1
    rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    rl.u_moc(w.ds, uid, 'H1', w.u(uid, lan='H1', frames=f1, xy=xy_h1), w.gate)
    luot = {f'L{k}': w.runs[u]['frames'] for k, u in enumerate(w.runs)}
    if h1_in_luot:
        luot[f"L{list(w.runs).index(uid)}@H1"] = (f1, 'H1')
    rl.tien_de(w.ds, 'S1', w.td(luot=luot, thieu=thieu, h1=h1_in_luot))


@pytest.mark.parametrize('fault', ['other_run', 'task', 't0', 'esp32', 'video', 'same_session', 'wrong_lan',
                                   'other_segment', 'other_closing_clip', 'missing_segment', 'missing_h0_segment',
                                   'missing_closing_sha', 'missing_segment_lost_h1', 'missing_segment_split',
                                   'no_run_blocks'])
@pytest.mark.parametrize('stage', ['final', 'screen'])              # Liam 01/12: so-h kept for tune runs too
def test_x3cd_2_so_h_checks_h1_run_and_closing_clip(w, fault, stage):
    uid = w.run(1, so_h=False, stage=stage)
    run = w.runs[uid]
    gf = rl.read_gate_file(w.gate, allow_fake=True)
    gate = rl.floor_gate(rl.fake_gate(gate_file=gf, stage='screen'))
    s0 = json.load(open(run['score']))
    s0['gate_v3'] = gate
    segment = dict(h_mo_sha256='a' * 64, h_dong_sha256='b' * 64)
    s0['khung_tuong_doi_v1']['luot']['doan_buoi'] = segment
    if fault == 'missing_h0_segment':
        del s0['khung_tuong_doi_v1']['luot']['doan_buoi']
    del s0['khung_tuong_doi_v1']['lan_cham_id']
    s0['khung_tuong_doi_v1']['lan_cham_id'] = rl._scoring_id(s0['khung_tuong_doi_v1'])
    if fault == 'no_run_blocks':
        del s0['khung_tuong_doi_v1']
    w.rows[0].update(rl.gate_columns(gate, sha(wj(run['score'], s0))))
    w.save()
    frames = wt(run['rd'] / 'frames1.csv', 'H1 frames')
    common = w.sources('H0' if fault == 'same_session' else 'H1')
    block = rl.fake_moc_block(run['rd'], frames, common, 'H1')
    luot = block['luot']
    luot['doan_buoi'] = dict(segment)
    changes = dict(task='O1-F08', t0_log_us=9090000, esp32_sha256='e' * 64, video_sha256='f' * 64)
    for field, case in zip(changes, ('task', 't0', 'esp32', 'video')):
        if fault == case or fault == 'other_run' and case != 'task':
            luot[field] = changes[field]
    if fault == 'wrong_lan':
        luot['lan_cham'] = 'H0'
    if fault == 'other_segment':
        luot['doan_buoi']['h_mo_sha256'] = 'c' * 64
    if fault == 'other_closing_clip':
        wj(w.ses1, dict(video_sha256='c' * 64))
        next(r for r in block['nguon'] if r['vai_tro'] == 'session')['sha256'] = sha(w.ses1)
    if fault.startswith('missing_segment'):
        del luot['doan_buoi']
    if fault == 'missing_closing_sha':
        del luot['doan_buoi']['h_dong_sha256']
    del block['lan_cham_id']
    block['lan_cham_id'] = rl._scoring_id(block)
    h1 = dict(outcome='dat', gate_v3=gate, frames_sha256=sha(frames), khung_tuong_doi_v1=block)
    if fault == 'missing_segment_lost_h1':
        h1.update(outcome='hong_he_do', gate_v3=None)
    if fault == 'missing_segment_split':
        h1.update(outcome='khong_dat', gate_v3=rl.floor_gate(rl.fake_gate(e_trk=0.5, gate_file=gf, stage='screen')))
    if fault == 'no_run_blocks':
        del h1['khung_tuong_doi_v1']
    final = rl.fake_score_final(run['rd'], 3, h1)
    if fault.startswith('missing_') or fault == 'no_run_blocks':
        row = rl.so_h(w.ds, uid, final)
        assert row['outcome_sau'] == 'chua_ket_luan' and 'h1_khac_doan_buoi' in row['flags']
        # Replay a row written with the original combination rule, including an unverified H1 loss.
        combined = json.load(open(final))
        legacy = dict(row, outcome_sau=combined['outcome'], flags=','.join(combined['calib_drift']['flags']))
        rl._write_all(os.path.join(w.ds, rl.SO_H), rl.SO_H_COLS, [legacy])
        after, = rl.apply_after(w.rows, w.ds)
        assert after['run_outcome'] == 'chua_ket_luan' and 'h1_khac_doan_buoi' in after['moc_flags']
        assert not after.get(rl.SO_H_LOST)
    else:
        with pytest.raises(rl.LogError, match='H1'):
            rl.so_h(w.ds, uid, final)
        assert not rl.read_rows(os.path.join(w.ds, rl.SO_H))


@pytest.fixture
def so_h_pair(w):
    uid = w.run(1, so_h=False)
    run = w.runs[uid]
    gate = rl.floor_gate(rl.fake_gate(gate_file=rl.read_gate_file(w.gate, allow_fake=True), stage='screen'))
    h0 = json.load(open(run['score']))
    w.rows[0].update(rl.gate_columns(gate, sha(wj(run['score'], dict(h0, gate_v3=gate)))))
    w.save()
    frames = wt(run['rd'] / 'h1' / 'frames.csv', 'H1 frames')
    block = rl.fake_moc_block(run['rd'], frames, w.sources('H1'), 'H1')
    return uid, run['rd'], gate, block


def historical_h_row(w, uid, rd, h1):
    final = rl.fake_score_final(rd, 3, h1)
    data = json.load(open(final))
    data['calib_drift'].update(s0_session_sha256=sha(w.ses), s1_session_sha256=sha(w.ses1))
    row = rl.so_h(w.ds, uid, wj(final, data))
    assert row['outcome_sau'] == h1['outcome'] == rl.apply_so_h(w.rows, w.ds)[0]['run_outcome']
    return final, data, row


def check_bad_h_row(w, reader, final, data, row, match):
    cd = data['calib_drift']
    cd['h1_score_sha256'] = rl.canonical_sha256(cd['h1_score'])
    row['score_final_sha256'] = sha(wj(final, data))
    ledger = os.path.join(w.ds, rl.SO_H)
    if reader == 'so_h':
        rl._write_all(ledger, rl.SO_H_COLS, [])
        with pytest.raises(rl.LogError, match=match):
            rl.so_h(w.ds, row['run_uid'], final)
        assert rl.read_rows(ledger) == []
    else:
        rl._write_all(ledger, rl.SO_H_COLS, [row])
        with pytest.raises(rl.LogError, match=match):
            rl.apply_so_h(w.rows, w.ds)
        with pytest.raises(rl.LogError, match=match):
            rl.scoring_of(w.rows[0], w.ds, 'H1')


@pytest.mark.parametrize('reader', ['so_h', 'apply_so_h'])
@pytest.mark.parametrize('fault', ['copied_luot', 't0_log_us', 'esp32_sha256', 'video_sha256',
                                   's0_session_sha256', 's1_session_sha256'])
def test_x3v2_2_lost_h1_checks_own_score_and_sessions(w, so_h_pair, reader, fault):
    uid, rd, _, block = so_h_pair
    h1 = dict(scoring_inputs(block), khung_tuong_doi_v1=block, outcome='hong_he_do', gate_v3=None)
    final, data, row = historical_h_row(w, uid, rd, h1)
    cd = data['calib_drift']
    if fault.endswith('session_sha256'):
        cd[fault] = 'e' * 64
        match = fault
    else:
        fields = dict(t0_log_us=9090000, esp32_sha256='e' * 64, video_sha256='f' * 64)
        changes = {k: fields[k] for k in (('t0_log_us', 'esp32_sha256') if fault == 'copied_luot' else (fault,))}
        cd['h1_score'].update(changes)
        match = 'H1.*luot'
    check_bad_h_row(w, reader, final, data, row, match)


@pytest.mark.parametrize('reader', ['so_h', 'apply_so_h'])
@pytest.mark.parametrize('fault', ['other_csv', 'changed_file', 'other_csv_without_luot'])
def test_x3v3_2_direct_h1_checks_esp32_source(w, so_h_pair, reader, fault):
    uid, rd, _, block = so_h_pair
    csv_path = rd / 'esp32.csv'
    csv_path.write_bytes(b'FAKE ESP32')
    block['nguon'].append(dict(vai_tro='esp32', duong_dan=csv_path.name, sha256=sha(csv_path)))
    del block['lan_cham_id']
    block['lan_cham_id'] = rl._scoring_id(block)
    h1 = dict(scoring_inputs(block), khung_tuong_doi_v1=block, outcome='hong_he_do', gate_v3=None)
    final, data, row = historical_h_row(w, uid, rd, h1)

    if fault == 'changed_file':
        csv_path.write_bytes(b't_us,speed\n100,1\n')
    else:
        other = rd / 'other.csv'
        other.write_bytes(b't_us,speed\n200,2\n')
        stored_block = data['calib_drift']['h1_score']['khung_tuong_doi_v1']
        ref = next(r for r in stored_block['nguon'] if r['vai_tro'] == 'esp32')
        ref.update(duong_dan=other.name, sha256=sha(other))
        del stored_block['lan_cham_id']
        if fault == 'other_csv_without_luot':
            del stored_block['luot']
        else:
            stored_block['lan_cham_id'] = rl._scoring_id(stored_block)
    check_bad_h_row(w, reader, final, data, row, '(?i)H1.*esp32')


@pytest.mark.parametrize('reader', ['so_h', 'apply_so_h'])
@pytest.mark.parametrize('fault', ['node_t0', 'node_luot', 'node_sha', 'clock_esp32', 'clock_sha', 'clip', 'track'])
def test_x3v2_2_grid_h1_checks_hashed_inputs(w, so_h_pair, reader, fault):
    uid, rd, gate, block = so_h_pair
    run = block['luot']
    clock = dict(format='c8b_gio_v1', task=run['task'], nodes_s=[0., 1.],
                 sha256=dict(esp32=run['esp32_sha256'], frames=run['frames_sha256']))
    track = dict(video_sha256=run['video_sha256'], frames_sha256=run['frames_sha256'], session_sha256=sha(w.ses1))
    for role, obj in [('gio', clock), ('track', track)]:
        path = wj(rd / 'h1' / f'{role}.json', obj)
        block['nguon'].append(dict(vai_tro=role, duong_dan=path, sha256=sha(path)))
    del block['lan_cham_id']
    block['lan_cham_id'] = rl._scoring_id(block)
    refs = {r['vai_tro']: r for r in block['nguon']}
    h1 = dict(task=run['task'], outcome='dat', gate_v3=gate, trang_thai_luot='cham', n_nut_cham=2,
              gio_sha256=refs['gio']['sha256'], nodes_s=clock['nodes_s'], nodes_ok=[True, True],
              hong_nut=[False, False], nguon_nut=[], khung_tuong_doi_v1=block)
    for i, d in enumerate(clock['nodes_s']):
        domain = dict(block['mien_phai_phu'], nut=i, D_s=d)
        node = dict(scoring_inputs(block), outcome='dat', khung_tuong_doi_v1=dict(luot=run, mien_phai_phu=domain,
                    gio_sha256=h1['gio_sha256'], nguon_chien_dich=block['nguon']))
        del node['video_sha256']  # c7_score records the run video in the referenced track.
        path = wj(rd / 'h1' / f'nut_{i}.json', node)
        h1['nguon_nut'].append(dict(nut=i, duong_dan=path, sha256=sha(path)))
    final, data, row = historical_h_row(w, uid, rd, h1)
    grid = data['calib_drift']['h1_score']
    grid_refs = {r['vai_tro']: r for r in grid['khung_tuong_doi_v1']['nguon']}
    if fault.startswith('node'):
        ref = grid['nguon_nut'][1]
        node = json.load(open(ref['duong_dan']))
        if fault == 'node_luot':
            node['khung_tuong_doi_v1']['luot']['video_sha256'] = 'e' * 64
        elif fault == 'node_t0':
            node['t0_log_us'] = 9090000
        else:
            node['note'] = 'changed after hashing'
        digest = sha(wj(ref['duong_dan'], node))
        if fault != 'node_sha':
            ref['sha256'] = digest
    elif fault.startswith('clock'):
        ref = grid_refs['gio']
        if fault == 'clock_esp32':
            clock['sha256']['esp32'] = 'e' * 64
        else:
            clock['note'] = 'changed after hashing'
        digest = sha(wj(ref['duong_dan'], clock))
        if fault == 'clock_esp32':
            grid['gio_sha256'] = ref['sha256'] = digest
    elif fault == 'track':
        ref = grid_refs['track']
        ref['sha256'] = sha(wj(ref['duong_dan'], dict(track, video_sha256='e' * 64)))
    else:
        grid['clip'] = dict(clip_sha256='e' * 64)
    grid_block = grid['khung_tuong_doi_v1']
    if fault in ('clock_esp32', 'track'):
        # Keep the nodes and their hashes consistent with the replacement source.
        for ref in grid['nguon_nut']:
            node = json.load(open(ref['duong_dan']))
            node['khung_tuong_doi_v1'].update(nguon_chien_dich=grid_block['nguon'], gio_sha256=grid['gio_sha256'])
            node['esp32_sha256'] = clock['sha256']['esp32']
            ref['sha256'] = sha(wj(ref['duong_dan'], node))
    del grid_block['lan_cham_id']
    grid_block['lan_cham_id'] = rl._scoring_id(grid_block)
    check_bad_h_row(w, reader, final, data, row, 'H1')


def test_x3v2_2_unverified_h1_loss_is_inconclusive(w, so_h_pair):
    uid, rd, _, block = so_h_pair
    h1 = dict(scoring_inputs(block), khung_tuong_doi_v1=block, outcome='hong_he_do')
    final, data, old_row = historical_h_row(w, uid, rd, h1)
    cd = data['calib_drift']
    del cd['h1_score']['t0_log_us']
    cd['h1_score_sha256'] = rl.canonical_sha256(cd['h1_score'])
    old_row['score_final_sha256'] = sha(wj(final, data))
    ledger = os.path.join(w.ds, rl.SO_H)
    rl._write_all(ledger, rl.SO_H_COLS, [])
    row = rl.so_h(w.ds, uid, final)
    assert row['outcome_sau'] == 'chua_ket_luan' and 'h1_khac_doan_buoi' in row['flags']
    rl._write_all(ledger, rl.SO_H_COLS, [old_row])
    replay, = rl.apply_so_h(w.rows, w.ds)
    assert replay['run_outcome'] == 'chua_ket_luan' and not replay.get(rl.SO_H_LOST)


@pytest.mark.parametrize('reader', ['apply_after', 'apply_moc', 'u_moc'])
def test_x3cd_2_replay_refuses_other_run_with_matching_manifest_and_premise(w, monkeypatch, reader):
    original = rl.fake_moc_block
    other_run = False

    def score_block(*args, **kwargs):
        block = original(*args, **kwargs)
        block['luot']['doan_buoi'] = dict(h_mo_sha256='a' * 64, h_dong_sha256='b' * 64)
        if other_run and block['luot']['lan_cham'] == 'H1':
            block['luot'].update(t0_log_us=9090000, esp32_sha256='e' * 64, video_sha256='f' * 64)
        del block['lan_cham_id']
        block['lan_cham_id'] = rl._scoring_id(block)
        return block

    monkeypatch.setattr(rl, 'fake_moc_block', score_block)
    uid = w.run(1, so_h=False)
    run = w.runs[uid]
    gate = rl.floor_gate(rl.fake_gate(gate_file=rl.read_gate_file(w.gate, allow_fake=True), stage='screen'))
    h0 = json.load(open(run['score']))
    assert h0['khung_tuong_doi_v1']['luot']['t0_log_us'] == h0['t0_log_us'] != 9090000
    session0 = next(r for r in h0['khung_tuong_doi_v1']['nguon'] if r['vai_tro'] == 'session')
    session0['duong_dan'] = os.path.relpath(w.ses, run['rd'])
    w.rows[0].update(rl.gate_columns(gate, sha(wj(run['score'], dict(h0, gate_v3=gate)))))
    w.save()
    frames = wt(run['rd'] / 'h1' / 'frames.csv', 'H1 frames')
    luot = {'L0': run['frames'], 'L0@H1': (frames, 'H1')}

    def score_final():
        block = score_block(run['rd'], frames, w.sources('H1'), 'H1')
        session1 = next(r for r in block['nguon'] if r['vai_tro'] == 'session')
        session1['duong_dan'] = os.path.relpath(w.ses1, run['rd'] / 'h1')
        h1 = dict(outcome='dat', gate_v3=gate, frames_sha256=sha(frames), khung_tuong_doi_v1=block)
        return rl.fake_score_final(run['rd'], 3, h1, name='h1/score_final.json')

    so = rl.so_h(w.ds, uid, score_final())
    u0 = rl.u_moc(w.ds, uid, 'H0', w.u(uid), w.gate)
    u1 = rl.u_moc(w.ds, uid, 'H1', w.u(uid, 'H1', frames=frames), w.gate)
    rl.tien_de(w.ds, 'S1', w.td(luot=luot, h1=True))
    good, = rl.apply_after(w.rows, w.ds)
    assert (good['run_outcome'], good['moc_flags']) == ('dat', '')

    # Recreate the historical receipts with every H1 hash and scoring ID pointing to the other run.
    other_run = True
    so['score_final_sha256'] = sha(score_final())
    rl._write_all(os.path.join(w.ds, rl.SO_H), rl.SO_H_COLS, [so])
    path = w.u(uid, 'H1', frames=frames)
    u1['u_sha256'] = sha(path)
    rl._write_all(os.path.join(w.ds, rl.U_MOC), rl.U_MOC_COLS, [u0, u1])
    w.drop_row(rl.TIEN_DE, lambda _: False)
    premise = w.td(luot=luot, h1=True)
    rl.tien_de(w.ds, 'S1', premise)
    manifest = json.load(open(path + '.manifest.json'))
    assert manifest['file_cham_sha256'] == sha(run['rd'] / 'score_H1.json')
    assert manifest['lan_cham_id'] == json.load(open(premise))['sha256']['luot']['L0@H1']['lan_cham_id']

    with pytest.raises(rl.LogError, match='H1.*luot'):
        if reader == 'u_moc':
            w.drop_row(rl.U_MOC, lambda r: r['lan'] == 'H0')
            rl.u_moc(w.ds, uid, 'H1', path, w.gate)
        else:
            apply = rl.apply_after if reader == 'apply_after' else rl.apply_moc
            row, = apply(w.rows, w.ds)
            pytest.fail(f"{reader} accepted the other run: {row['run_outcome']=}, {row['moc_flags']=}")


@pytest.mark.parametrize('u_session, u_flag', [('missing', 'cho_u_moc'), ('H_z', 'u_moc_khac_buoi'),
                                              ('H_a', 'u_moc_khac_khung')])
def test_x3cd_4_h1_session_absent_from_verified_premise(w, u_session, u_flag):
    uid = w.run(1, so_h=False)
    h1_setup(w, uid)
    path = rl.read_rows(os.path.join(w.ds, rl.TIEN_DE))[0]['file']
    td = json.load(open(path))
    del td['sha256']['sessions']['H_z']
    # H_z still has a genuine source in nguon. Its SHA is outside the declared segment.
    w.drop_row(rl.TIEN_DE, lambda _: False)
    rl.tien_de(w.ds, 'S1', wj(path, td))
    if u_session != 'H_z':
        w.drop_row(rl.U_MOC, lambda r: r['lan'] != 'H1')
    if u_session == 'H_a':
        path = w.u(uid, 'H1', frames=w.runs[uid]['f1'])
        u = json.load(open(path))
        ref = next(r for r in u['nguon'] if r['vai_tro'] == 'session')
        ref.update(duong_dan=w.ses, sha256=sha(w.ses))
        rl.u_moc(w.ds, uid, 'H1', wj(path, u), w.gate)
    row = w.moc()[uid]
    assert row['run_outcome'] == 'chua_ket_luan'
    assert set(row['moc_flags'].split(',')) == {u_flag, 'h1_khac_doan_buoi'}


def _third_final_h1(w, h1_outcome):
    w.run(1, stage='final', so_h=False, outcome='hong_he_do')
    w.run(2, stage='final', so_h=False, outcome='hong_he_do')
    uid = w.run(3, stage='final', so_h=False)
    run = w.runs[uid]
    gf = rl.read_gate_file(w.gate, allow_fake=True)
    gate = rl.floor_gate(rl.fake_gate(gate_file=gf, stage='final'))
    score = json.load(open(run['score']))
    w.rows[2].update(rl.gate_columns(gate, sha(wj(run['score'], dict(score, gate_v3=gate)))))
    w.save()
    frames = wt(run['rd'] / 'frames1.csv', 'H1 frames')
    h1 = dict(outcome=h1_outcome, frames_sha256=sha(frames),
              khung_tuong_doi_v1=rl.fake_moc_block(run['rd'], frames, w.sources('H1'), 'H1'))
    if h1_outcome == 'khong_dat':
        h1['gate_v3'] = rl.floor_gate(rl.fake_gate(gate_file=gf, e_trk=0.5, stage='final'))
    return uid, rl.fake_score_final(run['rd'], 3.0, h1)


@pytest.mark.parametrize('h1_outcome', ['khong_dat', 'hong_he_do'])
def test_x3cd_4_apply_after_checks_session_of_split_or_lost_h1(w, h1_outcome):
    uid, score = _third_final_h1(w, h1_outcome)
    late = w.run(4, stage='final', so_h=False)
    rl.so_h(w.ds, uid, score)
    path = w.td()
    rl.tien_de(w.ds, 'S1', path)
    before = _after(w.ds)
    assert before[uid]['run_outcome'] == ('hong_he_do' if h1_outcome == 'hong_he_do' else 'chua_ket_luan')
    assert bool(before[late].get(rl.RETRO_FLAG)) == (h1_outcome == 'hong_he_do')

    premise = json.load(open(path))
    del premise['sha256']['sessions']['H_z']
    w.drop_row(rl.TIEN_DE, lambda _: False)
    rl.tien_de(w.ds, 'S1', wj(path, premise))
    after = _after(w.ds)
    assert (after[uid]['run_outcome'], after[uid].get('moc_flags')) == ('chua_ket_luan', 'h1_khac_doan_buoi')
    assert not after[uid].get(rl.SO_H_LOST) and after[uid].get('fail_cause') != rl.FAIL_SO_H
    assert not after[late].get(rl.RETRO_FLAG)
    assert after['S1:1']['run_outcome'] == 'hong_he_do'


@pytest.mark.parametrize('command', ['begin', 'end'])
@pytest.mark.parametrize('covered', [False, True], ids=['outside-premise', 'covered'])
def test_x3v2_7_final_loss_limit_uses_h1_session(w, command, covered):
    gain = fr.write_gain_file(str(w.tmp / 'gain_frozen.json'), fr.sample_gain())
    rl.freeze(w.ds, 'A-PID', 'khong_du_luot_xac_nhan', 'A-PID/G1', gain, at='2020-01-01T00:00:00')
    uid, score = _third_final_h1(w, 'hong_he_do')

    def begin_fourth():
        return rl.begin(w.ds, 'S2', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'final', gain_set='A-PID/G1')

    if command == 'end':
        begin_fourth()
    assert rl.so_h(w.ds, uid, score)['outcome_sau'] == 'hong_he_do'
    path = w.td()
    if not covered:
        premise = json.load(open(path))
        del premise['sha256']['sessions']['H_z']
        wj(path, premise)
    rl.tien_de(w.ds, 'S1', path)
    after = _after(w.ds)
    assert after[uid]['run_outcome'] == ('hong_he_do' if covered else 'chua_ket_luan')
    assert (rl.final_key(after[uid]) in rl.check_final_limits(list(after.values()))) == covered

    write = begin_fourth if command == 'begin' else lambda: rl.end(w.ds, 'hong_he_do', fail_cause='mat_khung_FAKE')
    if covered:
        with pytest.raises(rl.LogError, match='stopped after 3 lost runs'):
            write()
        assert len(_after(w.ds)) == 3
        assert bool(rl._load_open(w.ds)) == (command == 'end')
    else:
        write()
        if command == 'begin':
            assert rl._load_open(w.ds)['row']['run_uid'] == 'S2:1'
        else:
            assert _after(w.ds)['S2:1']['run_outcome'] == 'hong_he_do'


def test_8b_h1_covered_and_below_the_lock_keeps_dat(w):
    a, b = w.run(1, so_h=False), w.run(2)
    rl.u_moc(w.ds, b, 'H0', w.u(b), w.gate)
    h1_setup(w, a)
    got = w.moc()
    assert got[a]['run_outcome'] == 'dat' and got[b]['run_outcome'] == 'dat'


def test_x3_3_cd_h1_embedded_scoring_hash_recomputed(w):
    uid = w.run(1, so_h=False)
    h1_setup(w, uid)
    rows = rl.read_rows(os.path.join(w.ds, rl.SO_H))
    path = rows[0]['score_final_file']
    with open(path, encoding='utf-8') as f:
        score = json.load(f)
    score['calib_drift']['h1_score']['changed'] = True
    rows[0]['score_final_sha256'] = sha(wj(path, score))
    rl._write_all(os.path.join(w.ds, rl.SO_H), rl.SO_H_COLS, rows)
    with pytest.raises(rl.LogError, match='canonical embedded H1'):
        w.moc()


def test_8b_h1_above_the_lock(w):
    a = w.run(1, so_h=False)
    h1_setup(w, a, xy_h1=0.02)
    assert w.moc()[a]['moc_flags'] == 'u_moc_vuot'
    assert w.moc()[a]['U_moc_xy_m'] == '0.02'


def test_8b_h1_not_covered_lowers_that_run_only(w):
    a, b = w.run(1, so_h=False), w.run(2)
    rl.u_moc(w.ds, b, 'H0', w.u(b), w.gate)
    h1_setup(w, a, h1_in_luot=False)
    got = w.moc()
    assert (got[a]['moc_flags'], got[b]['run_outcome']) == ('tien_de_khong_phu_h1', 'dat')


def test_8b_h1_id_in_luot_thieu_kiem(w):
    a, b = w.run(1, so_h=False), w.run(2)
    rl.u_moc(w.ds, b, 'H0', w.u(b), w.gate)
    h1_setup(w, a, thieu=('L0@H1',))
    got = w.moc()
    assert (got[a]['moc_flags'], got[b]['run_outcome']) == ('tien_de_luot_thieu', 'dat')


def test_8b_h1_row_missing_and_so_h_row_removed(w):
    a = w.run(1, so_h=False)
    h1_setup(w, a)
    w.drop_row(rl.U_MOC, lambda r: r['lan'] != 'H1')
    assert w.moc()[a]['moc_flags'] == 'cho_u_moc'
    rl._write_all(os.path.join(w.ds, rl.SO_H), rl.SO_H_COLS, [])
    assert w.moc()[a]['moc_flags'] == 'cho_so_h'         # RC1-2: no so-h row, the scorings needed are unknown


def test_8b_h1_row_without_so_h_stops(w):
    a = w.run(1, so_h=False)
    h1_setup(w, a)
    rl._write_all(os.path.join(w.ds, rl.SO_H), rl.SO_H_COLS, [])
    with pytest.raises(rl.LogError, match='H1'):
        w.moc()


# ── summary, freeze, s05_final_table, begin ─────────────────────────────────────────────────────────────────────

def test_10_summary_counts_and_gate_file(w, monkeypatch):
    # the row checks of R134 / O1 v11.33 (boot answers, gate columns) are tested elsewhere; these FAKE rows lack them
    monkeypatch.setattr(rl, 'check_query_rows', lambda tun, ds: None)
    monkeypatch.setattr(rl, 'check_gate_rows', lambda tun, gate_file=None: None)
    monkeypatch.setattr(rl, 'apply_so_h', lambda tun, ds: tun)        # raw so-h rows (World); real ones: demo tests
    # explore car runs keep the rule (_moc_mien: tune runs exempt; final runs need a freeze row for summary)
    a, b = w.run(1, stage='explore'), w.run(2, stage='explore')
    rl.u_moc(w.ds, a, 'H0', w.u(a, xy=0.02), w.gate)                  # lowered
    rl.tien_de(w.ds, 'S1', w.td())                                     # b waits for its U file
    for recorded in w.rows:
        gain = fr.write_trial_gain(recorded['results_dir'])
        recorded.update(trial_gain_file=gain, trial_gain_sha256=sha(gain), boot_before=fr.BOOT)
    w.save()
    row = {r['campaign']: r for r in rl.summary(w.ds)}['A-PID']
    assert (row['moc_ha_n'], row['moc_cho_n']) == ('1', '1')
    g2 = rl.read_gate_file(w.gate_file(w.tmp / 'gate2.json', U_moc_dong_xy_m=0.02), allow_fake=True)
    with pytest.raises(rl.LogError, match='another gate file'):
        rl.summary(w.ds, gate_file=g2)


def test_11_freeze_confirm_block(w, monkeypatch):
    monkeypatch.setattr(rl, 'apply_so_h', lambda tun, ds: tun)        # so-h rows written directly below
    monkeypatch.setattr(rl, 'now', lambda: rl.dt.datetime(2026, 11, 21, 9))
    a = w.run(1, stage='confirm', block='B1')                         # its so-h row: ghi_luc 2026-01-01
    gain = fr.write_gain_file(str(w.tmp / 'gain_A_PID_G1.json'), fr.sample_gain())
    gf = rl.read_gate_file(w.gate, allow_fake=True)                   # KS-5: freeze reads the gate file
    # Liam 01/12 (_moc_mien): a confirm run of the fast path needs no U / premise file; only 2 x |G| is missing here
    with pytest.raises(rl.LogError, match=r'not exactly 2 valid runs at gate level\(s\) O1-F05 1'):   # KS-5, KS2-14
        rl.freeze(w.ds, 'A-PID', 'khoi_xac_nhan_dat', 'A-PID/G1', gain, at='2099-01-01T00:00:00', gate_file=gf)
    b = w.run(2, session='S2', stage='confirm', block='B1', outcome='khong_dat')
    with pytest.raises(rl.LogError, match='not all dat'):             # the outcome still decides the block
        rl.freeze(w.ds, 'A-PID', 'khoi_xac_nhan_dat', 'A-PID/G1', gain, at='2099-01-01T00:00:00', gate_file=gf)
    w.rows[-1]['run_outcome'] = 'dat'
    w.save()
    full(w, a, b)                       # rows typed for tune runs: files checked, times and numbers decide nothing
    rl.freeze(w.ds, 'A-PID', 'khoi_xac_nhan_dat', 'A-PID/G1', gain, at='2026-11-20T23:00:00', gate_file=gf)
    assert rl.freeze_rows(w.ds)['A-PID']['stop_reason'] == 'khoi_xac_nhan_dat'


def test_ks5_freeze_khoi_xac_nhan_dat_needs_the_gate_file(w, monkeypatch, capsys):
    """KS-5 (Sol S05 lock round 1; Liam 30/11 at CODE 'Cho lam'): without the gate file freeze cannot check
    2 x |G| (S05 4.3), so khoi_xac_nhan_dat is refused before anything is written; other stop reasons unchanged."""
    monkeypatch.setattr(rl, 'apply_so_h', lambda tun, ds: tun)
    a, b = w.run(1, stage='confirm', block='B1'), w.run(2, stage='confirm', block='B1')
    full(w, a, b)
    gain = fr.write_gain_file(str(w.tmp / 'gain_A_PID_G1.json'), fr.sample_gain())
    with pytest.raises(rl.LogError, match='needs --gate-file'):
        rl.freeze(w.ds, 'A-PID', 'khoi_xac_nhan_dat', 'A-PID/G1', gain, at='2099-01-01T00:00:00')
    args = ['--dataset', w.ds, 'freeze', '--campaign', 'A-PID', '--stop-reason', 'khoi_xac_nhan_dat',
            '--gain-set', 'A-PID/G1', '--gain-file', gain, '--at', '2099-01-01T00:00:00']
    assert rl.main(args) == 2 and 'needs --gate-file' in capsys.readouterr().err
    assert not os.path.exists(os.path.join(w.ds, rl.FREEZE))
    g2 = rl.read_gate_file(w.gate_file(w.tmp / 'gate2.json', U_moc_dong_xy_m=0.02), allow_fake=True)
    with pytest.raises(rl.LogError, match='scored with the gate file'):   # the gate file of the logged runs
        rl.freeze(w.ds, 'A-PID', 'khoi_xac_nhan_dat', 'A-PID/G1', gain, at='2099-01-01T00:00:00', gate_file=g2)
    assert rl.main(args + ['--gate-file', w.gate, '--gate-file-fake']) == 0
    assert rl.freeze_rows(w.ds)['A-PID']['stop_reason'] == 'khoi_xac_nhan_dat'
    rl.freeze(w.ds, 'A-LADRC', 'cham_tran_gio', 'A-LADRC/G1',                 # another reason: no gate file needed
              fr.write_gain_file(str(w.tmp / 'gain_A_LADRC_G1.json'), fr.sample_gain('LADRC')))


def test_12_final_table_uses_the_outcome_after_both(w, monkeypatch):
    import s05_final_table as s5
    w.run(1, stage='final', outcome='hong_he_do')
    w.rows[0].update(gate_json_sha256='', gate_file_sha256='', fail_cause='mat_khung_FAKE')
    w.save()
    seen = []

    def spy(tun, ds):
        seen.append(len(tun))
        raise rl.LogError('SPY')
    monkeypatch.setattr(rl, 'apply_after', spy)
    with pytest.raises(ValueError, match='SPY'):
        s5.load_runs(w.ds, 'score.json', 'esp32.csv', gate_file=w.gate, gate_file_fake=True)
    assert seen == [1]


def test_12_begin_does_not_use_the_rule(w, monkeypatch):
    monkeypatch.setattr(rl, 'apply_so_h', lambda tun, ds: tun)        # raw so-h rows (World)
    a = w.run(1)
    rl.u_moc(w.ds, a, 'H0', w.u(a, xy=0.02), w.gate)                  # a lowered by the rule
    run = rl.begin(w.ds, 'S1', 'A-PID', 'HW', 'PID', 'O1-F05', '0.5', 'screen', gain_set='A-PID/G1')
    assert run['row']['run_uid'] == 'S1:2'


def test_cli_u_moc_and_tien_de(w, capsys):
    a = w.run(1)
    assert rl.main(['--dataset', w.ds, 'u-moc', '--run-uid', a, '--file', w.u(a), '--gate-file', w.gate]) == 0
    assert rl.main(['--dataset', w.ds, 'tien-de', '--session', 'S1', '--file', w.td()]) == 0
    assert rl.main(['--dataset', w.ds, 'tien-de', '--session', 'S1', '--file', w.td()]) == 2
    with open(os.path.join(w.ds, rl.U_MOC), newline='', encoding='utf-8') as f:
        assert next(csv.reader(f)) == rl.U_MOC_COLS
    assert w.after()[a]['run_outcome'] == 'dat'


def test_s6_10_luot_is_the_list_of_ids(w):
    a = w.run(1)
    rl.u_moc(w.ds, a, 'H0', w.u(a), w.gate)
    good = json.load(open(w.td()))
    with pytest.raises(rl.LogError, match='list of run ids'):              # a mapping instead of the list
        rl.tien_de(w.ds, 'S1', wj(w.tmp / 'td' / 'x1.json', dict(good, luot={'L0': 1})))
    with pytest.raises(rl.LogError, match='every id of luot'):             # an id without frames
        rl.tien_de(w.ds, 'S1', wj(w.tmp / 'td' / 'x2.json', dict(json.load(open(w.td())), luot=['L0', 'L9'])))


def test_s6_10_h1_not_supported_lowers_every_run_needing_h1(w):
    """TD3-1 of CODE_KIEMCHEO: h1_ho_tro false, even with the H1 frames listed, every run needing H1 is lowered."""
    a, b = w.run(1, so_h=False), w.run(2)
    rl.u_moc(w.ds, b, 'H0', w.u(b), w.gate)
    h1_setup(w, a)
    p = os.path.join(w.ds, rl.TIEN_DE)
    td_file = rl.read_rows(p)[0]['file']
    d = json.load(open(td_file))
    rl._write_all(p, rl.TIEN_DE_COLS, [])
    rl.tien_de(w.ds, 'S1', wj(w.tmp / 'td' / 'no_h1.json', dict(d, h1_ho_tro=False)))
    got = w.moc()
    assert (got[a]['moc_flags'], got[b]['run_outcome']) == ('tien_de_khong_phu_h1', 'dat')


def test_s6_10_h1_frames_under_the_h0_id_do_not_cover_h1(w):
    """TD3-1: the H1 scoring with the same frames sha256 as H0 (one id in luot) is not an H1 coverage, h1_ho_tro or not."""
    a = w.run(1, so_h=False)
    rd, f0 = w.runs[a]['rd'], w.runs[a]['frames']
    block = rl.fake_moc_block(rd, f0, w.sources('H1'), 'H1')
    h1 = dict(scoring_inputs(block), khung_tuong_doi_v1=block)
    h1_sha = sha(wt(rd / 'score_H1.json', json.dumps(h1, sort_keys=True, separators=(',', ':'), ensure_ascii=False)))
    sf = wj(rd / 'score_final.json', {'outcome': 'dat', 'calib_drift': {'h1_score': h1, 'h1_score_sha256': h1_sha,
                                                                        's0_session_sha256': sha(w.ses),
                                                                        's1_session_sha256': sha(w.ses1)}})
    rl.append_row(os.path.join(w.ds, rl.SO_H), rl.SO_H_COLS,
                  dict(run_uid=a, outcome_tam='dat', outcome_sau='dat', flags='calib_drift', vuot='true',
                       D_H_mm='3', score_final_file=sf, score_final_sha256=sha(sf), ghi_luc='2026-11-20T10:00:00'))
    rl.u_moc(w.ds, a, 'H0', w.u(a), w.gate)
    rl.u_moc(w.ds, a, 'H1', w.u(a, lan='H1'), w.gate)
    rl.tien_de(w.ds, 'S1', w.td(h1=True))                       # luot = [L0] with the frames of H0 = H1
    assert w.moc()[a]['moc_flags'] == 'tien_de_khong_phu_h1'
    w.drop_row(rl.TIEN_DE, lambda _: False)
    rl.tien_de(w.ds, 'S1', w.td(h1=True, luot={'L0': f0, 'L0@H1': (f0, 'H1')}))
    assert w.moc()[a]['run_outcome'] == 'dat'


def test_rc1_3_h1_record_needs_lan_cham_h1(w):
    """RC1-3: a second id with the H1 frames but no lan_cham is a record of H0, not a coverage of H1."""
    a = w.run(1, so_h=False)
    h1_setup(w, a, h1_in_luot=False)
    p = os.path.join(w.ds, rl.TIEN_DE)
    d = json.load(open(rl.read_rows(p)[0]['file']))
    rl._write_all(p, rl.TIEN_DE_COLS, [])
    d['luot'].append('X')
    d['sha256']['luot']['X'] = dict(frames=sha(w.runs[a]['f1']))       # no lan_cham: H0
    d['h1_ho_tro'] = True
    rl.tien_de(w.ds, 'S1', wj(w.tmp / 'td' / 'h1_no_lan.json', d))
    assert w.moc()[a]['moc_flags'] == 'tien_de_khong_phu_h1'


def test_rc1_4_gate_sha_of_every_u_row(w):
    a, b = w.run(1), w.run(2)
    full(w, a, b)
    p = os.path.join(w.ds, rl.U_MOC)
    rows = rl.read_rows(p)
    rows[1]['gate_file_sha256'] = 'b' * 64
    rl._write_all(p, rl.U_MOC_COLS, rows)
    with pytest.raises(rl.LogError, match='gate_file_sha256 of the row'):
        w.after()


# ── the demo: the whole chain with the real so-h (RC1-1, RC1-2, RC1-6) ─────────────────────────────────────────

@pytest.fixture
def demo(tmp_path):
    d = str(tmp_path / 'dry')
    rl.demo(d)
    return d


def _after(ds):
    return {r['run_uid']: r for r in rl.apply_after(rl.live_rows(rl.read_rows(os.path.join(ds, rl.TUNING))), ds)}


def _rows_of(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def _drop(ds, name, cols, keep):
    rl._write_all(os.path.join(ds, name), cols, [r for r in rl.read_rows(os.path.join(ds, name)) if keep(r)])


def _final_dat(ds):
    return next(r for r in rl.read_rows(os.path.join(ds, rl.TUNING))
                if r['session_id'] == 'FAKE-F1' and r['run_outcome'] == 'dat')


def _table(ds, out):
    import s05_final_table as T
    os.makedirs(out)
    assert T.main(['table', '--dataset', ds, '--out', out, '--gate-file', os.path.join(ds, 'FAKE_gate_c8.json'), '--gate-file-fake']) == 0
    return {r['run_uid']: r for r in _rows_of(os.path.join(out, 'S05_final_runs.csv'))}


def test_demo_chain_keeps_every_judged_car_run(demo):
    got = _after(demo)
    car = {r['run_uid']: r for r in got.values() if r['platform'] == 'HW' and 'moc_flags' in r}
    # FAKE-A1:2 (khong_dat), the final dat run; FAKE-A1:3 is chua_ket_luan at so-h (split), not under the rule
    assert len(car) == 2 and all(r['moc_flags'] == '' for r in car.values())
    # Liam 01/12 (_moc_mien): the tune run keeps its outcome without U; its U columns stay empty
    assert {r['stage']: (r['run_outcome'], r['U_moc_xy_m']) for r in car.values()} == {
        'screen': ('khong_dat', ''), 'final': ('dat', '0.004')}
    rows = {r['campaign']: r for r in _rows_of(os.path.join(demo, rl.SUMMARY))}
    assert all((r['moc_cho_n'], r['moc_ha_n']) == ('0', '0') for r in rows.values())


def test_demo_final_table_exports_the_outcome_flags_and_u(demo, tmp_path):
    uid = _final_dat(demo)['run_uid']
    t = _table(demo, str(tmp_path / 't1'))
    assert (t[uid]['outcome'], t[uid]['moc_flags'], t[uid]['U_moc_xy_m']) == ('dat', '', '0.004')
    _drop(demo, rl.TIEN_DE, rl.TIEN_DE_COLS, lambda r: r['session_id'] != 'FAKE-F1')
    t = _table(demo, str(tmp_path / 't2'))
    assert (t[uid]['outcome'], t[uid]['moc_flags']) == ('chua_ket_luan', 'cho_tien_de')


def test_demo_rc1_1_vuot_edited_by_hand_stops(demo):
    uid = _final_dat(demo)['run_uid']
    p = os.path.join(demo, rl.SO_H)
    rows = rl.read_rows(p)
    for r in rows:
        if r['run_uid'] == uid:
            r['vuot'] = 'true'
    rl._write_all(p, rl.SO_H_COLS, rows)
    with pytest.raises(rl.LogError, match='vuot'):
        _after(demo)


def test_demo_rc1_2_so_h_row_removed_waits(demo):
    uid = _final_dat(demo)['run_uid']
    _drop(demo, rl.SO_H, rl.SO_H_COLS, lambda r: r['run_uid'] != uid)
    got = _after(demo)[uid]
    assert (got['run_outcome'], got['moc_flags']) == ('chua_ket_luan', 'cho_so_h')
    row = {r['campaign']: r for r in rl.summary(demo, gate_file=rl.read_gate_file(
        os.path.join(demo, 'FAKE_gate_c8.json'), allow_fake=True))}['A-PID']
    assert row['moc_cho_n'] == '1'


def test_demo_real_so_h_above_eps_needs_and_checks_h1(demo):
    """so-h above eps_H with H0 and H1 both khong_dat (real so-h, checked by check_score_final): U of H1 needed;
    with it, the premise (h1_ho_tro false) does not cover H1, so the run is chua_ket_luan (S6-10b TD3-1)."""
    uid = 'FAKE-A1:2'
    r = next(x for x in rl.read_rows(os.path.join(demo, rl.TUNING)) if x['run_uid'] == uid)
    d = r['results_dir']
    gf = rl.read_gate_file(os.path.join(demo, 'FAKE_gate_c8.json'), allow_fake=True)
    f1 = rl.fake_frames(os.path.join(d, 'h1'), 'H1 ' + uid)
    common = {k: os.path.join(demo, 'FAKE_moc', f'FAKE_{k}.json') for k in ('tap_moc', 'u_so', 'session')}
    premise_row, = [x for x in rl.read_rows(os.path.join(demo, rl.TIEN_DE)) if x['session_id'] == r['session_id']]
    premise = json.load(open(premise_row['file']))
    common['session'] = next(e['duong_dan'] for e in premise['nguon'] if e['vai_tro'] == 'session_H_z')
    h1 = dict(khung_tuong_doi_v1=rl.fake_moc_block(d, f1, common, 'H1'), FAKE=True, outcome='khong_dat', frames_sha256=sha(f1), gate_v3=rl.floor_gate(rl.fake_gate(
        e_trk=0.5, gate_file=gf, level=r['trajectory'], stage='screen')))
    _drop(demo, rl.SO_H, rl.SO_H_COLS, lambda x: x['run_uid'] != uid)
    rl.so_h(demo, uid, rl.fake_score_final(d, 3.0, h1=h1, name='sf_h1.json'))
    got = _after(demo)[uid]
    # Liam 01/12 (_moc_mien): FAKE-A1:2 is a screen run: the H1 scoring is checked by so-h, no U / premise needed
    # (before: chua_ket_luan 'tien_de_khong_phu_h1,cho_u_moc'; the final-run case is test_8b_*, test_s6_10_*)
    assert (r['stage'], got['run_outcome'], got['moc_flags']) == ('screen', 'khong_dat', '')
    rl.u_moc(demo, uid, 'H1', rl.fake_u_moc(d, r['trajectory'], common, lan='H1', frames=f1, xy=0.02),
             os.path.join(demo, 'FAKE_gate_c8.json'))
    got = _after(demo)[uid]                            # a U above the lock typed anyway decides nothing for it
    assert (got['run_outcome'], got['moc_flags'], got['U_moc_xy_m']) == ('khong_dat', '', '')


# ── S05 v3.44 (O1 v11.40): caps and clip H hours (CODE 18/11) ─────────────────────────────────────────────────────

def _summary_rows(ds):
    gf = rl.read_gate_file(os.path.join(ds, 'FAKE_gate_c8.json'), allow_fake=True)
    return {r['campaign']: r for r in rl.summary(ds, gate_file=gf)}


def test_s05_h4_h5_lowered_runs_stay_in_the_caps(demo):
    """S05 v3.44 §4.3 H4-H5: a run made chua_ket_luan by the premise / anchor rule still counts in the car-run and
    hour caps (§4.1), like any chua_ket_luan run. Liam 01/12 (_moc_mien): tune runs are no longer lowered by it, so
    the tune session losing its premise changes nothing; the final run losing its premise waits, caps unchanged."""
    keep = ('N_HW', 'N_HW_tune', 'N_hong', 'T_operator_h', 'T_tune_no_hoc_h', 'cap_hit')
    before = {k: _summary_rows(demo)['A-PID'][k] for k in keep}
    _drop(demo, rl.TIEN_DE, rl.TIEN_DE_COLS, lambda r: r['session_id'] != 'FAKE-A1')
    after = _summary_rows(demo)['A-PID']
    assert after['moc_cho_n'] == '0' and _after(demo)['FAKE-A1:2']['run_outcome'] == 'khong_dat'
    _drop(demo, rl.TIEN_DE, rl.TIEN_DE_COLS, lambda r: r['session_id'] != 'FAKE-F1')
    after = _summary_rows(demo)['A-PID']
    assert after['moc_cho_n'] == '1'                                   # the final dat run waits for its premise
    assert {k: after[k] for k in keep} == before


def test_s05_h6_clip_h_hours_in_t_and_apart(demo):
    """S05 v3.44 §3.2 H6: an effort row of clip H filming (ghi_chu 'clip_h ...', the campaign code) is in T_operator
    and T_tune like any effort row, and given apart in T_clip_h_h; a B-chung row is split like the others."""
    b = _summary_rows(demo)
    rl.effort(demo, '2026-11-20', '07:00', '07:15', campaign='A-PID', ghi_chu='clip_h FAKE 4 clip H buoi FAKE-A1')
    rl.effort(demo, '2026-11-20', '07:15', '07:21', campaign='A-PID', ghi_chu='FAKE other work')
    rl.effort(demo, '2026-11-20', '12:00', '12:30', campaign='B-chung', ghi_chu='clip_h FAKE buoi chung')
    a = _summary_rows(demo)
    assert a['A-PID']['T_clip_h_h'] == '0.250' and b['A-PID']['T_clip_h_h'] == '0.000'
    for k in ('T_operator_h', 'T_tune_no_hoc_h'):
        assert abs(float(a['A-PID'][k]) - float(b['A-PID'][k]) - 0.35) < 1e-9, k
    assert a['B-chung']['T_clip_h_h'] == '0.500'
    assert float(a['B-PID']['T_clip_h_h']) + float(a['B-LADRC']['T_clip_h_h']) == 0.5


def test_rs1_1_clip_h_is_never_hoc(demo):
    """RS1-1: clip H filming counts in the hour cap, so a clip_h row cannot carry the hoc label."""
    with pytest.raises(rl.LogError, match='clip_h row cannot be hoc'):
        rl.effort(demo, '2026-11-20', '07:00', '07:15', campaign='A-PID', nhan='hoc', ghi_chu='clip_h FAKE')
    with pytest.raises(rl.LogError, match='clip_h row cannot be hoc'):
        rl.hoc_start(demo, 'A-PID', 'clip_h FAKE')
    p = os.path.join(demo, rl.EFFORT)
    rows = rl.read_rows(p)
    rows.append(dict(rows[0], chien_dich='A-PID', khoan='', nhan='hoc', ghi_chu=f'{rl.MANUAL} clip_h FAKE by hand'))
    rl._write_all(p, rl.EFFORT_COLS, rows)
    with pytest.raises(rl.LogError, match='cannot be hoc'):
        _summary_rows(demo)


def test_rs1_2_short_effort_rows_keep_their_time(demo):
    """RS1-2 (Liam 18/11 "Sửa luôn"): gio with 4 decimals (0.36 s); four 1-minute clip_h rows give the hours of one
    4-minute row within the quantum (0.18 s per row; RS3-1), a 5 s row no longer vanishes (0.01 h was 36 s per row)."""
    b = _summary_rows(demo)['A-PID']
    for m in range(4):
        r = rl.effort(demo, '2026-11-20', f'07:0{m}', f'07:0{m + 1}', campaign='A-PID', ghi_chu=f'clip_h FAKE {m}')
        assert r['gio'] == '0.0167'
    rl.effort(demo, '2026-11-20', '07:10:00', '07:10:05', campaign='A-PID', ghi_chu='clip_h FAKE 5 s')
    a = _summary_rows(demo)['A-PID']
    assert a['T_clip_h_h'] == '0.068'                                   # 4 x 0.0167 + 0.0014 h
    assert abs(float(a['T_tune_no_hoc_h']) - float(b['T_tune_no_hoc_h']) - 0.068) < 0.0015


def test_rs3_1_split_and_joined_rows_agree_within_the_quantum(tmp_path):
    """RS3-1: the same 4 minutes as four rows or as one row; the stored gio sums differ by at most 0.18 s per row."""
    d = str(tmp_path / 'e')
    os.makedirs(d)
    split = [float(rl.effort(d, '2026-11-20', f'07:0{m}', f'07:0{m + 1}', campaign='A-PID', ghi_chu='clip_h x')['gio'])
             for m in range(4)]
    joined = float(rl.effort(d, '2026-11-20', '08:00', '08:04', campaign='A-PID', ghi_chu='clip_h y')['gio'])
    assert abs(sum(split) - 4 / 60) * 3600 <= 0.18 * 4 + 1e-9
    assert abs(joined - 4 / 60) * 3600 <= 0.18 + 1e-9
    assert abs(sum(split) - joined) * 3600 <= 0.18 * 5 + 1e-9


# ── Sol review round 1 (06/12): KC1-1, a fast-route H0 node identifies its run ─────────────────────────────────

def fast_h0(rd, task, node_over=None, report_over=None, session_sha=''):
    """A fast-route H0 (c7_nhanh cham, FAKE): the node file under nhanh/cham/mot_nut — khung_tuong_doi_v1 without
    a luot block, nguon a dict — and the ket_luan_nhanh.json naming it (sha256.{esp32,frames,clip,session,mot_nut},
    luot.{luot_id,task,session_video_sha256})."""
    node = dict(task=task, outcome='dat', nhanh=True, t0_log_us=1310000.0,
                esp32_sha256=rl.fake_run_inputs()['esp32_sha256'], frames_sha256='f' * 64,
                khung_tuong_doi_v1=dict(nguon=dict(FAKE=1)))
    node.update(node_over or {})
    nut = wj(os.path.join(rd, 'nhanh', 'cham', 'mot_nut', 'nut.json'), node)
    report = dict(nhan='duong_nhanh_v1',
                  sha256=dict(esp32=node['esp32_sha256'], frames=node['frames_sha256'],
                              clip=rl.fake_run_inputs()['video_sha256'], session=session_sha,
                              mot_nut=sha(nut)),
                  luot=dict(luot_id='FAKE', task=task, session_video_sha256='a' * 64))
    report.update(report_over or {})
    return nut, wj(os.path.join(rd, 'nhanh', 'cham', 'ket_luan_nhanh.json'), report)


@pytest.mark.parametrize('fault', [None, 'h_mo', 't0', 'no_session_video', 's0'])
def test_kc1_1_fast_h0_node_identifies_the_run(w, fault):
    """KC1-1: the H0 of a fast-route run (its ket_luan names the node; khung_tuong_doi_v1 carries no luot) still
    identifies the run at the clip H comparison: task, t0, esp32 and clip come from the node and its ket_luan,
    the session from sha256.session, the opening clip from luot.session_video_sha256."""
    uid = w.run(1, so_h=False)
    run = w.runs[uid]
    rd = run['rd']
    gf = rl.read_gate_file(w.gate, allow_fake=True)
    gate = rl.floor_gate(rl.fake_gate(gate_file=gf, stage='screen'))
    nut, _ = fast_h0(rd, 'O1-F05', node_over=dict(gate_v3=gate), session_sha=sha(w.ses))
    w.rows[0].update(rl.gate_columns(gate, sha(nut)))
    w.save()
    frames = wt(rd / 'h1' / 'frames.csv', 'H1 frames')
    block = rl.fake_moc_block(rd, frames, w.sources('H1'), 'H1')
    if fault == 'h_mo':
        block['luot']['doan_buoi']['h_mo_sha256'] = 'c' * 64
    if fault == 't0':
        block['luot']['t0_log_us'] = 9090000
    if fault in ('h_mo', 't0'):
        block['lan_cham_id'] = rl._scoring_id(block)
    h1 = dict(scoring_inputs(block), outcome='dat', gate_v3=gate, khung_tuong_doi_v1=block)
    final = rl.fake_score_final(rd, 3, h1, h0_name='nhanh/cham/mot_nut/nut.json')
    data = json.load(open(final))
    data['calib_drift']['s0_session_sha256'] = sha(w.ses1) if fault == 's0' else sha(w.ses)
    wj(final, data)
    kl = os.path.join(rd, 'nhanh', 'cham', 'ket_luan_nhanh.json')
    if fault == 'no_session_video':
        rep = json.load(open(kl))
        del rep['luot']['session_video_sha256']
        wj(kl, rep)
    if fault in ('h_mo', 't0', 's0'):
        with pytest.raises(rl.LogError):
            rl.so_h(w.ds, uid, final)
    elif fault == 'no_session_video':
        row = rl.so_h(w.ds, uid, final)
        assert row['outcome_sau'] == 'chua_ket_luan' and 'h1_khac_doan_buoi' in row['flags']
    else:
        row = rl.so_h(w.ds, uid, final)
        assert row['outcome_sau'] == 'dat' and 'h1_khac_doan_buoi' not in row['flags']
