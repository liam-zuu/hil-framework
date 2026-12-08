"""S05 v3.67. Exercise the floor CLI with synthetic captures and the on-disk plan."""
import datetime as dt
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import gate_c8
import rq3_log as R
import s05_fake_runs as fake
import s05_final_table as table
import s05_kiem_cuoi_plan as plan


def fast_nut(d, task, fields=None):
    """A c7_nhanh cham layout under the run folder d (FAKE): nhanh/cham/mot_nut/nut.json (the fields of score.json
    plus the fast ones, so its SHA differs) and the ket_luan_nhanh.json naming it (nhan duong_nhanh_v1,
    sha256.mot_nut; luot.task the run task). fields: more node keys (outcome hong_he_do, t1_kind, ...)."""
    d = Path(d)
    node = json.loads((d / 'score.json').read_text())
    node.update(task=task, nhanh=True, t0_log_us=1310000.0, esp32_sha256='e' * 64, frames_sha256='f' * 64)
    node.update(fields or {})
    nut = d / 'nhanh' / 'cham' / 'mot_nut' / 'nut.json'
    nut.parent.mkdir(parents=True, exist_ok=True)
    nut.write_text(json.dumps(node))
    report = dict(nhan='duong_nhanh_v1',
                  sha256=dict(esp32=node['esp32_sha256'], frames=node['frames_sha256'], clip='c' * 64,
                              session='5' * 64, mot_nut=R.sha256_file(nut)),
                  luot=dict(luot_id='FAKE', task=task, session_video_sha256='a' * 64))
    (nut.parent.parent / 'ket_luan_nhanh.json').write_text(json.dumps(report))
    return nut


def so_inputs(d, day_file='score.json'):
    """The dau_vao a c7_nhanh so of run folder d would record: the fast ket_luan and the full-chain node
    (score.json here; a K grid's node file would take its own SHA and frames_sha256)."""
    d = Path(d)
    report = json.loads((d / 'nhanh/cham/ket_luan_nhanh.json').read_text())
    day = json.loads((d / day_file).read_text())
    return dict(nhanh_frames_sha256=report['sha256']['frames'], nhanh_dets_sha256=None,
                day_frames_sha256=day.get('frames_sha256'), day_dets_sha256=None,
                cham_nhanh_sha256=R.sha256_file(d / 'nhanh/cham/ket_luan_nhanh.json'),
                cham_day_sha256=R.sha256_file(d / day_file))


def pending_task(root, uid):
    """The trajectory of a run still waiting for its primary score (O1-F05 once already graded)."""
    return next((p['row']['trajectory'] for p in R.pending_runs(root) if p['row']['run_uid'] == uid), 'O1-F05')


class Floor:
    def __init__(self, root, monkeypatch):
        self.root = root
        self.time = dt.datetime(2026, 12, 6, 8)
        monkeypatch.setattr(R, 'now', lambda: self.time)
        self.sets = {}
        for owner in R.GAIN_OWNERS:
            ctrl = plan.controller_of(owner)
            path = fake.write_gain_file(str(root / ('gain_' + owner + '.json')), fake.sample_gain(ctrl))
            gs = owner + '/G01'
            self.sets[owner] = dict(gain_set_id=gs, gain_file=path, gain_sha256=R.sha256_file(path))
            if owner in R.TUNED:
                R.freeze(str(root), owner, 'het_ung_vien', gs, path)
        self.items, _ = plan.write_plan(root, 'real', self.sets, 407, {}, 'khoi_con', True)
        self.gp = str(root / 'gate.json')
        gate_c8.write_gate(self.gp, gate_c8.fake_gate(tuple(R.FIG8)))
        self.gf = R.read_gate_file(self.gp, True)
        self.tick()

    def tick(self, seconds=1):
        self.time += dt.timedelta(seconds=seconds)

    def cli(self, *args):
        return R.main(['--dataset', str(self.root), *map(str, args)])

    def close(self, item, ref=''):
        run = R.begin(str(self.root), 'S', item['owner'], 'HW', item['controller'], item['trajectory'],
                      item['speed_mps'], 'final', item['gain_set_id'], replaces_run_uid=ref)
        uid = run['row']['run_uid']
        R.step(str(self.root), 'run')
        self.tick(7)
        d = self.root / ('capture' + run['row']['iter_no'])
        g = R.floor_gate(R.fake_gate(gate_file=self.gf, level=item['trajectory']))
        qb, qa = fake.write_final_run(str(d), 'HW', fake.sample_gain(item['controller']),
                                      score_extra=dict(task=item['trajectory'], gate_v3=g, outcome='dat'))
        assert self.cli('end', '--cho-cham', '--results-dir', d, '--query-before', qb, '--query-after', qa,
                        '--esp32-log', 'esp32.csv', '--gain-ack', 'gain_ack.txt') == 0
        fast_nut(d, item['trajectory'])
        self.tick()
        return uid, d

    def grade(self, run, reason='F', *extra):
        uid, d = run
        route = 'nhanh' if reason in ('F', 'K_dat') else 'day_du'
        gate = d / 'nhanh/cham/mot_nut/nut.json' if route == 'nhanh' else d / 'score.json'
        return self.cli('cham', '--run-uid', uid, '--outcome', 'dat', '--gate-file', self.gp, '--gate-file-fake',
                        '--gate-json', gate, '--duong-cham', route, '--ly-do', reason,
                        '--plan-dir', self.root, *extra)

    def screen(self, run, *extra, node=None):
        # node: fields of the screened fast node (outcome hong_he_do for a loss, the run task always)
        uid, d = run
        if node is not None:
            fast_nut(d, pending_task(self.root, uid), node)
        return self.cli('sang-loc', '--run-uid', uid, '--gate-json', d / 'nhanh/cham/mot_nut/nut.json', *extra)


@pytest.fixture
def floor(tmp_path, monkeypatch):
    return Floor(tmp_path, monkeypatch)


def so_file(path, k2_dat=True, m=0.0021, deg=0.16, v_m=0.0, v_deg=0.0, dau_vao=None):
    """A c7_nhanh so output (compare_frames, compare_verdict): K2's five metrics on the spec thresholds, K3's cells with
    thresholds m / deg (c7_nhanh: 5 % of U) and values v_m / v_deg; dat as c7_nhanh judges them. dau_vao: the input
    digests the file records (so_inputs of the run folder; KC1-7 checks them against the run)."""
    k2 = {k: dict(gia_tri=0.0, nguong=v, dat=k2_dat) for k, v in
          dict(xy_max_mm=0.5, psi_max_deg=0.05, goc_max_px=0.1, hop_le_mot_ben_pct=1.0, lien_tiep=6).items()}
    k3 = {k: dict(gia_tri='dat', nguong='dat', dat=True) for k in ['outcome'] + [f'g{i}_state' for i in range(1, 6)]}
    k3.update({f'g1_t_done_{i}_s': dict(gia_tri=0.0, nguong=0.0167, dat=True) for i in (1, 2)})
    k3.update({f'{g}_{s}_m': dict(gia_tri=v_m, nguong=m, dat=v_m <= m) for g in ('g2', 'g3', 'g4')
               for s in ('q', 'lo', 'hi')})
    k3.update({f'g5_{s}_deg': dict(gia_tri=v_deg, nguong=deg, dat=v_deg <= deg) for s in ('q', 'lo', 'hi')})
    k3_dat = all(c['dat'] for c in k3.values())
    out = dict(K2=dict(k2, dat=k2_dat), K3=dict(k3, dat=k3_dat), dat=k2_dat and k3_dat)
    if dau_vao is not None:
        out['dau_vao'] = dau_vao
    Path(path).write_text(json.dumps(out))


def test_pending_time_ids_checks_and_retry(floor, monkeypatch):
    f = floor
    i = next(p for p in f.items if p['trajectory'] in R.FIG8)
    a, b = f.close(i), f.close(i)
    assert [a[0], b[0]] == ['S:1', 'S:2']
    assert not R.read_rows(f.root / R.TUNING)
    for call in (lambda: R.summary(f.root), lambda: R.freeze(str(f.root), 'A-PID', 'het_ung_vien', '', ''),
                 lambda: table.load_runs(f.root, 'score.json', 'esp32.csv')):
        with pytest.raises((R.LogError, ValueError), match='cho cham'):
            call()
    assert plan.cmd_check(f.root, f.root) == 1
    f.tick(7200)
    assert f.grade(b, 'F', '--outcome', 'khong_dat') == 2
    # Failure between the two appends is recoverable even while a different run is open.
    real_append = R.append_row
    def interrupted(path, cols, row):
        if Path(path).name == R.FINAL_ROUTE:
            raise OSError('interrupted')
        return real_append(path, cols, row)
    R.begin(str(f.root), 'S', i['owner'], 'HW', i['controller'], i['trajectory'], i['speed_mps'],
            'final', i['gain_set_id'])
    with monkeypatch.context() as m:
        m.setattr(R, 'append_row', interrupted)
        with pytest.raises(OSError, match='interrupted'):
            f.grade(b)
    assert f.grade(b) == 0 and f.grade(b) == 2
    assert R._require_open(f.root)['row']['run_uid'] == 'S:3'
    assert f.grade(a) == 0
    rows = R.read_rows(f.root / R.TUNING)
    assert [r['run_uid'] for r in rows] == [b[0], a[0]]
    for r in rows:
        assert r['t_run_s'] == '7' and r['t_operator_wait_s'] == '0'
        assert (dt.datetime.fromisoformat(r['wall_end']) - dt.datetime.fromisoformat(r['wall_start'])).seconds == 7
    assert len(R.read_rows(f.root / R.FINAL_ROUTE)) == 2
    assert not R.pending_runs(f.root)


@pytest.mark.parametrize('stage,platform,owner', [('screen', 'HW', 'A-PID'), ('explore', 'HW', 'A-PID'),
                                                   ('final_hil', 'HIL', 'RQ2')])
def test_defer_only_floor_final(floor, stage, platform, owner):
    R.begin(str(floor.root), 'S', owner, platform, 'PID', 'O1-F05', '0.5', stage, 'A-PID/G01')
    assert floor.cli('end', '--cho-cham') == 2
    assert R._load_open(floor.root) and not R.pending_runs(floor.root)


@pytest.mark.parametrize('bad', ['query', 'ack', 'gain', 'gate', 'fail_cause', 'clock', 'replacement'])
def test_cham_keeps_final_checks(floor, bad):
    f = floor
    item = next(p for p in f.items if p['trajectory'] in R.FIG8)
    run = f.close(item, 'missing:1' if bad == 'replacement' else '')
    uid, d = run
    opts = []
    if bad == 'query':
        Path(R.pending_runs(f.root)[0]['query_files'][0][0]).write_text('wrong boot')
    elif bad == 'ack':
        (d / 'gain_ack.txt').unlink()
    elif bad == 'gain':
        p = d / 'esp32.csv.events.txt'
        p.write_bytes(b'\n'.join(x for x in p.read_bytes().splitlines()
                                 if not x.split(b' ', 1)[-1].startswith(b'#gain,')))
    elif bad == 'gate':
        p = d / 'nhanh/cham/mot_nut/nut.json'                         # the fast primary of route F
        data = json.loads(p.read_text())
        data['gate_v3']['g3']['state'] = 'khong_dat'
        p.write_text(json.dumps(data))
    elif bad == 'fail_cause':
        opts = ['--fail-cause', R.FAIL_SO_H]
    elif bad == 'clock':
        opts = ['--outcome', 'hong_he_do', '--fail-cause', R.C8B_GIO_FAIL]
    assert f.grade(run, 'F', *opts) == 2
    assert R.pending_runs(f.root)[0]['row']['run_uid'] == uid
    assert not R.read_rows(f.root / R.TUNING)


@pytest.mark.parametrize('c,q,common,expected,thr', [
    ('g2', .1021, .01, True, {}), ('g3', .2, .0979, True, {}), ('g4', .10210001, .09789999, False, {}),
    ('g5', 7.66, 0, True, {}), ('g5', 8., 7.34, True, {}), ('g5', 7.66001, 7.33999, False, {}),
    ('g3', .301, .01, True, {'g3': .3})])
def test_middle_q_only(c, q, common, expected, thr):
    from s05_final_scoring import near_gate
    g = {g: dict(q=0, lo=.1, hi=7.5, chung=dict(q=0)) for g in ('g2', 'g3', 'g4', 'g5')}
    g[c]['q_so_do'] = dict(q=q, q_chung=common, nut=2)
    assert near_gate(g, dict({'g2': .1, 'g5': 7.5}, **thr)) is expected


def test_k_grid_uses_middle_node(tmp_path):
    from s05_final_scoring import fast_facts
    from types import SimpleNamespace
    g = R.floor_gate(R.fake_gate())
    g['g4']['q'] = .099
    p = tmp_path / 'middle.json'
    p.write_text(json.dumps(dict(gate_v3=g)))
    score = dict(gate_v3=dict(R.floor_gate(R.fake_gate()), luoi={}), nodes_s=[-.001, 0, .001],
                 nodes_ok=[True] * 3, nguon_nut=[dict(nut=1, duong_dan=p.name, sha256=R.sha256_file(p))])
    gf = SimpleNamespace(data={'dieu_2b': {'thresholds': {'g2': .1, 'g5': 7.5}}})
    assert fast_facts(score, tmp_path / 'grid.json', gf) == (False, True)


def test_k_evidence_and_fallback(floor, capsys):
    from s05_final_scoring import comparison
    f = floor
    first = next(p for p in f.items if p['trajectory'].startswith('O1-K'))
    later = next(p for p in f.items if p['cell'] == first['cell'] and p['rep'] == 2)
    a, b = f.close(first), f.close(first)       # K block 1 and, same cell, the first attempt of its block 2 item
    pair = a[1] / 'so.json'
    nut_a = a[1] / 'nhanh/cham/mot_nut/nut.json'
    # S2: K of blocks 2-5 waits for the K control of block 1; a floor K run is graded with the plan
    capsys.readouterr()
    assert f.grade(b, 'luat_lui') == 2 and 'chua quyet' in capsys.readouterr().err
    assert f.cli('cham', '--run-uid', b[0], '--outcome', 'dat', '--gate-file', f.gp, '--gate-file-fake', '--gate-json',
                 b[1] / 'score.json', '--duong-cham', 'day_du', '--ly-do', 'luat_lui') == 2
    # K block 1: the full chain, and a judged pair needs its comparison file (KC1-6/7: with --diem-nhanh, the fast
    # node it compared, and the file's dau_vao checked against this run)
    assert f.grade(a, 'K_dat') == 2 and f.grade(a, 'doi_chung_K') == 2
    pair.write_text(json.dumps(dict(K2=dict(dat=True), K3=None, dat=True, dau_vao=so_inputs(a[1]))))
    assert f.grade(a, 'doi_chung_K', '--file-so', pair, '--diem-nhanh', nut_a) == 2
    # Q1 (a): c7_nhanh passes 2.11 mm on 5 % of U (2.122 mm), S05 4.3 (2) fails it on 2.1 mm. The failing pair
    # decides the control 'truot' at once; block 2-5 then takes luat_lui.
    so_file(pair, m=0.0021218831251085617, deg=0.15988747040821782, v_m=0.00211, dau_vao=so_inputs(a[1]))
    assert f.grade(a, 'doi_chung_K', '--file-so', pair, '--diem-nhanh', nut_a) == 0
    rec = next(x for x in R.read_rows(f.root / R.FINAL_ROUTE) if x['run_uid'] == a[0])
    assert rec['so_dat'] == 'false' and '0.0021218831' in rec['so_nguong'] and 'dat file true' in rec['so_nguong']
    assert f.grade(b, 'K_dat') == 2
    assert f.grade(b, 'luat_lui') == 0
    rows = R.read_rows(f.root / R.TUNING)
    mapping = {a[0]: first['order'], b[0]: later['order']}
    check = lambda rs=rows: plan.route_problems([first, later], rs, mapping, f.root)
    assert not check()
    # Same valid records, wrong plan reps. The plan, including the replacement pointer, decides the block.
    assert plan.route_problems([first, later], rows, {**mapping, b[0]: first['order']}, f.root)
    assert plan.route_problems(f.items, rows, mapping, f.root) == []          # truot needs no other item
    routes = R.read_rows(f.root / R.FINAL_ROUTE)
    def write():
        R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    so_file(pair, dau_vao=so_inputs(a[1]))
    _, dat, note = comparison(pair)
    routes[0].update(so_dat=dat, so_sha256=R.sha256_file(pair), so_nguong=note)
    write()
    assert plan.route_problems(f.items, rows, mapping, f.root)      # passing pair, 11 items left: not decided
    assert check()                                  # plan [first, later]: control 'dat', luat_lui flagged
    # A valid nhanh record takes the fast node as primary (KC1-9): the tuning row of b is made to match it here.
    nut_b = b[1] / 'nhanh/cham/mot_nut/nut.json'
    rows_b = [dict(r, gate_json_sha256=R.sha256_file(nut_b)) if r['run_uid'] == b[0] else r for r in rows]
    routes[1].update(gate_json=str(nut_b.resolve()), gate_json_sha256=R.sha256_file(nut_b),
                     duong_cham='nhanh', ly_do='K_dat', diem_nhanh=str(nut_b.resolve()),
                     nhanh_sha256=R.sha256_file(nut_b))
    write()
    assert not check(rows_b)
    graded = routes[0]['cham_luc']
    routes[0]['cham_luc'] = '9999'                  # comparisons finished later cannot license a fast primary
    write()
    assert check(rows_b)
    # mat_dau takes a fast node that lost the car (KC1-9): write one for a, the record keeps its sha.
    lost_a = fast_nut(a[1], first['trajectory'], dict(outcome='hong_he_do', t1_kind='loi_theo_doi'))
    routes[0].update(cham_luc=graded, ly_do='mat_dau', file_so='', so_dat='', so_sha256='', so_nguong='',
                     diem_nhanh=str(lost_a.resolve()), nhanh_sha256=R.sha256_file(lost_a))
    write()
    assert check(rows_b)                            # zero comparable pairs: 'truot', K_dat flagged
    routes[1].update(gate_json=str((b[1] / 'score.json').resolve()),
                     gate_json_sha256=R.sha256_file(b[1] / 'score.json'),
                     duong_cham='day_du', ly_do='luat_lui', diem_nhanh='', nhanh_sha256='')
    write()
    assert not check()
    routes[0]['gate_json_sha256'] = ''
    write()
    assert check()


@pytest.mark.parametrize('v_m,v_deg,file_dat,spec_dat', [
    (0.0021, 0.16, False, True),            # on the spec numbers; c7_nhanh's 0.159887 deg fails G5
    (0.00211, 0.0, True, False),            # within 5 % of U (2.122 mm), beyond 2.1 mm
    (0.0, 0.15995, False, True),
    (0.0, 0.1601, False, False)])
def test_k3a_spec_numbers(tmp_path, v_m, v_deg, file_dat, spec_dat):
    from s05_final_scoring import comparison
    p = tmp_path / 'so.json'
    so_file(p, m=0.0021218831251085617, deg=0.15988747040821782, v_m=v_m, v_deg=v_deg)
    assert json.loads(p.read_text())['dat'] is file_dat
    _, dat, note = comparison(p)
    assert dat == str(spec_dat).lower() and '0.1598874704' in note


def test_k3a_keeps_k2_and_states(tmp_path):
    from s05_final_scoring import comparison
    p = tmp_path / 'so.json'
    so_file(p, k2_dat=False)
    assert comparison(p)[1] == 'false'
    so_file(p)
    assert comparison(p)[1] == 'true'
    d = json.loads(p.read_text())
    d['K3']['g3_state']['dat'] = d['K3']['dat'] = d['dat'] = False
    p.write_text(json.dumps(d))
    assert comparison(p)[1] == 'false'
    so_file(p)
    d = json.loads(p.read_text())
    d['K2']['xy_max_mm']['nguong'] = 0.6
    p.write_text(json.dumps(d))
    with pytest.raises(ValueError, match='K2 xy_max_mm'):
        comparison(p)
    so_file(p)
    d = json.loads(p.read_text())
    del d['K3']['g5_hi_deg']
    p.write_text(json.dumps(d))
    with pytest.raises(ValueError, match='g5_hi_deg'):
        comparison(p)


def test_k_control_rule():
    sets = {o: dict(gain_set_id=o + '/G01', gain_file='', gain_sha256='') for o in plan.OWNERS}
    items = plan.plan_rows('real', sets, 407, 'khoi_con')
    control = [p for p in items if p['rep'] == 1 and p['trajectory'].startswith('O1-K')]
    assert len(control) == 12

    def book(entries):
        rows, routes, item_of = [], {}, {}
        for j, (p, outcome, why, so) in enumerate(entries, 1):
            uid = f'S:{j}'
            rows.append(dict(run_uid=uid, run_outcome=outcome, attempt_no=str(j)))
            if outcome != 'cho_cham':
                routes[uid] = dict(run_uid=uid, ly_do=why, file_so='' if so is None else 'so.json',
                                   so_dat='' if so is None else str(so).lower(), cham_luc=f'2026-12-06T09:{j:02d}',
                                   attempt_no=str(j))
            item_of[uid] = p['order']
        return rows, item_of, routes
    ok = [(p, 'dat', 'doi_chung_K', True) for p in control]
    assert plan.k_control(items, *book(ok)) == 'dat'
    assert plan.k_control(items, *book(ok[:11])) is None                      # an item without its sample yet
    assert plan.k_control(items, *book(ok[:5] + [(control[5], 'khong_dat', 'doi_chung_K', False)])) == 'truot'
    assert plan.k_control(items, *book([(p, 'dat', 'mat_dau', None) for p in control])) == 'truot'   # no pair
    # The sample is the first run the primary score does not confirm lost.
    assert plan.k_control(items, *book([(control[0], 'hong_he_do', 'doi_chung_K', None)] + ok)) == 'dat'
    # An earlier run still waiting leaves the item unknown, but every graded run with its file gives a pair
    # (KC1-6): the failing pair of the run after it already decides 'truot'.
    wait = [(control[0], 'cho_cham', '', None), (control[0], 'dat', 'doi_chung_K', False)] + ok[1:]
    assert plan.k_control(items, *book(wait)) == 'truot'
    rows, item_of, routes = book(ok)
    assert plan.k_control(items, rows, item_of, routes, before='2026-12-06T09:05') is None
    # A cell stopped after three confirmed losses has no sample; with the others passing the control passes.
    lost3 = [(control[0], 'hong_he_do', 'doi_chung_K', None)] * 3 + ok[1:]
    assert plan.k_control(items, *book(lost3)) is None
    assert plan.k_control(items, *book(lost3), stopped={control[0]['cell']}) == 'dat'


def test_floor_history_out_of_counts():
    def run(j, outcome, ref='', screen=''):
        return {'run_uid': f'S:{j}', 'stage': 'final', 'platform': 'HW', 'campaign': 'A-PID',
                'gain_set_id': 'A-PID/G01', 'trajectory': 'O1-F05', 'speed_mps': '0.5', 'run_outcome': outcome,
                'replaces_run_uid': ref, R.FLOOR_ATTEMPT: str(j), R.FLOOR_SCREEN: screen}
    # S05 4.6 v3.59: screened lost on the fast route, replaced, then the primary score keeps the first run (graded
    # after its replacement): the replacement is history, out of the 5 valid runs.
    o, r1 = run(1, 'dat', screen=R.SCREEN_LOST), run(2, 'dat', 'S:1')
    others = [run(j, 'dat') for j in range(3, 7)]
    rows = R.mark_floor_history([r1, o] + others)
    assert [r['run_uid'] for r in rows if r.get(R.FLOOR_HISTORY)] == ['S:2']
    assert not R.check_finals(rows)
    with pytest.raises(R.LogError, match='more than'):
        R.check_final_limits([r1, o] + others)
    with pytest.raises(R.LogError, match='not a hong_he_do'):
        R.check_finals(R.mark_floor_history([dict(o, **{R.FLOOR_SCREEN: ''}), r1]))
    # The replaced run may still wait for its primary score when the fast route screened it lost.
    assert not R.check_finals([r1], {'S:1': dict(o, run_outcome='cho_cham')})
    with pytest.raises(R.LogError, match='not a hong_he_do'):
        R.check_finals([r1], {'S:1': dict(o, run_outcome='cho_cham', **{R.FLOOR_SCREEN: ''})})
    with pytest.raises(R.LogError, match='not an earlier run'):
        R.check_finals([dict(r1, **{R.FLOOR_ATTEMPT: '0'}), o])
    # 'khong thu du luot' only when the primary score confirms all three losses.
    lost3 = [run(1, 'hong_he_do', screen=R.SCREEN_LOST), run(2, 'hong_he_do', 'S:1', R.SCREEN_LOST),
             run(3, 'hong_he_do', 'S:2', R.SCREEN_LOST)]
    assert R.check_finals(R.mark_floor_history(lost3[::-1]))
    rows = R.mark_floor_history([dict(lost3[0], run_outcome='dat')] + lost3[1:])
    assert not R.check_finals(rows) and [bool(r.get(R.FLOOR_HISTORY)) for r in rows] == [False, True, True]


def test_screening_keeps_the_floor_moving(floor, capsys):
    f = floor
    sub1 = f.items[:15]
    ks = [p for p in sub1 if p['trajectory'].startswith('O1-K')]
    runs = {}

    def out_next(code, session=''):
        capsys.readouterr()
        assert plan.cmd_next(f.root, f.root, session) == code
        return capsys.readouterr().out
    for item in sub1:
        assert f'luot moi: order {item["order"]},' in out_next(0)
        run = runs[item['order']] = f.close(item)
        if item is ks[0]:
            hong = dict(outcome='hong_he_do')                            # KC1-8: the verdict is the node's
            assert f.screen(run, '--hong-he-do', node=hong) == 2         # a loss needs its cause
            assert f.screen(run, '--hong-he-do', '--fail-cause', 'camera', node=hong) == 0
            assert f.screen(run) == 2                                   # one screening per run
        elif item is ks[-1]:
            pass                                                        # left unscreened for now
        elif item in ks:
            assert f.screen(run) == 0
        else:
            assert f.grade(run) == 0
    o = runs[ks[0]['order']]
    out = out_next(0)
    assert 'LUOT THAY' in out and f'replaces_run_uid {o[0]}' in out and 'sang loc khong_hong' in out
    r1 = f.close(ks[0], o[0])
    assert f.screen(r1) == 0
    out = out_next(1)               # one K run neither scored nor screened: no controller change yet
    assert 'order 16' not in out and runs[ks[-1]['order']][0] in out
    assert f.screen(runs[ks[-1]['order']]) == 0
    assert 'luot moi: order 16,' in out_next(0)
    assert plan.cmd_check(f.root, f.root) == 1                          # cho cham
    # The primary scores come later: the replacement first, then the run the fast route lost, which it keeps.
    for run in [r1, o] + [runs[p['order']] for p in ks[2:]]:
        nut = run[1] / 'nhanh/cham/mot_nut/nut.json'
        so_file(run[1] / 'so.json', dau_vao=so_inputs(run[1]))
        assert f.grade(run, 'doi_chung_K', '--file-so', run[1] / 'so.json', '--diem-nhanh', nut) == 0
    marks = {r['run_uid']: r for r in R.apply_after(R.read_rows(f.root / R.TUNING), f.root)}
    assert marks[r1[0]].get(R.FLOOR_HISTORY) and not marks[o[0]].get(R.FLOOR_HISTORY)
    # Screened khong_hong but the primary score finds it lost: replaced first in a later session.
    k1 = runs[ks[1]['order']]
    assert f.cli('cham', '--run-uid', k1[0], '--outcome', 'hong_he_do', '--fail-cause', 'camera', '--gate-file', f.gp,
                 '--gate-file-fake', '--gate-json', k1[1] / 'score.json', '--duong-cham', 'day_du', '--ly-do',
                 'doi_chung_K', '--plan-dir', f.root) == 0
    out = out_next(0, 'S2')                                         # a session-dependent answer (KC1-2)
    assert f'replaces_run_uid {k1[0]}' in out and 'order 16' not in out
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 0
    assert f'lich su (S05 4.6 v3.59, sau mau cua muc): 1 {r1[0]}' in capsys.readouterr().out


def test_screening_files_and_fast_primary(floor):
    f = floor
    item = next(p for p in f.items if p['trajectory'] in R.FIG8)
    run = f.close(item)
    nut = run[1] / 'nhanh/cham/mot_nut/nut.json'
    other = f.root / 'gate.json'                                        # not under the run's results_dir
    assert f.cli('sang-loc', '--run-uid', run[0], '--gate-json', other) == 2
    assert f.cli('sang-loc', '--run-uid', 'S:99', '--gate-json', nut) == 2
    assert f.cli('sang-loc', '--run-uid', run[0], '--gate-json', run[1] / 'score.json') == 2  # not a fast output
    assert f.screen(run, '--hong-he-do', '--fail-cause', 'camera', node=dict(outcome='hong_he_do')) == 0
    row, = R.read_rows(f.root / R.FINAL_SCREEN)
    assert row['sang_loc'] == R.SCREEN_LOST and row['file_nhanh_sha256'] == R.sha256_file(nut)
    assert not R.read_rows(f.root / R.TUNING)
    # A fast primary is the screened verdict itself.
    assert f.grade(run) == 2
    assert f.grade(run, 'F', '--outcome', 'hong_he_do', '--fail-cause', 'camera') == 0
    assert f.screen(run) == 2                                           # scored: nothing left to screen


def test_floor_replay_screening_known_at_begin():
    sets = {o: dict(gain_set_id=o + '/G01', gain_file='', gain_sha256='') for o in plan.OWNERS}
    items = plan.plan_rows('real', sets, 407, 'khoi_con')

    def attempt(ix, j, outcome, ref='', screen='', waiting=(), screened=()):
        p = items[ix]
        return dict(run_uid=f'S:{j}', session_id='S', gain_set_id=p['gain_set_id'], trajectory=p['trajectory'],
                    run_outcome=outcome, wall_start=f'2026-12-06T08:00:{j:02d}', attempt_no=str(j),
                    replaces_run_uid=ref, sang_loc=screen, waiting_at_start=json.dumps(sorted(waiting)),
                    sang_loc_at_start=json.dumps(sorted(screened)))
    def errors(rs):
        return plan.replay_floor(items, rs, {})[2]
    head = [attempt(0, 1, 'cho_cham', screen=R.SCREEN_LOST)]
    head += [attempt(i, i + 1, 'dat', waiting={'S:1'}, screened={'S:1'}) for i in range(1, 15)]
    w = dict(waiting={'S:1'}, screened={'S:1'})
    assert not errors(head + [attempt(0, 16, 'dat', 'S:1', **w)])
    assert errors(head + [attempt(0, 16, 'dat', 'S:1', waiting={'S:1'})])           # screening came after its begin
    assert errors(head + [attempt(15, 16, 'dat', **w)])                              # its replacement comes first
    ok = [dict(head[0], sang_loc=R.SCREEN_OK)] + head[1:]
    assert not errors(ok + [attempt(15, 16, 'dat', **w)])
    assert errors(ok + [attempt(15, 16, 'dat', waiting={'S:1'})])                    # unscreened at its begin
    # N = 3 in the session by the fast route: no fourth run of the item, the next sub-block goes on.
    r2 = attempt(0, 16, 'cho_cham', 'S:1', R.SCREEN_LOST, **w)
    w3 = dict(waiting={'S:1', 'S:16'}, screened={'S:1', 'S:16'})
    r3 = attempt(0, 17, 'cho_cham', 'S:16', R.SCREEN_LOST, **w3)
    w4 = dict(waiting={'S:1', 'S:16', 'S:17'}, screened={'S:1', 'S:16', 'S:17'})
    assert not errors(head + [r2, r3, attempt(15, 18, 'dat', **w4)])
    assert errors(head + [r2, r3, attempt(0, 18, 'dat', 'S:17', **w4)])
    book, _, _, _ = plan.replay_floor(items, head + [r2, r3], {})
    assert items[0]['cell'] in book.stopped and plan.floor_choices(items, book, set())[0]['order'] == 16


def test_fast_grid_without_scored_node(tmp_path):
    from s05_final_scoring import fast_facts
    def grid(**node):
        p = tmp_path / 'nut_000.json'
        p.write_text(json.dumps(dict(outcome='hong_he_do', fail_cause='he_do', gate_v3=None, **node)))
        return dict(gate_v3=None, trang_thai_luot='hong_he_do', outcome='hong_he_do', fail_cause='he_do',
                    nguon_nut=[dict(nut=0, duong_dan=p.name, sha256=R.sha256_file(p))])
    assert fast_facts(grid(t1_kind='khoang_trong'), tmp_path / 'luoi.json', None) == (True, False)
    assert fast_facts(grid(hong_cua_so_tc=True, t1_kind=''), tmp_path / 'luoi.json', None) == (False, False)


def test_floor_block_pid_then_ladrc(floor, capsys):
    f = floor
    runs = []
    missing = None
    near_run = None
    def expect_next(fragment, code=0):
        capsys.readouterr()
        assert plan.cmd_next(f.root, f.root) == code
        assert fragment in capsys.readouterr().out

    for i, item in enumerate(f.items[:30]):
        expect_next(f'luot moi: order {i + 1},')
        run = f.close(item)
        runs.append(run)
        is_k = item['trajectory'].startswith('O1-K')
        if not is_k and missing is None:
            missing = (item, run)
            assert f.cli('cham', '--run-uid', run[0], '--outcome', 'hong_he_do', '--fail-cause', 'camera',
                         '--duong-cham', 'nhanh', '--ly-do', 'F') == 0
        elif is_k:
            pair = run[1] / 'so.json'
            so_file(pair, dau_vao=so_inputs(run[1]))
            assert f.grade(run, 'doi_chung_K', '--file-so', pair,
                           '--diem-nhanh', run[1] / 'nhanh/cham/mot_nut/nut.json') == 0
        elif near_run is None:
            near_run = run
            threshold = f.gf.data['dieu_2b']['thresholds']['g2']
            g = R.floor_gate(R.fake_gate(e_trk=threshold, gate_file=f.gf, level=item['trajectory']))
            p = fast_nut(run[1], item['trajectory'],
                         dict(gate_v3=g, outcome=g['outcome_decide']))
            assert f.grade(run, 'F', '--gate-json', p, '--outcome', g['outcome_decide']) == 2
            # Leave this scored file pending until the end of the PID sub-block.
        else:
            assert f.grade(run) == 0
        if i == 14:
            item0, lost = missing
            capsys.readouterr()
            assert plan.cmd_next(f.root, f.root) == 0
            out = capsys.readouterr().out
            assert 'replaces_run_uid ' + lost[0] in out and 'cho cham' in out and near_run[0] in out
            replacement = f.close(item0, lost[0])
            assert f.grade(replacement) == 0
            capsys.readouterr()
            assert plan.cmd_next(f.root, f.root) == 1
            out = capsys.readouterr().out
            assert 'cho cham' in out and near_run[0] in out and 'order 16' not in out
            assert f.grade(near_run, 'sat_nguong', '--diem-nhanh', p) == 0
    assert plan.cmd_check(f.root, f.root) == 0
    assert len(R.read_rows(f.root / R.TUNING)) == 31
    # A missing H1 still demotes a fast primary. A full primary retains its session and U requirements.
    auto = next(r for r in R.read_rows(f.root / R.FINAL_ROUTE) if r['duong_cham'] == 'nhanh' and r['gate_json_sha256'])
    for uid, d in runs:
        if uid in (near_run[0], auto['run_uid']):
            # the fast H0 of the nhanh primary lives in its c7_nhanh layout (KC1-12)
            h0 = 'score.json' if uid == near_run[0] else 'nhanh/cham/mot_nut/nut.json'
            R.so_h(str(f.root), uid,
                   R.fake_score_final(str(d), .5 if uid == near_run[0] else None, h0_name=h0))
    effective = {r['run_uid']: r for r in R.apply_after(R.read_rows(f.root / R.TUNING), f.root)}
    assert 'thieu_H1' in effective[auto['run_uid']]['so_h_flags']
    assert 'cho_tien_de' in effective[near_run[0]]['moc_flags']
    assert 'cho_tien_de' not in effective[auto['run_uid']].get('moc_flags', '')



def test_final_config_six_owners_and_k_clock(tmp_path, monkeypatch):
    import c7_nhanh as fast
    import s05_cau_hinh_nhanh as cfg
    from test_c7_nhanh import config, track_fixture
    from types import SimpleNamespace
    from subprocess import CompletedProcess

    p = tmp_path / 'input'
    p.write_text('input')
    h = tmp_path / 'H.mov'
    h.write_text('H')
    session = tmp_path / 'session.json'
    session.write_text(json.dumps(dict(kind='c7_session', video_sha256=cfg.sha256(h))))
    gate = SimpleNamespace(sha256='a' * 64, run_so_do=lambda *args: ())
    monkeypatch.setattr(cfg.gate_c8, 'read_gate_c8', lambda _: gate)
    monkeypatch.setattr(cfg, 'locked_inputs', lambda _, task=None: (list(R.FIG8), gate.sha256, {
        k: str(p) for k in ('a6', 'xoay', 'truc_xe', 'khoa_gop') + (('truc_xe_K2',) if task == 'O1-K2' else ())}))
    for owner in plan.OWNERS:
        for task in ('O1-K1', 'O1-K2', 'O1-F08'):
            rid = f'{owner}_G01_{task}_1_lai1'
            d = tmp_path / rid
            d.mkdir()
            for suffix in ('.csv', '.csv.events.txt', '_sender.txt'):
                (d / (rid + suffix)).write_text('capture')
            args = ['--luot-dir', str(d), '--task', task, '--gate-file', str(p), '--hang-so', str(p),
                    '--clip', str(p), '--session', str(session), '--mau-clip', str(h)]
            assert cfg.main(args + ['--final']) == 0
            made = json.loads((d / 'cau_hinh.json').read_text(encoding='utf-8'))
            assert ('truc_xe_K2' in made) == (task == 'O1-K2')                # H4: the K2 axis, for K2 only
            if task == 'O1-K1':
                (d / 'cau_hinh.json').unlink()
                assert cfg.main(args) == 2
    # Stop after the actual node argv has been assembled. No camera, firmware or hardware.
    c = config(tmp_path)
    c['task'] = 'O1-K2'
    c['truc_xe_K2'] = c['truc_xe']                                      # H4: a K2 config carries the K2 axis
    conf, frames = tmp_path / 'config.json', tmp_path / 'frames.csv'
    fast.write_json(conf, c)
    track_fixture(frames, tmp_path / 'dets_nhanh.npz', tmp_path)
    calls = []
    def step(argv, **kw):
        calls.append(argv)
        if 'tools/c8b_gio.py' in argv:
            fast.write_json(argv[argv.index('--out') + 1], dict(nodes_s=[0]))
        return CompletedProcess(argv, 2 if '--nut' in argv else 0)
    monkeypatch.setattr(fast.subprocess, 'run', step)
    assert fast.main(['cham', '--cau-hinh', str(conf), '--frames', str(frames), '--out', str(tmp_path / 'out'),
                      '--u-tu-luot-F', str(p)]) == 2
    assert calls[0][calls[0].index('--u-tu-luot-F') + 1] == str(p)
    assert '--allow-final-set' in calls[-1]


def test_fast_loss_and_near_full_exception(floor):
    f = floor
    item = next(p for p in f.items if p['trajectory'] in R.FIG8)
    run = f.close(item)
    p = fast_nut(run[1], item['trajectory'], dict(t1_kind='loi_theo_doi'))
    assert f.grade(run, 'F', '--gate-json', p) == 2
    assert f.grade(run, 'sat_nguong', '--diem-nhanh', p) == 2
    assert f.grade(run, 'mat_dau', '--diem-nhanh', p) == 0
    row, = R.read_rows(f.root / R.TUNING)
    assert row['run_outcome'] == 'dat'


def test_floor_replay_wait_barrier_and_last_loss(tmp_path):
    sets = {o: dict(gain_set_id=o + '/G01', gain_file='', gain_sha256='') for o in plan.OWNERS}
    items = plan.plan_rows('real', sets, 407, 'khoi_con')
    def attempt(ix, j, outcome, ref='', graded=None):
        p = items[ix]
        return dict(run_uid=f'S:{j}', session_id='S', gain_set_id=p['gain_set_id'], trajectory=p['trajectory'],
                    run_outcome=outcome, wall_start=f'2026-12-06T08:00:{j:02d}',
                    cham_luc=f'2026-12-06T08:00:{(j if graded is None else graded):02d}', replaces_run_uid=ref)
    lost = attempt(0, 1, 'hong_he_do')
    rows = [lost] + [attempt(i, i + 1, 'dat') for i in range(1, 15)]
    def errors(rs):
        return plan.replay_floor(items, rs, {})[2]
    r2 = attempt(0, 16, 'hong_he_do', 'S:1')
    r3 = attempt(0, 17, 'hong_he_do', 'S:16')
    assert not errors(rows + [r2, r3, attempt(15, 18, 'dat')])
    assert errors([lost, r2])
    assert errors(rows + [attempt(15, 16, 'dat')])
    assert errors(rows + [r2, dict(r3, replaces_run_uid='S:1')])
    # A replacement of a known lost item may run while another item of the sub-block still waits for its H0
    # (graded after the replacement started); a run of the next sub-block still waits for it.
    rows[-1]['cham_luc'] = '2026-12-06T08:00:27'
    assert not errors(rows + [r2])
    r2_ok = attempt(0, 16, 'dat', 'S:1')
    assert errors(rows + [r2_ok, attempt(15, 17, 'dat')])


# ── Sol review round 1 (06/12): the KC1-* cases ───────────────────────────────────────────────────────────────

def test_kc1_2_next_needs_the_session_when_a_loss_came_late(floor, capsys):
    """KC1-2: a run screened khong_hong whose primary score says hong_he_do — what next runs depends on the
    session it would start in (the replacement belongs to the session after, S05 4.6): --session then."""
    f = floor
    item = next(p for p in f.items if p['trajectory'].startswith('O1-K') and p['rep'] == 1)
    for p in f.items:                                                    # the plan order decides: run it first
        if int(p['order']) < int(item['order']):
            assert f.screen(f.close(p)) == 0
    run = f.close(item)
    assert f.screen(run) == 0                                                  # khong_hong on the fast route
    assert f.cli('cham', '--run-uid', run[0], '--outcome', 'hong_he_do', '--fail-cause', 'camera',
                 '--gate-file', f.gp, '--gate-file-fake', '--gate-json', run[1] / 'score.json',
                 '--duong-cham', 'day_du', '--ly-do', 'doi_chung_K', '--plan-dir', f.root) == 0
    capsys.readouterr()
    assert plan.cmd_next(f.root, f.root) == 2
    assert '--session' in capsys.readouterr().out
    capsys.readouterr()
    assert plan.cmd_next(f.root, f.root, 'S') == 0                           # in its own session: no loss known
    out = capsys.readouterr().out
    assert 'LUOT THAY' not in out and 'luot moi:' in out
    capsys.readouterr()
    assert plan.cmd_next(f.root, f.root, 'S2') == 0
    out = capsys.readouterr().out
    assert 'LUOT THAY' in out and f'replaces_run_uid {run[0]}' in out
    f.close(item, run[0])            # a replacement begun in the same session is flagged by check
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 1
    assert 'not waiting for a replacement' in capsys.readouterr().out


def test_kc1_3_confirmed_losses_stop_the_cell(floor, capsys):
    """KC1-3: the in-session book stops an item after three screenings hong, but 'khong thu du luot' is printed
    only when the primary scores confirm the three losses (S05 4.6 v3.59)."""
    f = floor
    item = next(p for p in f.items if p['trajectory'].startswith('O1-K') and p['rep'] == 1)
    runs = []
    for _ in range(3):
        ref = runs[-1][0] if runs else ''
        run = f.close(item, ref)
        assert f.screen(run, '--hong-he-do', '--fail-cause', 'he_do',
                        node=dict(outcome='hong_he_do', fail_cause='he_do')) == 0
        runs.append(run)
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 1                                 # three runs still cho cham
    assert 'khong thu du luot' not in capsys.readouterr().out
    for run in runs:
        assert f.cli('cham', '--run-uid', run[0], '--outcome', 'hong_he_do', '--fail-cause', 'he_do',
                     '--gate-file', f.gp, '--gate-file-fake', '--gate-json', run[1] / 'score.json',
                     '--duong-cham', 'day_du', '--ly-do', 'doi_chung_K', '--plan-dir', f.root) == 0
    capsys.readouterr()
    plan.cmd_check(f.root, f.root)
    assert f"khong thu du luot: {item['cell']}" in capsys.readouterr().out


def test_kc1_3_the_in_session_loss_keeps_its_replacement(floor, capsys):
    """KC1-3: a run screened hong whose primary score arrives mid-session and says dat: in that session the
    loss stands (the fast route already ordered the replacement), so next --session still proposes it last."""
    f = floor
    sub1 = f.items[:15]
    item = next(p for p in sub1 if p['trajectory'].startswith('O1-K'))
    run = None
    for p in sub1:                                                     # every item of the sub-block begun
        r = f.close(p)
        if p is item:
            run = r
            assert f.screen(run, node=dict(outcome='hong_he_do', fail_cause='he_do')) == 0
            nut = run[1] / 'nhanh/cham/mot_nut/nut.json'
            assert f.cli('cham', '--run-uid', run[0], '--outcome', 'dat', '--gate-file', f.gp,
                         '--gate-file-fake', '--gate-json', run[1] / 'score.json', '--duong-cham', 'day_du',
                         '--ly-do', 'doi_chung_K', '--diem-nhanh', nut, '--plan-dir', f.root) == 0
    capsys.readouterr()
    assert plan.cmd_next(f.root, f.root, 'S') == 0
    out = capsys.readouterr().out
    assert 'LUOT THAY' in out and f'replaces_run_uid {run[0]}' in out


def _floor_row(j, outcome, **over):
    return dict(run_uid=f'S:{j}', stage='final', platform='HW', campaign='A-PID', gain_set_id='A-PID/G01',
                trajectory='O1-F05', speed_mps='0.5', run_outcome=outcome,
                **{R.FLOOR_ATTEMPT: str(j), **over})


def test_kc1_4_retro_stop_follows_run_order():
    """KC1-4: run order (attempt_no), not grading order, walks the loss streak — a valid run graded before the
    third loss but taken after it is retro-flagged (S05 4.6 v3.59); the confirmed stop does not raise."""
    lost = {R.SO_H_LOST: '1'}
    rows = [_floor_row(4, 'dat'), _floor_row(1, 'hong_he_do', **lost),
            _floor_row(2, 'hong_he_do', **lost), _floor_row(3, 'hong_he_do', **lost)]
    marked = R.mark_retro_stops(rows)
    assert marked[0].get(R.RETRO_FLAG) == '1'
    assert R._final_stops(marked) == {R.final_key(rows[0])}
    # A loss the primary score showed after a khong_hong screening counts the same way (S05 4.6 v3.59).
    scr = {R.FLOOR_SCREEN: R.SCREEN_OK}
    rows = [_floor_row(4, 'dat'), _floor_row(1, 'hong_he_do', **scr),
            _floor_row(2, 'hong_he_do', **scr), _floor_row(3, 'hong_he_do', **scr)]
    marked = R.mark_retro_stops(rows)
    assert marked[0].get(R.RETRO_FLAG) == '1'
    assert R._final_stops(marked) == {R.final_key(rows[0])}


def test_kc1_5_a_pending_run_keeps_its_place_in_the_streak():
    """KC1-5: a floor run still waiting for its primary score keeps its run-order place but is unknown — it
    resets the streak: a cell stops only across three runs whose losses are known."""
    lost = {R.SO_H_LOST: '1'}
    rows = [_floor_row(1, 'hong_he_do', **lost), _floor_row(3, 'hong_he_do', **lost),
            _floor_row(4, 'hong_he_do', **lost)]
    pending = {'S:2': _floor_row(2, 'cho_cham')}
    assert R._final_stops(rows, pending) == set()
    assert not R.check_finals(rows, pending)
    # Its primary arrives hong: three losses in run order — the cell stops; run 4 is retro (taken after the
    # stop that only the late comparisons showed), not an error.
    rows.append(_floor_row(2, 'hong_he_do', **lost))
    marked = R.mark_retro_stops(rows)
    assert marked[2].get(R.RETRO_FLAG) == '1'                                # the run of attempt 4
    assert R._final_stops(marked) == {R.final_key(rows[0])}


def test_kc1_6_k_control_counts_every_graded_pair():
    """KC1-6: the K control walks ALL runs of the 12 block-1 items — the pair of a replacement counts too, and
    an unknown run leaves its item undecided."""
    sets = {o: dict(gain_set_id=o + '/G01', gain_file='', gain_sha256='') for o in plan.OWNERS}
    items = plan.plan_rows('real', sets, 407, 'khoi_con')
    control = [p for p in items if p['rep'] == 1 and p['trajectory'].startswith('O1-K')]

    def book(entries):
        rows, routes, item_of = [], {}, {}
        for j, (p, outcome, why, so) in enumerate(entries, 1):
            uid = f'S:{j}'
            rows.append(dict(run_uid=uid, run_outcome=outcome, attempt_no=str(j)))
            if outcome != 'cho_cham':
                routes[uid] = dict(run_uid=uid, ly_do=why, file_so='' if so is None else 'so.json',
                                   so_dat='' if so is None else str(so).lower(), cham_luc=f'2026-12-06T09:{j:02d}',
                                   attempt_no=str(j))
            item_of[uid] = p['order']
        return rows, item_of, routes

    ok = [(p, 'dat', 'doi_chung_K', True) for p in control]
    # The original, screened hong but primary dat, kept its passing pair; the replacement's pair fails -> truot.
    two = [(control[0], 'dat', 'doi_chung_K', True), (control[0], 'dat', 'doi_chung_K', False)]
    assert plan.k_control(items, *book(two + ok[1:])) == 'truot'
    # The replacement still waiting leaves the item unknown.
    pending = [(control[0], 'dat', 'doi_chung_K', True), (control[0], 'cho_cham', '', None)]
    assert plan.k_control(items, *book(pending + ok[1:])) is None


def test_kc1_6_doi_chung_k_without_a_pair_needs_a_fast_loss(floor):
    """KC1-6: a judged block-1 K run without its c7_nhanh so file is allowed only with --diem-nhanh a fast
    output hong_he_do NOT by tracking loss — not by screened hong alone, not by a tracking loss."""
    f = floor
    ks = [p for p in f.items if p['trajectory'].startswith('O1-K') and p['rep'] == 1]
    run = f.close(ks[0])

    def grade(uid, d, *extra):
        return f.cli('cham', '--run-uid', uid, '--outcome', 'dat', '--gate-file', f.gp, '--gate-file-fake',
                     '--gate-json', d / 'score.json', '--duong-cham', 'day_du', '--ly-do', 'doi_chung_K',
                     '--plan-dir', f.root, *extra)

    assert f.screen(run, node=dict(outcome='hong_he_do', fail_cause='he_do')) == 0
    assert grade(run[0], run[1]) == 2                                        # screened hong is not evidence
    nut = run[1] / 'nhanh/cham/mot_nut/nut.json'
    assert grade(run[0], run[1], '--diem-nhanh', nut) == 0                   # the fast route's own loss
    run2 = f.close(ks[1])
    lost = fast_nut(run2[1], ks[1]['trajectory'], dict(outcome='hong_he_do', t1_kind='loi_theo_doi'))
    assert grade(run2[0], run2[1], '--diem-nhanh', lost) == 2                # a tracking loss is mat_dau
    run3 = f.close(ks[2])
    kl = run3[1] / 'nhanh/cham/ket_luan_nhanh.json'
    rep = json.loads(kl.read_text())
    rep['loi'] = 'FAKE stopped before a node'
    del rep['sha256']['mot_nut']
    kl.write_text(json.dumps(rep))
    assert grade(run3[0], run3[1], '--diem-nhanh', kl) == 0                  # a route stopped before a node


def test_kc1_7_the_comparison_file_belongs_to_its_run(floor, capsys):
    """KC1-7: --file-so is the c7_nhanh so of THIS run: dau_vao names the fast ket_luan and the full-chain node
    of the run; another run's file is refused at cham and flagged at check."""
    f = floor
    ks = [p for p in f.items if p['trajectory'].startswith('O1-K') and p['rep'] == 1]
    a, b = f.close(ks[0]), f.close(ks[1])
    so_a, so_b = a[1] / 'so.json', b[1] / 'so.json'
    so_file(so_a, dau_vao=so_inputs(a[1]))
    so_file(so_b, dau_vao=so_inputs(b[1]))

    def grade_a(so):
        return f.cli('cham', '--run-uid', a[0], '--outcome', 'dat', '--gate-file', f.gp, '--gate-file-fake',
                     '--gate-json', a[1] / 'score.json', '--duong-cham', 'day_du', '--ly-do', 'doi_chung_K',
                     '--file-so', so, '--diem-nhanh', a[1] / 'nhanh/cham/mot_nut/nut.json',
                     '--plan-dir', f.root)

    assert grade_a(so_b) == 2                                                # the pair of run B, not of run A
    assert grade_a(so_a) == 0
    routes = R.read_rows(f.root / R.FINAL_ROUTE)
    routes[0]['file_so'] = str(so_b.resolve())
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 1
    assert a[0] in capsys.readouterr().out


def test_kc1_8_the_screening_reads_the_fast_verdict(floor):
    """KC1-8: sang-loc takes hong/khong_hong from the fast output itself — --hong-he-do only cross-checks, and
    a loss needs its fail cause (the node's or --fail-cause)."""
    f = floor
    items = [p for p in f.items if p['trajectory'] in R.FIG8]
    run = f.close(items[0])
    assert f.screen(run, node=dict(outcome='hong_he_do', fail_cause='he_do')) == 0
    row, = R.read_rows(f.root / R.FINAL_SCREEN)
    assert (row['sang_loc'], row['fail_cause']) == (R.SCREEN_LOST, 'he_do')
    # The primary judged on the fast route is the screened node, not another file.
    nut2 = run[1] / 'nhanh/cham/mot_nut/nut2.json'
    nut2.write_text(json.dumps(dict(json.loads((run[1] / 'nhanh/cham/mot_nut/nut.json').read_text()), x=1)))
    assert f.cli('cham', '--run-uid', run[0], '--outcome', 'hong_he_do', '--fail-cause', 'he_do',
                 '--gate-file', f.gp, '--gate-file-fake', '--gate-json', nut2, '--duong-cham', 'nhanh',
                 '--ly-do', 'F', '--plan-dir', f.root) == 2
    # A node verdict dat refuses --hong-he-do; a node without its task names no run.
    run2 = f.close(items[1])
    assert f.screen(run2, '--hong-he-do', node=dict(outcome='dat')) == 2
    run3 = f.close(items[2])
    nut3 = fast_nut(run3[1], items[2]['trajectory'], dict(outcome='dat'))
    node = json.loads(nut3.read_text())
    del node['task']
    nut3.write_text(json.dumps(node))
    kl3 = run3[1] / 'nhanh/cham/ket_luan_nhanh.json'
    rep3 = json.loads(kl3.read_text())
    rep3['sha256']['mot_nut'] = R.sha256_file(nut3)
    kl3.write_text(json.dumps(rep3))
    assert f.cli('sang-loc', '--run-uid', run3[0], '--gate-json', nut3) == 2
    # The ket_luan of a route stopped before a node screens hong as well.
    run4 = f.close(items[3])
    kl4 = run4[1] / 'nhanh/cham/ket_luan_nhanh.json'
    rep4 = json.loads(kl4.read_text())
    rep4['loi'] = 'FAKE stopped before a node'
    del rep4['sha256']['mot_nut']
    kl4.write_text(json.dumps(rep4))
    assert f.cli('sang-loc', '--run-uid', run4[0], '--gate-json', kl4, '--fail-cause', 'he_do') == 0
    row4 = R.read_rows(f.root / R.FINAL_SCREEN)[-1]
    assert (row4['sang_loc'], row4['fail_cause']) == (R.SCREEN_LOST, 'he_do')


def test_kc1_9_fast_route_evidence(floor):
    """KC1-9: the fast route takes the fast node as primary (never a full-chain score); sat_nguong and mat_dau
    need --diem-nhanh, mat_dau a node that lost the car — including the early-return loss without t1_kind."""
    from s05_final_scoring import fast_facts
    f = floor
    item = next(p for p in f.items if p['trajectory'] in R.FIG8)
    run = f.close(item)
    assert f.grade(run, 'F', '--gate-json', run[1] / 'score.json') == 2      # not a fast output
    assert f.grade(run, 'mat_dau') == 2                                    # no fast evidence
    nut = run[1] / 'nhanh/cham/mot_nut/nut.json'
    assert f.grade(run, 'mat_dau', '--diem-nhanh', nut) == 2               # the node did not lose the car
    early = fast_nut(run[1], item['trajectory'], dict(outcome='hong_he_do', gate_v3=None, t1_kind='',
                     outcome_reasons=['g2: no certain violation before t1 = 3.000 s']))
    assert fast_facts(json.loads(early.read_text()), early, None) == (True, False)
    assert f.grade(run, 'F', '--gate-json', early) == 2                    # lost: no fast primary
    assert f.grade(run, 'mat_dau', '--diem-nhanh', early) == 0


def test_kc1_10_cho_cham_needs_the_saved_capture(floor):
    """KC1-10: end --cho-cham refuses while the capture is incomplete — the run stays open, no pending file."""
    f = floor
    item = next(p for p in f.items if p['trajectory'] in R.FIG8)
    R.begin(str(f.root), 'S', item['owner'], 'HW', item['controller'], item['trajectory'],
            item['speed_mps'], 'final', item['gain_set_id'])
    R.step(str(f.root), 'run')
    d = f.root / 'cap'
    d.mkdir()
    files = [d / n for n in ('qb.txt', 'qa.txt', 'gain_ack.txt', 'esp32.csv', 'esp32.csv.events.txt')]
    for p in files:
        p.write_text(p.name)            # KC1-10: distinct content — the two query files are two questions
    args = ['--results-dir', str(d), '--query-before', str(d / 'qb.txt'), '--query-after', str(d / 'qa.txt'),
            '--esp32-log', 'esp32.csv', '--gain-ack', 'gain_ack.txt']
    assert f.cli('end', '--cho-cham', *args[2:]) == 2                       # no run folder named
    assert R._load_open(str(f.root)) is not None and not R.pending_runs(str(f.root))
    for p in files:
        bak = p.with_name(p.name + '.bak')
        p.rename(bak)
        try:
            assert f.cli('end', '--cho-cham', *args) == 2, p.name
            assert R._load_open(str(f.root)) is not None and not R.pending_runs(str(f.root))
        finally:
            bak.rename(p)
    # As end: without --esp32-log, one named CSV/events pair in the run folder is the capture; two are refused.
    for n in ('esp32.csv', 'esp32.csv.events.txt'):
        (d / n).rename(d / ('R1_' + n))
    (d / 'R2.csv').write_text('x')
    (d / 'R2.csv.events.txt').write_text('x')
    assert f.cli('end', '--cho-cham', *args[:-4], '--gain-ack', 'gain_ack.txt') == 2
    assert R._load_open(str(f.root)) is not None and not R.pending_runs(str(f.root))
    (d / 'R2.csv').unlink()
    (d / 'R2.csv.events.txt').unlink()
    assert f.cli('end', '--cho-cham', *args[:-4], '--gain-ack', 'gain_ack.txt') == 0
    assert R._load_open(str(f.root)) is None and R.pending_runs(str(f.root))


def test_kc1_12_negative_cases(floor, capsys):
    """KC1-12: a block-1 K mat_dau needs the fast node that lost the car; a replacement begun in the session
    where the loss was not yet known (KC1-2) is flagged by check."""
    f = floor
    item = next(p for p in f.items if p['trajectory'].startswith('O1-K') and p['rep'] == 1)
    run = f.close(item)
    assert f.cli('cham', '--run-uid', run[0], '--outcome', 'dat', '--gate-file', f.gp, '--gate-file-fake',
                 '--gate-json', run[1] / 'score.json', '--duong-cham', 'day_du', '--ly-do', 'mat_dau',
                 '--plan-dir', f.root) == 2                                  # mat_dau without fast evidence
    assert f.screen(run) == 0                                                # khong_hong on the fast route
    assert f.cli('cham', '--run-uid', run[0], '--outcome', 'hong_he_do', '--fail-cause', 'he_do',
                 '--gate-file', f.gp, '--gate-file-fake', '--gate-json', run[1] / 'score.json',
                 '--duong-cham', 'day_du', '--ly-do', 'doi_chung_K', '--plan-dir', f.root) == 0
    f.close(item, run[0])               # the loss was not yet known at this begin (same session): flagged
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 1
    assert 'not waiting for a replacement' in capsys.readouterr().out


# ── Sol review round 2 (07/12): KC1-6 / KC1-10 follow-ups and the KC2-* cases ─────────────────────────────────

def _small_floor(tmp_path, monkeypatch, items):
    """A Floor whose plan is `items` (the order_cells output) instead of the 150-run plan."""
    monkeypatch.setattr(plan, 'order_cells', lambda seed, xep, reps=5: list(items))
    return Floor(tmp_path, monkeypatch)


def _close_screened(f, p, late=False):
    """Close a plan item and screen it: late=True overwrites the fast node with one that lost tracking but
    keeps verdict dat (sang-loc khong_hong — the loss shows only at the primary score, S05 4.6 v3.59)."""
    run = f.close(p)
    nut = fast_nut(run[1], p['trajectory'], dict(t1_kind='khoang_trong')) if late else None
    assert f.screen(run) == 0
    return run, nut


def _grade_late_loss(f, run, nut):
    """Grade a _close_screened(late=True) run hong_he_do on the full route (mat_dau: the fast node that lost
    the car), as the primary score would."""
    return f.cli('cham', '--run-uid', run[0], '--outcome', 'hong_he_do', '--fail-cause', 'camera',
                 '--gate-file', f.gp, '--gate-file-fake', '--gate-json', run[1] / 'score.json',
                 '--duong-cham', 'day_du', '--ly-do', 'mat_dau', '--diem-nhanh', nut, '--plan-dir', f.root)


def test_l4_kc1_6_tracking_loss_refuses_doi_chung_k_with_file_so(floor, capsys):
    """KC1-6: a K block-1 run whose fast node lost the car (tracking loss) is mat_dau — never doi_chung_K,
    --file-so or not; such a pair never enters the K control (S05 4.3 (2))."""
    from s05_final_scoring import comparison
    f = floor
    item = next(p for p in f.items if p['trajectory'].startswith('O1-K') and p['rep'] == 1)
    uid, d = f.close(item)
    nut = fast_nut(d, item['trajectory'], dict(outcome='hong_he_do', t1_kind='khoang_trong'))
    so = d / 'so.json'
    so_file(so, k2_dat=False, dau_vao=so_inputs(d))

    def grade(reason, *extra):
        return f.cli('cham', '--run-uid', uid, '--outcome', 'dat', '--gate-file', f.gp, '--gate-file-fake',
                     '--gate-json', d / 'score.json', '--duong-cham', 'day_du', '--ly-do', reason,
                     '--diem-nhanh', nut, '--plan-dir', f.root, *extra)

    assert grade('doi_chung_K', '--file-so', so) == 2                        # a lost node is no pair
    assert [p['row']['run_uid'] for p in R.pending_runs(f.root)] == [uid]
    assert grade('mat_dau') == 0
    # A record hand-edited to doi_chung_K + file_so is caught the same way (route_problems re-runs make_route).
    sha, dat, note = comparison(so)
    routes = R.read_rows(f.root / R.FINAL_ROUTE)
    routes[0].update(ly_do='doi_chung_K', file_so=str(so.resolve()), so_sha256=sha, so_dat=dat, so_nguong=note)
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 1
    assert uid in capsys.readouterr().out


def test_l4_kc1_6_k_control_skips_a_lost_pair(tmp_path):
    """KC1-6: the --file-so of a run whose recorded fast node lost the car is no K pair — it cannot decide
    'truot' (S05 4.3 (2))."""
    sets = {o: dict(gain_set_id=o + '/G01', gain_file='', gain_sha256='') for o in plan.OWNERS}
    items = plan.plan_rows('real', sets, 407, 'khoi_con')
    control = [p for p in items if p['rep'] == 1 and p['trajectory'].startswith('O1-K')]
    d = tmp_path / 'runx'
    d.mkdir()
    (d / 'score.json').write_text('{}')
    nut = fast_nut(d, control[0]['trajectory'], dict(t1_kind='khoang_trong'))

    def book(entries):
        rows, routes, item_of = [], {}, {}
        for j, (p, outcome, fast) in enumerate(entries, 1):
            uid = f'S:{j}'
            rows.append(dict(run_uid=uid, run_outcome=outcome, attempt_no=str(j)))
            routes[uid] = dict(run_uid=uid, ly_do='doi_chung_K', file_so='so.json',
                               so_dat='false' if fast else 'true', cham_luc=f'2026-12-06T09:{j:02d}',
                               attempt_no=str(j), diem_nhanh=str(fast or ''),
                               nhanh_sha256=R.sha256_file(fast) if fast else '')
            item_of[uid] = p['order']
        return rows, item_of, routes

    ok = [(p, 'dat', None) for p in control]
    assert plan.k_control(items, *book(ok)) == 'dat'
    # 11 passing pairs plus a failing pair whose fast node lost the car: skipped, still 'dat' (base: 'truot').
    assert plan.k_control(items, *book([(control[0], 'dat', nut)] + ok[1:])) == 'dat'


def test_l4_kc1_10_cho_cham_refuses_one_query_file(floor):
    """KC1-10: --query-before and --query-after are two questions, before and after the run — the same file
    (same path or same bytes) is refused and the run stays open."""
    f = floor
    item = next(p for p in f.items if p['trajectory'] in R.FIG8)
    R.begin(str(f.root), 'S', item['owner'], 'HW', item['controller'], item['trajectory'],
            item['speed_mps'], 'final', item['gain_set_id'])
    R.step(str(f.root), 'run')
    d = f.root / 'cap'
    d.mkdir()
    for n in ('qb.txt', 'qa.txt', 'gain_ack.txt', 'esp32.csv', 'esp32.csv.events.txt'):
        (d / n).write_text(n)
    (d / 'qb2.txt').write_bytes((d / 'qb.txt').read_bytes())                 # other name, same bytes
    args = ['--results-dir', str(d), '--esp32-log', 'esp32.csv', '--gain-ack', 'gain_ack.txt']
    for qa in ('qb.txt', 'qb2.txt'):
        assert f.cli('end', '--cho-cham', *args, '--query-before', str(d / 'qb.txt'),
                     '--query-after', str(d / qa)) == 2
        assert R._load_open(str(f.root)) is not None and not R.pending_runs(str(f.root))
    assert f.cli('end', '--cho-cham', *args, '--query-before', str(d / 'qb.txt'),
                 '--query-after', str(d / 'qa.txt')) == 0
    assert len(R.pending_runs(str(f.root))) == 1


def test_l4_kc2_1_both_grading_orders(tmp_path, monkeypatch):
    """KC2-1: the run order decides the stop, not the grading order — the dat run taken after the three losses
    is retro-flagged (S05 4.6 v3.59, B8S2-2) whichever order the four primary scores arrive in."""
    items = [(i, 1, 'A-PID', 'O1-F02') for i in range(1, 5)]
    monkeypatch.setattr(plan, 'order_cells', lambda seed, xep, reps=5: list(items))
    seen = {}
    for name, order in (('a', (0, 1, 2, 3)), ('b', (3, 0, 1, 2))):
        ds = tmp_path / name
        ds.mkdir()
        f = Floor(ds, monkeypatch)
        runs, nuts = [], {}
        for i, p in enumerate(f.items):
            run, nut = _close_screened(f, p, i < 3)
            runs.append(run)
            nuts[i] = nut
        for i in order:
            if i < 3:
                assert _grade_late_loss(f, runs[i], nuts[i]) == 0
            else:
                assert f.grade(runs[i], 'F') == 0
        tun = R.apply_after(R.live_rows(R.read_rows(ds / R.TUNING)), str(ds))
        seen[name] = {r['run_uid']: (r['run_outcome'], r.get(R.RETRO_FLAG, '')) for r in tun}
        stopped = R.check_finals(tun, R.floor_pending(str(ds)))
        assert R.final_key(next(r for r in tun if r['run_uid'] == 'S:1')) in stopped
    assert seen['a'] == seen['b']
    # Logged 'dat'; the concluded outcome is chua_ket_luan because the session premise is still open
    # (cho_tien_de) — the retro mark stands either way.
    assert seen['a']['S:4'] == ('chua_ket_luan', '1')
    live = {r['run_uid']: r['run_outcome'] for r in R.live_rows(R.read_rows(tmp_path / 'a' / R.TUNING))}
    assert live['S:4'] == 'dat'


def test_l4_kc2_2_begin_follows_next_in_session(tmp_path, monkeypatch, capsys):
    """KC2-2: begin refuses a run of a stopped cell by the same N = 3 knowledge next --session uses — three
    losses the primary scores confirmed stop the cell for a LATER session, not for the session that took them
    (S05 4.6 v3.59)."""
    f = _small_floor(tmp_path, monkeypatch, [(i, 1, 'A-PID', 'O1-F02') for i in range(1, 6)])
    for p in f.items[:3]:
        run, nut = _close_screened(f, p, True)
        assert _grade_late_loss(f, run, nut) == 0
    item4 = f.items[3]
    capsys.readouterr()
    assert plan.cmd_next(f.root, f.root, 'S2') == 0
    out = capsys.readouterr().out
    assert 'stopped cells' in out and 'luot moi' not in out and 'LUOT THAY' not in out
    with pytest.raises(R.LogError, match='stopped after'):
        R.begin(str(f.root), 'S2', item4['owner'], 'HW', item4['controller'], item4['trajectory'],
                item4['speed_mps'], 'final', item4['gain_set_id'])
    # In the session that took the losses they were khong_hong screenings: order 4 is in order there.
    capsys.readouterr()
    assert plan.cmd_next(f.root, f.root, 'S') == 0
    out = capsys.readouterr().out
    assert f"luot moi: order {item4['order']}," in out
    f.close(item4)


def test_l4_kc2_2_begin_follows_next_for_a_replacement(tmp_path, monkeypatch, capsys):
    """KC2-2 for a replacement: the first loss came from the primary score after a khong_hong screening, the
    next two from the fast route in the session — the session knows a streak of two, so the replacement of the
    last lost run may begin there (the confirmed log's three would refuse it)."""
    f = _small_floor(tmp_path, monkeypatch, [(i, 1, 'A-PID', 'O1-F02') for i in range(1, 6)])

    def fast_loss(run):
        assert f.screen(run, '--hong-he-do', '--fail-cause', 'he_do',
                        node=dict(outcome='hong_he_do', fail_cause='he_do')) == 0
        assert f.grade(run, 'F', '--outcome', 'hong_he_do', '--fail-cause', 'he_do') == 0

    a = f.close(f.items[0])
    nut_a = fast_nut(a[1], 'O1-F02', dict(t1_kind='khoang_trong'))
    assert f.screen(a) == 0
    assert _grade_late_loss(f, a, nut_a) == 0
    b = f.close(f.items[1])
    fast_loss(b)
    c = f.close(f.items[1], b[0])
    fast_loss(c)
    capsys.readouterr()
    assert plan.cmd_next(f.root, f.root, 'S') == 0
    out = capsys.readouterr().out
    assert 'LUOT THAY' in out and f'replaces_run_uid {c[0]}' in out
    f.close(f.items[1], c[0])


def test_l4_kc2_3_retro_run_keeps_its_place(tmp_path, monkeypatch, capsys):
    """KC2-3: a retro-flagged run stays in the acquisition history for the order checks — out of the final
    book, the counts and the table only; dropped before rebuilding the order, the next run looks out of order."""
    f = _small_floor(tmp_path, monkeypatch,
                     [(1, 1, 'A-PID', 'O1-F02'), (2, 1, 'A-PID', 'O1-F02'), (3, 1, 'A-PID', 'O1-F02'),
                      (4, 1, 'A-PID', 'O1-F02'), (4, 1, 'A-PID', 'O1-F05')])
    runs = []
    for i, p in enumerate(f.items):
        run, nut = _close_screened(f, p, i < 3)
        runs.append((run, nut))
    with monkeypatch.context() as m:
        # KC2-3 apart from KC2-1: on the base the grading itself would refuse the run after the stop.
        m.setattr(R, 'check_finals', lambda *a, **k: set())
        for run, nut in runs[:3]:
            assert _grade_late_loss(f, run, nut) == 0
        assert f.grade(runs[3][0], 'F') == 0
        assert f.grade(runs[4][0], 'F') == 0
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 0
    out = capsys.readouterr().out
    assert 'expected order' not in out and f"khong thu du luot: {f.items[0]['cell']}" in out
    info, plan_rows = plan.load_plan(str(f.root))
    tun, rows, logged = plan.final_rows(str(f.root), info)
    assert next(r for r in rows if r['run_uid'] == 'S:4').get(R.RETRO_FLAG) == '1'
    state, errors, _, stopped, item_of = plan.replay_checked(plan_rows, rows, tun, info, logged)
    errors += plan.route_problems(plan_rows, rows, item_of, str(f.root), stopped)
    assert errors == []
    assert state['4'] != 'done'


def test_table_reads_each_floor_final_score_by_sha(tmp_path):
    """S05 v3.67 4.3, 6.3: the final table reads a floor final run's primary score by its gate_json_sha256, whether it
    came from the fast path (nhanh/cham/mot_nut/nut.json) or the full chain (another name); one --score-name cannot
    name both. Other rows keep the --score-name file (a tune row with a wrong name is still refused)."""
    fast_name = 'nhanh/cham/mot_nut/nut.json'

    def run_dir(name, file_name, body):
        d = tmp_path / name
        (d / file_name).parent.mkdir(parents=True, exist_ok=True)
        (d / file_name).write_text(json.dumps(body))
        return d, R.sha256_file(str(d / file_name))

    d_fast, sha_fast = run_dir('fast', fast_name, dict(src='fast', t_end_union=5.0, t0_log_us=1))
    d_full, sha_full = run_dir('full', 'score.json', dict(src='full', t_end_union=6.0, t0_log_us=2))
    row = dict(platform='HW', stage='final', run_outcome='dat')
    assert table.read_run_score(dict(row, run_uid='S:1', results_dir=str(d_fast), gate_json_sha256=sha_fast),
                                str(tmp_path), fast_name)['src'] == 'fast'
    assert table.read_run_score(dict(row, run_uid='S:2', results_dir=str(d_full), gate_json_sha256=sha_full),
                                str(tmp_path), fast_name)['src'] == 'full'
    with pytest.raises(ValueError, match='SHA-256 differs'):     # no file with that SHA under the run folder
        table.read_run_score(dict(row, run_uid='S:3', results_dir=str(d_full), gate_json_sha256='0' * 64),
                             str(tmp_path), fast_name)
    # BK1-1: a copy of the scorer file with the same SHA in the run folder is refused by name, never taken silently
    (d_full / 'backup.json').write_bytes((d_full / 'score.json').read_bytes())
    with pytest.raises(ValueError, match='backup.json'):
        table.read_run_score(dict(row, run_uid='S:2', results_dir=str(d_full), gate_json_sha256=sha_full),
                             str(tmp_path), fast_name)
    with pytest.raises(R.LogError, match='keep only the scorer output'):
        R.h0_file(dict(row, run_uid='S:2', results_dir=str(d_full), gate_json_sha256=sha_full), str(tmp_path))
    # BK2-1: a HIL row keeps the first file with that SHA (two hil_o1_score runs on one input write the same bytes)
    assert R.h0_file(dict(row, platform='HIL', run_uid='H:1', results_dir=str(d_full), gate_json_sha256=sha_full),
                     str(tmp_path)) in (str(d_full / 'backup.json'), str(d_full / 'score.json'))
    # BK1-4: a grid whose node path is relative with a sub-folder; BK1-5: a lost grid (no node scored) gives no values
    d_grid = tmp_path / 'grid'
    (d_grid / 'day_du' / 'nodes').mkdir(parents=True)
    node = d_grid / 'day_du' / 'nodes' / 'nut_001.json'
    node.write_text(json.dumps(dict(src='node', t_end_union=7.0, t0_log_us=3)))
    grid = dict(trang_thai_luot='cham', gate_v3=dict(luoi=dict(nut_tam=1)),
                nguon_nut=[dict(nut=1, duong_dan='nodes/nut_001.json', sha256=R.sha256_file(str(node)))])
    (d_grid / 'day_du' / 'luoi.json').write_text(json.dumps(grid))
    sha_grid = R.sha256_file(str(d_grid / 'day_du' / 'luoi.json'))
    assert table.read_run_score(dict(row, run_uid='S:5', results_dir=str(d_grid), gate_json_sha256=sha_grid),
                                str(tmp_path), fast_name)['src'] == 'node'
    (d_grid / 'day_du' / 'luoi.json').write_text(json.dumps(dict(trang_thai_luot='hong_he_do', gate_v3=None)))
    sha_lost = R.sha256_file(str(d_grid / 'day_du' / 'luoi.json'))
    assert table.read_run_score(dict(row, run_uid='S:6', results_dir=str(d_grid), gate_json_sha256=sha_lost,
                                     run_outcome='hong_he_do'), str(tmp_path), fast_name) == {}
    with pytest.raises(ValueError, match='SHA-256 differs'):     # a tune row: unchanged
        table.read_run_score(dict(row, stage='confirm', run_uid='S:4', results_dir=str(d_fast),
                                  gate_json_sha256=sha_full), str(tmp_path), fast_name)
