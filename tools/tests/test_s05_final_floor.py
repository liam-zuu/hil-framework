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
        self.tick()
        return uid, d

    def grade(self, run, reason='F', *extra):
        uid, d = run
        route = 'nhanh' if reason in ('F', 'K_dat') else 'day_du'
        return self.cli('cham', '--run-uid', uid, '--outcome', 'dat', '--gate-file', self.gp, '--gate-file-fake',
                        '--gate-json', d / 'score.json', '--duong-cham', route, '--ly-do', reason,
                        '--plan-dir', self.root, *extra)

    def screen(self, run, *extra):
        return self.cli('sang-loc', '--run-uid', run[0], '--gate-json', run[1] / 'score.json', *extra)


@pytest.fixture
def floor(tmp_path, monkeypatch):
    return Floor(tmp_path, monkeypatch)


def so_file(path, k2_dat=True, m=0.0021, deg=0.16, v_m=0.0, v_deg=0.0):
    """A c7_nhanh so output (compare_frames, compare_verdict): K2's five metrics on the spec thresholds, K3's cells with
    thresholds m / deg (c7_nhanh: 5 % of U) and values v_m / v_deg; dat as c7_nhanh judges them."""
    k2 = {k: dict(gia_tri=0.0, nguong=v, dat=k2_dat) for k, v in
          dict(xy_max_mm=0.5, psi_max_deg=0.05, goc_max_px=0.1, hop_le_mot_ben_pct=1.0, lien_tiep=6).items()}
    k3 = {k: dict(gia_tri='dat', nguong='dat', dat=True) for k in ['outcome'] + [f'g{i}_state' for i in range(1, 6)]}
    k3.update({f'g1_t_done_{i}_s': dict(gia_tri=0.0, nguong=0.0167, dat=True) for i in (1, 2)})
    k3.update({f'{g}_{s}_m': dict(gia_tri=v_m, nguong=m, dat=v_m <= m) for g in ('g2', 'g3', 'g4')
               for s in ('q', 'lo', 'hi')})
    k3.update({f'g5_{s}_deg': dict(gia_tri=v_deg, nguong=deg, dat=v_deg <= deg) for s in ('q', 'lo', 'hi')})
    k3_dat = all(c['dat'] for c in k3.values())
    Path(path).write_text(json.dumps(dict(K2=dict(k2, dat=k2_dat), K3=dict(k3, dat=k3_dat), dat=k2_dat and k3_dat)))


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
        p = d / 'score.json'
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
    # S2: K of blocks 2-5 waits for the K control of block 1; a floor K run is graded with the plan
    capsys.readouterr()
    assert f.grade(b, 'luat_lui') == 2 and 'chua quyet' in capsys.readouterr().err
    assert f.cli('cham', '--run-uid', b[0], '--outcome', 'dat', '--gate-file', f.gp, '--gate-file-fake', '--gate-json',
                 b[1] / 'score.json', '--duong-cham', 'day_du', '--ly-do', 'luat_lui') == 2
    # K block 1: the full chain, and a judged pair needs its comparison file
    assert f.grade(a, 'K_dat') == 2 and f.grade(a, 'doi_chung_K') == 2
    pair.write_text(json.dumps(dict(K2=dict(dat=True), K3=None, dat=True)))
    assert f.grade(a, 'doi_chung_K', '--file-so', pair) == 2
    # Q1 (a): c7_nhanh passes 2.11 mm on 5 % of U (2.122 mm), S05 4.3 (2) fails it on 2.1 mm. The failing pair
    # decides the control 'truot' at once; block 2-5 then takes luat_lui.
    so_file(pair, m=0.0021218831251085617, deg=0.15988747040821782, v_m=0.00211)
    assert f.grade(a, 'doi_chung_K', '--file-so', pair) == 0
    rec = next(x for x in R.read_rows(f.root / R.FINAL_ROUTE) if x['run_uid'] == a[0])
    assert rec['so_dat'] == 'false' and '0.0021218831' in rec['so_nguong'] and 'dat file true' in rec['so_nguong']
    assert f.grade(b, 'K_dat') == 2
    assert f.grade(b, 'luat_lui') == 0
    rows = R.read_rows(f.root / R.TUNING)
    mapping = {a[0]: first['order'], b[0]: later['order']}
    check = lambda: plan.route_problems([first, later], rows, mapping, f.root)
    assert not check()
    # Same valid records, wrong plan reps. The plan, including the replacement pointer, decides the block.
    assert plan.route_problems([first, later], rows, {**mapping, b[0]: first['order']}, f.root)
    assert plan.route_problems(f.items, rows, mapping, f.root) == []          # truot needs no other item
    routes = R.read_rows(f.root / R.FINAL_ROUTE)
    def write():
        R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    so_file(pair)
    _, dat, note = comparison(pair)
    routes[0].update(so_dat=dat, so_sha256=R.sha256_file(pair), so_nguong=note)
    write()
    assert plan.route_problems(f.items, rows, mapping, f.root)      # passing pair, 11 items left: not decided
    assert check()                                  # plan [first, later]: control 'dat', luat_lui flagged
    routes[1].update(duong_cham='nhanh', ly_do='K_dat', diem_nhanh=str((b[1] / 'score.json').resolve()),
                     nhanh_sha256=R.sha256_file(b[1] / 'score.json'))
    write()
    assert not check()
    graded = routes[0]['cham_luc']
    routes[0]['cham_luc'] = '9999'                  # comparisons finished later cannot license a fast primary
    write()
    assert check()
    routes[0].update(cham_luc=graded, ly_do='mat_dau', file_so='', so_dat='', so_sha256='', so_nguong='')
    write()
    assert check()                                  # zero comparable pairs: 'truot', K_dat flagged
    routes[1].update(duong_cham='day_du', ly_do='luat_lui', diem_nhanh='', nhanh_sha256='')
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
    # An earlier run still waiting: the failing pair of the run after it is not the sample (yet).
    wait = [(control[0], 'cho_cham', '', None), (control[0], 'dat', 'doi_chung_K', False)] + ok[1:]
    assert plan.k_control(items, *book(wait)) is None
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

    def out_next(code):
        capsys.readouterr()
        assert plan.cmd_next(f.root, f.root) == code
        return capsys.readouterr().out
    for item in sub1:
        assert f'luot moi: order {item["order"]},' in out_next(0)
        run = runs[item['order']] = f.close(item)
        if item is ks[0]:
            assert f.screen(run, '--hong-he-do') == 2                   # a loss needs its cause
            assert f.screen(run, '--hong-he-do', '--fail-cause', 'camera') == 0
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
        so_file(run[1] / 'so.json')
        assert f.grade(run, 'doi_chung_K', '--file-so', run[1] / 'so.json') == 0
    marks = {r['run_uid']: r for r in R.apply_after(R.read_rows(f.root / R.TUNING), f.root)}
    assert marks[r1[0]].get(R.FLOOR_HISTORY) and not marks[o[0]].get(R.FLOOR_HISTORY)
    # Screened khong_hong but the primary score finds it lost: replaced first in a later session.
    k1 = runs[ks[1]['order']]
    assert f.cli('cham', '--run-uid', k1[0], '--outcome', 'hong_he_do', '--fail-cause', 'camera', '--gate-file', f.gp,
                 '--gate-file-fake', '--gate-json', k1[1] / 'score.json', '--duong-cham', 'day_du', '--ly-do',
                 'doi_chung_K', '--plan-dir', f.root) == 0
    out = out_next(0)
    assert f'replaces_run_uid {k1[0]}' in out and 'order 16' not in out
    capsys.readouterr()
    assert plan.cmd_check(f.root, f.root) == 0
    assert f'lich su (S05 4.6 v3.59, sau mau cua muc): 1 {r1[0]}' in capsys.readouterr().out


def test_screening_files_and_fast_primary(floor):
    f = floor
    item = next(p for p in f.items if p['trajectory'] in R.FIG8)
    run = f.close(item)
    other = f.root / 'gate.json'                                        # not under the run's results_dir
    assert f.cli('sang-loc', '--run-uid', run[0], '--gate-json', other) == 2
    assert f.cli('sang-loc', '--run-uid', 'S:99', '--gate-json', run[1] / 'score.json') == 2
    assert f.screen(run, '--hong-he-do', '--fail-cause', 'camera') == 0
    row, = R.read_rows(f.root / R.FINAL_SCREEN)
    assert row['sang_loc'] == R.SCREEN_LOST and row['file_nhanh_sha256'] == R.sha256_file(run[1] / 'score.json')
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
            so_file(pair)
            assert f.grade(run, 'doi_chung_K', '--file-so', pair) == 0
        elif near_run is None:
            near_run = run
            p = run[1] / 'fast.json'
            threshold = f.gf.data['dieu_2b']['thresholds']['g2']
            g = R.floor_gate(R.fake_gate(e_trk=threshold, gate_file=f.gf, level=item['trajectory']))
            p.write_text(json.dumps(dict(task=item['trajectory'], gate_v3=g, outcome=g['outcome_decide'])))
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
            assert f.grade(near_run, 'sat_nguong', '--diem-nhanh', near_run[1] / 'fast.json') == 0
    assert plan.cmd_check(f.root, f.root) == 0
    assert len(R.read_rows(f.root / R.TUNING)) == 31
    # A missing H1 still demotes a fast primary. A full primary retains its session and U requirements.
    auto = next(r for r in R.read_rows(f.root / R.FINAL_ROUTE) if r['duong_cham'] == 'nhanh' and r['gate_json_sha256'])
    for uid, d in runs:
        if uid in (near_run[0], auto['run_uid']):
            R.so_h(str(f.root), uid, R.fake_score_final(str(d), .5 if uid == near_run[0] else None))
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
    monkeypatch.setattr(cfg, 'locked_inputs', lambda _: (list(R.FIG8), gate.sha256,
                        {k: str(p) for k in ('a6', 'xoay', 'truc_xe', 'khoa_gop')}))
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
            if task == 'O1-K1':
                (d / 'cau_hinh.json').unlink()
                assert cfg.main(args) == 2
    # Stop after the actual node argv has been assembled. No camera, firmware or hardware.
    c = config(tmp_path)
    c['task'] = 'O1-K2'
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
    p = run[1] / 'fast.json'
    full = run[1] / 'score.json'
    data = json.loads(full.read_text())
    data['t1_kind'] = 'loi_theo_doi'
    p.write_text(json.dumps(data))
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
