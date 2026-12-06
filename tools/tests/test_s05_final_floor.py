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
                        '--gate-json', d / 'score.json', '--duong-cham', route, '--ly-do', reason, *extra)


@pytest.fixture
def floor(tmp_path, monkeypatch):
    return Floor(tmp_path, monkeypatch)


def so_file(path, dat=True, m=0.0021, deg=0.16):
    """A c7_nhanh so output on the spec thresholds (S05 4.3 (2)): K2's five metrics, K3's g2-g4 / g5 gates."""
    k2 = {k: dict(gia_tri=0.0, nguong=v, dat=dat) for k, v in
          dict(xy_max_mm=0.5, psi_max_deg=0.05, goc_max_px=0.1, hop_le_mot_ben_pct=1.0, lien_tiep=6).items()}
    k3 = {f'{g}_{s}_m': dict(gia_tri=0.0, nguong=m, dat=dat) for g in ('g2', 'g3', 'g4') for s in ('q', 'lo', 'hi')}
    k3.update({f'g5_{s}_deg': dict(gia_tri=0.0, nguong=deg, dat=dat) for s in ('q', 'lo', 'hi')})
    Path(path).write_text(json.dumps(dict(K2=dict(k2, dat=dat), K3=dict(k3, dat=dat), dat=dat)))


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


def test_k_evidence_and_fallback(floor):
    f = floor
    k = next(p for p in f.items if p['trajectory'].startswith('O1-K'))
    first, later = k.copy(), dict(k, order=31, rep=2, block=2)
    a = f.close(k)
    pair = a[1] / 'so.json'
    pair.write_text(json.dumps(dict(K2=dict(dat=True), K3=None, dat=True)))
    assert f.grade(a, 'doi_chung_K', '--file-so', pair) == 2
    so_file(pair)
    assert f.grade(a, 'doi_chung_K', '--file-so', pair) == 0
    b = f.close(k)
    assert f.grade(b, 'K_dat') == 0
    rows = R.read_rows(f.root / R.TUNING)
    mapping = {a[0]: first['order'], b[0]: later['order']}
    check = lambda: plan.route_problems([first, later], rows, mapping, f.root)
    assert not check()
    # Same valid records, wrong plan reps. The plan, including the replacement pointer, decides the block.
    assert plan.route_problems([first, later], rows, {**mapping, b[0]: first['order']}, f.root)
    routes = R.read_rows(f.root / R.FINAL_ROUTE)
    for passed, why, expected in ((False, 'K_dat', False), (False, 'luat_lui', True), (True, 'luat_lui', False)):
        so_file(pair, dat=passed)
        routes[0].update(so_dat=str(passed).lower(), so_sha256=R.sha256_file(pair))
        if why == 'luat_lui':
            routes[1].update(duong_cham='day_du', ly_do=why, diem_nhanh='', nhanh_sha256='')
        R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
        assert (not check()) is expected
    routes[0].update(ly_do='mat_dau', file_so='', so_dat='', so_sha256='')
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    assert not check()  # zero comparable pairs: full chain for the later K
    routes[0]['gate_json_sha256'] = ''
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    assert check()
    routes[0]['gate_json_sha256'] = R.sha256_file(a[1] / 'score.json')
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    # A control K run graded day_du/doi_chung_K without --file-so is "not compared", not a failed pair:
    # with the one compared pair passing, the later K_dat stays eligible.
    d = f.close(k)
    assert f.grade(d, 'doi_chung_K') == 0
    routes = R.read_rows(f.root / R.FINAL_ROUTE)
    by_uid = {x['run_uid']: x for x in routes}
    by_uid[a[0]].update(duong_cham='day_du', ly_do='doi_chung_K',
                        gate_json_sha256=R.sha256_file(a[1] / 'score.json'), file_so=str(pair.resolve()),
                        so_sha256=R.sha256_file(pair), so_dat='true', so_nguong='')
    by_uid[b[0]].update(duong_cham='nhanh', ly_do='K_dat',
                        diem_nhanh=str((b[1] / 'score.json').resolve()),
                        nhanh_sha256=R.sha256_file(b[1] / 'score.json'))
    by_uid[d[0]]['cham_luc'] = by_uid[a[0]]['cham_luc']
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    rows = R.read_rows(f.root / R.TUNING)
    third = dict(k, order=61)
    assert not plan.route_problems([first, third, later], rows,
                                   {a[0]: first['order'], d[0]: third['order'], b[0]: later['order']}, f.root)
    # S05 4.3 (2): a pair on c7_nhanh's 5%-of-U thresholds is accepted by cham but recorded so_dat 'false'
    # (so_nguong says why); the later K_dat is flagged, luat_lui passes.
    c = f.close(k)
    so_file(c[1] / 'so.json', m=0.0021218831251085617, deg=0.15988747040821782)
    assert f.grade(c, 'doi_chung_K', '--file-so', c[1] / 'so.json') == 0
    routes = R.read_rows(f.root / R.FINAL_ROUTE)
    rec = next(x for x in routes if x['run_uid'] == c[0])
    assert rec['so_dat'] == 'false' and rec['so_nguong']
    rec['cham_luc'] = by_uid[a[0]]['cham_luc']       # known to the later K
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    rows = R.read_rows(f.root / R.TUNING)
    fourth = dict(k, order=81)
    mapping = {a[0]: first['order'], c[0]: fourth['order'], d[0]: third['order'], b[0]: later['order']}
    assert plan.route_problems([first, third, fourth, later], rows, mapping, f.root)
    next(x for x in routes if x['run_uid'] == b[0]).update(duong_cham='day_du', ly_do='luat_lui',
                                                          diem_nhanh='', nhanh_sha256='')
    R._write_all(str(f.root / R.FINAL_ROUTE), R.ROUTE_COLS, routes)
    assert not plan.route_problems([first, third, fourth, later], rows, mapping, f.root)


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
            pair.write_text(json.dumps(dict(K2=dict(dat=True), K3=dict(dat=True), dat=True)))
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
