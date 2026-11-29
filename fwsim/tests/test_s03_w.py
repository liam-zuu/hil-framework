"""S03 v8.8 §3.1a. W searches with analytical gates and small real-DLL runs."""
from contextlib import contextmanager, nullcontext
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import s03_doe as s3
import s03_jobs as jobs
import s03_w as w
import s04_ga as s4


def test_small_pymoo_search_runs_E_budget_and_stops_F_at_first_hit():
    nodes = {'kp_xy': [1., 2., 4., 8.], 'ki_xy': [1., 2., 4.]}
    anchor = {'kp_xy': 2., 'ki_xy': 2.}
    seen = []

    def gate(g):
        seen.append(g.copy())
        return dict(score=dict(g1=0., g2=1.5-g['kp_xy'], g3=g['kp_xy']-5, g4=0., g5=0.))

    hit = w.search(nodes, anchor, 17, gate, name='kp_xy', side='H', population=6, generations=3)
    assert len(seen) == 18 and seen[0] == anchor
    assert hit[0]['kp_xy'] == max(g['kp_xy'] for g in seen if 1.5 <= g['kp_xy'] <= 5)
    seen.clear()
    hit = w.search(nodes, anchor, 18, gate, name='kp_xy', fixed=4., population=6, generations=3)
    assert len(seen) == 1 and hit[0] == dict(anchor, kp_xy=4.)
    seen.clear()
    assert w.search(nodes, anchor, 19, gate, name='kp_xy', fixed=8., population=6, generations=3) is None
    assert len(seen) == 18


@pytest.mark.parametrize('side,value,expected', [('H', 3., 4.), ('L', 1.8, 1.)])
def test_round_out_to_adjacent_node(side, value, expected):
    end = w.rounded_end([1., 2., 4., 8., 16.], 'ki_xy', side, {'ki_xy': value})
    assert end['value'] == expected and end['witness'] == {'ki_xy': value}


@pytest.mark.parametrize('side,sign', [('L', -1), ('H', 1)])
def test_E_breaks_float32_ties_by_generation_then_population_index(monkeypatch, side, sign):
    target = 3. + sign
    def generations(problem, *args, **kwargs):
        # Rows 1, 2 of generation one and row 0 of generation two tie at firmware precision.
        for rows in [[(3., 1.), (target, 2.), (target + sign * 1e-8, 3.)],
                     [(target + sign * 2e-8, 4.), (3., 5.), (3., 6.)]]:
            problem._evaluate(np.log(rows), {})
    monkeypatch.setattr(w, 'minimize', generations)
    gate = lambda g: dict(score=dict.fromkeys(('g1', 'g2', 'g3', 'g4', 'g5'), 0.))
    hit, _ = w.search({'kp_xy': [1., 6.], 'ki_xy': [1., 6.]}, {'kp_xy': 3., 'ki_xy': 1.},
                      17, gate, name='kp_xy', side=side, population=3, generations=2)
    assert hit['ki_xy'] == pytest.approx(2.)


def test_equal_end_expansion():
    axis = dict(L=dict(value=2.), H=dict(value=2.))
    w.expand_equal(axis, [1., 2., 4.])
    assert (axis['L']['value'], axis['H']['value']) == (1., 4.)


@pytest.mark.parametrize('args,expected', [
    (('XF', 'PID'), 'S03v8.8|W|XF|pid|-|-|-|1'),
    (('E', 'ADRC', 'omega_o_xy', 'H'), 'S03v8.8|W|E|ladrc|omega_o_xy|tren|-|1'),
    (('F', 'PID', 'ki_wz', 'L', 0), 'S03v8.8|W|F|pid|ki_wz|duoi|0|1'),
    (('F', 'PID', 'ki_wz', 'H', 23, 2), 'S03v8.8|W|F|pid|ki_wz|tren|23|2'),
    (('F0', 'ADRC', 'pos_ki', 'L', 0), 'S03v8.8|W|F0|ladrc|pos_ki|duoi|0|1'),
])
def test_search_id_and_seed(args, expected):
    assert w.search_id(*args) == expected
    assert w.search_seed(expected) == int(hashlib.sha256(expected.encode('ascii')).hexdigest()[:8], 16)


def test_repeated_adjacent_node_uses_next_attempt():
    job = dict(ctrl='PID', nodes={'kp_xy': [1., 2., 4.]})
    end = dict(value=2., witness={'kp_xy': 2.}, checks=[])
    first = w.adjacent_task(job, 'kp_xy', 'H', end)
    end['checks'].append(dict(node=4., result=False))
    second = w.adjacent_task(job, 'kp_xy', 'H', end)
    assert [first.identity, second.identity] == ['S03v8.8|W|F|pid|kp_xy|tren|2|1',
                                                 'S03v8.8|W|F|pid|kp_xy|tren|2|2']


def test_domain_commitment_and_no_population_reuse(tmp_path, toy_gate):
    defaults = dict(zip(s3.FACTORS['PID'], (1.5,.05,1.,.05,6.,3.,1.)))
    nodes = w.grid('PID', defaults)
    folder = tmp_path / 'sealed' / 'W'
    toy_gate(lambda ctrl, g: False)
    sha = w.build(folder, {'PID': nodes}, {'PID': defaults}, {},
                  n_w=15 * 480, dll='', speeds=[.2], mu=.5, n_jobs=1, population=4, generations=1)
    path = folder / 'W.json'
    assert sha == hashlib.sha256(path.read_bytes()).hexdigest()
    doc = json.loads(path.read_bytes())
    assert doc['PID']['nguon_W'] == 'bang'
    # Seal a narrower toy result and put a malformed evaluated-point journal beside it.
    axis = doc['PID']['gains']['kp_xy']
    axis['L'].update(value=nodes['kp_xy'][1], source='phep_tim')
    (folder / 'PID-kp_xy-E.jsonl').write_bytes(b'never an input to S0 or GA')
    path.write_text(json.dumps(doc), encoding='utf-8')
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    (tmp_path / 'meta.yaml').write_text(f'W_sha256: "{sha}"\n')
    dom = s4.read_domain(str(tmp_path), 'PID')
    assert dom[0]['nodes'] == nodes['kp_xy'][1:] and dom[0]['L_src'] == 'phep_tim'
    assert all('witness' not in axis for axis in dom)
    path.write_bytes(path.read_bytes() + b' ')
    with pytest.raises(SystemExit, match='SHA-256'):
        s4.read_domain(str(tmp_path), 'PID')


def test_W_points_do_not_enter_GA_screening_or_RSM(tmp_path):
    import rsm_compare as rsm
    import s03_sangloc as screening

    folder = tmp_path / 'sealed' / 'W'
    folder.mkdir(parents=True)
    design, runs = [], []
    for pid, (box, codes) in rsm.expected_codes().items():
        point = dict(controller='PID', point_id=pid, box=box)
        design.append(dict(point, **{f'X{i}': x for i, x in enumerate(codes, 1)}))
        runs.append(dict(point, v=.2, mu=.5, status='ok', completed='true', e_perp_max=.05,
                         tv_duty=1., n_upper_frames=0, n_back_frames=0))
    s3.write_csv(folder.parent / 'design.csv', design)
    s3.write_csv(folder.parent / 'runs.csv', runs)
    inp = SimpleNamespace(s03=tmp_path, ctrl_lock=lambda c: dict(speeds=[.2], eval_mu=[.5]),
                          mu_mid=.5, mu_levels=[.5])
    defaults = DEFAULTS['PID']
    nodes = w.grid('PID', defaults)
    score = dict(f1=.05, f2=1., **dict.fromkeys(('g1', 'g2', 'g3', 'g4', 'g5'), 0.))
    evaluator = SimpleNamespace(ctrl='PID', candidate=lambda *args: score)

    samples = []
    for marker in (1.1, 1.2):
        witness = dict(defaults, k_psi=marker, kp_xy=nodes['kp_xy'][0])
        box = w.table_box(nodes, defaults)
        box.update(x_f=witness, nguon_W='phep_tim')
        box['gains']['kp_xy']['L']['witness'] = witness
        data = json.dumps({'PID': box}).encode()
        (folder / 'W.json').write_bytes(data)
        (tmp_path / 'meta.yaml').write_text(f'W_sha256: "{hashlib.sha256(data).hexdigest()}"\n')
        (folder / 'PID-kp_xy-L-E.jsonl').write_text(json.dumps(
            dict(gains=witness, repeat=True, score=dict(score, f1=marker))) + '\n')

        dom = s4.read_domain(str(tmp_path), 'PID')
        history = []
        s4.run_seed(evaluator, dom, 101, 4, 1, (1., 2.), history, [], log=lambda msg: None)
        screened = screening.classify_rows('PID', [[.25] * 7, [.75] * 7],
                                           w.selected_nodes('PID', w.read_locked(tmp_path)['PID']), 'S0')
        fitted = rsm.fit_points(inp, 'PID')
        gains = [{n: r[n] for n in nodes} for r in history] + [r['g'] for r in screened]
        assert len(history) == 4 and len(screened) == 2 and witness not in gains
        assert len(fitted) == len(rsm.FIT_IDS) and all(r['f1'] == .05 for r in fitted)
        samples.append((gains, fitted))
    assert samples[0] == samples[1]


def test_real_runs_have_identical_per_run_and_combined_digests(tmp_path):
    dll = str(Path(s3.HERE) / 'build' / 'fwsim.dll')
    fw = s3.fwsim.FirmwareSim(dll)
    tasks = [(key, ctrl, s3.defaults(fw, ctrl), v, .436)
             for key, ctrl, v in [(2, 'PID', .8), (0, 'ADRC', .5), (1, 'PID', .2)]]
    def digests(n):
        rows = []
        for key, (row, log) in jobs.run_batch(tasks, n, dll, fw, s3.o1.Path8(), str(tmp_path)):
            assert log is not None, row
            rows.append((key, s3.row_text(row), s3.log_digest(log)))
        assert [r[0] for r in rows] == [0, 1, 2]
        return rows, hashlib.sha256(json.dumps(rows, sort_keys=True).encode()).hexdigest()
    assert digests(1) == digests(2)


def test_real_w_build_has_identical_journals_and_digests_across_job_counts(tmp_path, monkeypatch):
    dll = str(Path(s3.HERE) / 'build' / 'fwsim.dll')
    defaults = s3.defaults(s3.fwsim.FirmwareSim(dll), 'PID')
    nodes = {name: [gain * .99, gain * 1.01] for name, gain in defaults.items()}
    # Leave adjacent nodes for F after E rounds outward on this axis.
    nodes['kp_xy'] = [defaults['kp_xy'] * x for x in (.99, .9901, 1., 1.0099, 1.01)]
    grids = {'PID': nodes}
    population, generations = 4, 1
    endpoints = {f'PID-{name}-{side}-E' for name in nodes for side in ('L', 'H')}

    def run(n_jobs):
        folder = tmp_path / f'jobs-{n_jobs}'
        digest = w.build(folder, grids, {'PID': defaults}, {'PID': None}, n_w=40 * 480,
                         dll=dll, speeds=[.5], mu=.436, n_jobs=n_jobs,
                         population=population, generations=generations)
        data = (folder / 'W.json').read_bytes()
        assert digest == hashlib.sha256(data).hexdigest()
        box = json.loads(data)['PID']
        assert box['XF'] == 'tìm thấy' and box['nguon_W'] == 'phep_tim' and b'dung_T_W' not in data
        assert any(box['gains']['kp_xy'][side]['checks'] for side in ('L', 'H'))

        journals = {}
        combined = hashlib.sha256()
        kinds = set()
        for path in sorted(folder.glob('*.jsonl')):
            journals[path.stem] = path.read_bytes()
            rows = [json.loads(line) for line in journals[path.stem].splitlines()]
            if path.stem in endpoints:
                assert sum(r.get('repeat') is False for r in rows) == population * generations, path.stem
            for row in rows:
                if 'search' in row:
                    assert row['seed'] == int(hashlib.sha256(row['search'].encode('ascii')).hexdigest()[:8], 16)
                    kinds.add(row['search'].split('|')[2])
                    continue
                run_digest, = row['digests']  # one gate speed per evaluation or replay
                assert len(run_digest) == 64
                combined.update(bytes.fromhex(run_digest))
        assert endpoints <= journals.keys() and {'XF', 'E', 'F', 'F0'} == kinds
        return data, journals, combined.hexdigest()

    serial = run(1)
    pool = jobs.pool

    @contextmanager
    def reverse_submission(*args):
        with pool(*args) as ordered:
            def reverse_batch(fn, tasks):
                return reversed(list(ordered(fn, reversed(tasks))))
            yield reverse_batch

    monkeypatch.setattr(jobs, 'pool', reverse_submission)
    assert serial == run(2)


def install_toy_gate(monkeypatch, passes):
    monkeypatch.setattr(s3.fwsim, 'FirmwareSim', lambda dll: None)
    monkeypatch.setattr(s3.o1, 'Path8', lambda: None)

    def gate(fw, path, ctrl, gains, speed, mu):
        completed = 'true' if passes(ctrl, gains) else 'false'
        row = dict(status='ok', completed=completed, tv_duty=1., e_perp_max=.05,
                   e_trk_max=.04, e_bao_max=.03, e_theta_cmd_max_deg=4.,
                   **dict.fromkeys(s4.KEP_FRAC_COLS, 0.))
        return row, gains

    def replay(cmd, *, input, **kwargs):
        job = json.loads(input)
        result = w.evaluate(None, None, job['ctrl'], job['gains'], job['speeds'], job['mu'])
        Path(cmd[-1]).write_text(json.dumps(result), encoding='utf-8')
    monkeypatch.setattr(s4, 'safe_run_gate', gate)
    monkeypatch.setattr(w, 'subprocess', SimpleNamespace(run=replay))


@pytest.fixture
def toy_gate(monkeypatch):
    monkeypatch.setattr(jobs, 'pool', lambda *args: nullcontext(map))
    return lambda passes: install_toy_gate(monkeypatch, passes)


DEFAULTS = {c: dict(zip(s3.FACTORS[c], v)) for c, v in
            [('PID', (1.5,.05,1.,.05,6.,3.,1.)), ('ADRC', (8.,30.,8.,30.,6.,3.,1.))]}


def install_cross_gain_case(monkeypatch):
    base = dict(dict.fromkeys(s3.FACTORS['PID'], 3.), pos_ki=2.)
    first = dict(base, kp_xy=2., kp_wz=4.25, ki_wz=1.8, k_psi=np.nextafter(7., np.inf))
    second = dict(base, kp_xy=7., kp_wz=4.75, ki_wz=1.2)
    own = dict(base, ki_wz=1.6)
    replacement = dict(base, kp_xy=1.)
    neighbor = dict(base, kp_xy=2., kp_wz=6., ki_xy=2.25)
    region = [base, first, second, own, replacement, neighbor, dict(first, ki_wz=0.)]
    install_toy_gate(monkeypatch, lambda ctrl, g: g in region)
    endpoints = {('kp_xy', 'L'): first, ('kp_xy', 'H'): second, ('ki_wz', 'L'): own}
    real_search = w.search

    def search(nodes, anchor, seed, audit, *, name, side, fixed, **kwargs):
        if fixed == 0:
            with np.errstate(divide='raise', invalid='raise'):
                return real_search(nodes, anchor, seed, audit, name=name, fixed=0., **kwargs)
        if side:
            candidates = [endpoints.get((name, side), base)]
        else:
            candidates = [dict(anchor, **{name: fixed})]
            if (name, fixed) == ('kp_xy', 1.):
                candidates.append(replacement)
            if (name, fixed) == ('kp_wz', 6.):
                candidates.append(neighbor)
        for g in candidates:
            result = audit(g)
            if w.feasible(result):
                return g, result
        return None

    monkeypatch.setattr(w, 'search', search)
    def build(folder, grants=50, workers=1):
        nodes = {n: list(map(float, range(1, 8))) for n in base}
        w.build(folder, {'PID': nodes}, {'PID': base}, {'PID': base}, grants * 480 + 479,
                '', [.2], .5, workers, population=4, generations=2)
        return json.loads((folder / 'W.json').read_bytes())['PID']
    return build, base, first, neighbor


@pytest.fixture
def cross_gain_box(monkeypatch):
    monkeypatch.setattr(jobs, 'pool', lambda *args: nullcontext(map))
    return install_cross_gain_case(monkeypatch)


def init_cross_gain_worker(folder):
    jobs.redirect_worker(folder)
    install_cross_gain_case(pytest.MonkeyPatch())


def test_reconciled_W_and_journals_match_with_one_and_two_workers(tmp_path, monkeypatch):
    spawn = jobs.pool
    build, *_ = install_cross_gain_case(monkeypatch)
    monkeypatch.setattr(jobs, 'pool', lambda count, init, args: spawn(count, init_cross_gain_worker, args))
    snapshots = []
    for workers in (1, 2):
        folder = tmp_path / str(workers)
        box = build(folder, workers=workers)
        snapshots.append({p.name: p.read_bytes() for p in [folder / 'W.json', *folder.glob('*.jsonl')]})
    assert snapshots[0] == snapshots[1]
    assert box['gains']['ki_xy']['L']['source'] == 'hoa_giai'


def search_rows(folder, name, side, identity):
    rows = [json.loads(line) for line in (folder / f'PID-{name}-{side}-F.jsonl').read_bytes().splitlines()]
    start = next(i for i, row in enumerate(rows) if row.get('search') == identity)
    stop = next((i for i in range(start + 1, len(rows)) if 'search' in rows[i]), len(rows))
    return rows[start + 1:stop]


def test_reconcile_rechecks_cross_gain_witnesses_in_queue_order(tmp_path, cross_gain_box):
    build, base, first, neighbor = cross_gain_box
    box = build(tmp_path)
    axes = box['gains']
    assert axes['kp_xy']['L']['witness'] == dict(base, kp_xy=1.)  # first was superseded
    high = axes['kp_wz']['H']
    assert (high['value'], high['source'], high['witness']) == (6., 'phep_tim', neighbor)
    assert high['checks'] == [dict(node=n, result=r) for n, r in [(4., False), (6., True), (7., False)]]
    assert high['n_checks'] == 3 and high['witness_position'] == 'tại nút'
    assert 'tại nút' in high['explanation'] and 'không tìm thấy' in high['explanation']
    cross = axes['ki_xy']['L']
    assert (cross['value'], cross['source'], cross['witness_position']) == (2., 'hoa_giai', 'trong ô nút')
    assert cross['checks'][-1] == dict(node=1., result=False) and cross['witness'] == neighbor
    at_bound = axes['k_psi']['H']
    assert (at_bound['source'], at_bound['value'], at_bound['witness_position']) == ('hoa_giai', 7., 'tại nút')
    assert at_bound['checks'] == [dict(node=4., result=False)]

    f6 = w.search_id('F', 'PID', 'kp_wz', 'H', 5)
    assert search_rows(tmp_path, 'kp_wz', 'H', f6)[0]['gains'] == dict(first, kp_wz=6.)
    queue = [json.loads(line) for line in (tmp_path / 'queue.jsonl').read_bytes().splitlines()]
    assert [(r['round'], r['search']) for r in queue if r['round'] >= 2] == [
        (2, f6), (3, w.search_id('F', 'PID', 'ki_xy', 'L', 0)), (3, w.search_id('F', 'PID', 'kp_wz', 'H', 6)),
        (4, w.search_id('F0', 'PID', 'ki_wz', 'L', 0)), (4, w.search_id('F0', 'PID', 'pos_ki', 'L', 0))]
    for path in tmp_path.glob('PID-*.jsonl'):
        kind = 'start'
        for line in path.read_bytes().splitlines():
            row = json.loads(line)
            if 'search' in row:
                kind = row['search'].split('|')[2]
            elif row['repeat'] and kind != 'F0':
                for n, value in row['gains'].items():
                    assert np.float32(axes[n]['L']['value']) <= np.float32(value) <= np.float32(axes[n]['H']['value'])


@pytest.mark.parametrize('grants,name,side,value', [(26, 'kp_wz', 'H', 5.), (27, 'ki_xy', 'L', 2.)])
def test_final_witness_hull_survives_exhausted_budget(tmp_path, cross_gain_box, grants, name, side, value):
    build, _, first, neighbor = cross_gain_box
    axes = build(tmp_path, grants)['gains']
    end = axes[name][side]
    assert (end['value'], end['source']) == (value, 'hoa_giai')
    assert end['witness'] == (first if grants == 26 else neighbor)
    assert end['witness_position'] == 'trong ô nút' and 'chưa kiểm nút kề ngoài' in end['explanation']
    assert axes['ki_wz']['L']['zero'] == w.NOT_RUN
    if grants == 27:
        assert axes['kp_wz']['H']['source'] == 'dung_T_W'
        assert 'hết T_W' in axes['kp_wz']['H']['explanation']
    assert len((tmp_path / 'queue.jsonl').read_bytes().splitlines()) == grants


def test_F0_uses_first_representative_or_xf_after_equal_end_expansion(tmp_path, cross_gain_box):
    build, base, first, _ = cross_gain_box
    axes = build(tmp_path)['gains']
    for n, rep, hit in [('ki_wz', first, True), ('pos_ki', base, False)]:
        rows = search_rows(tmp_path, n, 'L', w.search_id('F0', 'PID', n, 'L', 0))
        assert rows[0]['gains'] == dict(rep, **{n: 0.})
        assert len(rows) == (2 if hit else 8) and all(r['gains'][n] == 0. for r in rows)
        assert axes[n]['L']['zero'] is hit
    assert axes['ki_wz']['L']['source'] == 'can_bang'
    for side, node in [('L', 1.), ('H', 3.)]:
        end = axes['pos_ki'][side]
        assert (end['value'], end['source'], end['witness'], end['witness_position']) == (node, 'noi', None, None)
        assert end['checks'] == [dict(node=node, result=False)]
        assert 'không tìm thấy' in end['explanation'] and 'bề rộng' in end['explanation']


def test_lock_rejects_witness_outside_final_box(tmp_path, cross_gain_box, monkeypatch):
    build, *_ = cross_gain_box
    expand = w.expand_equal
    def shrink(axis, ns):
        expand(axis, ns)
        if axis['H']['witness'] and axis['H']['witness']['k_psi'] > 7.:
            axis['H']['value'] = 6.
    monkeypatch.setattr(w, 'expand_equal', shrink)
    with pytest.raises(s3.S03Stop, match='witness'):
        build(tmp_path)
    assert not (tmp_path / 'W.json').exists()


def test_lock_rejects_ladrc_witness_on_triangle_boundary(tmp_path, toy_gate, monkeypatch):
    base = DEFAULTS['ADRC']
    toy_gate(lambda ctrl, g: True)
    def task_result(task):
        if (task.name, task.side) == ('omega_c_xy', 'L'):
            return dict(base, omega_o_xy=96.)  # 8 + 2 * 96 = 200, inside the axis bounds
        return base
    monkeypatch.setattr(w, 'do_task', task_result)
    with pytest.raises(s3.S03Stop, match='witness'):
        build_toy(tmp_path, {'ADRC': base}, n_w=14 * 480)
    assert not (tmp_path / 'W.json').exists()


@pytest.fixture
def budget_search(toy_gate, monkeypatch):
    bad_start = dict(DEFAULTS['ADRC'], k_psi=1.01)
    toy_gate(lambda ctrl, g: g != bad_start)
    seen = []

    def search(nodes, anchor, seed, evaluate_one, *, name=None, side=None, fixed=None, **kw):
        ctrl = evaluate_one.job['ctrl']
        gains = dict(anchor or DEFAULTS[ctrl])
        if name is None:
            gains = DEFAULTS[ctrl].copy()
        elif side is not None:
            # Only kp_xy needs two rounds of neighbours. The other ends hit their bounds in E.
            index = (2 if side == 'L' else -3) if name == 'kp_xy' else (0 if side == 'L' else -1)
            gains[name] = nodes[name][index]
        else:
            gains[name] = fixed
        result = evaluate_one(gains)
        assert w.feasible(result)
        seen.append(seed)
        return gains, result

    monkeypatch.setattr(w, 'search', search)

    def build(folder, n_w, witnesses, n_jobs=1):
        # Supply both mappings backwards. The search key order comes from §2.1.
        grids = {c: {n: [v * k for k in (.7, .8, .9, 1., 1.1, 1.2, 1.3)]
                     for n, v in reversed(DEFAULTS[c].items())} for c in reversed(witnesses)}
        w.build(folder, grids, DEFAULTS, witnesses, n_w, '', [.2], .5, n_jobs)
        return json.loads((folder / 'W.json').read_bytes())

    return build, seen, bad_start


@pytest.mark.parametrize('missing', [False, True])
def test_worst_case_stops_before_xf_or_e(tmp_path, budget_search, missing):
    build, seen, bad_start = budget_search
    starts = {'PID': DEFAULTS['PID'], 'ADRC': None if missing else bad_start}
    required = 480 * (1 + 28)
    with pytest.raises(s3.S03Stop, match=rf'N_W.*{required}'):
        build(tmp_path / 'short', required - 1, starts)
    assert not seen and not (tmp_path / 'short' / 'W.json').exists()
    doc = build(tmp_path / 'exact', required, starts)
    assert all(b['x_f'] for b in doc.values())
    keys = [w.search_id('XF', 'ADRC')] + [w.search_id('E', c, n, s) for c in s3.CONTROLLERS
                                          for n in s3.FACTORS[c] for s in ('L', 'H')]
    assert seen == list(map(w.search_seed, keys))


@pytest.mark.parametrize('extra,low,high,n_f0', [
    (479, 2, -3, 0), (480, 1, -3, 0), (3 * 480 + 479, 0, -2, 0),
    (4 * 480 + 479, 0, -1, 0), (5 * 480, 0, -1, 1),
])
def test_round_prefix_charges_480_per_early_hit(tmp_path, budget_search, extra, low, high, n_f0):
    build, seen, _ = budget_search
    pid = DEFAULTS['PID']
    box = build(tmp_path, (1 + 14) * 480 + extra, {'PID': None})['PID']
    axis = box['gains']['kp_xy']
    ns = [pid['kp_xy'] * k for k in (.7, .8, .9, 1., 1.1, 1.2, 1.3)]
    for end, index, moved in [(axis['L'], low, 2 - low), (axis['H'], high, high + 3)]:
        assert end['value'] == ns[index] and end['n_checks'] == moved
        assert end['source'] == ('can_bang' if index in (0, -1) else 'dung_T_W')
    zero_ends = [box['gains'][n]['L'] for n in s3.FACTORS['PID'] if s3.gain_table.lower('PID', n) == 0]
    assert [e['zero'] for e in zero_ends] == [True] * n_f0 + [w.NOT_RUN] * (len(zero_ends) - n_f0)
    assert all(e['source'] == 'can_bang' for e in zero_ends)
    assert len(seen) == 15 + extra // 480
    assert w.phase_count(tmp_path, 'PID') == 2 * len(seen)  # one gate run and one replay per hit


@pytest.mark.parametrize('partial', [False, True])
def test_queue_barriers_and_journals_with_reversed_completion(tmp_path, budget_search, monkeypatch, partial):
    build, seen, _ = budget_search
    batches = []

    @contextmanager
    def pool(n_jobs, *args):
        def ordered(fn, tasks):
            tasks = list(tasks)
            before = len(seen)
            reverse = n_jobs == 2
            results = list(map(fn, reversed(tasks) if reverse else tasks))
            if len(seen) > before:
                batches.append(seen[before:])
            return reversed(results) if reverse else results
        yield ordered

    monkeypatch.setattr(jobs, 'pool', pool)
    starts = {'PID': None}
    rounds = [[w.search_id('XF', 'PID')],
              [w.search_id('E', 'PID', n, s) for n in s3.FACTORS['PID'] for s in ('L', 'H')],
              [w.search_id('F', 'PID', 'kp_xy', s, i) for s, i in [('L', 1), ('H', 5)]],
              [w.search_id('F', 'PID', 'kp_xy', s, i) for s, i in [('L', 0), ('H', 6)]],
              [w.search_id('F0', 'PID', n, 'L', 0) for n in s3.FACTORS['PID'] if s3.gain_table.lower('PID', n) == 0]]
    if partial:
        rounds = rounds[:3] + [rounds[3][:1]]
    n_w = 480 * sum(map(len, rounds)) + 479
    artifacts = []
    for jobs_count in (1, 2):
        folder = tmp_path / str(jobs_count)
        batches.clear()
        box = build(folder, n_w, starts, jobs_count)['PID']
        if partial:
            assert box['gains']['kp_xy']['H']['source'] == 'dung_T_W'
        assert batches == [list(map(w.search_seed, r if jobs_count == 1 else reversed(r))) for r in rounds]
        queue = [json.loads(line) for line in (folder / 'queue.jsonl').read_bytes().splitlines()]
        assert [(r['round'], r['search']) for r in queue] == [
            (i, key) for i, keys in zip((0, 0, 1, 2, 3), rounds) for key in keys]
        artifacts.append({p.name: p.read_bytes() for p in [folder / 'W.json', *folder.glob('*.jsonl')]})
    assert artifacts[0] == artifacts[1]


def build_toy(folder, witnesses, n_w=100 * 480, **sizes):
    grids = {c: w.grid(c, DEFAULTS[c]) for c in witnesses}
    w.build(folder, grids, DEFAULTS, witnesses, n_w, dll='', speeds=[.2], mu=.5, n_jobs=1, **sizes)
    return json.loads((folder / 'W.json').read_bytes())


def start_rows(folder, ctrl):
    journal = folder / f'{ctrl}-start.jsonl'
    return [json.loads(line) for line in journal.read_bytes().splitlines()]


def test_project_c12_in_float32_before_replay(tmp_path, toy_gate):
    table = s3.gain_table
    floor = table.positive_lower('PID', 'pos_ki')
    ceiling = table.upper('PID', 'kp_wz')
    original = dict(DEFAULTS['PID'], ki_xy=0., ki_wz=.005, kp_wz=ceiling * 2,
                    pos_ki=np.nextafter(floor, 0.), kp_xy=np.nextafter(table.upper('PID', 'kp_xy'), np.inf))
    projected = dict(original, ki_xy=table.positive_lower('PID', 'ki_xy'),
                     ki_wz=table.positive_lower('PID', 'ki_wz'), kp_wz=ceiling)
    toy_gate(lambda ctrl, g: g == projected)
    box = build_toy(tmp_path, {'PID': original}, population=4, generations=1)['PID']
    assert box['x_p'] == box['x_f'] == projected and box['XF'] == 'không chạy'
    assert box['projection'] == {n: {'from': original[n], 'to': projected[n]} for n in ('ki_xy','ki_wz','kp_wz')}
    rows = start_rows(tmp_path, 'PID')
    assert [(r['gains'], r['repeat']) for r in rows] == [(projected, False), (projected, True)]


def test_failed_xp_xf_finds_first_hit_other_controller_uses_table(tmp_path, toy_gate):
    pid = DEFAULTS['PID']
    toy_gate(lambda ctrl, g: ctrl == 'PID' and g != pid)
    doc = build_toy(tmp_path, {'PID': pid, 'ADRC': None}, population=4, generations=2)
    xf = doc['PID']['x_f']
    assert doc['PID']['XF'] == 'tìm thấy' and xf != pid
    rows = start_rows(tmp_path, 'PID')
    assert [(r['gains'], r['repeat']) for r in rows if 'gains' in r] == [(pid, False), (xf, False), (xf, True)]
    header, = [row for row in rows if 'search' in row]
    assert header['reuse_first'] == 'x_p'
    nodes = w.grid('PID', pid)
    expected = np.exp(np.random.default_rng(header['seed']).uniform(
        np.log([ns[0] for ns in nodes.values()]), np.log([ns[-1] for ns in nodes.values()])))
    np.testing.assert_array_equal([xf[n] for n in nodes], expected)
    for n, ns in w.selected_nodes('PID', doc['PID']).items():
        assert ns[0] <= xf[n] <= ns[-1]
    assert len(list(tmp_path.glob('PID-*-?-E.jsonl'))) == 14
    assert_failed_xf(tmp_path, 'ADRC', doc['ADRC'], 8)


def assert_failed_xf(folder, ctrl, box, count):
    rows = start_rows(folder, ctrl)
    identity = f'S03v8.8|W|XF|{"pid" if ctrl == "PID" else "ladrc"}|-|-|-|1'
    assert [r['search'] for r in rows if 'search' in r] == [identity]
    assert len([r for r in rows if 'gains' in r]) == count
    assert len(list(folder.glob(ctrl + '-*.jsonl'))) == 1
    assert box['nguon_W'] == 'bang' and box['XF'] == 'không tìm thấy' and box['x_f'] is None
    for n, axis in box['gains'].items():
        for side, bound in [('L', s3.gain_table.positive_lower), ('H', s3.gain_table.upper)]:
            end = axis[side]
            assert end['value'] == bound(ctrl, n) and end['source'] == 'can_bang'
            assert end['E'] == end['F'] == 'không chạy'
            assert end['witness'] is None and end['n_checks'] == 0 and end['checks'] == []
            assert end['witness_position'] is None and 'bảng chặn' in end['explanation']
        if s3.gain_table.lower(ctrl, n) == 0:
            assert axis['L']['F0'] == axis['L']['zero'] == 'không chạy'


def test_both_xf_fail_full_budget_without_witness_or_valid_triangle(tmp_path, toy_gate):
    invalid = dict(DEFAULTS['ADRC'], omega_c_xy=190.)
    toy_gate(lambda ctrl, g: False)
    doc = build_toy(tmp_path, {'PID': None, 'ADRC': invalid})
    for ctrl, candidate in [('PID', None), ('ADRC', invalid)]:
        assert doc[ctrl]['x_p'] == candidate
        assert_failed_xf(tmp_path, ctrl, doc[ctrl], 480 + int(candidate is not None))
        rows = start_rows(tmp_path, ctrl)
        if candidate is not None:
            assert rows[0]['score']['status'] == 'ngoai_bang' and rows[0]['score']['n_runs'] == 0
        header = next(i for i, r in enumerate(rows) if 'search' in r)
        first_pop = [r['gains'] for r in rows[header + 1:header + 25]]
        nodes = w.grid(ctrl, DEFAULTS[ctrl])
        expected = np.exp(np.random.default_rng(rows[header]['seed']).uniform(
            np.log([ns[0] for ns in nodes.values()]), np.log([ns[-1] for ns in nodes.values()]), (24, 7)))
        np.testing.assert_array_equal([[g[n] for n in nodes] for g in first_pop], expected)


def test_w_replay_rejects_changed_log_or_loss_of_feasibility(tmp_path, monkeypatch):
    dest = tmp_path / 'check.repeat.json'
    audit = object.__new__(w.Audit)
    audit.folder, audit.tag, audit.job, audit.index = tmp_path, 'check', {}, 0
    audit.journal = tmp_path / 'journal.jsonl'
    first = dict(score=dict.fromkeys(('g1','g2','g3','g4','g5'), 0.), digests=['a'])
    for second in (dict(first, digests=['b']), dict(first, score=dict(first['score'], g1=1.))):
        monkeypatch.setattr(w.subprocess, 'run', lambda *a, **kw: dest.write_text(json.dumps(second)))
        with pytest.raises(s3.S03Stop, match='bit-for-bit'):
            audit.confirm(({}, first))


def test_middle_mu_gate_uses_active_speeds_and_s04_constraints(monkeypatch):
    gains = dict(zip(s3.FACTORS['ADRC'], (8.,30.,8.,30.,6.,3.,1.)))
    calls = []
    def gate(fw, path, ctrl, g, v, mu):
        calls.append((v, mu))
        return dict(completed='true', status='ok', e_perp_max=.05, tv_duty=1.,
                    e_trk_max=.04, e_bao_max=.03, e_theta_cmd_max_deg=4.), None
    monkeypatch.setattr(s4, 'safe_run_gate', gate)
    def check(g):
        return w.evaluate(None, None, 'ADRC', g, (.2,.8), .436)
    result = check(gains)
    assert w.feasible(result) and result['score']['n_runs'] == 2
    assert calls == [(.2,.436),(.8,.436)]
    for bad in (dict(gains, omega_c_xy=190.), dict(gains, k_psi=-1.)):
        result = check(bad)
        assert not w.feasible(result) and result['score']['n_runs'] == 0
    assert len(calls) == 2
    monkeypatch.setattr(s4, 'safe_run_gate', lambda *a: (dict(completed='', status='run_error'), None))
    assert not w.feasible(check(gains))


def test_granted_search_finishes_regardless_of_elapsed_time(tmp_path, toy_gate, monkeypatch):
    import itertools
    # Only the reporting clock exists here. Each read advances by a full day.
    monkeypatch.setattr(w, 'time', SimpleNamespace(time=itertools.count(step=86400).__next__))
    toy_gate(lambda ctrl, g: True)
    box = build_toy(tmp_path, {'PID': None}, n_w=17 * 480, population=4, generations=1)['PID']
    assert box['XF'] == 'tìm thấy' and box['x_f']
    assert len(list(tmp_path.glob('PID-*-?-E.jsonl'))) == 14
    checks = [check for axis in box['gains'].values() for side in ('L', 'H') for check in axis[side]['checks']]
    assert len(checks) == 2 and all(check['result'] for check in checks)


def test_machine_record_contains_simd_and_declared_parallelism(monkeypatch):
    monkeypatch.setenv('NPY_DISABLE_CPU_FEATURES', 'AVX512F')
    machine = jobs.machine_info(3)
    assert machine['jobs'] == 3 and machine['logical_threads'] > 0
    assert machine['cpu'] and machine['python'] and machine['numpy']
    assert 'found' in machine['numpy_runtime'] and machine['NPY_DISABLE_CPU_FEATURES'] == 'AVX512F'


def test_x5s6_sealed_journal_keeps_the_per_run_fields(tmp_path, monkeypatch):
    """X5S-6 (S03 v8.10 3.1a): at two speeds one run has pen_tv_duty = 1 and g4_state dat; the W
    journal keeps v, mu, status, pen_* and g3_state ... g5_state of every run, not only the score."""
    import s04_ga as s4
    rows = {.2: dict(status='ok', pen_tv_duty=1, g3_state='dat', g4_state='dat', g5_state='dat'),
            .8: dict(status='ok', pen_tv_duty=0, g3_state='dat', g4_state='khong_dat', g5_state='dat')}
    monkeypatch.setattr(s4, 'safe_run_gate', lambda fw, path, ctrl, g, v, mu: (dict(rows[v]), None))
    monkeypatch.setattr(s4, 'validate_attempt_one', lambda ctrl, row, **kw: row)
    monkeypatch.setattr(s4, 'score', lambda rs, flag: dict(f1=.05, f2=1e6, g1=1., g2=0., g3=0., g4=0., g5=0.))
    result = w.evaluate(None, None, 'PID', dict(DEFAULTS['PID']), [.2, .8], .5)
    runs = {r['v']: r for r in result['runs']}
    assert runs[.2]['pen_tv_duty'] == 1 and runs[.2]['g4_state'] == 'dat' and runs[.2]['mu'] == .5
    assert runs[.8]['g4_state'] == 'khong_dat' and runs[.8]['status'] == 'ok'
    assert all(k in runs[.2] for k in ['pen_' + q for q in s4.PEN_KEYS] + ['g3_state', 'g5_state'])
    json.dumps(result, allow_nan=False)                                  # the journal line stays JSON


def test_rx5_12_search_size_other_than_24_by_20_only_in_tests(tmp_path, monkeypatch):
    """RX5-12 (S03 3.1a): each W search is charged 480, the 24 x 20 search; another size is refused
    outside a test."""
    monkeypatch.delenv('PYTEST_CURRENT_TEST', raising=False)
    with pytest.raises(ValueError, match='480 per search'):
        w.build(tmp_path, {}, DEFAULTS, {}, 480, '', [.2], .5, 1, population=4, generations=1)
