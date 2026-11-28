"""S03 v8.8 §3.1a. W searches with analytical gates and small real-DLL runs."""
from contextlib import contextmanager, nullcontext
import hashlib
import json
from pathlib import Path
import sys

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


@pytest.mark.parametrize('side,end,expected,reason', [('H', 3., 8., 'phep_tim'), ('L', 1.8, 1., 'can_bang')])
def test_round_out_adjacent_restart_zero_and_replay(side, end, expected, reason):
    ns = [1., 2., 4., 8., 16.]
    job = dict(ctrl='PID', nodes={'ki_xy': ns}, anchor={'ki_xy': 2.}, deadline=10)
    calls, confirmed = [], []
    def run(key, anchor, name, side=None, fixed=None, deadline=None):
        calls.append((key, anchor.copy()))
        if fixed == 16.:
            return None
        return ({name: end if fixed is None else fixed}, {})
    e = w.find_end(job, 'ki_xy', side, run, confirmed.append)
    assert e['value'] == (4. if side == 'H' else 1.)
    f = w.find_end(job, 'ki_xy', side, run, confirmed.append, previous=e, clock=lambda: 1.)
    assert (f['value'], f['source']) == (expected, reason)
    if side == 'H':
        assert [x['result'] for x in f['checks']] == [True, False]
        assert calls[-1][1] == {'ki_xy': 8.}
    else:
        assert f['zero'] is True and calls[-1][0] == 'S03v8.8|W|F0|pid|ki_xy|duoi|0|1'
    assert len(confirmed) == 2


def test_time_limit_and_equal_end_expansion():
    job = dict(ctrl='PID', nodes={'kp_xy': [1., 2., 4.]}, deadline=10)
    end = dict(value=2., source='phep_tim', witness={'kp_xy': 2.}, checks=[])
    w.find_end(job, 'kp_xy', 'H', pytest.fail, pytest.fail, previous=end, clock=lambda: 10.)
    assert end['source'] == 'dung_T_W' and end['value'] == 2.
    axis = dict(L=end.copy(), H=end.copy())
    w.expand_equal(axis, job['nodes']['kp_xy'])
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
    job = dict(ctrl='PID', nodes={'kp_xy': [1., 2., 4.]}, deadline=10)
    end = dict(value=2., source='phep_tim', witness={'kp_xy': 2.}, checks=[])
    searches = []
    for _ in range(2):
        w.find_end(job, 'kp_xy', 'H', lambda key, *a, **kw: searches.append(key),
                   pytest.fail, previous=end, clock=lambda: 1.)
    assert searches == ['S03v8.8|W|F|pid|kp_xy|tren|2|1', 'S03v8.8|W|F|pid|kp_xy|tren|2|2']


def test_domain_commitment_and_no_population_reuse(tmp_path, toy_gate):
    defaults = dict(zip(s3.FACTORS['PID'], (1.5,.05,1.,.05,6.,3.,1.)))
    nodes = w.grid('PID', defaults)
    folder = tmp_path / 'sealed' / 'W'
    toy_gate(lambda ctrl, g: False)
    sha = w.build(folder, {'PID': nodes}, {'PID': defaults}, {},
                  hours=1, dll='', speeds=[.2], mu=.5, n_jobs=1, population=4, generations=1)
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
        digest = w.build(folder, grids, {'PID': defaults}, {'PID': None}, hours=24,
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


@pytest.fixture
def toy_gate(monkeypatch):
    """Exercise the production jobs and journals with a deterministic feasibility function."""
    monkeypatch.setattr(jobs, 'pool', lambda *args: nullcontext(map))
    monkeypatch.setattr(s3.fwsim, 'FirmwareSim', lambda dll: None)
    monkeypatch.setattr(s3.o1, 'Path8', lambda: None)

    def install(passes):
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
        monkeypatch.setattr(w.subprocess, 'run', replay)
    return install


DEFAULTS = {c: dict(zip(s3.FACTORS[c], v)) for c, v in
            [('PID', (1.5,.05,1.,.05,6.,3.,1.)), ('ADRC', (8.,30.,8.,30.,6.,3.,1.))]}


def build_toy(folder, witnesses, **sizes):
    grids = {c: w.grid(c, DEFAULTS[c]) for c in witnesses}
    w.build(folder, grids, DEFAULTS, witnesses, hours=1., dll='', speeds=[.2], mu=.5, n_jobs=1, **sizes)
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


def test_neighbor_deadline_includes_witness_replay():
    job = dict(ctrl='PID', nodes={'kp_xy': [1., 2., 4.]}, deadline=10)
    end = dict(value=2., source='phep_tim', witness={'kp_xy': 2.}, checks=[])
    now = [9.]
    def verify(hit):
        now[0] = 11.
    w.find_end(job, 'kp_xy', 'H', lambda *a, **k: ({'kp_xy': 4.}, {}), verify,
               previous=end, clock=lambda: now[0])
    assert end['source'] == 'dung_T_W' and end['value'] == 2.
    assert end['checks'] == [dict(node=4., result='dung_T_W')]


def test_machine_record_contains_simd_and_declared_parallelism(monkeypatch):
    monkeypatch.setenv('NPY_DISABLE_CPU_FEATURES', 'AVX512F')
    machine = jobs.machine_info(3)
    assert machine['jobs'] == 3 and machine['logical_threads'] > 0
    assert machine['cpu'] and machine['python'] and machine['numpy']
    assert 'found' in machine['numpy_runtime'] and machine['NPY_DISABLE_CPU_FEATURES'] == 'AVX512F'
