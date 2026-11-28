"""V4 §1i–1n. Endpoint searches with analytical gates and small real-DLL runs."""
import hashlib
import json
from pathlib import Path
import sys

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
        assert f['zero'] is True and calls[-1][0].endswith('/zero')
    assert len(confirmed) == 2


def test_time_limit_and_equal_end_expansion():
    job = dict(ctrl='PID', nodes={'kp_xy': [1., 2., 4.]}, deadline=10)
    end = dict(value=2., source='phep_tim', witness={'kp_xy': 2.}, checks=[])
    w.find_end(job, 'kp_xy', 'H', pytest.fail, pytest.fail, previous=end, clock=lambda: 10.)
    assert end['source'] == 'dung_T_W' and end['value'] == 2.
    axis = dict(L=end.copy(), H=end.copy())
    w.expand_equal(axis, job['nodes']['kp_xy'])
    assert (axis['L']['value'], axis['H']['value']) == (1., 4.)


def test_seed_plan_requires_predeclared_distinct_search_ids(tmp_path):
    grids = {'PID': {'ki_xy': [1., 2.]}}
    plan = dict(zip(w.seed_keys('PID', grids['PID']), range(20)))
    p = tmp_path / 'seed.json'
    p.write_text(json.dumps(plan))
    assert w.seed_plan(p, grids) == plan
    p.write_text(json.dumps(dict.fromkeys(plan, 1)))
    with pytest.raises(ValueError, match='distinct'):
        w.seed_plan(p, grids)
    with pytest.raises(ValueError, match='CODE'):
        w.seed_plan(None, grids)


def test_domain_commitment_and_no_population_reuse(tmp_path):
    defaults = dict(zip(s3.FACTORS['PID'], (1.5,.05,1.,.05,6.,3.,1.)))
    nodes = w.grid('PID', defaults)
    folder = tmp_path / 'sealed' / 'W'
    sha = w.build(folder, {'PID': nodes}, {'PID': defaults}, {'PID': None}, {}, None, '', [], .5, 1)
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


def test_real_w_build_has_identical_journals_and_digests_across_job_counts(tmp_path):
    dll = str(Path(s3.HERE) / 'build' / 'fwsim.dll')
    defaults = s3.defaults(s3.fwsim.FirmwareSim(dll), 'PID')
    nodes = {name: [gain * .99, gain * 1.01] for name, gain in defaults.items()}
    # Leave adjacent nodes for F after E rounds outward on this axis.
    nodes['kp_xy'] = [defaults['kp_xy'] * x for x in (.99, .9901, 1., 1.0099, 1.01)]
    grids = {'PID': nodes}
    schedule = tmp_path / 'seeds.json'
    schedule.write_text(json.dumps({k: i for i, k in enumerate(w.seed_keys('PID', nodes))}), encoding='utf-8')
    seeds = w.seed_plan(schedule, grids)
    population, generations = 4, 1
    endpoints = {f'PID-{name}-{side}-E' for name in nodes for side in ('L', 'H')}

    def run(n_jobs):
        folder = tmp_path / f'jobs-{n_jobs}'
        digest = w.build(folder, grids, {'PID': defaults}, {'PID': defaults}, seeds, hours=24,
                         dll=dll, speeds=[.5], mu=.436, n_jobs=n_jobs,
                         population=population, generations=generations)
        data = (folder / 'W.json').read_bytes()
        assert digest == hashlib.sha256(data).hexdigest()
        box = json.loads(data)['PID']
        assert box['nguon_W'] == 'phep_tim' and b'dung_T_W' not in data
        assert any(box['gains']['kp_xy'][side]['checks'] for side in ('L', 'H'))

        journals = {}
        combined = hashlib.sha256()
        for path in sorted(folder.glob('*.jsonl')):
            journals[path.stem] = path.read_bytes()
            rows = [json.loads(line) for line in journals[path.stem].splitlines()]
            if path.stem in endpoints:
                assert sum(r.get('repeat') is False for r in rows) == population * generations, path.stem
            for row in rows:
                if 'search' in row:
                    assert row['seed'] == seeds[row['search']]
                    continue
                run_digest, = row['digests']  # one gate speed per evaluation or replay
                assert len(run_digest) == 64
                combined.update(bytes.fromhex(run_digest))
        assert endpoints <= journals.keys()
        return data, journals, combined.hexdigest()

    assert run(1) == run(2)


def test_build_search_repairs_one_start_falls_back_for_other(tmp_path, monkeypatch):
    from contextlib import contextmanager
    defaults = {c: dict(zip(s3.FACTORS[c], v)) for c, v in
                [('PID', (1.5,.05,1.,.05,6.,3.,1.)), ('ADRC', (8.,30.,8.,30.,6.,3.,1.))]}
    grids = {c: w.grid(c, d) for c, d in defaults.items()}
    schedule = {k: i for i, k in enumerate(k for c, ns in grids.items() for k in w.seed_keys(c, ns))}

    @contextmanager
    def serial(*args):
        yield map
    monkeypatch.setattr(w.jobs, 'pool', serial)
    confirmed = []
    class ToyAudit:
        def __init__(self, job, tag):
            self.ctrl = job['ctrl']
            self.journal = tmp_path / (tag + '.jsonl')
        def __call__(self, g):
            good = self.ctrl == 'PID' and g != defaults['PID']
            return dict(score=dict(g1=0. if good else 1., g2=0., g3=0., g4=0., g5=0.))
        def confirm(self, hit):
            assert self(hit[0]) == hit[1]
            confirmed.append(hit[0])
    monkeypatch.setattr(w, 'Audit', ToyAudit)
    dest = tmp_path / 'W'
    w.build(dest, grids, defaults, defaults.copy(), schedule, 1., '', [.2], .5, 2, population=4, generations=2)
    doc = json.loads((dest / 'W.json').read_bytes())
    assert doc['PID']['x_f'] != defaults['PID'] and doc['PID']['x_f'] in confirmed
    assert doc['ADRC']['nguon_W'] == 'bang' and doc['ADRC']['x_f'] is None
    assert len([f for f in tmp_path.glob('PID-*-E.jsonl') if 'start' not in f.name]) == 14
    for n, ns in w.selected_nodes('PID', doc['PID']).items():
        assert ns[0] <= doc['PID']['x_f'][n] <= ns[-1]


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
