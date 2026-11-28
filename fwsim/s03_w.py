"""S03 v8.8 §3.1a. Independent endpoint searches and their sealed evidence."""
import bisect
import contextlib
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import pymoo
from pymoo.algorithms.soo.nonconvex.ga import GA
from pymoo.core.problem import Problem
from pymoo.optimize import minimize

import s03_doe as s3
import s03_jobs as jobs
from s03_v88 import GENERATIONS, POPULATION, W_FILE, W_SHA_KEY
import s04_ga as s4


def c12_starts(root, speeds, dll, controllers):
    """Read each original x_c that passed the sealed C12 recheck at the active speeds."""
    import o1_feas_search as c12
    meta = c12.strict_yaml(s4.s03_text(root, 'meta.yaml'))
    if (meta['kind'], meta['status'], meta['tool_check']) != ('recheck', 'complete', False):
        raise ValueError('W needs a complete campaign C12 recheck')
    if (tuple(sorted(meta['levels'])) != tuple(sorted(speeds)) or meta['dll_sha256'] != s3.sha256_file(dll)
            or meta['a_r'] != s3.o1.A_R):
        raise ValueError('C12 recheck levels, DLL or acceleration differ from S03')
    raw = s4.s03_read(root, 'sealed/manifest.json')
    if not raw or hashlib.sha256(raw).hexdigest() != meta['sealed_sha256']['manifest.json']:
        raise ValueError('C12 recheck manifest mismatch')
    data = s4.s03_read(root, 'sealed/recheck_c8.csv')
    if not data or hashlib.sha256(data).hexdigest() != json.loads(raw)['files']['recheck_c8.csv']:
        raise ValueError('C12 recheck data mismatch')
    rows = list(csv.DictReader(io.StringIO(data.decode('utf-8'))))
    witnesses, src = c12.read_source(meta['source_run'])
    if src['sealed_sha256']['manifest.json'] != meta['source_manifest_sha256']:
        raise ValueError('C12 recheck and source witness commitments differ')
    result = {}
    for ctrl in controllers:
        active = set(speeds)
        # C12 labels() prefers the exact set and then the first qualifying larger set.
        sets = sorted(zip(c12.SET_NAMES, c12.LEVEL_SETS), key=lambda item: set(item[1]) != active)
        result[ctrl] = None
        for tag, levels in sets:
            if not active <= set(levels):
                continue
            attempts = [r for r in rows if r['controller'] == ctrl and r['witness_of'] == tag]
            if len(attempts) != len(active) or {float(r['v']) for r in attempts} != active:
                raise ValueError('C12 recheck is missing a gate speed')
            if all(r['real'] == 'true' and r['gate_pass'] == 'true' for r in attempts):
                result[ctrl] = witnesses[ctrl, tag]['gains']
                break
    return result


def phase_count(folder, ctrl):
    total = 0
    for journal in Path(folder).glob(ctrl + '-*.jsonl'):
        with journal.open(encoding='utf-8') as f:
            for line in f:
                total += json.loads(line).get('score', {}).get('n_runs', 0)
    return total


def grid(ctrl, defaults):
    return {name: s3.w_nodes(ctrl, name, defaults[name]) for name in s3.FACTORS[ctrl]}


def search_id(kind, ctrl, name=None, side=None, node=None, attempt=1):
    controller = {'PID': 'pid', 'ADRC': 'ladrc'}[ctrl]
    end = {None: '-', 'L': 'duoi', 'H': 'tren'}[side]
    return f'S03v8.8|W|{kind}|{controller}|{name or "-"}|{end}|{node if node is not None else "-"}|{attempt}'


def search_seed(identity):
    return int.from_bytes(hashlib.sha256(identity.encode('ascii')).digest()[:4], 'big')


SEED_META = dict(identity='S03v8.8|W|<loai>|<controller>|<gain>|<dau>|<nut>|<lan>',
                 formula="int.from_bytes(sha256(identity.encode('ascii')).digest()[:4], 'big')",
                 example=search_id('XF', 'PID'))


def project_start(ctrl, candidate):
    """Project x_c onto the positive table in firmware precision and retain every change."""
    projected, changes = candidate.copy(), {}
    table = s3.gain_table
    for name, value in candidate.items():
        lo, hi = table.positive_lower(ctrl, name), table.upper(ctrl, name)
        v = table._f32(value)
        if v < table._f32(lo):
            projected[name] = lo
        elif v > table._f32(hi):
            projected[name] = hi
        else:
            continue
        changes[name] = {'from': value, 'to': projected[name]}
    return projected, changes


def evaluate(fw, path, ctrl, gains, speeds, mu):
    """Apply the table and triangle checks before the shared S04 gate, validation and score."""
    valid = s3.gain_table.classify(ctrl, gains)
    if not (valid.trong_bang and valid.trong_tam_giac):
        return dict(score=s4.score_ngoai_bang(len(speeds)), digests=[])
    rows, digests = [], []
    for v in speeds:
        row, log = s4.safe_run_gate(fw, path, ctrl, gains, v, mu)
        row = s4.validate_attempt_one(ctrl, row, require_fractions=True)
        rows.append((mu, v, row))
        digests.append(hashlib.sha256(json.dumps(s3.log_digest(log), sort_keys=True).encode()).hexdigest()
                       if log is not None else None)
    return dict(score=s4.score(rows, False), digests=digests)


def constraints(result):
    return [result['score'][f'g{i}'] for i in range(1, s4.N_CONSTR + 1)]


def feasible(result):
    return all(v <= 0 for v in constraints(result))


class Found(Exception):
    """Return the first feasible F, F0 or XF candidate for immediate replay."""


class TimeLimit(Exception):
    """The neighbouring-node search exceeded the declared wall-clock deadline."""


def search(nodes, anchor, seed, evaluate_one, *, name=None, side=None, fixed=None,
           population=POPULATION, generations=GENERATIONS, deadline=None, anchor_result=None):
    """Search in log coordinates. XF can reuse the recorded x_p score as its first candidate."""
    if pymoo.__version__ != s4.PYMOO_CHECKED:
        raise s3.S03Stop('W requires the S04-checked pymoo version')
    endpoint = side is not None and fixed is None
    axes = [n for n in nodes if fixed is None or n != name]
    low = np.log([nodes[n][0] for n in axes])
    high = np.log([nodes[n][-1] for n in axes])
    initial = np.empty((population, len(axes)))
    offset = int(anchor is not None)
    if anchor is not None:
        # A coordinate equal to a bound in float32 can lie just beyond it in binary64.
        initial[0] = np.clip(np.log([anchor[n] for n in axes]), low, high)
    initial[offset:] = np.random.default_rng(seed).uniform(low, high, initial[offset:].shape)
    best = None
    count = 0

    class GainProblem(Problem):
        def _evaluate(self, X, out, *args, **kwargs):
            nonlocal best, count
            objectives, violations = [], []
            for vector in X:
                if deadline is not None and time.monotonic() >= deadline:
                    raise TimeLimit
                first_anchor = count == 0 and anchor is not None
                g = dict(anchor) if first_anchor else dict(zip(axes, map(float, np.exp(vector))))
                if fixed is not None:
                    g[name] = fixed
                count += 1
                result = anchor_result if first_anchor and anchor_result is not None else evaluate_one(g)
                con = constraints(result)
                cv = sum(max(0., v) for v in con)  # S04 PYMOO_CV: eps=0, unscaled sum.
                objective = (1 if side == 'L' else -1) * math.log(g[name]) if endpoint else cv
                objectives.append(objective)
                violations.append(con)
                positive_box = all(n == name and fixed == 0 or s3.gain_table._f32(ns[0]) <=
                                   s3.gain_table._f32(g[n]) <= s3.gain_table._f32(ns[-1])
                                   for n, ns in nodes.items())
                if deadline is not None and time.monotonic() >= deadline:
                    raise TimeLimit
                if positive_box and feasible(result) and (best is None or objective < best[0]):
                    best = (objective, g, result)
                    if not endpoint:
                        raise Found
            out['F'], out['G'] = np.asarray(objectives), np.asarray(violations)

    problem = GainProblem(n_var=len(axes), n_obj=1, n_ieq_constr=s4.N_CONSTR, xl=low, xu=high)
    try:
        minimize(problem, GA(pop_size=population, sampling=initial, eliminate_duplicates=False),
                 ('n_gen', generations), seed=seed, verbose=False)
    except Found:
        pass
    return best[1:] if best is not None else None


class Audit:
    def __init__(self, job, tag):
        self.job = job
        self.tag = tag
        self.fw = s3.fwsim.FirmwareSim(job['dll'])
        self.path = s3.o1.Path8()
        self.folder = Path(job['folder'])
        self.journal = self.folder / (tag + '.jsonl')

    def __call__(self, g):
        result = evaluate(self.fw, self.path, self.job['ctrl'], g, self.job['speeds'], self.job['mu'])
        self.record(g, result)
        return result

    def record(self, g, result, repeat=False):
        with self.journal.open('a', encoding='utf-8') as f:
            print(json.dumps(dict(gains=g, repeat=repeat, **result), allow_nan=False), file=f)

    def confirm(self, hit):
        g, first = hit
        payload = dict(self.job, gains=g)
        with (self.folder / (self.tag + '.log')).open('ab') as log:
            repeat = self.folder / (self.tag + '.repeat.json')
            subprocess.run([sys.executable, __file__, str(repeat)], input=json.dumps(payload).encode(),
                           stdout=log, stderr=log, check=True, env={**os.environ, **jobs.THREAD_ENV})
        second = json.loads(repeat.read_bytes())
        repeat.unlink()
        self.record(g, second, repeat=True)
        if not all(first['digests']) or not first['digests'] or first != second or not feasible(second):
            raise s3.S03Stop('W witness failed bit-for-bit replay')


# TODO(S03 v8.8 §3.1a, part 3): reconcile the witness hull and report each endpoint's evidence.
def find_end(job, name, side, run, confirm, *, previous=None, clock=time.monotonic):
    """E, outward rounding in firmware precision, then the sequence of adjacent F searches."""
    nodes = job['nodes']
    values = nodes[name]
    ctrl = job['ctrl']
    step = -1 if side == 'L' else 1
    if previous is None:
        hit = run(search_id('E', ctrl, name, side), job['anchor'], name=name, side=side)
        if hit is None:
            raise s3.S03Stop('endpoint search lost its feasible initial candidate')
        confirm(hit)
        e = s3.gain_table._f32(hit[0][name])
        f32_nodes = list(map(s3.gain_table._f32, values))
        index = bisect.bisect_right(f32_nodes, e) - 1 if side == 'L' else bisect.bisect_left(f32_nodes, e)
        if not 0 <= index < len(values):
            raise s3.S03Stop('endpoint outside the positive grid')
        return dict(value=values[index], source='phep_tim', witness=hit[0], checks=[], zero=None)
    end = previous
    index = values.index(end['value'])
    while 0 <= index + step < len(values):
        if job['deadline'] is not None and clock() >= job['deadline']:
            end['source'] = 'dung_T_W'
            break
        nxt = index + step
        try:
            attempt = 1 + sum(check['node'] == values[nxt] for check in end['checks'])
            key = search_id('F', ctrl, name, side, nxt, attempt)
            hit = run(key, end['witness'], name=name, fixed=values[nxt], deadline=job['deadline'])
        except TimeLimit:
            end['checks'].append(dict(node=values[nxt], result='dung_T_W'))
            end['source'] = 'dung_T_W'
            break
        if hit is None:
            end['checks'].append(dict(node=values[nxt], result=False))
            break
        confirm(hit)
        if job['deadline'] is not None and clock() >= job['deadline']:
            # §1m: T_W ran out before the move was confirmed (identical replay); the end stays where it is
            end['checks'].append(dict(node=values[nxt], result='dung_T_W'))
            end['source'] = 'dung_T_W'
            break
        end['checks'].append(dict(node=values[nxt], result=True))
        index = nxt
        end.update(value=values[index], witness=hit[0])
    else:
        end['source'] = 'can_bang'
    if side == 'L' and index == 0 and s3.gain_table.lower(job['ctrl'], name) == 0:
        try:
            key = search_id('F0', ctrl, name, side, 0)
            hit = run(key, end['witness'], name=name, fixed=0., deadline=job['deadline'])
            if hit:
                confirm(hit)
            end['zero'] = hit is not None
        except TimeLimit:
            end['zero'] = 'dung_T_W'
    return end


NOT_RUN = 'không chạy'


def find_start(job, audit, run):
    ctrl, candidate = job['ctrl'], job['anchor']
    projected, changes = project_start(ctrl, candidate) if candidate is not None else (None, {})
    start = dict(x_p=projected, projection=changes, XF=NOT_RUN, x_f=None)
    anchor, first = None, None
    if projected is not None:
        result = audit(projected)
        if s3.gain_table.classify(ctrl, projected).trong_tam_giac:
            if feasible(result):
                audit.confirm((projected, result))
                start['x_f'] = projected
                return start
            anchor, first = projected, result
    hit = run(search_id('XF', ctrl), anchor, anchor_result=first)
    if hit is None:
        start['XF'] = 'không tìm thấy'
    else:
        audit.confirm(hit)
        start.update(XF='tìm thấy', x_f=hit[0])
    return start


def do_task(task):
    job, name, side, previous = task
    phase = 'E' if previous is None else 'F'
    tag = f'{job["ctrl"]}-start' if name is None else f'{job["ctrl"]}-{name}-{side}-{phase}'
    with (Path(job['folder']) / (tag + '.log')).open('a', encoding='utf-8') as diag, \
            contextlib.redirect_stdout(diag), contextlib.redirect_stderr(diag):
        audit = Audit(job, tag)

        def run(key, anchor, **kwargs):
            seed = search_seed(key)
            header = dict(search=key, seed=seed)
            if kwargs.get('anchor_result') is not None:
                header['reuse_first'] = 'x_p'
            with audit.journal.open('a', encoding='utf-8') as f:
                print(json.dumps(header), file=f)
            return search(job['nodes'], anchor, seed, audit,
                          population=job['population'], generations=job['generations'], **kwargs)

        if name:
            return find_end(job, name, side, run, audit.confirm, previous=previous)
        return find_start(job, audit, run)


def table_box(nodes, defaults, ctrl=None):
    gains = {}
    for name, ns in nodes.items():
        axis = dict(default=defaults[name])
        for side, value in [('L', ns[0]), ('H', ns[-1])]:
            axis[side] = dict(value=value, source='can_bang', witness=None, checks=[], zero=None,
                              E=NOT_RUN, F=NOT_RUN)
        if ctrl is not None and s3.gain_table.lower(ctrl, name) == 0:
            axis['L'].update(F0=NOT_RUN, zero=NOT_RUN)
        gains[name] = axis
    return dict(nguon_W='bang', x_f=None, gains=gains)


def expand_equal(axis, ns):
    lo, hi = axis['L'], axis['H']
    if lo['value'] == hi['value']:
        i = ns.index(lo['value'])
        lo['value'], hi['value'] = ns[max(0, i - 1)], ns[min(len(ns) - 1, i + 1)]
        axis['expanded_equal_ends'] = True


def build(folder, grids, defaults, witnesses, hours, dll, speeds, mu, n_jobs, *,
          population=POPULATION, generations=GENERATIONS):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    doc = {}
    todo = []
    # TODO(S03 v8.8 §3.1a, part 2): allocate N_W in queue order across search rounds.
    deadline = time.monotonic() + hours * 3600 if hours is not None else None
    for ctrl, nodes in grids.items():
        anchor = witnesses.get(ctrl)
        if anchor is not None and set(anchor) != set(nodes):
            raise ValueError('invalid W search configuration')
        todo.append(dict(ctrl=ctrl, anchor=anchor, dll=os.path.abspath(dll), folder=str(folder.resolve()),
                         speeds=list(speeds), mu=mu, nodes=nodes, deadline=deadline,
                         population=population, generations=generations))
    if todo:
        with jobs.pool(n_jobs, jobs.redirect_worker, (str(folder),)) as ordered:
            starts = ordered(do_task, [(job, None, None, None) for job in todo])
            tasks = []
            for job, start in zip(todo, starts):
                ctrl = job['ctrl']
                if start['x_f'] is None:
                    doc[ctrl] = table_box(job['nodes'], defaults[ctrl], ctrl)
                else:
                    job['anchor'] = start['x_f']
                    axes = {n: dict(default=defaults[ctrl][n]) for n in job['nodes']}
                    doc[ctrl] = dict(nguon_W='phep_tim', gains=axes)
                    tasks.extend((job, n, s, None) for n in job['nodes'] for s in ('L', 'H'))
                doc[ctrl].update(start)
            # All E jobs finish before the finite-time neighbouring-node phase starts.
            endpoints = list(ordered(do_task, tasks))
            checks = [(j, n, s, end) for (j, n, s, _), end in zip(tasks, endpoints)]
            for (job, n, side, _), end in zip(checks, ordered(do_task, checks)):
                doc[job['ctrl']]['gains'][n][side] = end
            for job in todo:
                if doc[job['ctrl']]['x_f'] is None:
                    continue
                for n, ns in job['nodes'].items():
                    axis = doc[job['ctrl']]['gains'][n]
                    lo, hi = axis['L'], axis['H']
                    expand_equal(axis, ns)
                    f32 = s3.gain_table._f32
                    if not f32(lo['value']) <= f32(job['anchor'][n]) <= f32(hi['value']):
                        raise s3.S03Stop('W does not contain x_f')
    for ctrl in doc.values():
        for axis in ctrl['gains'].values():
            for side in ('L', 'H'):
                axis[side]['n_checks'] = len(axis[side]['checks'])
    data = json.dumps(doc, allow_nan=False, sort_keys=True, indent=2).encode()
    dest = folder / 'W.json'
    tmp = dest.with_suffix('.tmp')
    tmp.write_bytes(data)
    tmp.replace(dest)
    return hashlib.sha256(data).hexdigest()


def read_locked(root):
    raw = s4.s03_read(root, W_FILE)
    meta = s4.s03_text(root, 'meta.yaml') or ''
    try:
        digest = s4.meta_value(meta, W_SHA_KEY)
    except KeyError:
        digest = None
    if raw is None or hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError('W.json missing or SHA-256 differs from meta.yaml')
    return json.loads(raw)


def selected_nodes(ctrl, box):
    axes = box['gains']
    if set(axes) != set(s3.FACTORS[ctrl]):
        raise ValueError('W does not contain all seven gain axes')
    result = {}
    for n in s3.FACTORS[ctrl]:
        axis = axes[n]
        lo, hi = axis['L']['value'], axis['H']['value']
        ns = s3.w_nodes(ctrl, n, axis['default'])
        if lo not in ns or hi not in ns or not lo < hi:
            raise ValueError(f'W endpoints of {ctrl}/{n} must be distinct ordered grid nodes')
        result[n] = ns[ns.index(lo):ns.index(hi) + 1]
    return result


if __name__ == '__main__':
    request = json.load(sys.stdin)
    replay = evaluate(s3.fwsim.FirmwareSim(request['dll']), s3.o1.Path8(), request['ctrl'],
                      request['gains'], request['speeds'], request['mu'])
    Path(sys.argv[1]).write_text(json.dumps(replay, allow_nan=False), encoding='utf-8')
