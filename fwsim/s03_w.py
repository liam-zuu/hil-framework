"""S03 v8.8 §3.1a. Independent endpoint searches and their sealed evidence."""
import bisect
import contextlib
import csv
from dataclasses import dataclass
import hashlib
import io
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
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


def search(nodes, anchor, seed, evaluate_one, *, name=None, side=None, fixed=None,
           population=POPULATION, generations=GENERATIONS, anchor_result=None):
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


NOT_RUN = 'không chạy'
SEARCH_COST = POPULATION * GENERATIONS


class BudgetShortfall(s3.S03Stop):
    """The locked candidate budget cannot cover round zero in the worst case."""


def rounded_end(values, name, side, witness):
    e = s3.gain_table._f32(witness[name])
    f32_nodes = list(map(s3.gain_table._f32, values))
    index = bisect.bisect_right(f32_nodes, e) - 1 if side == 'L' else bisect.bisect_left(f32_nodes, e)
    if not 0 <= index < len(values):
        raise s3.S03Stop('endpoint outside the positive grid')
    return dict(value=values[index], source='phep_tim', witness=witness, checks=[], zero=None)


def prepare_start(item):
    job, candidate = item
    ctrl = job['ctrl']
    projected, changes = project_start(ctrl, candidate) if candidate is not None else (None, {})
    start = dict(x_p=projected, projection=changes, XF=NOT_RUN, x_f=None)
    if projected is None:
        return start, None
    audit = Audit(job, ctrl + '-start')
    result = audit(projected)
    if s3.gain_table.classify(ctrl, projected).trong_tam_giac:
        if feasible(result):
            audit.confirm((projected, result))
            start['x_f'] = projected
        return start, result
    return start, None


@dataclass
class SearchTask:
    kind: str
    job: dict
    anchor: dict | None
    name: str | None = None
    side: str | None = None
    node: int | None = None
    attempt: int = 1
    anchor_result: dict | None = None

    @property
    def identity(self):
        return search_id(self.kind, self.job['ctrl'], self.name, self.side, self.node, self.attempt)

    @property
    def tag(self):
        ctrl = self.job['ctrl']
        if self.kind == 'XF':
            return ctrl + '-start'
        return f'{ctrl}-{self.name}-{self.side}-{"E" if self.kind == "E" else "F"}'

    @property
    def staged(self):
        return Path(self.job['stage']) / (self.identity.replace('|', '_') + '.jsonl')


def do_task(task):
    """Run one granted search through witness replay and spool its evidence for ordered publication."""
    job = task.job
    started = time.time()
    try:
        with (Path(job['folder']) / (task.tag + '.log')).open('a', encoding='utf-8') as diag, \
                contextlib.redirect_stdout(diag), contextlib.redirect_stderr(diag):
            audit = Audit(job, task.tag)
            audit.journal = task.staged
            seed = search_seed(task.identity)
            header = dict(search=task.identity, seed=seed)
            if task.anchor_result is not None:
                header['reuse_first'] = 'x_p'
            with audit.journal.open('w', encoding='utf-8') as f:
                print(json.dumps(header), file=f)
            fixed = job['nodes'][task.name][task.node] if task.kind == 'F' else None
            if task.kind == 'F0':
                fixed = 0.
            hit = search(job['nodes'], task.anchor, seed, audit, name=task.name,
                         side=task.side if task.kind == 'E' else None, fixed=fixed,
                         population=job['population'], generations=job['generations'],
                         anchor_result=task.anchor_result)
            if hit is not None:
                audit.confirm(hit)
                return hit[0]
            if task.kind == 'E':
                raise s3.S03Stop('endpoint search lost its feasible initial candidate')
    finally:
        task.staged.with_suffix('.time').write_text(json.dumps([started, time.time()]), encoding='utf-8')


class SearchQueue:
    def __init__(self, n_w, ordered):
        self.remaining = n_w
        self.ordered = ordered
        self.issued = []

    def run_round(self, tasks, number):
        """Commit the affordable prefix before dispatch and join every result before returning."""
        granted = tasks[:self.remaining // SEARCH_COST]
        self.remaining -= SEARCH_COST * len(granted)
        self.issued.extend((number, task) for task in granted)
        return list(self.ordered(do_task, granted))

    def publish(self, folder, timings):
        from s03_sangloc import _stamp
        with (folder / 'queue.jsonl').open('w', encoding='utf-8') as queue_log:
            for number, task in self.issued:
                entry = dict(round=number, search=task.identity, seed=search_seed(task.identity))
                print(json.dumps(entry), file=queue_log)
                if task.staged.exists():
                    with task.staged.open('rb') as src, (folder / (task.tag + '.jsonl')).open('ab') as dst:
                        shutil.copyfileobj(src, dst)
                    task.staged.unlink()
                clock_file = task.staged.with_suffix('.time')
                if clock_file.exists():
                    started, ended = json.loads(clock_file.read_bytes())
                    timings.append(dict(**entry, moc_bat_dau=_stamp(started), moc_ket_thuc=_stamp(ended),
                                        giay_may=ended - started))


def adjacent_task(job, name, side, end):
    values = job['nodes'][name]
    index = values.index(end['value']) + (-1 if side == 'L' else 1)
    if not 0 <= index < len(values):
        end['source'] = 'can_bang'
        return None
    attempt = 1 + sum(check['node'] == values[index] for check in end['checks'])
    return SearchTask('F', job, end['witness'], name, side, index, attempt)


def run_neighbors(queue, pending, doc, number):
    while pending:
        hits = queue.run_round(pending, number)
        following = []
        for i, task in enumerate(pending):
            job, name, side = task.job, task.name, task.side
            end = doc[job['ctrl']]['gains'][name][side]
            if i >= len(hits):
                end['source'] = 'dung_T_W'
                continue
            node = job['nodes'][name][task.node]
            hit = hits[i]
            end['checks'].append(dict(node=node, result=hit is not None))
            if hit is not None:
                end.update(value=node, witness=hit)
                nxt = adjacent_task(job, name, side, end)
                if nxt is not None:
                    following.append(nxt)
        pending = following
        number += 1
    return number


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


def search_box(queue, jobs_by_ctrl, witnesses, defaults):
    starts, xf_tasks = {}, []
    probes = [(job, witnesses.get(ctrl)) for ctrl, job in jobs_by_ctrl.items()]
    for (job, _), (start, first) in zip(probes, queue.ordered(prepare_start, probes)):
        starts[job['ctrl']] = start
        if start['x_f'] is None:
            xf_tasks.append(SearchTask('XF', job, start['x_p'] if first is not None else None,
                                       anchor_result=first))
    n_e = 14 * len(jobs_by_ctrl)
    required = SEARCH_COST * (len(xf_tasks) + n_e)
    if queue.remaining < required:
        raise BudgetShortfall(f'N_W={queue.remaining} below required {required} candidates '
                              f'({len(xf_tasks)} XF + {n_e} E at {SEARCH_COST} each); report to THESIS and Liam')
    for task, hit in zip(xf_tasks, queue.run_round(xf_tasks, 0)):
        starts[task.job['ctrl']].update(XF='tìm thấy' if hit is not None else 'không tìm thấy', x_f=hit)

    doc, endpoints = {}, []
    for ctrl, job in jobs_by_ctrl.items():
        start = starts[ctrl]
        if start['x_f'] is None:
            box = table_box(job['nodes'], defaults[ctrl], ctrl)
        else:
            box = dict(nguon_W='phep_tim', gains={n: dict(default=defaults[ctrl][n]) for n in job['nodes']})
            endpoints.extend(SearchTask('E', job, start['x_f'], n, s) for n in job['nodes'] for s in ('L', 'H'))
        doc[ctrl] = {**box, **start}

    pending = []
    for task, hit in zip(endpoints, queue.run_round(endpoints, 0)):
        job, name, side = task.job, task.name, task.side
        end = rounded_end(job['nodes'][name], name, side, hit)
        doc[job['ctrl']]['gains'][name][side] = end
        nxt = adjacent_task(job, name, side, end)
        if nxt is not None:
            pending.append(nxt)
    number = run_neighbors(queue, pending, doc, 1)
    # TODO(S03 v8.8 §3.1a, part 3): reconcile the witness hull here, before expansion and F0.

    zeros = []
    for ctrl, job in jobs_by_ctrl.items():
        anchor = starts[ctrl]['x_f']
        if anchor is None:
            continue
        for n, ns in job['nodes'].items():
            axis = doc[ctrl]['gains'][n]
            lo, hi = axis['L'], axis['H']
            old_lo = lo['value']
            expand_equal(axis, ns)
            f32 = s3.gain_table._f32
            if not f32(lo['value']) <= f32(anchor[n]) <= f32(hi['value']):
                raise s3.S03Stop('W does not contain x_f')
            if lo['value'] == ns[0] and s3.gain_table.lower(ctrl, n) == 0:
                lo['zero'] = NOT_RUN
                zeros.append(SearchTask('F0', job, lo['witness'] if old_lo == lo['value'] else anchor,
                                        n, 'L', 0))
    for task, hit in zip(zeros, queue.run_round(zeros, number)):
        doc[task.job['ctrl']]['gains'][task.name]['L']['zero'] = hit is not None
    return doc


def build(folder, grids, defaults, witnesses, n_w, dll, speeds, mu, n_jobs, *,
          population=POPULATION, generations=GENERATIONS, timings=None):
    if type(n_w) is not int or n_w < 0:
        raise ValueError('N_W must be a nonnegative integer candidate count')
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    jobs_by_ctrl = {}
    with tempfile.TemporaryDirectory(dir=folder) as stage:
        for ctrl in s3.CONTROLLERS:
            if ctrl not in grids:
                continue
            nodes = {n: grids[ctrl][n] for n in s3.FACTORS[ctrl]}
            candidate = witnesses.get(ctrl)
            if candidate is not None and set(candidate) != set(nodes):
                raise ValueError('invalid W search configuration')
            jobs_by_ctrl[ctrl] = dict(ctrl=ctrl, nodes=nodes, dll=os.path.abspath(dll), folder=str(folder.resolve()),
                                      stage=stage, speeds=list(speeds), mu=mu,
                                      population=population, generations=generations)
        queue = None
        try:
            with jobs.pool(n_jobs, jobs.redirect_worker, (str(folder),)) as ordered:
                queue = SearchQueue(n_w, ordered)
                doc = search_box(queue, jobs_by_ctrl, witnesses, defaults)
        finally:
            if queue is not None:
                queue.publish(folder, timings if timings is not None else [])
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
