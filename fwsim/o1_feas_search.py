"""
o1_feas_search.py: feasibility search of S05 C12 / O1 v11.12 section 3.9 item 5 on fwsim.

Question (O1 3.9 (5); gate dossier v3.2 section 4, CLAUDE_THESIS
00_OVERVIEW/2026-11-12_De_xuat_cong_dung_tune_bam_huong_van_toc_v3.md): for each controller, is there ONE
set of the 7 gains that passes G1-G5 at EVERY speed level of a level set at once, on fwsim?
Design: CLAUDE_THESIS 03_CODE/docs/2026-11-14_Thiet_ke_tim_kha_thi_C12_v1.md (Liam 14/11/2026, CODE_FEAS
local_bda8d6df, "Duyệt, code luôn (Recommended)"; Q1 "Trạng thái + số đo", Q2 "Sau Codex 2 vòng").
Codex Sol round 1 (C12-1..13, 03_CODE/docs/review/2026-11-14_Tham_dinh_C12_vong1.md), Liam 14/11 "Sửa cả 13 +
vòng 2 (Recommended)".

Configuration (as S03 3.3): campaign firmware DLL (--expect-fw: the commit the DLL must be built from, clean),
plant 'traction' (method A), mu 0.436 (middle), IMU 20 Hz with the measured-noise replay, seed 1
(s03_doe.IMU, s03_doe.SEED); figure 8 with o1_feasibility.Schedule (a_r = o1_feasibility.A_R = 0.5 m/s^2
unless --a-r); gains set as s03_doe.sim_kwargs; scored with o1_gate_eval.evaluate_fig8 + o1_gate.gate
(u_t = 0, DECIDE_ALL). K1, K2 are not run. Every module of the S04 SIM_SOURCES lock and the plant blobs are
imported, never changed. --a-r sets the module attribute o1_feasibility.A_R at run time, in the parent and
in every child (the file is not touched; recorded in meta.yaml).

Search (design 4):
  domain   per gain the C12 witness box [a, b] of box_of / c12_bounds (O1 v11.43 3.9: the S03 v8.7 box, cut
           to the campaign gain table with campaign=True), not the S03 v8.8 sweep grid; log
           coding when b/a >= 4 (s03_doe.scale_of), else linear; GA variable ln g or g on [xl, xu].
  GA       pymoo GA (single objective), pop 24, 20 generations, seed 20261113, default operators; first
           population: the firmware default + 23 points drawn uniform in the coded box with
           numpy default_rng(20261113) (the same draw for every controller and level set). When the
           duplicate elimination leaves no new offspring, pymoo ends the search (C12-8): the number of
           generations and candidates run and the reason are written to sealed/notes.json only.
  V        sum over levels of c + sum_{G2..G5} h; c = 0 only when G1 'dat', status 'ok', run_bad 0 and
           n_undef 0 for G2-G5, else 1; h = max(0, q / threshold - 1), 1 when q is not finite;
           a run_error level counts c = 1 and h = 1 each (the GA goes on).
  witness  the first evaluated candidate with V = 0 (generation, index order).
  no early stop: all 6 searches (2 controllers x 3 nested level sets) run their whole budget.
After all searches, a FIXED schedule (C12-3) for the 6 positions (controller x set): every position is run
again in a NEW process on its levels at the middle mu, then at the low and high mu; a position without a
witness runs the default gains, and those runs are dropped. For a witness, the log digests must be equal
bit for bit and G1-G5 must pass when scored independently of V, level by level (key (v, mu), C12-7);
otherwise no witness is written and the script stops (meta.yaml status: stopped).
Nested sets T3 = {0.2, 0.5, 0.8} -> T2 = {0.2, 0.5} -> T1 = {0.2}: a witness of a larger set is a witness of
its subsets (checked on the stored per-level results by level key); a set is 'tim_thay' when its own search
or a larger set's search has a witness. Feasibility level set = the first of T3, T2, T1 where both
controllers have 'tim_thay'; none -> 'rong' (O1 3.9 (3b)). The script never gives
'bat_kha_thi_co_chung_minh'.

Information fence (O1 3.9 (5), dossier 4 (6)):
  sealed/   witnesses, search history, determinism check, subset check, low / high mu check, the default-gain
            rows and logs until the end, notes, child logs, a random nonce (C12-1), manifest.json.
  public    meta.yaml: SHA-256 of sealed/witness.csv and of sealed/manifest.json only (both hold the nonce,
            so a guessed table cannot be checked against them, C12-1); status complete / stopped (C12-4);
            box.csv; at the very end labels.csv, default_gains.csv (fixed columns: states of G1-G5 and q of
            G2-G5, Liam Q1; C12-10), logs_default/; console.txt.
  console   one start line, 'job k/6 started', and at the very end the labels, the level set and the
            default-gain table. A failing child prints one fixed sentence (C12-6).

Sub-commands:
  python fwsim/o1_feas_search.py search  --out 05_DATA/results/O1_FEAS/<date>_runNN --expect-fw 16702ff [--dll D] [--jobs 6]
  python fwsim/o1_feas_search.py recheck --from <search run> --out <new> --levels 0.2,0.8 --a-r A --expect-fw C [--dll D]
  python fwsim/o1_feas_search.py inbox   --from <search run> --out <new> --s03 <S03 main run> --s03-unsealed
  recheck (after C8): --levels is any non-empty subset of {0.2, 0.5, 0.8} (the C8 set is an intersection,
  O1 3.9 (2), C12-2); every set T among T1..T3 whose levels hold it is run (witness, or default gains when
  none: fixed schedule); a controller is 'con_dat' when a witness of such a T passes at every C8 level.
  recheck and inbox accept only a search run with status complete, tool_check false and an intact sealed/
  (manifest and its public SHA-256, C12-4).
  --tool-check (search): mu 0.5, pop 4, 2 generations, folder marked tool_check: true; labels and the
  default table are NOT printed, only the mean time of one run. Never main numbers.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import math
import os
import secrets
import shutil
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, '..', 'tools'), os.path.join(HERE, '..', 'rpi5')):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import fwsim                                            # noqa: E402
import o1_feasibility as o1                             # noqa: E402
import o1_gate as G                                     # noqa: E402
import o1_gate_eval as E                                # noqa: E402
import s03_doe as s3                                    # noqa: E402
import s04_ga as s4                                     # noqa: E402
import tune_ga                                          # noqa: E402

SCRIPT_VERSION = 'o1_feas_search_v2'
CONTROLLERS = ('PID', 'ADRC')
LEVELS = (0.2, 0.5, 0.8)
LEVEL_SETS = ((0.2, 0.5, 0.8), (0.2, 0.5), (0.2,))     # nested, largest first (O1 3.9 (5))
SET_NAMES = ('T3', 'T2', 'T1')
GA_SEED = 20261113
POP, N_GEN = 24, 20
TOOL_POP, TOOL_GEN = 4, 2
MU_MID, MU_LO, MU_HI = 0.436, 0.413, 0.473              # MU_FLOOR/2026-11-09_run02 min, mean, max
MU_TOOL = 0.5                                           # fwsim assumption (S03 --trial)
FOUND, NOT_FOUND = 'tim_thay', 'chua_tim_thay'
EMPTY_SET = 'rong'
DEFAULT_COLS = (['controller', 'v', 'mu', 'g1_state'] + [f'{k}_{f}' for k in G.MEASURED for f in ('state', 'q')]
                + ['status'])                           # public default-gain table (Liam Q1; C12-10)
CHILD_FAILED = 'a child process failed; the details are under sealed/ (not printed: O1 3.9 (5))'


class FeasStop(Exception):
    """A stop of the design (determinism check, configuration): print the reason only."""


class LevelCheckError(FeasStop, ValueError):
    """Level rows that do not hold exactly the expected levels (C12-7): the run stops and is closed as
    'stopped' like any FeasStop (C12R2-2); still a ValueError for the helpers' callers."""


# ── domain ────────────────────────────────────────────────────────────────────────────

def c12_bounds(name, default, lo, hi):
    """O1 v11.43 §3.9 keeps the S03 v8.7 C12 witness search box."""
    a = default / 10 if lo == 0 else min(default / 10, lo)
    b = max(10 * default, hi)
    return a, min(b, 48.0) if name.startswith('omega_o') else b


def box_of(ctrl, default, campaign=False):
    """[{name, default, a, b, scale, xl, xu}] for the 7 gains (design 4.1). default: {name: value}."""
    lo_b, hi_b = tune_ga.BOUNDS[ctrl]
    out = []
    for name, lo, hi in zip(s3.FACTORS[ctrl], lo_b, hi_b):
        d = float(default[name])
        if not (d > 0.0 and math.isfinite(d)):
            raise FeasStop(f'{ctrl} {name}: default {d!r} is not > 0, the box needs a > 0 (dossier 4 (2))')
        a, b = c12_bounds(name, d, lo, hi)
        if campaign:  # O1 v11.43: repeat C12 on the original box intersected with the campaign table.
            a = max(a, s3.gain_table.lower(ctrl, name))
            b = min(b, s3.gain_table.upper(ctrl, name))
        if not (0.0 < a <= d <= b):
            raise FeasStop(f'{ctrl} {name}: default {d} outside its box [{a}, {b}]')
        scale = s3.scale_of(a, b)[0]
        xl, xu = (math.log(a), math.log(b)) if scale == 'log' else (a, b)
        out.append(dict(controller=ctrl, name=name, default=d, a=a, b=b, scale=scale, xl=xl, xu=xu))
    return out


def encode(box, g):
    return np.array([math.log(g[d['name']]) if d['scale'] == 'log' else float(g[d['name']]) for d in box])


def decode(box, x):
    """GA vector -> gains {name: value}, clipped to [a, b]; the coded default decodes to the default exactly."""
    g = {}
    for d, xi in zip(box, x):
        xi = float(xi)
        e = math.log(d['default']) if d['scale'] == 'log' else d['default']
        if xi == e:
            g[d['name']] = d['default']
            continue
        v = math.exp(xi) if d['scale'] == 'log' else xi
        g[d['name']] = min(max(v, d['a']), d['b'])
    return g


def first_population(box, seed=GA_SEED, pop=POP):
    """Row 0 the default, then pop - 1 rows uniform in the coded box (same draw for every box)."""
    u = np.random.default_rng(seed).random((pop - 1, len(box)))
    xl = np.array([d['xl'] for d in box])
    xu = np.array([d['xu'] for d in box])
    return np.vstack([encode(box, {d['name']: d['default'] for d in box}), xl + u * (xu - xl)])


def default_gains(box):
    return {d['name']: d['default'] for d in box}


# ── one level, one candidate ─────────────────────────────────────────────────────────

def _finite(x):
    try:
        return x is not None and not isinstance(x, bool) and math.isfinite(float(x))
    except (TypeError, ValueError):
        return False


def log_sha(log):
    """One SHA-256 over s03_doe.log_digest (equal <=> every log array equal bit for bit)."""
    return hashlib.sha256(json.dumps(s3.log_digest(log), sort_keys=True).encode()).hexdigest()


def level_penalty(r):
    """(c, {cond: h}, V_level) of one level result (design 4.3)."""
    if r.get('status') == 'run_error':
        return 1, {k: 1.0 for k in G.MEASURED}, 1.0 + len(G.MEASURED)
    ok = (r.get('g1_state') == 'dat' and r.get('status') == 'ok' and r.get('run_bad') == 0
          and all(r.get(f'{k}_n_undef') == 0 for k in G.MEASURED))
    c = 0 if ok else 1
    h = {}
    for k in G.MEASURED:
        q = r.get(f'{k}_q')
        h[k] = max(0.0, float(q) / G.THRESHOLDS[k] - 1.0) if _finite(q) else 1.0
    return c, h, float(c) + float(sum(h.values()))


def level_from_gate(v, mu, gt, status, run_bad):
    """Level result row from an o1_gate.gate() dict."""
    r = dict(v=v, mu=mu, status=status, run_bad=run_bad, error='', g1_state=gt['g1']['state'], g1_q=gt['g1']['q'])
    for k in G.MEASURED:
        r.update({f'{k}_state': gt[k]['state'], f'{k}_q': gt[k]['q'], f'{k}_n_undef': gt[k]['n_undef']})
    r['outcome_decide'] = gt['outcome_decide']
    return finish_level(r)


def error_level(v, mu, err):
    return finish_level(dict(v=v, mu=mu, status='run_error', run_bad=None, error=err, g1_state='', g1_q='',
                             outcome_decide='',
                             **{f'{k}_{f}': '' for k in G.MEASURED for f in ('state', 'q', 'n_undef')}))


def finish_level(r):
    c, h, vl = level_penalty(r)
    r.update(c=c, V_level=vl, **{f'{k}_h': h[k] for k in G.MEASURED})
    r.setdefault('log_sha', '')
    return r


def gate_pass(r):
    """Independent of V (SC-13): the gate outcome over the deciding conditions, status, run validity."""
    return r.get('outcome_decide') == 'dat' and r.get('status') == 'ok' and r.get('run_bad') == 0


def by_level(rows, levels, mu=None):
    """{v: row} of rows that must hold exactly the levels (unique keys, C12-7); mu: also check each row's mu."""
    keys = [(float(r['v']), float(r['mu'])) for r in rows]
    if len(set(keys)) != len(keys):
        raise LevelCheckError(f'duplicate level rows {keys}')
    vs = sorted(k[0] for k in keys)
    if vs != sorted(float(v) for v in levels):
        raise LevelCheckError(f'level rows {vs} are not the levels {sorted(levels)}')
    if mu is not None and any(k[1] != float(mu) for k in keys):
        raise LevelCheckError(f'level rows {keys} not all at mu {mu}')
    return {float(r['v']): r for r in rows}


def restrict_V(levels_rows, subset):
    """V of a candidate on the levels of a subset, from its stored per-level results (by level key, C12-7)."""
    rows = [r for r in levels_rows if float(r['v']) in {float(v) for v in subset}]
    by_level(rows, subset)
    return float(sum(float(r['V_level']) for r in rows))


class Runner:
    """Runs one level on fwsim (one DLL per process: the firmware keeps static state)."""

    def __init__(self, dll):
        self.fw = fwsim.FirmwareSim(dll)
        self.path = o1.Path8()
        self._cmd = {}
        self.campaign = False

    def defaults(self, ctrl):
        try:
            return s3.defaults(self.fw, ctrl)
        except s3.S03Stop as e:
            raise FeasStop(str(e)) from None

    def cmd_max(self, sch):
        key = (sch.v, sch.w0)
        if key not in self._cmd:
            self._cmd[key] = G.fig8_cmd_max(sch)
        return self._cmd[key]

    def level(self, ctrl, g, v, mu, keep_log=False):
        """(level result, log or None). A DLL / numeric failure is a run_error level."""
        if self.campaign:
            verdict = s3.gain_table.classify(ctrl, g)
            if not (verdict.trong_bang and verdict.trong_tam_giac):
                return error_level(v, mu, 'ngoai_bang'), None
        try:
            kw = s3.sim_kwargs(self.fw, ctrl, g)
        except s3.S03Stop as e:
            raise FeasStop(str(e)) from None
        try:
            sch = o1.Schedule(v)
            p = fwsim.plant_params(argparse.Namespace(ground='traction', mu=mu))
            log = fwsim.simulate(self.fw, sch.setpoint, sch.Tcmd + o1.T_LATE, p, seed=s3.SEED, mode=ctrl,
                                 imu=dict(s3.IMU), **kw)
            for k in ('pose', 'v_true', 'duty', 'pwm'):
                if not np.all(np.isfinite(log[k])):
                    raise FloatingPointError(f'non-finite {k} in the log')
            out, _, frames = E.evaluate_fig8(log, self.path, sch, lsum=p.lx + p.ly)
            val = fwsim.run_validity(log)
            vmax, wzmax = self.cmd_max(sch)
            gt = G.gate(frames, out['completed'], v_cmd_max=vmax, wz_cmd_max=wzmax, u_t=0.0,
                        decide=G.DECIDE_ALL, status=out['status'])
        except FeasStop:
            raise
        except Exception as exc:                 # noqa: BLE001 (unstable gains end as a run_error level)
            return error_level(v, mu, type(exc).__name__ + ': ' + str(exc)[:300]), None
        rb = val.get('run_bad')
        r = level_from_gate(v, mu, gt, out['status'], int(rb) if _finite(rb) else None)
        r['log_sha'] = log_sha(log)
        return r, (log if keep_log else None)

    def candidate(self, ctrl, g, levels, mu):
        """Level results in level order and V (design 4.3)."""
        rows = [self.level(ctrl, g, v, mu)[0] for v in levels]
        return rows, float(sum(r['V_level'] for r in rows))


# ── one GA search (runs in its own process) ──────────────────────────────────────────

def make_ga(pop, seed_pop):
    from pymoo.algorithms.soo.nonconvex.ga import GA
    return GA(pop_size=pop, sampling=seed_pop)


def ga_search(runner, ctrl, levels, mu, box, pop=POP, n_gen=N_GEN, seed=GA_SEED, algorithm=None):
    """The whole budget, no early stop. Returns (history [rows], witness dict or None, notes dict).
    notes: n_evaluated, generations run, new candidates per generation, end reason (C12-8)."""
    from pymoo.core.problem import Problem

    xl = np.array([d['xl'] for d in box])
    xu = np.array([d['xu'] for d in box])
    state = dict(gen=0, n=0)
    history, witness, per_gen = [], [None], []

    class Gains(Problem):
        def __init__(self):
            super().__init__(n_var=len(box), n_obj=1, xl=xl, xu=xu)

        def _evaluate(self, X, out, *args, **kwargs):
            F = []
            for k, x in enumerate(X):
                g = decode(box, x)
                rows, V = runner.candidate(ctrl, g, levels, mu)
                eid = state['n']
                state['n'] += 1
                for r in rows:
                    history.append(dict(controller=ctrl, eval_id=eid, gen=state['gen'], idx=k, V=V,
                                        **{f'gain_{n}': g[n] for n in g}, **r))
                if V == 0.0 and witness[0] is None:
                    witness[0] = dict(eval_id=eid, gen=state['gen'], idx=k, gains=g, levels=rows)
                F.append([V])
            out['F'] = np.array(F)

    problem = Gains()
    alg = (algorithm or make_ga)(pop, first_population(box, seed, pop))
    alg.setup(problem, termination=('n_gen', n_gen), seed=seed, verbose=False)
    end = 'budget'
    while alg.has_next():
        infills = alg.ask()
        if infills is None or len(infills) == 0:          # pymoo: no new offspring after duplicate elimination
            end = 'no_new_offspring'
            break
        state['gen'] += 1
        before = state['n']
        alg.evaluator.eval(problem, infills)
        alg.tell(infills=infills)
        per_gen.append(state['n'] - before)
    notes = dict(n_evaluated=state['n'], generations=state['gen'], per_generation=per_gen, end=end,
                 budget=pop * n_gen)
    return history, witness[0], notes


# ── child processes ──────────────────────────────────────────────────────────────────

def clean_json(x):
    """Non-finite floats -> None, NumPy scalars -> Python (strict JSON, C12-12)."""
    if isinstance(x, dict):
        return {k: clean_json(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean_json(v) for v in x]
    if isinstance(x, (np.bool_,)):
        return bool(x)
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        return float(x) if math.isfinite(float(x)) else None
    return x


def dump_json(obj, path, **kw):
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(clean_json(obj), f, allow_nan=False, **kw)


def job_main(job_path):
    """--job: one search or one list of level runs in this process; result JSON next to the job file."""
    with open(job_path, encoding='utf-8') as f:
        job = json.load(f)
    if job.get('a_r') is not None:
        o1.A_R = float(job['a_r'])
    t0 = time.time()
    runner = Runner(job['dll'])
    runner.campaign = job.get('campaign', False)
    kind = job['kind']
    if kind == 'search':
        hist, wit, notes = ga_search(runner, job['controller'], tuple(job['levels']), job['mu'], job['box'],
                                     job['pop'], job['n_gen'], job['seed'])
        res = dict(history=hist, witness=wit, notes=notes)
    elif kind == 'levels':                 # given gains at given levels, mu (post-search schedule, recheck)
        res = dict(levels=[])
        for g, v, mu in job['runs']:
            r, log = runner.level(job['controller'], g, v, mu, keep_log=bool(job.get('log_dir')))
            if log is not None:
                s3.save_log(job['log_dir'], f"{job['controller']}_{job['tag']}_v{v}_mu{mu}", log)
            res['levels'].append(r)
    else:
        raise ValueError(kind)
    res['elapsed_s'] = time.time() - t0
    dump_json(res, job_path + '.out.json')


def run_jobs(jobs, work, n_parallel, say=None):
    """Run job dicts as child processes (at most n_parallel at once). stdout / stderr of each child go to
    a file under work (sealed/). Returns the result dicts in job order. A failing child: FeasStop with one
    fixed sentence (C12-6)."""
    os.makedirs(work, exist_ok=True)
    paths = []
    for i, job in enumerate(jobs):
        p = os.path.join(work, f"job_{job['name']}.json")
        dump_json(job, p)
        paths.append(p)
    pending, running, k = list(range(len(jobs))), {}, 0
    while pending or running:
        while pending and len(running) < max(1, n_parallel):
            i = pending.pop(0)
            k += 1
            if say:
                say(f'job {k}/{len(jobs)} started')
            logf = open(paths[i] + '.log', 'w', encoding='utf-8')
            running[i] = (subprocess.Popen([sys.executable, os.path.abspath(__file__), '--job', paths[i]],
                                           stdout=logf, stderr=subprocess.STDOUT), logf)
        time.sleep(0.2)
        for i in list(running):
            proc, logf = running[i]
            if proc.poll() is not None:
                logf.close()
                del running[i]
                if proc.returncode != 0:
                    for j in list(running):
                        running[j][0].kill()
                        running[j][0].wait()
                        running[j][1].close()
                    raise FeasStop(CHILD_FAILED)
    out = []
    for p in paths:
        with open(p + '.out.json', encoding='utf-8') as f:
            out.append(json.load(f))
    return out


# ── labels ───────────────────────────────────────────────────────────────────────────

def labels(witnesses):
    """witnesses: {(ctrl, set_name): witness dict or None} (after the determinism check).
    Returns (label rows, inherit rows, level set name or EMPTY_SET)."""
    rows, inh = [], []
    for ctrl in CONTROLLERS:
        for j, (sn, lv) in enumerate(zip(SET_NAMES, LEVEL_SETS)):
            own = witnesses.get((ctrl, sn)) is not None
            via = None
            if not own:
                for bigger in SET_NAMES[:j]:
                    w = witnesses.get((ctrl, bigger))
                    if w is not None:
                        sub = [r for r in w['levels'] if float(r['v']) in set(lv)]
                        vs = restrict_V(w['levels'], lv)
                        ok = vs == 0.0 and all(gate_pass(r) for r in by_level(sub, lv).values())
                        inh.append(dict(controller=ctrl, set=sn, from_set=bigger, V_subset=vs, gate_pass=ok))
                        if ok and via is None:
                            via = bigger
            rows.append(dict(controller=ctrl, set=sn, levels=' '.join(str(v) for v in lv),
                             own_search=FOUND if own else NOT_FOUND,
                             label=FOUND if (own or via) else NOT_FOUND))
    chosen = EMPTY_SET
    for sn in SET_NAMES:
        if all(r['label'] == FOUND for r in rows if r['set'] == sn):
            chosen = sn
            break
    return rows, inh, chosen


# ── outputs ──────────────────────────────────────────────────────────────────────────

class Console:
    """Every console line also goes to console.txt (public): the only things printed (design 5)."""

    def __init__(self, out):
        self.f = open(os.path.join(out, 'console.txt'), 'a', encoding='utf-8')

    def __call__(self, text):
        print(text, flush=True)
        self.f.write(text + '\n')
        self.f.flush()


def write_csv(path, rows, cols=None):
    s3.write_csv(path, clean_json(rows), cols)


def sealed_manifest(sealed, extra=None):
    """manifest.json (per-file SHA-256, sealed) and the public commitment: SHA-256 of witness.csv (if any)
    and of manifest.json; both files hold the nonce (C12-1). extra: top-level keys merged into the
    manifest (C3-43: the S03 levels commitment of inbox)."""
    files = {}
    for root, _, names in os.walk(sealed):
        for n in sorted(names):
            p = os.path.join(root, n)
            rel = os.path.relpath(p, sealed).replace(os.sep, '/')
            if rel != 'manifest.json':
                files[rel] = s3.sha256_file(p)
    with open(os.path.join(sealed, 'nonce.txt'), encoding='utf-8') as f:
        nonce = f.read().strip()
    dump_json(dict(nonce=nonce, files=files, **(extra or {})),
              os.path.join(sealed, 'manifest.json'), indent=1, sort_keys=True)
    pub = {'manifest.json': s3.sha256_file(os.path.join(sealed, 'manifest.json'))}
    if 'witness.csv' in files:
        pub['witness.csv'] = files['witness.csv']
    return pub


def new_out(out):
    if os.path.isdir(out) and os.listdir(out):
        sys.exit(f'{out} already holds data: use a new folder.')
    os.makedirs(os.path.join(out, 'sealed'), exist_ok=True)
    with open(os.path.join(out, 'sealed', 'nonce.txt'), 'w', encoding='utf-8') as f:
        f.write(secrets.token_hex(32) + '\n')


def source_state(dll, expect_fw):
    """DLL build of the campaign firmware: clean and built from --expect-fw (C12-5)."""
    with open(os.path.join(os.path.dirname(os.path.abspath(dll)), 'fwsim_build.json'), encoding='utf-8') as f:
        build = json.load(f)
    esp = build.get('esp32') or {}
    commit = str(esp.get('commit') or '')
    if esp.get('dirty', True) is not False:
        raise FeasStop('fwsim.dll built from a dirty firmware tree: not usable here')
    exp = str(expect_fw or '')
    if len(exp) < 7 or not commit or not (commit.startswith(exp) or exp.startswith(commit)):
        raise FeasStop(f'fwsim.dll built from firmware {commit or "?"}, not the expected {exp or "?"} (--expect-fw)')
    dll_sha = s3.sha256_file(dll)
    if not build.get('dll_sha256') or build['dll_sha256'] != dll_sha:     # the DLL is the one built (C12R2-3)
        raise FeasStop('fwsim.dll is not the DLL recorded in fwsim_build.json (dll_sha256)')
    return dict(hil_framework=s3.git_state(os.path.join(HERE, '..')), dll_sha256=dll_sha,
                build=build, script=s3.file_git_state(os.path.abspath(__file__)))


def write_meta(out, kind, status, a, src, extra, public_sha):
    lines = [f'spec: "S05 C12, O1 v11.12 section 3.9 item 5; gate dossier v3.2 section 4; design '
             f'03_CODE/docs/2026-11-14_Thiet_ke_tim_kha_thi_C12_v1.md"',
             f'kind: {kind}', f'status: {status}', f'script_version: {SCRIPT_VERSION}',
             f'date: {time.strftime("%Y-%m-%d")}',
             'setup: sim                     # fwsim: ESP32 firmware C code (DLL) + rpi5/plant_step.py, NOT hardware',
             'operator: Claude (phien CODE_FEAS)',
             f'tool_check: {"true" if getattr(a, "tool_check", False) else "false"}']
    if src:
        lines += [f'expect_fw: {json.dumps(getattr(a, "expect_fw", None))}',
                  f'firmware: {json.dumps(src["build"])}', f'dll_sha256: {src["dll_sha256"]}',
                  f'hil_framework: {json.dumps(src["hil_framework"])}', f'script: {json.dumps(src["script"])}',
                  f'plant: {fwsim.plant_meta(fwsim.plant_params(argparse.Namespace(ground="traction", mu=MU_MID)))}',
                  f'imu: {json.dumps(s3.IMU)}', f'seed_plant_imu: {s3.SEED}', f'a_r: {o1.A_R}',
                  f'o1_constants: {json.dumps(dict(D=o1.D, delta=o1.DELTA, v_d=o1.V_D, t_d=o1.T_D, t_late=o1.T_LATE))}',
                  f'gate: {json.dumps(dict(version=G.GATE_VERSION, thresholds=G.THRESHOLDS, u_t=0.0, decide=list(G.DECIDE_ALL), eval=E.EVAL_VERSION))}',
                  f'libraries: {json.dumps(fwsim.lib_versions())}']
    for k, v in extra.items():
        lines.append(f'{k}: {json.dumps(clean_json(v))}')
    lines.append(f'sealed_sha256: {json.dumps(public_sha, sort_keys=True)}   '
                 f'# O1 3.9 (5): witness.csv and manifest.json (both hold a sealed nonce, C12-1); nobody opens sealed/ before A ends')
    with open(os.path.join(out, 'meta.yaml'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')


INTERPRETATIONS = [
    'c = 0 needs n_undef = 0 for G2-G5 ("moi q huu han" read as every frame finite, as gate() needs for dat)',
    'a run_error level counts c = 1 and h = 1 each; the GA goes on (unstable gains are a search result)',
    'the same seed 20261113 and the same 23 coded points for every controller and level set',
    'witness = first V = 0 in evaluation order (generation, index); the 6 searches run in parallel processes',
    'pymoo ending a search when no new offspring is left (duplicate elimination) is recorded, sealed (C12-8)',
    'recheck: a controller keeps its label when a witness of a set holding the C8 levels passes at every C8 level',
]


def _close_sealed(sealed, history, wit, notes, t0, wit_written=True):
    write_csv(os.path.join(sealed, 'history.csv'), history or [dict(controller='')])
    with open(os.path.join(sealed, 'nonce.txt'), encoding='utf-8') as f:
        nonce = f.read().strip()
    wrows = []
    for c in CONTROLLERS:
        for sn in SET_NAMES:
            w = wit.get((c, sn)) if wit_written else None
            wrows.append(dict(controller=c, set=sn, found=w is not None,
                              eval_id=w['eval_id'] if w else '', gen=w['gen'] if w else '',
                              **{f'gain_{n}': (w['gains'][n] if w else '') for n in s3.FACTORS[c]}, nonce=nonce))
    cols = (['controller', 'set', 'found', 'eval_id', 'gen']
            + sorted({k for r in wrows for k in r if k.startswith('gain_')}) + ['nonce'])
    write_csv(os.path.join(sealed, 'witness.csv'), wrows, cols)
    dump_json({f'{c}|{sn}': (wit.get((c, sn)) if wit_written else None) for c in CONTROLLERS for sn in SET_NAMES},
              os.path.join(sealed, 'witness.json'))
    notes['elapsed_s'] = time.time() - t0
    dump_json(notes, os.path.join(sealed, 'notes.json'), indent=1)
    _drop_job_results(sealed)
    return sealed_manifest(sealed)


def _drop_job_results(sealed):
    jd = os.path.join(sealed, 'jobs')
    for n in (os.listdir(jd) if os.path.isdir(jd) else []):
        if n.endswith('.out.json'):                      # job results are in history / witness / csv now
            os.remove(os.path.join(jd, n))


def post_schedule(wit, defaults, set_levels):
    """Fixed post-search schedule (C12-3): one entry per position (ctrl, set) in fixed order, with the witness
    gains or, without a witness, the default gains {ctrl: {name: value}} (substitute, results dropped)."""
    out, set_levels = [], list(set_levels)               # iterated once per controller
    for c in CONTROLLERS:
        for sn, lv in set_levels:
            w = wit.get((c, sn))
            out.append(dict(key=(c, sn), levels=tuple(lv), real=w is not None,
                            gains=w['gains'] if w else dict(defaults[c])))
    return out


def close_stopped(out, kind, a, src, sealed, notes, t0, reason):
    """Close a stopped run (C12R2-1, -2): job results kept (no history written yet), notes with the reason,
    the manifest over everything in sealed/, meta.yaml status: stopped."""
    notes = dict(notes, stop=reason, elapsed_s=time.time() - t0)
    dump_json(notes, os.path.join(sealed, 'notes.json'), indent=1)
    write_meta(out, kind, 'stopped', a, src, {}, sealed_manifest(sealed))


def cmd_search(a):
    new_out(a.out)
    say = Console(a.out)
    sealed = os.path.join(a.out, 'sealed')
    tool = a.tool_check
    if a.a_r is not None:
        o1.A_R = float(a.a_r)
    t0 = time.time()
    notes = dict(jobs={})
    src = None
    try:
        src = source_state(a.dll, a.expect_fw)
        mu = MU_TOOL if tool else MU_MID
        pop, n_gen = (TOOL_POP, TOOL_GEN) if tool else (POP, N_GEN)
        say(f'o1_feas_search search: {"TOOL-CHECK, " if tool else ""}mu {mu}, a_r {o1.A_R}, '
            f'firmware {src["build"].get("esp32", {}).get("commit")}, out {a.out}')
        runner = Runner(a.dll)
        runner.campaign = a.a_r is not None
        boxes = {c: box_of(c, runner.defaults(c), runner.campaign) for c in CONTROLLERS}
        write_csv(os.path.join(a.out, 'box.csv'), [d for c in CONTROLLERS for d in boxes[c]])
        # default gains at the middle mu, every level: sealed until the end (C12-10)
        dflt, t_runs = [], []
        for c in CONTROLLERS:
            for v in LEVELS:
                t1 = time.time()
                r, log = runner.level(c, default_gains(boxes[c]), v, mu, keep_log=True)
                t_runs.append(time.time() - t1)
                if log is not None:
                    s3.save_log(os.path.join(sealed, 'logs_default'), f'{c}_v{v}', log)
                dflt.append(dict(controller=c, **r))
        write_csv(os.path.join(sealed, 'default_runs.csv'), dflt)
        jobs = [dict(name=f'search_{c}_{sn}', kind='search', dll=os.path.abspath(a.dll), controller=c,
                     levels=list(lv), mu=mu, box=boxes[c], pop=pop, n_gen=n_gen, seed=GA_SEED, a_r=o1.A_R, campaign=runner.campaign)
                for c in CONTROLLERS for sn, lv in zip(SET_NAMES, LEVEL_SETS)]
        res = run_jobs(jobs, os.path.join(sealed, 'jobs'), a.jobs, say)
        wit, history = {}, []
        for job, r in zip(jobs, res):
            key = (job['controller'], SET_NAMES[LEVEL_SETS.index(tuple(job['levels']))])
            history += [dict(set=key[1], **h) for h in r['history']]
            notes['jobs'][job['name']] = dict(elapsed_s=r['elapsed_s'], **r['notes'])
            wit[key] = r['witness']
        # fixed post-search schedule (C12-3): every position, middle mu (determinism), then low and high mu
        sched = post_schedule(wit, {c: default_gains(boxes[c]) for c in CONTROLLERS}, zip(SET_NAMES, LEVEL_SETS))
        mus = () if tool else (MU_LO, MU_HI)                   # tool-check: the fwsim assumption only
        pjobs = [dict(name=f'post_{e["key"][0]}_{e["key"][1]}', kind='levels', dll=os.path.abspath(a.dll),
                      controller=e['key'][0], tag=e['key'][1],
                      runs=[(e['gains'], v, m) for m in (mu,) + mus for v in e['levels']],
                      log_dir=os.path.join(sealed, 'logs'), a_r=o1.A_R, campaign=runner.campaign) for e in sched]
        pres = run_jobs(pjobs, os.path.join(sealed, 'jobs'), a.jobs)
        rc_rows, mu_rows, bad = [], [], []
        for e, pr in zip(sched, pres):
            c, sn = e['key']
            again = pr['levels']
            mid = [r for r in again if float(r['mu']) == float(mu)]
            ok_all = True
            if e['real']:
                first = by_level(wit[e['key']]['levels'], e['levels'], mu)
                second = by_level(mid, e['levels'], mu)
                for v in e['levels']:
                    same = bool(first[v]['log_sha']) and first[v]['log_sha'] == second[v]['log_sha']
                    ok = same and gate_pass(second[v])
                    ok_all &= ok
                    rc_rows.append(dict(controller=c, set=sn, v=v, same_log=same, gate_pass=gate_pass(second[v]),
                                        ok=ok))
                if not ok_all:
                    bad.append(e['key'])
                for m in mus:
                    lv = by_level([r for r in again if float(r['mu']) == m], e['levels'], m)
                    mu_rows.append(dict(controller=c, set=sn, mu=m, gate_pass_all=all(gate_pass(r) for r in lv.values()),
                                        V=sum(r['V_level'] for r in lv.values())))
        write_csv(os.path.join(sealed, 'recheck.csv'), rc_rows or [dict(controller='', set='', v='', same_log='',
                                                                        gate_pass='', ok='')])
        write_csv(os.path.join(sealed, 'mu_lohi.csv'), mu_rows or [dict(controller='', set='', mu='',
                                                                        gate_pass_all='', V='')])
        if bad:
            notes['stop'] = 'determinism / independent gate check failed'
            notes['stop_sets'] = sorted(set(bad))
            pub = _close_sealed(sealed, history, wit, notes, t0, wit_written=False)
            write_meta(a.out, 'search', 'stopped', a, src, dict(stop='determinism check'), pub)
            raise FeasStop('determinism check failed: no witness written (S03 3.4); report to CODE and Liam')
        lab, inh, chosen = labels(wit)
        write_csv(os.path.join(sealed, 'inherit.csv'), inh or [dict(controller='', set='', from_set='',
                                                                    V_subset='', gate_pass='')])
        # public, at the very end (C12-10): labels, default-gain table with fixed columns, default logs
        write_csv(os.path.join(a.out, 'labels.csv'),
                  lab + [dict(controller='both', set='feasibility_level_set', levels=chosen, own_search='', label='')])
        write_csv(os.path.join(a.out, 'default_gains.csv'), [{k: r.get(k, '') for k in DEFAULT_COLS} for r in dflt],
                  DEFAULT_COLS)
        if os.path.isdir(os.path.join(sealed, 'logs_default')):
            shutil.move(os.path.join(sealed, 'logs_default'), os.path.join(a.out, 'logs_default'))
        pub = _close_sealed(sealed, history, wit, notes, t0)
        write_meta(a.out, 'search', 'complete', a, src, dict(
            mu=mu, level_sets=dict(zip(SET_NAMES, LEVEL_SETS)), ga=dict(algorithm='pymoo GA (single objective)',
            pop=pop, n_gen=n_gen, seed=GA_SEED, first_population='default + 23 uniform in the coded box'),
            boxes=boxes, interpretations=INTERPRETATIONS,
            files=['box.csv', 'default_gains.csv', 'labels.csv', 'logs_default/', 'console.txt', 'sealed/']), pub)
    except FeasStop as e:
        if not os.path.isfile(os.path.join(a.out, 'meta.yaml')):
            close_stopped(a.out, 'search', a, src, sealed, notes, t0, f'{type(e).__name__}: {e}')
        raise
    if tool:
        say(f'tool-check done: mean time of one default-gain run {np.mean(t_runs):.2f} s '
            f'({len(t_runs)} runs, G4 scoring included)')
        return
    say('labels (O1 3.9 (5); tim_thay = feasible on this fwsim configuration, not on the car):')
    for r in lab:
        say(f"  {r['controller']:4s} {r['set']} {{{r['levels']}}}: {r['label']}")
    say(f'feasibility level set: {chosen}' + ('' if chosen == EMPTY_SET else
                                              f' {{{" ".join(map(str, LEVEL_SETS[SET_NAMES.index(chosen)]))}}}'))
    say('default gains at mu %.3f (G1 state; G2-G5 state and q; G5 in deg):' % mu)
    for r in dflt:
        say(f"  {r['controller']:4s} v {r['v']}: G1 {r['g1_state']}, " + ', '.join(
            f"{k.upper()} {r[f'{k}_state']} {_q(r[f'{k}_q'])}" for k in G.MEASURED) + f", status {r['status']}")


def _q(x):
    return f'{float(x):.4f}' if _finite(x) else 'nan'


def strict_yaml(text):
    """meta.yaml parsed by PyYAML's safe loader that refuses a repeated key at any level, whatever its
    spelling (`status : x`, `"status": x`): C12R2-5, C12R3-1."""
    import yaml

    class Strict(yaml.SafeLoader):
        pass

    def mapping(loader, node, deep=False):
        keys = [loader.construct_object(k, deep=True) for k, _ in node.value]
        if len({repr(k) for k in keys}) != len(keys):
            raise yaml.constructor.ConstructorError(None, None, 'repeated key in a mapping', node.start_mark)
        return yaml.SafeLoader.construct_mapping(loader, node, deep)
    Strict.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, mapping)
    return yaml.load(text, Loader=Strict)


def read_source(run):
    """Witnesses of a COMPLETE, non-tool-check search run with an intact sealed/ (C12-4)."""
    import yaml
    try:
        with open(os.path.join(run, 'meta.yaml'), encoding='utf-8') as f:
            meta = strict_yaml(f.read())
    except OSError:
        sys.exit(f'{run}: no meta.yaml')
    except yaml.YAMLError:
        sys.exit(f'{run}: meta.yaml is not valid (repeated key or bad YAML)')
    if not isinstance(meta, dict) or (meta.get('kind'), meta.get('status'), meta.get('tool_check')) != \
            ('search', 'complete', False):
        sys.exit(f'{run}: not a complete main search run (kind, status, tool_check)')
    pub = meta.get('sealed_sha256')
    if not isinstance(pub, dict):
        sys.exit(f'{run}: meta.yaml has no sealed_sha256 mapping')
    sealed = os.path.join(run, 'sealed')
    man_p = os.path.join(sealed, 'manifest.json')
    if not os.path.isfile(man_p) or s3.sha256_file(man_p) != pub.get('manifest.json'):
        sys.exit(f'{run}: sealed/manifest.json does not match meta.yaml')
    with open(man_p, encoding='utf-8') as f:
        man = json.load(f)
    for rel, sha in man['files'].items():
        p = os.path.join(sealed, rel)
        if not os.path.isfile(p) or s3.sha256_file(p) != sha:
            sys.exit(f'{run}: a sealed file does not match the manifest')
    with open(os.path.join(sealed, 'witness.json'), encoding='utf-8') as f:
        raw = json.load(f)
    return {tuple(k.split('|')): v for k, v in raw.items()}, meta


def parse_levels(text):
    try:
        lv = tuple(sorted(float(x) for x in text.split(',')))
    except ValueError:
        sys.exit(f'--levels {text}: numbers separated by commas')
    if not lv or len(set(lv)) != len(lv) or not set(lv) <= set(LEVELS):
        sys.exit(f'--levels {text}: a non-empty subset of {LEVELS} without repeats')
    return lv


def cmd_recheck(a):
    """After C8 (O1 3.9 (5), R2V-11): every set T among T1..T3 holding the C8 levels is run on the C8
    configuration (a_r, binary) at every C8 level, with its witness or, without one, the default gains
    (fixed schedule); console: 'con_dat' / 'khong_con_dat' per controller."""
    levels = parse_levels(a.levels)
    wit, search_meta = read_source(getattr(a, 'from'))
    new_out(a.out)
    say = Console(a.out)
    sealed = os.path.join(a.out, 'sealed')
    o1.A_R = float(a.a_r)
    t0 = time.time()
    src = None
    try:
        src = source_state(a.dll, a.expect_fw)
        say(f'o1_feas_search recheck: levels {levels}, a_r {o1.A_R}, '
            f'firmware {src["build"].get("esp32", {}).get("commit")}')
        runner = Runner(a.dll)
        dflts = {c: {n: float(runner.defaults(c)[n]) for n in s3.FACTORS[c]} for c in CONTROLLERS}   # no GA box (C12R2-6)
        sets = [(sn, lv) for sn, lv in zip(SET_NAMES, LEVEL_SETS) if set(levels) <= set(lv)]
        sched = post_schedule(wit, dflts, [(sn, levels) for sn, _ in sets])
        jobs = [dict(name=f'recheck_{e["key"][0]}_{e["key"][1]}', kind='levels', dll=os.path.abspath(a.dll),
                     controller=e['key'][0], tag=e['key'][1], runs=[(e['gains'], v, MU_MID) for v in levels],
                     log_dir=os.path.join(sealed, 'logs'), a_r=o1.A_R, campaign=True) for e in sched]
        res = run_jobs(jobs, os.path.join(sealed, 'jobs'), a.jobs)
        rows, out = [], []
        passed = {c: False for c in CONTROLLERS}
        for e, r in zip(sched, res):
            lv = by_level(r['levels'], levels, MU_MID)
            verdict = s3.gain_table.classify(e['key'][0], e['gains'])
            in_range = verdict.trong_bang and verdict.trong_tam_giac
            ok = in_range and all(gate_pass(x) for x in lv.values())
            for x in lv.values():
                rows.append(dict(controller=e['key'][0], witness_of=e['key'][1], real=e['real'], **x,
                                 gate_pass=in_range and gate_pass(x)))
            if e['real'] and ok:
                passed[e['key'][0]] = True
        write_csv(os.path.join(sealed, 'recheck_c8.csv'), rows or [dict(controller='')])
        for c in CONTROLLERS:
            out.append(dict(controller=c, levels=' '.join(map(str, levels)), a_r=o1.A_R,
                            result='con_dat' if passed[c] else 'khong_con_dat'))
        write_csv(os.path.join(a.out, 'labels_recheck.csv'), out)
        dump_json(dict(elapsed_s=time.time() - t0, source=getattr(a, 'from')), os.path.join(sealed, 'notes.json'))
        _drop_job_results(sealed)
        write_meta(a.out, 'recheck', 'complete', a, src, dict(source_run=os.path.abspath(getattr(a, 'from')), levels=list(levels),
                                                              source_manifest_sha256=search_meta['sealed_sha256']['manifest.json'],
                                                              interpretations=INTERPRETATIONS), sealed_manifest(sealed))
    except FeasStop as e:
        if not os.path.isfile(os.path.join(a.out, 'meta.yaml')):
            close_stopped(a.out, 'recheck', a, src, sealed, dict(source=getattr(a, 'from')), t0,
                          f'{type(e).__name__}: {e}')
        raise
    for r in out:
        say(f"  {r['controller']:4s} {{{r['levels']}}} a_r {r['a_r']}: {r['result']}")


def inside(g, L, H):
    """g in [L - tol, H + tol], tol = BOUND_RTOL (H - L), as s03_doe.check_bounds (C12-13)."""
    tol = s3.BOUND_RTOL * (H - L)
    return bool(math.isfinite(g) and L - tol <= g <= H + tol)


S03_INBOX_LEVELS = 'sealed/levels_sangloc.csv'   # S04 v6.7 9.6: B's domain is the sealed file


def s03_unsealed_gate(a):
    """C3-43 (L56; as s04_ga.py for a main run): checked on the command line and the PUBLIC
    <s03>/meta.yaml only, BEFORE anything under <s03>/sealed/ is looked at. FeasStop: without
    --s03-unsealed (campaign A may not have ended); a missing meta.yaml; a status other than 'ran to
    the end'; a trial line that is not exactly the bool false (inbox needs the main S03 run)."""
    if not getattr(a, 's03_unsealed', False):
        raise FeasStop('L56: inbox reads sealed/levels_sangloc.csv of the S03 run; give --s03-unsealed only '
                       'after campaign A ended (nothing under sealed/ was opened)')
    mp = os.path.join(a.s03, 'meta.yaml')
    try:
        meta = s4.s03_text(a.s03, 'meta.yaml', closed_dirs=('sealed', 'sealed_test'))
    except SystemExit as e:
        raise FeasStop(str(e)) from None
    if meta is None:
        raise FeasStop(f'{mp} missing: inbox needs the public meta.yaml of the S03 run (C3-43)')
    try:
        status = s4.meta_value(meta, 'status')
    except KeyError:
        status = None
    if status != 'ran to the end':
        raise FeasStop(f'{mp}: status {status!r} is not "ran to the end": inbox needs the finished main '
                       f'S03 run (C3-43)')
    try:
        trial = s4.meta_value(meta, 'trial')
    except KeyError:
        raise FeasStop(f'{mp}: missing trial: inbox needs the main S03 run with trial set to the bool false '
                       f'(C3-43)') from None
    if trial is not False:
        raise FeasStop(f'{mp}: trial is {trial!r}, not the bool false: inbox needs the main S03 run '
                       f'(C3-43)')


def cmd_inbox(a):
    """After the S03 main run (--s03-unsealed, C3-43): is each witness inside the [L, H] of S03
    sealed/levels_sangloc.csv (B's domain; S04 v6.7 9.6: the sealed levels of the v8.5 screening,
    never the public levels.csv)? sealed only; a missing sealed levels file stops (FeasStop)."""
    s03_unsealed_gate(a)                          # C3-43: BEFORE read_source / new_out: a refused call writes nothing
    wit, _ = read_source(getattr(a, 'from'))
    try:
        raw = s4.s03_read(a.s03, S03_INBOX_LEVELS, closed_dirs=('sealed_test',))
    except SystemExit as e:
        raise FeasStop(str(e)) from None
    if raw is None:
        lp = os.path.join(a.s03, *S03_INBOX_LEVELS.split('/'))
        raise FeasStop(f'{lp} missing: the sealed levels of the S03 v8.5 screening (S04 v6.7 section 9 item 6)')
    from s03_v88 import W_SHA_KEY
    meta = strict_yaml(s4.s03_text(a.s03, 'meta.yaml'))
    w_sha = meta.get(W_SHA_KEY)
    bounds = {}
    if W_SHA_KEY in meta or 'T' in next(csv.reader(io.StringIO(raw.decode('utf-8')))):
        import s03_w
        try:
            box = s03_w.read_locked(a.s03)
            bounds = {(ctrl, name): (ns[0], ns[-1]) for ctrl, data in box.items()
                      for name, ns in s03_w.selected_nodes(ctrl, data).items()}
        except (ValueError, KeyError, TypeError, SystemExit) as exc:
            raise FeasStop(str(exc)) from exc
    new_out(a.out)
    say = Console(a.out)
    sealed = os.path.join(a.out, 'sealed')
    # Parse the same bytes whose sha256 goes into the manifest.
    lv = {(r['controller'], r['factor']): (float(r['L']), float(r['H']))
          for r in csv.DictReader(io.StringIO(raw.decode('utf-8'), newline=''))}
    rows = []
    for (c, sn), w in sorted(wit.items()):
        if w is None:
            continue
        for n, g in w['gains'].items():
            row = dict(controller=c, set=sn, factor=n, inside=inside(g, *lv[(c, n)]))
            if bounds:
                l, h = bounds[c, n]
                f32 = s3.gain_table._f32
                row['inside_W'] = f32(l) <= f32(g) <= f32(h)
            rows.append(row)
    write_csv(os.path.join(sealed, 'inbox.csv'), rows or [dict(controller='', set='', factor='', inside='')])
    extra = dict(s03_levels=dict(file=S03_INBOX_LEVELS, sha256=hashlib.sha256(raw).hexdigest()))
    if bounds:
        extra['W_sha256'] = w_sha
    pub = sealed_manifest(sealed, extra=extra)
    with open(os.path.join(a.out, 'meta.yaml'), 'w', encoding='utf-8') as f:
        f.write(f'kind: inbox\nstatus: complete\nscript_version: {SCRIPT_VERSION}\ndate: {time.strftime("%Y-%m-%d")}\n'
                f'source_run: {json.dumps(getattr(a, "from"))}\ns03_run: {json.dumps(a.s03)}\n'
                f's03_levels_file: "sealed/levels_sangloc.csv"\n'
                f's03_unsealed: true\n'
                f'sealed_sha256: {json.dumps(pub, sort_keys=True)}\n')
    say('inbox written (sealed)')


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    if len(args) == 2 and args[0] == '--job':
        job_main(args[1])
        return
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('search')
    s.add_argument('--out', required=True)
    s.add_argument('--dll', default=os.path.join(HERE, 'build', 'fwsim.dll'))
    s.add_argument('--expect-fw', required=True, help='commit of the campaign firmware the DLL must be built from')
    s.add_argument('--jobs', type=int, default=6)
    s.add_argument('--a-r', type=float, default=None, help='a_r [m/s^2] (default o1_feasibility.A_R; C8 re-search)')
    s.add_argument('--tool-check', action='store_true')
    r = sub.add_parser('recheck')
    r.add_argument('--from', required=True)
    r.add_argument('--out', required=True)
    r.add_argument('--levels', required=True)
    r.add_argument('--a-r', type=float, required=True)
    r.add_argument('--dll', default=os.path.join(HERE, 'build', 'fwsim.dll'))
    r.add_argument('--expect-fw', required=True)
    r.add_argument('--jobs', type=int, default=6)
    i = sub.add_parser('inbox')
    i.add_argument('--from', required=True)
    i.add_argument('--out', required=True)
    i.add_argument('--s03', required=True)
    i.add_argument('--s03-unsealed', action='store_true',
                  help='campaign A has ended (L56): the sealed levels of the S03 main run may be read')
    a = ap.parse_args(args)
    try:
        dict(search=cmd_search, recheck=cmd_recheck, inbox=cmd_inbox)[a.cmd](a)
    except FeasStop as e:
        print(f'stopped: {e}', flush=True)
        sys.exit(2)


if __name__ == '__main__':
    main()
