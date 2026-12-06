"""
s05_kiem_cuoi_plan.py: the run order of the S05 final session (S05 4.6, 4.7, 6.3), on HIL or the car.

Design: CLAUDE_THESIS 03_CODE/docs/2026-11-30_Tra_loi_KS_S05_khoa_vong1.md, section DOEGA, KS-2 (Sol lock of S05,
round 1, 01_THESIS/review/2026-11-30_Review_S05_khoa_vong1.md table row KS-2). Liam 30/11 ~12:4x at CODE
local_fba6243b: "Cho lam" (write the final-session order tool before the first freeze, A-PID 3/12).

    python tools/s05_kiem_cuoi_plan.py plan --platform hil|real --seed-file <lock dossier> [--seed-key <key>]
                                            [--xep khoi_con|tron] --init-pid <gain_set_id>=<gain file>
                                            --init-ladrc <gain_set_id>=<gain file> --out <run_dir> [--dataset DS]
    python tools/s05_kiem_cuoi_plan.py plan ... --trial --order-seed N          (tool test, never the session)
    python tools/s05_kiem_cuoi_plan.py next <run_dir> [--session S] [--dataset DS]
    python tools/s05_kiem_cuoi_plan.py check <run_dir> [--dataset DS]

Cells: the six gain sets of the final session in the fixed label order of rq3_log.GAIN_OWNERS (A-PID, A-LADRC, B-PID,
B-LADRC, RQ2-INIT-PID, RQ2-INIT-LADRC) x the five conditions in O1 order (rq3_log.FINAL_SPEEDS: O1-F02, O1-F05, O1-F08,
O1-K1, O1-K2), 30 cells. The list is built from these labels, never from gain values; the four frozen sets come from
S05_freeze.csv (rq3_log.freeze_rows: gain_set_id, gain file, SHA-256 checked), the two initial sets from --init-pid,
--init-ladrc (file read and its controller checked by rq3_log.read_gain), so the order of the input rows does not
change the plan.

Blocks (KS-2): a block is one repetition, every cell once (30 runs); five blocks (rq3_log.FINAL_N) per platform. One
random.Random(seed) stream; inside each block (with --xep khoi_con: inside each controller sub-block) the cells,
sorted by label, are shuffled with rng.shuffle, block 1 to 5 in run order. --xep (default khoi_con):
  tron      the 30 cells of a block shuffled together (KS-2 as written);
  khoi_con  two sub-blocks of 15 cells, one per controller, PID first in odd repetitions and LADRC first in even
            ones (as tools/s02_plan.py alternates); one ESP32 binary change inside a block (the controller is set
            at build time, AGV 58b08be src/controller/vel_ctrl.h CTRL_MODE; vel_ctrl_set_mode is never called).
Chosen: khoi_con (Liam 30/11 ~12:5x at CODE local_fba6243b, "Duyet ca hai", for "xao trong tung controller");
tron stays for a test only. The choice is written in the plan file and in meta.yaml.

KS2-7 (Liam 01/12 at CODE "Cho sua luon"): --xep tron only with --trial; the dossier key is fixed by --platform
(seed_thu_tu_hil, seed_thu_tu_xe), --seed-key may only repeat it.
The seed is read from the lock dossier (--seed-file, JSON or YAML, top-level key of the platform), never typed: an
integer in [0, 2**32) (secrets.randbits(32)). Only --trial takes --order-seed. plan writes, never over an existing
file: <run_dir>/ke_hoach.csv (one row per planned run), <run_dir>/s05_kiem_cuoi_plan.json (arguments, seed and its
source with the dossier SHA-256, the six sets with their gain SHA-256, Python version, script commit, SHA-256 of
ke_hoach.csv) and the block 'thu_tu:' in <run_dir>/meta.yaml (created, or appended when the file has no 'thu_tu:';
S05 6.3: meta.yaml holds the random order and the seed).

The runs themselves are logged by tools/rq3_log.py (stage final on the car, final_hil on HIL) in m7_tuning_log.csv;
next and check read those rows (live rows, after the clip H comparison and the session premise: rq3_log.apply_after),
so the operator writes each run once. A logged run belongs to the cell (owner of gain_set_id, trajectory); its plan
item is the earliest item of that cell not yet filled by a valid run (dat, khong_dat, chua_ket_luan). Rows marked
rq3_log.RETRO_FLAG stay in the acquisition history the order checks walk (KC2-3) and are left out of the final
book, the counts and the table (as in rq3_log._final_stops).
  next   on the floor the first attempts of each controller sub-block run continuously. At its end, replace its
         losses before changing controller. S05 4.6 v3.59: a run waiting for its primary score counts by its fast
         screening (rq3_log sang-loc: khong_hong as done, hong as lost; N = 3 in the session by the fast route); only
         a run neither scored nor screened holds the controller change. A loss first found at the closing clip H
         comparison, or by the primary score of a run the fast route did not lose, takes priority at the start of the
         following session. In each item the sample is the first run, in run order, the primary score does not
         confirm lost; later runs are history (rq3_log.mark_floor_history). HIL replaces a known loss at once.
         An open run is reported before any proposal. On the floor, when a graded run has another state in its
         own session than it has later, next judges like check at the begin of --session S (the session about
         to run) and refuses to answer without it.
  check  every final row of the platform maps to a planned cell; first attempts follow the plan order; a run that
         starts a new session (session_id) after a session that left a pending replacement must be a pending
         replacement; reports done, stopped ('khong thu du luot', S05 4.6) and missing items. Counting rules of
         S05 4.7 (more than 5 valid runs, replaces_run_uid) stay in rq3_log (check_finals); check runs them too.
Interpretation (written, not in S05): "3 lost runs in a row in one condition of one gain set" counts the runs of
that cell in log order, other cells in between do not reset it (as rq3_log._final_stops).

KS3-1, KS3-3, KS3-6 (Sol lock of S05 round 3, 01_THESIS/review/2026-12-01_Review_S05_khoa_vong3.md; S05 v3.53 8.4
K28; Liam 01/12 ~19:3x at CODE "Dong y": fixed after the lock, on a branch from 141ed84, checked by tests):
  KS3-1  check judges the order of each run on what was known when it was chosen: the runs of earlier sessions with
         their outcome after the clip H comparison (that comparison closes a session), the runs of its own session
         with the outcome as logged. The list still to replace (next, check) uses the outcomes after the comparison.
         So a replacement that opens a session and turns lost only at the comparison at the end of that same session
         is replaced first in the following session, and the runs after it in its own session are in order. A loss
         known at once is replaced at the end of the floor sub-block, or immediately on HIL. A pending H0
         counts as attempted; its result first becomes known at the grading time recorded with the primary route,
         or at its fast screening when that was recorded before the begin of the run (sang_loc_at_start).
  KS3-3  replaces_run_uid must name the last lost run of its item (the run the replacement replaces), not an
         earlier lost run of the same item.
  KS3-6  the IMU noise seed of a HIL run (S05 6.3 "Seed nhieu": set beforehand by (condition, repetition), the same
         for every gain set, a replacement uses the seed of the run it replaces). The final HIL session follows S02
         v1.2 P2-8 (S05 4.6), and S02 (v1.4 P2-2, EA-14, L84) sets the noise seed to the repetition number (1 to 5),
         the same for every task and both controllers; so noise_seed = rep of the plan item (the same value for
         every condition: a function of (condition, repetition) that does not use the condition). The car has no
         noise model: empty there. ke_hoach.csv holds the column noise_seed; next prints it as 'run_hil.py --seed N'
         (run_hil --seed is the seed of the replay start row, rpi5/run_hil.py ImuNoise(seed=args.seed)); a
         replacement takes the item, so the same seed. run_hil writes the seed in the frame-log manifest
         (imu_noise.seed, ImuNoise.describe), hil_o1_score copies it to the HIL score file whose SHA-256 is
         gate_json_sha256 of the row; check reads that file (rq3_log.h0_file: the file under results_dir with that
         SHA) and reports a HIL run whose imu_noise is off or whose seed is not that of its item, and a judged HIL
         run without a score file to read it from.
Prints the problems; exit 0 none, 1 some, 2 error; last line '#ket_qua,ma=<code>'.
"""
import argparse
import csv
import hashlib
import io
import json
import os
import platform as _platform
import random
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rq3_log as R  # noqa: E402

OWNERS = R.GAIN_OWNERS                      # A-PID, A-LADRC, B-PID, B-LADRC, RQ2-INIT-PID, RQ2-INIT-LADRC
CONDITIONS = tuple(R.FINAL_SPEEDS)          # O1-F02, O1-F05, O1-F08, O1-K1, O1-K2
REPS = R.FINAL_N
ENV = {'PID': 'esp32-s3-devkitc-1', 'LADRC': 'ladrc'}      # the two campaign envs (one binary each, QD 6)
STAGE = {'hil': 'final_hil', 'real': 'final'}
LOG_PLATFORM = {'hil': 'HIL', 'real': 'HW'}
XEP = ('tron', 'khoi_con')
SEED_KEY = {'hil': 'seed_thu_tu_hil', 'real': 'seed_thu_tu_xe'}   # KS2-7: the dossier key of each platform
PLAN_CSV, PLAN_JSON, META = 'ke_hoach.csv', 's05_kiem_cuoi_plan.json', 'meta.yaml'
PLAN_COLS = ['order', 'block', 'sub_block', 'order_in_block', 'cell', 'gain_set_id', 'owner', 'controller', 'env',
             'trajectory', 'speed_mps', 'rep', 'noise_seed', 'stage', 'log_campaign', 'gain_file', 'gain_sha256']
NOISE_SEED_RULE = ('S05 6.3 Seed nhieu by (condition, repetition), S05 4.6 HIL after S02 v1.2 P2-8, S02 v1.4 P2-2: '
                   'noise_seed = rep (1..5), every condition and gain set; replacement keeps it; car: none')
VALID = R.VALID
LOST = 'hong_he_do'


class PlanError(ValueError):
    pass


def controller_of(owner):
    return owner.rsplit('-', 1)[1]


def cell_id(owner, trajectory):
    return f'{owner}|{trajectory}'


def noise_seed(platform, rep):
    """KS3-6: the IMU noise seed of a plan item (module docstring): its repetition on HIL, none on the car."""
    return int(rep) if platform == 'hil' else ''


# ── plan ────────────────────────────────────────────────────────────────────────────────────────────────────────
def order_cells(seed, xep, reps=REPS):
    """The run order: list of (block, sub_block, owner, trajectory). One random.Random(seed) stream, block by block."""
    if xep not in XEP:
        raise PlanError(f'--xep one of {XEP}')
    rng = random.Random(seed)
    cells = [(o, c) for o in OWNERS for c in CONDITIONS]            # label order, never gain values
    out = []
    for rep in range(1, reps + 1):
        if xep == 'tron':
            groups = [(0, cells)]
        else:
            first = ('PID', 'LADRC') if rep % 2 == 1 else ('LADRC', 'PID')
            groups = [(i, [x for x in cells if controller_of(x[0]) == ctrl]) for i, ctrl in enumerate(first, 1)]
        for sub, group in groups:
            lst = list(group)
            rng.shuffle(lst)
            out += [(rep, sub, o, c) for o, c in lst]
    return out


def read_seed(path, key):
    """The seed of the lock dossier: top-level key of a JSON or YAML file, an integer in [0, 2**32)."""
    with open(path, 'rb') as f:
        raw = f.read()
    text = raw.decode('utf-8')
    try:
        data = json.loads(text)
    except ValueError:
        import yaml
        data = yaml.safe_load(io.StringIO(text))
    if not isinstance(data, dict) or key not in data:
        raise PlanError(f'{path}: no top-level key {key!r} (the order seed of the lock dossier)')
    seed = data[key]
    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed < 2 ** 32:
        raise PlanError(f'{path}: {key} = {seed!r} is not an integer in [0, 2**32) (secrets.randbits(32))')
    return seed, hashlib.sha256(raw).hexdigest()


def parse_init(text, owner, ds):
    gs, sep, path = (text or '').partition('=')
    if not sep or not gs or not path:
        raise PlanError(f'--init for {owner}: write <gain_set_id>=<gain file>')
    try:
        if R.gain_owner(gs) != owner:
            raise PlanError(f'{gs}: the initial set of {controller_of(owner)} is written {owner}/<id>')
    except R.LogError as exc:
        raise PlanError(str(exc)) from exc
    try:
        p, _, sha = R.read_gain(path, controller_of(owner), ds)
    except ValueError as exc:
        raise PlanError(str(exc)) from exc
    return dict(gain_set_id=gs, gain_file=path.replace('\\', '/'), gain_sha256=sha, resolved=p)


def gain_sets(ds, init_pid, init_ladrc):
    """The six sets: four from S05_freeze.csv (checked by rq3_log.freeze_rows), two initial ones."""
    try:
        frozen = R.freeze_rows(ds)
    except R.LogError as exc:
        raise PlanError(str(exc)) from exc
    missing = [c for c in R.TUNED if c not in frozen]
    if missing:
        raise PlanError(f'{R.FREEZE}: {missing} not frozen; the final session runs after all four freezes (S05 4.6)')
    sets = {c: dict(gain_set_id=frozen[c]['gain_set_id'], gain_file=frozen[c]['gain_file'].replace('\\', '/'),
                    gain_sha256=frozen[c]['gain_sha256']) for c in R.TUNED}
    sets['RQ2-INIT-PID'] = parse_init(init_pid, 'RQ2-INIT-PID', ds)
    sets['RQ2-INIT-LADRC'] = parse_init(init_ladrc, 'RQ2-INIT-LADRC', ds)
    return sets


def plan_rows(platform, sets, seed, xep, reps=REPS):
    rows, n_in_block, last_block = [], 0, None
    for i, (rep, sub, owner, traj) in enumerate(order_cells(seed, xep, reps), 1):
        n_in_block = 1 if rep != last_block else n_in_block + 1
        last_block = rep
        ctrl = controller_of(owner)
        s = sets[owner]
        rows.append(dict(order=i, block=rep, sub_block=sub, order_in_block=n_in_block, cell=cell_id(owner, traj),
                         gain_set_id=s['gain_set_id'], owner=owner, controller=ctrl, env=ENV[ctrl], trajectory=traj,
                         speed_mps=repr(R.FINAL_SPEEDS[traj]), rep=rep, noise_seed=noise_seed(platform, rep),
                         stage=STAGE[platform],
                         log_campaign='RQ2' if platform == 'hil' else owner,
                         gain_file=s['gain_file'], gain_sha256=s['gain_sha256']))
    return rows


def script_commit():
    try:
        sha = subprocess.run(['git', '-C', HERE, 'rev-parse', 'HEAD'], capture_output=True, text=True,
                             timeout=10).stdout.strip()
        dirty = subprocess.run(['git', '-C', HERE, 'status', '--porcelain', '--', os.path.basename(__file__)],
                               capture_output=True, text=True, timeout=10).stdout.strip()
        return dict(commit=sha or None, dirty=bool(dirty))
    except (OSError, subprocess.SubprocessError):
        return dict(commit=None, dirty=None)


def write_plan(out, platform, sets, seed, seed_src, xep, trial):
    os.makedirs(out, exist_ok=True)
    for name in (PLAN_CSV, PLAN_JSON):
        if os.path.exists(os.path.join(out, name)):
            raise PlanError(f'{os.path.join(out, name)} exists; a plan is never written over')
    meta_path = os.path.join(out, META)
    meta_text = ''
    if os.path.exists(meta_path):
        with open(meta_path, encoding='utf-8') as f:
            meta_text = f.read()
        if any(line.startswith('thu_tu:') for line in meta_text.splitlines()):
            raise PlanError(f'{meta_path} already has thu_tu:')
    rows = plan_rows(platform, sets, seed, xep)
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=PLAN_COLS, lineterminator='\n')
    w.writeheader()
    w.writerows(rows)
    data = buf.getvalue().encode('utf-8')
    with open(os.path.join(out, PLAN_CSV), 'wb') as f:
        f.write(data)
    plan_sha = hashlib.sha256(data).hexdigest()
    info = dict(platform=platform, stage=STAGE[platform], xep=xep, reps=REPS, trial=trial, seed=seed,
                seed_source=seed_src, rng='random.Random(seed).shuffle, one stream, block by block',
                python=_platform.python_version(), script=script_commit(), ke_hoach_sha256=plan_sha,
                owners=list(OWNERS), conditions=list(CONDITIONS), noise_seed_rule=NOISE_SEED_RULE,
                sets={o: {k: v for k, v in s.items() if k != 'resolved'} for o, s in sets.items()}, n_runs=len(rows))
    with open(os.path.join(out, PLAN_JSON), 'w', encoding='utf-8', newline='\n') as f:
        json.dump(info, f, indent=1, ensure_ascii=False)
    block = (f"thu_tu:     # S05 6.3: written by tools/s05_kiem_cuoi_plan.py plan\n"
             f"  seed: {seed}\n  seed_source: {json.dumps(seed_src, ensure_ascii=False)}\n"
             f"  xep: {xep}\n  trial: {str(trial).lower()}\n  ke_hoach_sha256: {plan_sha}\n"
             f"  script_commit: {info['script']['commit']}\n")
    sep = '' if not meta_text or meta_text.endswith('\n') else '\n'
    with open(meta_path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(meta_text + sep + block)
    return rows, info


# ── logged runs ─────────────────────────────────────────────────────────────────────────────────────────────────
def load_plan(run_dir):
    with open(os.path.join(run_dir, PLAN_JSON), encoding='utf-8') as f:
        info = json.load(f)
    with open(os.path.join(run_dir, PLAN_CSV), 'rb') as f:
        raw = f.read()
    if hashlib.sha256(raw).hexdigest() != info['ke_hoach_sha256']:
        raise PlanError(f'{PLAN_CSV} differs from the SHA-256 in {PLAN_JSON}')
    rows = list(csv.DictReader(io.StringIO(raw.decode('utf-8'))))
    return info, rows


def owner_of_row(r):
    gs = r.get('gain_set_id', '')
    if gs:
        return R.gain_owner(gs)
    return r.get('campaign', '')         # historical floor rows of RQ2-INIT-* carry the set by campaign only


def final_rows(ds, info):
    """The final rows of the plan's platform, in log order, as every rq3_log rule sees them (after the clip H
    comparison and the session premise), and KS3-1 the outcome of every run as logged (run_uid -> run_outcome).
    On the floor a row marked RETRO_FLAG stays in the list (the acquisition history the order checks walk); the
    final book, the counts and the table leave it out (KC2-3)."""
    live = R.live_rows(R.read_rows(os.path.join(ds, R.TUNING)))
    logged = {r.get('run_uid'): r.get('run_outcome') for r in live}
    tun = R.apply_after(live, ds)
    if info['platform'] == 'real':
        routes = {x['run_uid']: x for x in R.read_rows(os.path.join(ds, R.FINAL_ROUTE))}
        screens = R.screens(ds)
        # KC2-3: rows marked RETRO_FLAG stay in the list — they are the acquisition history the order checks
        # walk; the final book (floor_book with choosing None), the counts and the table leave them out.
        rows = [dict(r, **{k: routes.get(r['run_uid'], {}).get(k, '') for k in
                           ('cham_luc', 'attempt_no', 'waiting_at_start', 'sang_loc_at_start')}) for r in tun
                if R.floor_final(r)]
        graded = {r['run_uid'] for r in rows}
        rows.extend(dict(p['row'], run_outcome='cho_cham', attempt_no=p.get('attempt_no', ''),
                         waiting_at_start=json.dumps(p.get('waiting_at_start', [])),
                         sang_loc_at_start=json.dumps(p.get('screened_at_start', []))) for p in R.pending_runs(ds)
                    if p['row']['run_uid'] not in graded)
        for r in rows:                  # S05 4.6 v3.59: the in-session fast screening (rq3_log sang-loc)
            r['sang_loc'] = screens.get(r['run_uid'], {}).get('sang_loc', '')
        # The CSV is appended in grading order. Plan choices are made in acquisition order.
        rows.sort(key=lambda r: int(r.get('attempt_no') or 0))  # stable for earlier, synchronously logged runs
        return tun, rows, logged
    return tun, [r for r in tun if r.get('stage') == info['stage'] and r.get('platform') == LOG_PLATFORM[info['platform']]
                 and not r.get(R.RETRO_FLAG)], logged


def stopped_cells(tun, info, pending=None):
    out = set()
    for key in R._final_stops(tun, pending):
        if key[0] != info['stage'] or key[3] != LOG_PLATFORM[info['platform']]:
            continue
        owner = key[2].partition('/')[0] if key[2] else key[1]
        out.add(cell_id(owner, key[4]))
    return out


class _Book:
    """The item states of the plan as one kind of outcome gives them (KS3-1): state never | lost | done per item
    order, the last lost run of each item, lost runs in a row per cell, cells stopped (FINAL_LOST_N in a row)."""

    def __init__(self, plan):
        self.state = {p['order']: 'never' for p in plan}
        self.lost_uid, self.streak, self.stopped = {}, {}, set()

    def copy(self):
        b = _Book([])
        b.state, b.lost_uid, b.streak, b.stopped = (dict(self.state), dict(self.lost_uid), dict(self.streak),
                                                    set(self.stopped))
        return b

    def apply(self, item, uid, outcome):
        cell = item['cell']
        if outcome in VALID or outcome == R.SCREEN_OK:      # khong_hong: screened, waiting for its primary score
            self.state[item['order']] = 'done'
            self.streak[cell] = 0
        elif outcome == 'cho_cham':
            self.state[item['order']] = 'cho_cham'
            self.streak[cell] = 0           # unscreened: unknown, no loss streak across it (KC1-5)
        elif outcome == LOST:
            self.state[item['order']] = 'lost'
            self.lost_uid[item['order']] = uid
            self.streak[cell] = self.streak.get(cell, 0) + 1
            if self.streak[cell] >= R.FINAL_LOST_N:
                self.stopped.add(cell)

    def pending(self, plan):
        return [p for p in plan if self.state[p['order']] == 'lost' and p['cell'] not in self.stopped]


def replay(plan, rows, logged=None):
    """Walk the logged rows over the plan: per item 'state' never | lost | done; problems of order and mapping.

    KS2-2 (Sol lock round 2, Liam 01/12 at CODE "Cho sua luon"): a row without replaces_run_uid is a first attempt
    and takes the earliest never-tried item of its cell; a row with replaces_run_uid is a replacement and takes the
    item of the run it replaces (so a lost run seen only at the clip H comparison keeps its item, and the later
    first attempt of the next repetition keeps its own). KS2-1: the cells stopped after FINAL_LOST_N lost runs in a
    row are counted as the rows are replayed (as rq3_log._final_stops, cell runs in log order), so a cell counts as
    stopped only from its stopping run on.
    KS3-1 (module docstring): two books. 'fin' takes every run with its outcome after the clip H comparison (rows);
    'known' is what the operator knew when choosing the run: at the first run of a session a copy of fin (the
    comparisons of earlier sessions are done), then each run of the session with its outcome as logged (`logged`,
    run_uid -> run_outcome; missing: the outcome of the row). The order of every run is judged on 'known': a
    pending replacement runs before any other item, a first attempt is the earliest item never tried of a cell not
    stopped. KS3-3: replaces_run_uid names the last lost run of its item in 'known'. Returns state, problems,
    lost_uid, stopped of fin (the list still to replace) and item_of (run_uid -> item order)."""
    logged = logged or {}
    by_cell = {}
    for p in plan:
        by_cell.setdefault(p['cell'], []).append(p)
    fin = _Book(plan)
    known = fin.copy()
    item_of = {}                        # run_uid -> item order
    problems = []
    last_session, reported = object(), frozenset()
    for r in rows:
        uid = r.get('run_uid', '?')
        session = r.get('session_id', '')
        if session != last_session:     # KS3-1: a new session starts after the comparison of the sessions before it
            known, last_session, reported = fin.copy(), session, frozenset()
        try:
            cell = cell_id(owner_of_row(r), r.get('trajectory', ''))
        except R.LogError as exc:
            problems.append(f'{uid}: {exc}')
            continue
        items = by_cell.get(cell)
        if not items:
            problems.append(f'{uid}: cell {cell} is not in the plan')
            continue
        if cell in known.stopped:
            problems.append(f'{uid}: cell {cell} stopped after {R.FINAL_LOST_N} lost runs in a row; no run after that')
            continue
        ref = r.get('replaces_run_uid', '')
        if ref:
            order = item_of.get(ref)
            item = next((p for p in items if p['order'] == order), None)
            if item is None:
                problems.append(f'{uid}: replaces_run_uid {ref} is not a planned run of cell {cell}')
                continue
            if known.state[item['order']] != 'lost':
                problems.append(f'{uid}: replaces {ref}, whose item (order {item["order"]}) is not waiting for a '
                                'replacement')
                continue
            last = known.lost_uid[item['order']]
            if ref != last:             # KS3-3
                problems.append(f'{uid}: replaces_run_uid {ref} is not the last lost run of its item (order '
                                f'{item["order"]}): that is {last}')
        else:
            item = next((p for p in items if fin.state[p['order']] == 'never'), None)
            if item is None:
                pending = next((p for p in items if known.state[p['order']] == 'lost'), None)
                if pending is None:
                    problems.append(f'{uid}: cell {cell} has every planned run done already')
                    continue
                problems.append(f'{uid}: replacement of {known.lost_uid[pending["order"]]} without replaces_run_uid')
                item = pending
        item_of[uid] = item['order']
        pend = known.pending(plan)
        if pend and item['order'] not in {p['order'] for p in pend}:
            key = frozenset(p['order'] for p in pend)
            if key != reported:         # once per set of pending replacements
                names = ', '.join(f"{p['cell']} rep {p['rep']} ({known.lost_uid[p['order']]})" for p in pend)
                problems.append(f'{uid}: session {session} runs {cell} while replacements are pending ({names}); a '
                                'run lost at once is replaced right after it, a loss seen only at the clip H '
                                'comparison first in the next session (S05 4.6, KS-2, KS3-1)')
                reported = key
        if fin.state[item['order']] == 'never':
            first = next((p for p in plan if fin.state[p['order']] == 'never' and p['cell'] not in known.stopped),
                         None)
            if first is not None and first['order'] != item['order']:
                problems.append(f'{uid}: {cell} rep {item["rep"]} (order {item["order"]}) run before order '
                                f'{first["order"]} ({first["cell"]} rep {first["rep"]}); plan order broken')
        outcome = r.get('run_outcome')
        if outcome not in VALID and outcome != LOST:
            problems.append(f'{uid}: run_outcome {outcome!r} is not a judged final run')
            continue
        was = logged.get(uid, outcome)
        fin.apply(item, uid, outcome)
        known.apply(item, uid, was if (was in VALID or was == LOST) else outcome)
    return fin.state, problems, fin.lost_uid, fin.stopped, item_of


def floor_choices(plan, book, urgent):
    """Return admissible items. An empty list can mean the current sub-block is awaiting H0."""
    left = [p for p in plan if p['cell'] not in book.stopped and book.state[p['order']] != 'done']
    prior = [p for p in left if book.lost_uid.get(p['order']) in urgent and book.state[p['order']] == 'lost']
    if prior or not left:
        return prior
    sub = [p for p in left if (p['block'], p['sub_block']) == (left[0]['block'], left[0]['sub_block'])]
    fresh = [p for p in sub if book.state[p['order']] == 'never']
    if fresh:
        return fresh[:1]
    return [p for p in sub if book.state[p['order']] == 'lost']


def floor_book(plan, history, logged, choosing=None):
    """The floor book as known when `choosing` began (None: now). S05 4.6 v3.59: a run waiting for its primary score
    counts by its fast screening (sang_loc: khong_hong as done, hong as lost), recorded before that begin
    (sang_loc_at_start); unscreened it is unknown (cho_cham). In the session the screening, else the logged outcome,
    decides; a loss known only later (clip H comparison, or the primary score of a run the fast route did not lose)
    is replaced first in a later session (urgent). A run after the sample of its item is history: not applied.
    KC2-3: a run marked RETRO_FLAG is skipped for the final book (choosing None — the state, the counts and the
    stopped set); with a session it was known then and applies as any row."""
    book = _Book(plan)
    urgent = set()
    waiting = json.loads(choosing['waiting_at_start']) if choosing and choosing.get('waiting_at_start') else None
    screened = set(json.loads(choosing.get('sang_loc_at_start') or '[]')) if choosing else set()
    for item, r in history:
        if choosing is None and r.get(R.RETRO_FLAG):
            continue
        uid, result = r['run_uid'], r['run_outcome']
        screen = LOST if r.get('sang_loc') == R.SCREEN_LOST else r.get('sang_loc') or None
        provisional = screen or logged.get(uid, result)
        if (waiting is not None and uid in waiting) or (waiting is None and choosing and r.get('cham_luc')
                                                       and r['cham_luc'] > choosing.get('wall_start', '')):
            result = screen if screen and uid in screened else 'cho_cham'
        elif choosing and choosing['session_id'] == r['session_id']:
            result = provisional
        elif result == 'cho_cham':
            result = screen or result
        elif result == LOST and provisional != LOST:
            urgent.add(uid)
        if r.get('replaces_run_uid') and book.state[item['order']] == 'done':
            continue
        book.apply(item, uid, result)
    return book, urgent


def replay_floor(plan, rows, logged, choosing=None):
    by_order = {p['order']: p for p in plan}
    history, item_of, problems = [], {}, []
    for r in rows:
        uid = r['run_uid']
        book, urgent = floor_book(plan, history, logged, r)
        cell = cell_id(owner_of_row(r), r['trajectory'])
        candidates = [p for p in plan if p['cell'] == cell]
        if not candidates:
            problems.append(f'{uid}: cell {cell} is not in the plan')
            continue
        ref = r.get('replaces_run_uid')
        if ref:
            item = by_order.get(item_of.get(ref))
            if item is None or item['cell'] != cell:
                problems.append(f'{uid}: replaces_run_uid {ref} is not a planned run of cell {cell}')
                continue
            if book.state[item['order']] != 'lost':
                problems.append(f'{uid}: {ref} is not waiting for a replacement')
            elif ref != book.lost_uid[item['order']]:
                problems.append(f'{uid}: replaces_run_uid {ref} is not the last lost run of its item '
                                f'(order {item["order"]}): that is {book.lost_uid[item["order"]]}')
        else:
            item = next((p for p in candidates if book.state[p['order']] == 'never'), None)
            if item is None:
                problems.append(f'{uid}: cell {cell} has every planned run done already; missing replaces_run_uid')
                continue
        choices = floor_choices(plan, book, urgent)
        if item not in choices:
            waiting = [x['run_uid'] for p, x in history if book.state[p['order']] == 'cho_cham']
            if choices and book.state[choices[0]['order']] == 'lost':
                names = ', '.join('(' + book.lost_uid[p['order']] + ')' for p in choices)
                why = f'replacements are pending {names}'
            elif choices:
                why = f'expected order {choices[0]["order"]}'
            else:
                why = 'cho cham ' + ', '.join(waiting) if waiting else 'cell stopped or plan finished'
            problems.append(f'{uid}: session {r["session_id"]} runs order {item["order"]}: {why}; plan order broken')
        item_of[uid] = item['order']
        history.append((item, r))
    fin, urgent = floor_book(plan, history, logged, choosing)
    return fin, urgent, problems, item_of


def choosing_at(ds, session):
    """The `choosing` of a run beginning in `session` (next --session): the pending runs it finds waiting and
    already screened."""
    waiting = sorted(p['row']['run_uid'] for p in R.pending_runs(ds))
    return dict(session_id=session, waiting_at_start=json.dumps(waiting),
                sang_loc_at_start=json.dumps(sorted(set(waiting) & set(R.screens(ds)))))


def floor_stopped(ds, session):
    """KC2-2: the cells stopped (N = 3) as known when a floor run of `session` begins: floor_book's rule of
    next --session (in-session screening, else the logged outcome; earlier sessions their primary score), on
    items from the chains of the log (a replacement takes the item of the run it replaces)."""
    _, rows, logged = final_rows(ds, dict(platform='real'))
    items, item_of, history = [], {}, []
    for r in rows:
        item = item_of.get(r.get('replaces_run_uid')) if r.get('replaces_run_uid') else None
        if item is None:
            item = dict(order=len(items) + 1, cell=cell_id(owner_of_row(r), r['trajectory']))
            items.append(item)
        item_of[r['run_uid']] = item
        history.append((item, r))
    return floor_book(items, history, logged, choosing_at(ds, session))[0].stopped


def replay_checked(plan, rows, tun, info, logged=None):
    """replay, and the stopped cells it found compared with rq3_log._final_stops (both must give the same set)."""
    if info['platform'] == 'real':
        book, _, problems, item_of = replay_floor(plan, rows, logged or {})
        state, lost_uid, stopped = book.state, book.lost_uid, book.stopped
        if any(r['run_outcome'] == 'cho_cham' for r in rows):
            return state, problems, lost_uid, stopped, item_of   # rq3_log counts graded runs only; cho cham reported
    else:
        state, problems, lost_uid, stopped, item_of = replay(plan, rows, logged)
    try:
        rq3 = stopped_cells(tun, info)
    except R.LogError as exc:            # a run after a stopped cell: replay reports it too
        rq3 = stopped
        problems.append(f'rq3_log: {exc}')
    if rq3 != stopped:
        problems.append(f'stopped cells differ: replay {sorted(stopped)}, rq3_log {sorted(rq3)}')
    return state, problems, lost_uid, stopped, item_of


def k_control(plan, rows, item_of, routes, stopped=(), before=None):
    """S05 4.3 (2), (3): the K control of block 1 over EVERY run of its 12 items (item_of includes replacements
    and history runs), in run order. Returns 'dat', 'truot' or None (not decided yet). A run pending, without a
    route or graded after `before` leaves its item unknown; every graded run with its comparison file (file_so)
    gives a pair (so_dat). An item is settled when nothing is unknown and some run of it is not LOST (a sample
    exists), or its cell is stopped. One failing pair decides 'truot'; an undecided item leaves the control
    undecided; else 'dat' with at least one pair and all of them passing, 'truot' without any."""
    order_of = lambda r: int(routes.get(r['run_uid'], {}).get('attempt_no') or r.get('attempt_no') or 0)
    runs = {}
    for r in sorted(rows, key=order_of):
        runs.setdefault(item_of.get(r['run_uid']), []).append(r)
    pairs, settled = [], True
    for p in plan:
        if int(p['rep']) != 1 or not p['trajectory'].startswith('O1-K'):
            continue
        unknown, seen = False, False
        for r in runs.get(p['order'], []):
            if r.get(R.RETRO_FLAG):                             # KC2-3: a retro run stays in history only
                continue
            e = routes.get(r['run_uid'])
            if r['run_outcome'] == 'cho_cham' or not e or (before is not None and e['cham_luc'] > before):
                unknown = True
                continue
            seen = seen or r['run_outcome'] != LOST
            if e['file_so'] and not fast_lost(e):               # KC1-6: a lost fast node makes no pair
                pairs.append(e['so_dat'] == 'true')
        settled = settled and not unknown and (seen or p['cell'] in stopped)
    if not all(pairs):
        return 'truot'
    return None if not settled else 'dat' if pairs else 'truot'


def fast_loss_no_track(f):
    """A fast output (s05_final_scoring.fast_source) proving a hong_he_do NOT by tracking loss — the evidence
    that lets a judged K block 1 doi_chung_K run carry no comparison file (S05 4.3 (2)); the ket_luan of a route
    stopped before a node counts as hong."""
    import s05_final_scoring as scoring
    return (f is not None and scoring.fast_verdict(f) == 'hong_he_do'
            and not (f['kind'] == 'nut' and scoring.lost_track(f['data'])))


def fast_lost(e):
    """KC1-6: the recorded fast node of a route (diem_nhanh, nhanh_sha256) lost the car: its pair is no K
    comparison (S05 4.3 (2))."""
    import s05_final_scoring as scoring
    f = scoring.fast_source(e['diem_nhanh']) if e.get('diem_nhanh') else None
    return (f is not None and f['kind'] == 'nut' and f['sha'] == e.get('nhanh_sha256')
            and scoring.lost_track(f['data']))


def k_grading_problem(run_dir, ds, run, ly_do, outcome, file_so, diem_nhanh=''):
    """S2 (reviewer 06/12): cham of a floor K run. Block 1: day_du (doi_chung_K or mat_dau), a judged doi_chung_K run
    with its c7_nhanh so file; without it, only a fast output hong_he_do NOT by tracking loss (--diem-nhanh) —
    a tracking loss is mat_dau. Blocks 2-5: refused while the K control is not decided (k_control); then luat_lui
    after 'truot', not luat_lui after 'dat'. '' when the run may be written."""
    info, plan = load_plan(run_dir)
    if info['platform'] != 'real':
        return f'--plan-dir {run_dir}: not the floor plan'
    _, rows, logged = final_rows(ds, info)
    uid = run['run_uid']
    if uid not in {r['run_uid'] for r in rows}:
        rows = sorted(rows + [dict(run, sang_loc='')], key=lambda r: int(r.get('attempt_no') or 0))
    book, _, _, item_of = replay_floor(plan, rows, logged)
    item = next((p for p in plan if p['order'] == item_of.get(uid)), None)
    if item is None:
        return f'{uid}: no item of {run_dir}/{PLAN_CSV} for this run'
    me = next(r for r in rows if r['run_uid'] == uid)
    if int(item['rep']) == 1:
        if ly_do not in ('doi_chung_K', 'mat_dau'):
            return f'{uid}: K khoi 1 (order {item["order"]}): so chinh tu chuoi day du (day_du, doi_chung_K / mat_dau)'
        if ly_do == 'doi_chung_K':
            import s05_final_scoring as scoring
            f = scoring.fast_source(diem_nhanh) if diem_nhanh else None
            if f is not None and f['kind'] == 'nut' and scoring.lost_track(f['data']):
                return f'{uid}: duong nhanh mat dau: --ly-do mat_dau, khong phai doi_chung_K'
            if outcome in VALID and not file_so and not fast_loss_no_track(f):
                return (f'{uid}: K khoi 1 da phan: --file-so (c7_nhanh so, K2 + K3a), tru khi --diem-nhanh la '
                        'dau ra duong nhanh hong_he_do khong do mat dau')
        return ''
    routes = {e['run_uid']: e for e in R.read_rows(os.path.join(ds, R.FINAL_ROUTE))}
    decided = k_control(plan, rows, item_of, routes, book.stopped)
    if decided is None:
        return (f'{uid}: K khoi {item["rep"]}: doi chung K khoi 1 chua quyet; cho du 12 muc K khoi 1 co so chinh '
                '(va file so) roi moi cham (S05 4.3 (2), (3))')
    if (decided == 'truot') != (ly_do == 'luat_lui'):
        return f'{uid}: doi chung K khoi 1 {decided}: ly do {ly_do} sai (truot -> luat_lui; dat -> K_dat, sat_nguong, mat_dau)'
    return ''


def route_problems(plan, rows, item_of, ds, stopped=()):
    """Verify H0 files and use the plan repetition (also for replacements) to judge K eligibility."""
    import s05_final_scoring as scoring

    by_order = {p['order']: p for p in plan}
    control_orders = {p['order'] for p in plan if int(p['rep']) == 1 and p['trajectory'].startswith('O1-K')}
    entries = R.read_rows(os.path.join(ds, R.FINAL_ROUTE))
    routes = {e['run_uid']: e for e in entries}
    problems = []
    if len(entries) != len(routes):
        problems.append(f'{R.FINAL_ROUTE}: duplicate run_uid')
    later = []
    gates = {}
    for r in rows:
        uid = r['run_uid']
        if r['run_outcome'] == 'cho_cham':
            problems.append(f'{uid}: cho cham')
            continue
        item = by_order.get(item_of.get(uid))
        e = routes.get(uid)
        if not e or not item:
            problems.append(f'{uid}: missing primary route or plan item')
            continue
        try:
            path = e['gate_file']
            if path and path not in gates:
                gates[path] = R.read_gate_file(path, allow_fake=True)
            primary = R.h0_file(r, ds) if r.get('gate_json_sha256') else ''
            verified = scoring.make_route(r, e['duong_cham'], e['ly_do'], primary, gates.get(path),
                                          e['diem_nhanh'], e['file_so'], ds)
            if any(e[k] != v for k, v in verified.items()):
                raise ValueError('primary, fast or comparison file differs from the recorded route')
        except (R.LogError, OSError, ValueError, KeyError, TypeError) as exc:
            problems.append(f'{uid}: {exc}')
            continue
        if not r['trajectory'].startswith('O1-K'):
            continue
        if item['order'] in control_orders:
            if (e['duong_cham'] != 'day_du' or not r.get('gate_json_sha256')
                    or e['ly_do'] not in ('doi_chung_K', 'mat_dau')):
                problems.append(f'{uid}: K block 1 needs the full H0 score (day_du)')
            elif e['ly_do'] == 'doi_chung_K' and r['run_outcome'] in VALID and not e['file_so']:
                try:
                    f = scoring.fast_source(e['diem_nhanh']) if e['diem_nhanh'] else None
                    if f is not None and f['sha'] != e['nhanh_sha256']:
                        f = None
                    if not fast_loss_no_track(f):
                        raise ValueError('not a fast output hong_he_do without tracking loss')
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    problems.append(f'{uid}: K block 1 judged without its c7_nhanh so file: --diem-nhanh {exc} '
                                    '(S05 4.3 (2))')
        else:
            later.append((uid, e))
    for uid, e in later:
        # Comparisons finished later cannot retroactively license a fast primary.
        decided = k_control(plan, rows, item_of, routes, stopped, before=e['cham_luc'])
        if decided is None:
            problems.append(f'{uid}: K block 2-5 graded before the K control of block 1 was decided')
        elif decided == 'truot' and e['ly_do'] != 'luat_lui':
            problems.append(f'{uid}: K block 2-5 needs day_du (luat_lui); K block 1 not passed')
        elif decided == 'dat' and e['ly_do'] not in ('K_dat', 'sat_nguong', 'mat_dau'):
            problems.append(f'{uid}: K block 1 passed; check primary route')
    return problems


def seed_problems(plan, rows, item_of, ds):
    """KS3-6: the noise seed of every HIL run read from its score file (imu_noise.seed) against its plan item."""
    by_order = {p['order']: p for p in plan}
    out = []
    for r in rows:
        uid = r.get('run_uid', '?')
        p = by_order.get(item_of.get(uid))
        if p is None or p.get('noise_seed', '') == '':
            continue
        want = int(p['noise_seed'])
        if not r.get('gate_json_sha256'):
            if r.get('run_outcome') in VALID:
                out.append(f'{uid}: judged HIL run without a score file (gate_json_sha256): its noise seed (planned '
                           f'{want}) cannot be checked (KS3-6)')
            continue
        try:
            score, _ = R.read_json_sha(R.h0_file(r, ds), f'run {uid} score')
        except R.LogError as exc:
            out.append(f'{uid}: noise seed not checked: {exc} (KS3-6)')
            continue
        noise = score.get('imu_noise') if isinstance(score, dict) else None
        if not isinstance(noise, dict):
            out.append(f'{uid}: the score file has no imu_noise: the noise model was off (S05 4.6 v3.5: on)')
        elif noise.get('seed') != want:
            out.append(f"{uid}: noise seed {noise.get('seed')!r}, planned {want} for order {p['order']} "
                       f"({p['cell']} rep {p['rep']}; a replacement keeps the seed of its item, KS3-6)")
    return out


def next_item(plan, state, stopped):
    lost = [p for p in plan if state[p['order']] == 'lost' and p['cell'] not in stopped]
    if lost:
        return lost[0], True
    fresh = [p for p in plan if state[p['order']] == 'never' and p['cell'] not in stopped]
    return (fresh[0], False) if fresh else (None, False)


def describe(p, replacement):
    kind = 'LUOT THAY' if replacement else 'luot moi'
    return (f"{kind}: order {p['order']}, block {p['block']}" + (f"/{p['sub_block']}" if p['sub_block'] != '0' else '')
            + f", {p['gain_set_id']} ({p['controller']}, env {p['env']}), {p['trajectory']} @ {p['speed_mps']} m/s, "
              f"rep {p['rep']}, gain {p['gain_file']}")


def _session_dependent(rows, logged):
    """A graded floor row whose state at its choice (the in-session book of floor_book) differs from its state
    now: screened khong_hong but hong_he_do on the primary score, or the reverse; then the next item depends on
    the session it is chosen for and next needs --session."""
    for r in rows:
        if r['run_outcome'] == 'cho_cham':
            continue
        screen = r.get('sang_loc')
        if screen == R.SCREEN_LOST:
            lost_then = True
        elif screen == R.SCREEN_OK:
            lost_then = False
        else:
            lost_then = logged.get(r['run_uid'], r['run_outcome']) == LOST
        if lost_then != (r['run_outcome'] == LOST):
            return True
    return False


def cmd_next(run_dir, ds, session=''):
    info, plan = load_plan(run_dir)
    if R._load_open(ds) is not None:
        print('a run is open (rq3_open_run.json): end it with rq3_log.py end first')
        return 1
    tun, rows, logged = final_rows(ds, info)
    if info['platform'] == 'real':
        if not session and _session_dependent(rows, logged):
            print('next --session <buoi sap chay>: a graded run has another state in its own session than after '
                  '(screened khong_hong but hong_he_do on the primary score, or the reverse); name the session '
                  'the proposed run would start in (S05 4.6: such a replacement belongs to the next session)')
            return 2
        choosing = choosing_at(ds, session) if session else None
        book, urgent, problems, item_of = replay_floor(plan, rows, logged, choosing)
        choices = floor_choices(plan, book, urgent)
        item = next(iter(choices), None)
        lost_uid, stopped = book.lost_uid, book.stopped
        repl = item is not None and book.state[item['order']] == 'lost'
        waiting = [r['run_uid'] + (f" (sang loc {r['sang_loc']})" if r.get('sang_loc') else '')
                   for r in rows if r['run_outcome'] == 'cho_cham']
        if waiting:
            print('cho cham:', ', '.join(waiting))
            if not item and 'cho_cham' in book.state.values():
                print('khoi con cho cham chua sang loc: rq3_log.py sang-loc hay cham truoc khi doi controller')
                return 1
    else:
        state, problems, lost_uid, stopped, _ = replay_checked(plan, rows, tun, info, logged)
        item, repl = next_item(plan, state, stopped)
    for p in problems:
        print('PROBLEM', p)
    if item is None:
        print('plan finished: no planned run left' + (f'; stopped cells: {sorted(stopped)}' if stopped else ''))
        return 1 if problems else 0
    if rows:
        try:
            was = controller_of(owner_of_row(rows[-1]))
        except (R.LogError, IndexError):
            was = None
        if was and was != item['controller']:
            print(f"doi binary ESP32: {was} -> {item['controller']} (env {item['env']})")
    print(describe(item, repl) + (f", replaces_run_uid {lost_uid[item['order']]}" if repl else ''))
    if item.get('noise_seed', '') != '':                   # KS3-6
        print(f"run_hil.py --seed {item['noise_seed']}   (IMU noise seed of order {item['order']}, rep {item['rep']}; "
              'S05 6.3' + (', the seed of the run it replaces)' if repl else ')'))
    return 1 if problems else 0


def cmd_check(run_dir, ds):
    info, plan = load_plan(run_dir)
    tun, rows, logged = final_rows(ds, info)
    problems = []
    try:
        R.check_finals(tun, R.floor_pending(ds))
    except R.LogError as exc:
        problems.append(f'rq3_log: {exc}')
    state, more, _, stopped, item_of = replay_checked(plan, rows, tun, info, logged)
    problems += more
    problems += seed_problems(plan, rows, item_of, ds)
    confirmed = stopped                    # HIL: the book is the confirmed set (no in-session screening)
    if info['platform'] == 'real':
        problems += route_problems(plan, rows, item_of, ds, stopped)
        routes = {e['run_uid']: e for e in R.read_rows(os.path.join(ds, R.FINAL_ROUTE))}
        control = {p['order'] for p in plan if int(p['rep']) == 1 and p['trajectory'].startswith('O1-K')}
        lost = [u for u, order in item_of.items() if order in control and routes.get(u, {}).get('ly_do') == 'mat_dau']
        print(f'K khoi 1 mat dau: {len(lost)}', ', '.join(lost))
        import s05_final_scoring as scoring
        no_pair = []
        for u, order in item_of.items():
            e = routes.get(u)
            if order not in control or not e or e['file_so'] or not e['diem_nhanh']:
                continue
            try:
                f = scoring.fast_source(e['diem_nhanh'])
            except (OSError, ValueError):
                continue
            if f is not None and f['sha'] == e['nhanh_sha256'] and fast_loss_no_track(f):
                no_pair.append(u)
        print(f'K khoi 1 duong nhanh hong_he_do khong do mat dau (khong co cap so): {len(no_pair)}',
              ', '.join(no_pair))
        try:                                # KC1-3: 'khong thu du luot' and the counts on confirmed losses only
            confirmed = stopped_cells(tun, info, R.floor_pending(ds))
        except R.LogError as exc:
            problems.append(f'rq3_log: {exc}')
        history = [r['run_uid'] for r in tun if R.floor_final(r) and r.get(R.FLOOR_HISTORY)]
        print(f'lich su (S05 4.6 v3.59, sau mau cua muc): {len(history)}', ', '.join(history))

    done = sum(1 for v in state.values() if v == 'done')
    skipped = [p for p in plan if state[p['order']] != 'done' and p['cell'] in confirmed]
    left = [p for p in plan if state[p['order']] != 'done' and p['cell'] not in confirmed]
    print(f'{info["platform"]}: {done}/{len(plan)} planned runs done, {len(left)} left, '
          f'{len(skipped)} dropped in stopped cells')
    for c in sorted(confirmed):
        print(f'khong thu du luot: {c} (S05 4.6, {R.FINAL_LOST_N} lost runs in a row)')
    for p in problems:
        print('PROBLEM', p)
    return 1 if problems else 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.encode('ascii', 'replace').decode(),
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('plan')
    p.add_argument('--platform', choices=tuple(STAGE), required=True)
    p.add_argument('--xep', choices=XEP, default='khoi_con', help='khoi_con (chosen, Liam 30/11) or tron')
    p.add_argument('--seed-file')
    p.add_argument('--seed-key', help=f'optional; must be the key of --platform {SEED_KEY}')
    p.add_argument('--trial', action='store_true', help='tool test only: --order-seed allowed, trial: true')
    p.add_argument('--order-seed', type=int)
    p.add_argument('--init-pid', required=True, help='<RQ2-INIT-PID/id>=<gain file>')
    p.add_argument('--init-ladrc', required=True, help='<RQ2-INIT-LADRC/id>=<gain file>')
    p.add_argument('--out', required=True)
    for name in ('next', 'check'):
        q = sub.add_parser(name)
        q.add_argument('run_dir')
    sub.choices['next'].add_argument('--session', default='', help='the session the proposed run would start '
                                     '(floor: required when an in-session state differs from its later one)')
    for q in (p, sub.choices['next'], sub.choices['check']):
        q.add_argument('--dataset', default=os.environ.get('RQ3_DATASET', R.DEFAULT_DATASET))
    a = ap.parse_args(argv)
    code = 2
    try:
        if a.cmd == 'plan':
            if a.trial:
                if a.order_seed is None or a.seed_file or a.seed_key:
                    raise PlanError('--trial takes --order-seed only (no --seed-file / --seed-key)')
                if not 0 <= a.order_seed < 2 ** 32:
                    raise PlanError('--order-seed in [0, 2**32)')
                seed, src = a.order_seed, dict(order_seed='--order-seed (trial)')
            else:
                if a.order_seed is not None:
                    raise PlanError('--order-seed only with --trial: the seed comes from the lock dossier (S05 6.3)')
                if a.xep != 'khoi_con':
                    raise PlanError('--xep tron only with --trial: the session order is khoi_con (Liam 30/11; KS2-7)')
                if not a.seed_file:
                    raise PlanError('--seed-file is required (the lock dossier)')
                key = a.seed_key or SEED_KEY[a.platform]
                if key != SEED_KEY[a.platform]:
                    raise PlanError(f'--seed-key {key} does not match --platform {a.platform}: '
                                    f'the seed of that platform is {SEED_KEY[a.platform]} (KS2-7)')
                seed, sha = read_seed(a.seed_file, key)
                src = dict(file=a.seed_file.replace('\\', '/'), key=key, sha256=sha)
            sets = gain_sets(a.dataset, a.init_pid, a.init_ladrc)
            rows, info = write_plan(a.out, a.platform, sets, seed, src, a.xep, a.trial)
            print(f"plan {a.platform} xep {a.xep}: {len(rows)} runs, seed {seed}, ke_hoach.csv {info['ke_hoach_sha256']}")
            code = 0
        elif a.cmd == 'next':
            code = cmd_next(a.run_dir, a.dataset, a.session)
        else:
            code = cmd_check(a.run_dir, a.dataset)
    except (PlanError, R.LogError, OSError, ValueError, KeyError) as exc:
        print('ERROR', exc)
        code = 2
    print(f'#ket_qua,ma={code}')
    return code


if __name__ == '__main__':
    sys.exit(main())
