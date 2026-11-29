"""
s02_plan.py: spec S02 group A on HIL or the car: the run list (runs.csv frame) in block order with the test
order drawn from a seed, and a check of the filled-in runs.csv.

Design: 03_CODE/docs/2026-11-15_Thiet_ke_CODE_S02_v1.md (repo luan van) section 12; Liam 15/11, CODE_S02
local_ff3bd6e3, "Gom theo dieu kien (Recommended)"; spec S02 v1.10 P2-2 (Thu tu), P2-4, P2-5 (Khoi), P2-6
(runs.csv), P2-7 (A-S after the S05 final check).

    python tools/s02_plan.py plan --platform hil|real --order-seed N --out <run_dir>
                                  [--controllers PID,LADRC] [--reps 5] [--with-strafe] [--prep-s 3] [--trial]
    python tools/s02_plan.py check <run_dir> [--trial]

plan: a block is one controller x one condition (floor or lifted) x one repetition (P2-5). Blocks grouped by
condition (Liam 15/11): S02 v1.22 P2-2 "Thu tu" (Liam 29/11 at CODE "Doi: ke banh truoc (Recommended)", at
THESIS "Duyet, ap v1.22"; HIL and the car): every lifted block of the N repetitions runs first, then every floor
block (before v1.22: floor first). The order is fixed, not an option; it goes into s02_plan.json (conditions)
and check rebuilds the plan with it (a manifest without the key is from before v1.22: floor,lifted). Inside a
condition, repetition 1..N, and the two controllers alternate, the first one switching with the
repetition (rep 1: PID, LADRC; rep 2: LADRC, PID; ...). The tests of a block are shuffled by one
numpy default_rng(order_seed) stream, drawn block after block in this order. seed = noise_seed = the
repetition (S02 v1.4). A-S1, A-S2 only with --with-strafe. Each change of block is a change of ESP32 binary
(env column: P2-2 floor and lifted binaries). Writes <run_dir>/runs.csv (never over an existing file) and
<run_dir>/s02_plan.json (arguments, seed, the block list); meta.yaml stays the operator's (order_seed goes
there, P2-2).
  runs.csv columns: run_id, block, order_in_block, platform, controller, condition, test_id, speed_mps, rep,
  seed, noise_seed, env, command, file, then for the operator: v_batt_start, v_batt_end (REAL), aborted,
  result, reason, cause_group. tools/s02_metrics.py reads run_id, platform, controller, test_id, speed_mps,
  rep, file, aborted.
check (S2P1-8, -9, -14, Codex round 1): every row has result completed | broken | replaced; replaced needs
cause_group 1, 2 or 3 (the closed list of external causes, P2-5) and a later row of the same cell (test x
controller x repetition, rep as a number); broken needs a reason; aborted rows are not completed; per cell
exactly one completed or broken row, and with s02_plan.json in the folder every planned cell and no other
(the N runs are fixed, a broken run is not re-run, P2-4). Battery (REAL, P2-5): each block has the rest
voltage before its first and after its last run; a sag > 0.3 V needs block_status battery_rerun on every row
of the block and a later block of the same condition, repetition and controller; battery_rerun rows stay as
history and are not counted (tools/s02_metrics.py skips them, and replaced rows). Codex round 2: the main
numbers need s02_plan.json and repetitions exactly 1..5 (S2P1-8; another N only with plan --trial, checked
with check --trial); battery_rerun only on a REAL block whose own rest voltages sagged > 0.3 V, compared as
decimals of the written values (12.4 -> 12.1 is not over), and the later block runs every test of it again
(S2P2-3, S2P2-4); a completed run has missing_pct 0..100 and gen_pause_n >= 0 filled in (S2P1-14). Codex round 1
of v3 (S2M1-6): every row of a block has the same platform, controller, condition and repetition, the rows of a
block are together, each test belongs to its condition; with s02_plan.json each planned block keeps its key and a
row for every planned test, and a later block (not planned) has the key of a planned block and only its tests;
S2M2-3: planned blocks in the planned order; S2M3-2: inside a planned block the tests in the planned order, a test
run early allowed only as a replaced row (a wrong test run by mistake), re-runs of a passed test allowed.
S02 v1.17 P2-5 (Liam 17/11, CODE_S02 "Nhanh nho sau khi gop", "Them kiem nhom 1"; design section 40): the operator
copies the s02_metrics r_reason into reason; a run replaced for clock_sync_failed or camera_lost (measuring system
fault) needs cause_group 1; 3 runs in a row of one test and one controller replaced for clock_sync_failed -> stop
that test and tell Liam.
S02 v1.24 P2-5, P2-6 (Liam 29/11 at CODE, "lai lai ca khoi di"; Sol S2C-5, S2C2-7): a block stopped part way that
cannot finish in its session (incident, out of time, charging) has block_status interrupted on every row and is run
again whole in a later session; the runs it made stay as history (not counted), its runs not started keep an empty
result after its last run with a result, and its rest voltage before is needed (after: when measured). A re-run
block (of a battery_rerun or interrupted block) writes the number of the block it runs again in rerun_of_block;
planned blocks and replacement blocks leave it empty. Each battery_rerun or interrupted block has exactly one re-run
block, after it, with its key and every test of it; a re-run keeps the test order of the block it runs again (the
planned order; a re-run of a replacement block: that block's order), a replacement block has no order rule. A
runs.csv planned before v1.24 has no rerun_of_block column: read as empty (a re-run then needs the column).
Prints the problems; exit 0 none, 1 some, 2 error.
"""
import argparse
import csv
import json
import hashlib
import os
import re
import sys
from decimal import Decimal, InvalidOperation

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'rpi5'))
from trajectory_pub import GROUP_A, LIFTED_TESTS  # noqa: E402

FLOOR = ('A-L1', 'A-L2', 'A-C1', 'A-C2', 'A-F1', 'A-F2')
STRAFE = ('A-S1', 'A-S2')
ENV = {('PID', 'floor'): 'esp32-s3-devkitc-1', ('LADRC', 'floor'): 'ladrc',
       ('PID', 'lifted'): 'wheels_lifted', ('LADRC', 'lifted'): 'ladrc_wheels_lifted'}   # AGV platformio.ini
COLUMNS = ['run_id', 'block', 'order_in_block', 'platform', 'controller', 'condition', 'test_id', 'speed_mps',
           'rep', 'seed', 'noise_seed', 'env', 'command', 'file',
           'v_batt_start', 'v_batt_end', 'block_status', 'aborted', 'result', 'reason', 'cause_group',
           'missing_pct', 'gen_pause_n',          # S2P1-14: P2-6 missing_pct, generation pauses
           'rerun_of_block']                      # S02 v1.24 P2-6: the block a re-run block runs again
RERUN_COL = 'rerun_of_block'
OPTIONAL_COLUMNS = (RERUN_COL,)                # a runs.csv planned before v1.24 (S02/2026-11-30_run01): read as empty
RESULTS = ('completed', 'broken', 'replaced')
BLOCK_STATUS = ('', 'ok', 'battery_rerun', 'interrupted')   # S2P1-9: battery sagged > 0.3 V; v1.24: stopped part way
HIST_STATUS = ('battery_rerun', 'interrupted')              # blocks run again whole, their rows history (P2-5)
NOT_STARTED_EMPTY = ('v_batt_start', 'aborted', 'reason', 'cause_group', 'missing_pct', 'gen_pause_n')   # S2C3-3
SAG_MAX_V = Decimal('0.3')                     # P2-5; compared as decimals of the written values (S2P2-4)
REPS_MAIN = 5                                  # P2-4: 5 runs per cell; another N only as a declared trial (S2P1-8)
HIL_ARGS = '--ground traction --mu 0.436 --imu-noise 20'     # S02 P2-2: traction, mu_hd 0.436, IMU 20 Hz
CONDITIONS = ('lifted', 'floor')               # S02 v1.22 P2-2 "Thu tu": lifted blocks first, then floor
CONDITIONS_PRE_V122 = ('floor', 'lifted')      # manifests written before v1.22 have no conditions key


def _conditions(conditions):
    """The two conditions in run order: floor and lifted, each once (a list, tuple or 'a,b' string).
    S2K-5 (Sol round 1): another type (null, a number, a list of non-strings) is a ValueError, not a traceback."""
    items = conditions.split(',') if isinstance(conditions, str) else conditions
    if not isinstance(items, (list, tuple)) or not all(isinstance(x, str) for x in items):
        raise ValueError(f'conditions {conditions!r}: floor and lifted, each once')
    c = tuple(x.strip() for x in items)
    if sorted(c) != ['floor', 'lifted']:
        raise ValueError(f'conditions {",".join(c)}: floor and lifted, each once')
    return c


def blocks(controllers, reps, conditions=CONDITIONS):
    """[(condition, rep, controller)] in run order (module docstring)."""
    out = []
    for cond in _conditions(conditions):
        for rep in range(1, reps + 1):
            order = controllers if rep % 2 == 1 else controllers[::-1]
            out += [(cond, rep, c) for c in order]
    return out


def command(platform, test_id, run_id, rep, prep_s):
    if platform == 'hil':
        return (f'--run {run_id}="--test {test_id} --s02-prep {prep_s:g} {HIL_ARGS} --seed {rep}"')
    return f'python rpi5/s02_sender.py --ip <IP xe> --test {test_id} --prep-s {prep_s:g}' + (
        ' --allow-strafe' if test_id in STRAFE else '')


def plan(platform, controllers, reps, order_seed, with_strafe=False, prep_s=3.0, trial=False, conditions=CONDITIONS):
    """runs.csv rows and the block list. reps other than REPS_MAIN only with trial (S2P1-8, Codex round 2).
    conditions: the run order of the two conditions; S02 v1.22 is CONDITIONS, another order only to rebuild a
    manifest written before v1.22 (module docstring)."""
    if reps != REPS_MAIN and not trial:
        raise ValueError(f'--reps {reps}: the main numbers have {REPS_MAIN} runs per cell (P2-4); a trial with '
                         'another N needs --trial')
    if platform not in ('hil', 'real'):
        raise ValueError(f'--platform {platform}: hil or real (SIM orders its runs itself)')
    if sorted(controllers) != ['LADRC', 'PID']:
        raise ValueError(f'--controllers {controllers}: PID and LADRC (S02 P2-2)')
    if _conditions(conditions) != CONDITIONS and not trial:
        # S2K-1 (Sol round 1): from Python too, a main-number plan is in the v1.22 order only
        raise ValueError(f'conditions {",".join(_conditions(conditions))}: S02 v1.22 P2-2 runs '
                         f'{",".join(CONDITIONS)}; another order only with trial (rebuilding an old manifest)')
    rng = np.random.default_rng(order_seed)
    tests = {'floor': list(FLOOR) + (list(STRAFE) if with_strafe else []), 'lifted': list(LIFTED_TESTS)}
    rows, blist = [], []
    for b, (cond, rep, ctrl) in enumerate(blocks(controllers, reps, conditions), start=1):
        order = list(tests[cond])
        rng.shuffle(order)
        blist.append(dict(block=b, condition=cond, rep=rep, controller=ctrl, env=ENV[(ctrl, cond)], tests=order))
        for i, tid in enumerate(order, start=1):
            run_id = f'{tid}_{ctrl}_r{rep}'
            rows.append(dict(run_id=run_id, block=b, order_in_block=i, platform=platform, controller=ctrl,
                             condition=cond, test_id=tid, speed_mps=GROUP_A[tid].v, rep=rep, seed=rep,
                             noise_seed=rep if platform == 'hil' else '', env=ENV[(ctrl, cond)],
                             command=command(platform, tid, run_id, rep, prep_s),
                             file=('pi/' if platform == 'hil' else 'logs/') + f'{run_id}.csv',
                             v_batt_start='', v_batt_end='', block_status='', aborted='', result='', reason='',
                             cause_group='', missing_pct='', gen_pause_n='', rerun_of_block=''))
    return rows, blist


def _num(x):
    try:
        v = float(str(x).strip())
    except ValueError:
        return None
    return v if v == v and abs(v) != float('inf') else None     # S2P3-5: inf, 1e309 are not numbers here


def _dec(x):
    """The written value as a Decimal (12.4 - 12.1 is exactly 0.3, S2P2-4), None if not a finite number."""
    try:
        v = Decimal(str(x).strip())
    except InvalidOperation:
        return None
    return v if v.is_finite() else None


def _volts(rs):
    v0 = next((_dec(r['v_batt_start']) for r in rs if _dec(r['v_batt_start']) is not None), None)
    v1 = next((_dec(r['v_batt_end']) for r in reversed(rs) if _dec(r['v_batt_end']) is not None), None)
    return v0, v1


def _block_problems(rows, blocks, planned, rer=None):
    """S2M1-6 (Codex round 1 of v3; S2P3-4): a block is one platform x one controller x one condition x one
    repetition on every row, not only the first (P2-5 "Khoi"); its rows are together in runs.csv; each test belongs
    to the row's condition; with s02_plan.json, a planned block keeps its controller, condition, repetition and a row
    for every planned test of it (a test moved to another block is refused), and a block not in the plan (a later
    block: battery re-run, replacement runs) has the key of a planned block and only its tests. rer: {re-run block:
    the block it runs again} (_rerun_map, S02 v1.24 P2-6)."""
    out = []
    cond_tests = {'floor': set(FLOOR) | set(STRAFE), 'lifted': set(LIFTED_TESTS)}
    idx = {}
    for i, r in enumerate(rows):
        idx.setdefault(r['block'].strip(), []).append(i)
    key = {}
    for b, rs in blocks.items():
        ix = idx[b]
        if ix != list(range(ix[0], ix[-1] + 1)):
            out.append(f'block {b}: its rows are not together in runs.csv (lines {[i + 2 for i in ix]}; P2-5)')
        ks = {(r['platform'].strip().lower(), r['controller'].strip(), r['condition'].strip(), r['_rep']) for r in rs}
        if len(ks) > 1:
            out.append(f'block {b}: rows of {len(ks)} (platform, controller, condition, rep) {sorted(ks, key=str)}: '
                       'one block is one controller x one condition x one repetition (P2-5)')
        key[b] = (rs[0]['controller'].strip(), rs[0]['condition'].strip(), rs[0]['_rep'])
    for i, r in enumerate(rows, start=2):
        if r['test_id'].strip() not in cond_tests.get(r['condition'].strip(), set()):
            out.append(f'line {i} {r["run_id"]}: test {r["test_id"]!r} is not a {r["condition"]!r} test')
    if planned is None:
        return out
    pb = {str(bl['block']).strip(): bl for bl in planned}
    pkey = {b: (bl['controller'], bl['condition'], int(bl['rep'])) for b, bl in pb.items()}
    for b, rs in blocks.items():
        tests = [r['test_id'].strip() for r in rs]
        if b in pb:
            bl = pb[b]
            if key[b] != pkey[b]:
                out.append(f'block {b}: {key[b]} in runs.csv, {pkey[b]} in s02_plan.json')
            extra, miss = set(tests) - set(bl['tests']), set(bl['tests']) - set(tests)
            if extra:
                out.append(f'block {b}: tests {sorted(extra)} not planned in this block (s02_plan.json)')
            if miss:
                out.append(f'block {b}: planned tests {sorted(miss)} have no row in this block')
        else:
            same = [b2 for b2, k in pkey.items() if k == key[b]]
            if not same:
                out.append(f'block {b}: not in s02_plan.json and no planned block {key[b]}')
            elif not set(tests) <= set(pb[same[0]]['tests']):
                out.append(f'block {b}: tests {sorted(set(tests) - set(pb[same[0]]["tests"]))} not in the planned '
                           f'block {same[0]} {key[b]}')
    for b in pb:
        if b not in blocks:
            out.append(f'block {b}: planned (s02_plan.json), no row in runs.csv')
    # S2M2-3 (Codex round 2 of v3): the planned blocks run in the planned order (S02 v1.22 P2-2 "Thu tu": lifted
    # before floor, the order written in s02_plan.json; controllers alternating), and inside a planned block the
    # first run of each test in the planned order; later rows (a replacement in the same block, a later block) do
    # not count for the order
    seen = [b for b in dict.fromkeys(r['block'].strip() for r in rows) if b in pb]
    want = [str(bl['block']).strip() for bl in planned if str(bl['block']).strip() in blocks]
    if seen != want:
        out.append(f'planned blocks run in the order {seen}, planned {want} (P2-2)')
    # S2K-2 (Sol round 1): every block, a later one too (battery re-run, replacements), keeps the condition order of
    # the plan: no block of the first condition after a block of the second (P2-2 "Thu tu": every lifted block
    # first, then every floor block; P2-5: remaining blocks in the planned order)
    corder = list(dict.fromkeys(c for c in (bl.get('condition') for bl in planned) if isinstance(c, str)))
    # S2K2-3 (Sol round 2): a condition of another type in the manifest is not an order (reported elsewhere)
    last = None
    for b in dict.fromkeys(r['block'].strip() for r in rows):
        c = key[b][1]
        if c not in corder:
            continue
        if last is not None and corder.index(c) < corder.index(last[1]):
            out.append(f'block {b} ({c}) runs after block {last[0]} ({last[1]}): every {corder[0]} block runs '
                       f'before every {corder[-1]} block (P2-2)')
            break
        if last is None or corder.index(c) > corder.index(last[1]):
            last = (b, c)
    # S2M3-2 (Codex round 3 of v3): walk the block with a pointer to the next planned test: that test's row (even
    # one replaced later) moves the pointer; a test already passed is a re-run (replacement), allowed; a test not yet
    # due is allowed only as a replaced row (a wrong test run by mistake, P2-5 group 3), else the order is wrong
    # S2K2-1 (Sol round 2; THESIS 29/11, reading of v1.22 P2-5): a later block with the key of a battery_rerun
    # block is that block run again, so the same walk with the planned order of the original block; a later block
    # of replacement runs only has to hold tests of its block (checked above), no order rule
    # S02 v1.24 P2-6 (S2C2-7, replaces the S2C-3 guess by key): a re-run block names the block it runs again
    # (rerun_of_block) and keeps its test order: the planned order of a planned block, through a chain of re-runs,
    # or the order of a replacement block; a replacement block (the column empty) has no order rule
    rer = rer or {}

    def order_of(x):
        if x in pb:
            return list(pb[x]['tests'])
        if x in rer:
            return order_of(rer[x])
        return list(dict.fromkeys(r['test_id'].strip() for r in blocks[x]))

    for b, rs in blocks.items():
        if b in pb:
            plan_t = list(pb[b]['tests'])
        elif b in rer:
            plan_t = order_of(rer[b])
        else:
            continue
        i = 0
        for r in rs:
            t = r['test_id'].strip()
            if t not in plan_t:
                continue
            k = plan_t.index(t)
            if k == i:
                i += 1
                while i < len(plan_t) and plan_t[i] not in {x['test_id'].strip() for x in rs}:
                    i += 1                                   # a planned test with no row is reported above
            elif k > i and not (r['result'].strip() == 'replaced' and (r['cause_group'] or '').strip() == '3'):
                # S2K-6 (Sol round 1): a test run early is kept only as a wrong test run by mistake, group 3 (P2-5)
                out.append(f"block {b}: {r['run_id']} ({t}) runs before {plan_t[i]} (planned order {plan_t}; P2-2)")
                break
    # S2C3-1 (Sol round 3 of this branch): a re-run standing for the planned block P runs before every planned block
    # after P (P2-5: the remaining blocks in the planned order), however it was found (a re-run written late)
    ppos = {str(bl['block']).strip(): k for k, bl in enumerate(planned)}
    for b in blocks:
        p = _root(rer[b], pb, rer) if b in rer else None
        if p is None:
            continue
        q = next((x for x in blocks if x in ppos and ppos[x] > ppos[p] and idx[x][0] < idx[b][0]), None)
        if q is not None:
            out.append(f'block {b}: the re-run of block {rer[b]} runs after planned block {q} (the remaining blocks '
                       'in the planned order, P2-5)')
    return out


SYSTEM_FAULTS = ('clock_sync_failed', 'camera_lost')    # s02_metrics r_reason of a measuring system fault (P2-5)
SYNC_FAIL_STOP = 3                                       # S02 v1.17 P2-5: runs in a row before the test stops


def _system_fault(r):
    """The measuring system fault of a row's reason (the s02_metrics r_reason copied by the operator, case and
    leading spaces ignored), or ''."""
    why = r['reason'].strip().lower()
    return next((f for f in SYSTEM_FAULTS if why.startswith(f)), '')


def _not_started(r):
    """A run not started of an interrupted block (S02 v1.24): its result empty."""
    return r['block_status'].strip() == 'interrupted' and not (r['result'] or '').strip()


def _sync_fail_streaks(rows):
    """S02 v1.17 P2-5 (Liam 17/11, CODE_S02): SYNC_FAIL_STOP runs in a row of one test and one controller (rows of
    the pair in file order, across repetitions, a battery_rerun block included: its video was matched all the same)
    replaced for clock_sync_failed: the test stops and Liam is told (the fault is then in the clock matching, not in
    the run). Any other row of the pair resets the count."""
    out, run = [], {}
    for i, r in enumerate(rows, start=2):
        if _not_started(r):                           # S2C3-4 (Sol round 3): not a run, no reset
            continue
        pair = (r['test_id'].strip(), r['controller'].strip())
        if r['result'].strip() == 'replaced' and _system_fault(r) == 'clock_sync_failed':
            run.setdefault(pair, []).append(i)
            if len(run[pair]) == SYNC_FAIL_STOP:
                out.append(f'{pair[0]} {pair[1]}: {SYNC_FAIL_STOP} runs in a row replaced for clock_sync_failed '
                           f'(lines {run[pair]}): stop this test and tell Liam (S02 v1.17 P2-5)')
        else:
            run[pair] = []
    return out


def _root(b, pb, rer):
    """The planned block a block b stands for: b itself (planned), or through rerun_of_block (a re-run of a re-run
    ... of a planned block); None for a replacement block or a re-run of one (S2C3-1, S2C3-2, Sol round 3)."""
    while b not in pb and b in rer:
        b = rer[b]
    return b if b in pb else None


def _rerun_map(blocks, key, planned):
    """S02 v1.24 P2-6 (S2C2-7): (rer {re-run block R: the block X it runs again}, by_origin {X: [R, ...]},
    problems) from rerun_of_block. R is a later block (not planned) with one value on every row; X a block before R
    with the key of R whose rows are all battery_rerun or all interrupted. blocks: block -> rows in file order; key:
    block -> (controller, condition, rep); planned: the s02_plan.json blocks or None."""
    pb = {str(bl.get('block')).strip() for bl in planned} if planned is not None else set()
    pos = {b: k for k, b in enumerate(blocks)}
    rer, by, out = {}, {}, []
    for b, rs in blocks.items():
        vals = {(r.get(RERUN_COL) or '').strip() for r in rs}
        if len(vals) > 1:
            out.append(f'block {b}: {RERUN_COL} {sorted(vals)} differs between its rows (one value per block, P2-6)')
            continue
        x = vals.pop()
        if not x:
            continue
        if b in pb:
            out.append(f'block {b}: a planned block with {RERUN_COL} {x} (only a re-run block writes it, P2-6)')
        elif x not in blocks or pos[x] >= pos[b]:
            out.append(f'block {b}: {RERUN_COL} {x} is not a block before it in runs.csv (P2-6)')
        elif key[x] != key[b]:
            out.append(f'block {b}: {RERUN_COL} {x}, but block {x} is {key[x]}, this block {key[b]} (same key, P2-5)')
        elif {r['block_status'].strip() for r in blocks[x]} not in ({'battery_rerun'}, {'interrupted'}):
            out.append(f'block {b}: {RERUN_COL} {x}, but block {x} is not battery_rerun or interrupted: only such a '
                       'block is run again (P2-5); a replacement block leaves the column empty')
        else:
            rer[b] = x
            by.setdefault(x, []).append(b)
    for x, rs in by.items():
        if len(rs) > 1:
            out.append(f'block {x}: run again by {len(rs)} blocks {rs}: one whole block (P2-5)')
    return rer, by, out


def _hashable(k):
    return all(isinstance(x, (str, int)) or x is None for x in k)


def pham_vi(rows, planned, den_khoi):
    """Scope of a check or score after one session (den_khoi = N), one entry per row: None = in scope (planned blocks
    1..N and later blocks with the key of one of them), 'sau' = a planned block after N, 'sau_khoa' = a later block
    with the key of a planned block after N, 'ngoai_plan' = a later block with the key of no planned block (S2C2-5,
    check reports it). s02_metrics --den-khoi uses the same scope (S2C-2). Rows are read with .get (S2C2-6: a
    runs.csv without a column is reported by check, not raised here)."""
    bad = [k for k, bl in enumerate(planned) if not isinstance(bl, dict) or _num(bl.get('block')) is None]
    if bad:                                           # S2C3-7 (Sol round 3): the scope cannot be placed
        raise ValueError(f's02_plan.json: planned blocks {bad[:5]} (list index) have no block number')
    pb = {str(bl.get('block')).strip(): bl for bl in planned}
    late = {b for b, bl in pb.items() if int(bl['block']) > den_khoi}
    late_keys, keys = set(), set()
    for b, bl in pb.items():
        rep = _num(bl.get('rep'))
        k = (bl.get('controller'), bl.get('condition'), int(rep) if rep is not None and rep == int(rep) else None)
        if _hashable(k):                              # S2C-6: a manifest of another type is reported elsewhere
            keys.add(k)
            if b in late:
                late_keys.add(k)
    out = []
    for r in rows:
        b = (r.get('block') or '').strip()
        if b in late:
            out.append('sau')
            continue
        if b in pb:
            out.append(None)
            continue
        v = _num(r.get('rep'))
        k = ((r.get('controller') or '').strip(), (r.get('condition') or '').strip(),
             int(v) if v is not None and v == int(v) else None)
        out.append('sau_khoa' if k in late_keys else None if k in keys else 'ngoai_plan')
    return out


def _partial(rows, planned, den_khoi):
    """(rows to check, planned blocks to check, problems) of a check after one session (den_khoi = N): the
    planned blocks 1..N have run (with their later blocks: battery re-run, replacements), the planned blocks after N
    not yet: their rows have nothing filled in, and no later block has the key of one of them (CODE 29/11, Devin S02
    (c) CAN QUYET 1: check and score after each session, only the blocks that ran)."""
    out = []
    pb = {str(bl['block']).strip(): bl for bl in planned}
    top = max(int(bl['block']) for bl in planned)
    if not 1 <= den_khoi <= top:
        return rows, planned, [f'--den-khoi {den_khoi}: the plan has blocks 1..{top}']
    late = {b for b, bl in pb.items() if int(bl['block']) > den_khoi}
    keep = []
    filled = ('v_batt_start', 'v_batt_end', 'block_status', 'aborted', 'result', 'reason', 'cause_group',
              'missing_pct', 'gen_pause_n', RERUN_COL)
    for i, (r, sc) in enumerate(zip(rows, pham_vi(rows, planned, den_khoi)), start=2):
        b = r['block'].strip()
        if sc == 'sau':
            if any((r.get(c) or '').strip() for c in filled):
                out.append(f'line {i} {r["run_id"]}: block {b} is after --den-khoi {den_khoi} but has results')
            continue
        if sc == 'sau_khoa':
            out.append(f'line {i} {r["run_id"]}: block {b} has the key of a block after --den-khoi {den_khoi}')
            continue
        keep.append(r)
    return keep, [bl for bl in planned if str(bl['block']).strip() not in late], out


def _late_ran(rows, blocks, bkey, planned, full, rer):
    """S2C2-2 (Sol round 2 of this branch; P2-2, P2-5): work left for a later session is due only while it can still
    run in order. Returns why(block, battery): why it no longer can, or ''. battery (a battery_rerun block waiting for
    its re-run): a planned block after its own (a later block: after the planned block of its key) has a result, or a
    block of a later condition has one; a replaced run waiting for its later run (battery False): a block of a later
    condition has a result (replacement blocks of one condition have no order rule). rows, blocks, bkey: as in check;
    planned: the planned blocks 1..N; full: the whole plan (its condition order); rer: _rerun_map. S2C3-2 (Sol round 3):
    the planned rule only for a block standing for a planned block (_root); a replacement block, or a re-run of one,
    keeps the condition order only."""
    ppos = {str(bl.get('block')).strip(): k for k, bl in enumerate(planned)}
    corder = list(dict.fromkeys(c for c in (bl.get('condition') for bl in full) if isinstance(c, str)))
    ran = {b: any((x['result'] or '').strip() for x in rs) for b, rs in blocks.items()}

    def why(b, battery):
        if battery:
            o = _root(b, ppos, rer)
            if o is not None:
                b2 = next((p for p in ppos if ppos[p] > ppos[o] and ran.get(p)), None)
                if b2 is not None:
                    return f'planned block {b2} after it already ran'
        c = bkey[b][1]
        if c in corder:
            b2 = next((x for x in blocks if ran[x] and bkey[x][1] in corder
                       and corder.index(bkey[x][1]) > corder.index(c)), None)
            if b2 is not None:
                return f'a {bkey[b2][1]} block already ran (block {b2})'
        return ''
    return why


V_START = (Decimal('12.1'), Decimal('12.6'))  # P2-5: a REAL block starts only at a rest voltage in 12.1..12.6 V


def check(rows, planned=None, n_reps=None, den_khoi=None, pending=None):
    """Problems of a filled-in runs.csv (module docstring). planned: the s02_plan.json block list, when the
    folder has it: the exact set of cells (test x controller x repetition) the session must cover. n_reps: the
    planned repetitions must be exactly 1..n_reps (main numbers: REPS_MAIN; None for a declared trial).
    den_khoi: check after one session, only the planned blocks 1..den_khoi (_partial); None: the whole plan.
    pending: a list that gets the work left for a later session (den_khoi only, S2C-5): a battery_rerun block
    without its re-run yet, a replaced run without its later run yet; these are not problems then."""
    out = []
    pend = pending if pending is not None else []
    if not rows:
        return ['runs.csv has no row']
    miss = [c for c in COLUMNS if c not in rows[0] and c not in OPTIONAL_COLUMNS]
    if miss:
        return [f'runs.csv lacks columns {miss}']
    full = planned
    if planned is not None:
        # S2C3-7 (Sol round 3 of this branch): every planned block has a block number and a repetition, or the plan
        # cannot place the rows (and --den-khoi its scope)
        bad = [k for k, bl in enumerate(planned) if not isinstance(bl, dict) or _num(bl.get('block')) is None
               or _num(bl.get('rep')) is None]
        if bad:
            return out + [f's02_plan.json: planned blocks {bad[:5]} (list index) have no block number or repetition']
    if den_khoi is not None:
        if planned is None:
            return ['--den-khoi needs s02_plan.json (the planned blocks)']
        rows, planned, part = _partial(rows, planned, den_khoi)
        out += part
        if not rows:
            return out + [f'no row of the blocks 1..{den_khoi}']
    # repetitions as numbers (S2P1-8: "1" and "01" are one cell)
    for i, r in enumerate(rows, start=2):
        v = _num(r['rep'])
        ok = v is not None and v == int(v) and v >= 1
        if not ok:
            out.append(f'line {i} {r["run_id"]}: rep {r["rep"]!r} is not a repetition number')
        r['_rep'] = int(v) if ok else None
        if r['block_status'].strip() not in BLOCK_STATUS:
            out.append(f'line {i} {r["run_id"]}: block_status {r["block_status"]!r} not in {BLOCK_STATUS}')
    # battery per block (S2P1-9, P2-5): rest voltage before the first and after the last run of the block
    blocks = {}
    for r in rows:
        blocks.setdefault(r['block'].strip(), []).append(r)
    bkey = {b: (rs[0]['controller'].strip(), rs[0]['condition'].strip(), rs[0]['_rep']) for b, rs in blocks.items()}
    rer, by_origin, rp = _rerun_map(blocks, bkey, planned)
    out += rp
    out += _block_problems(rows, blocks, planned, rer)
    pend_cells = set()
    late_ran = _late_ran(rows, blocks, bkey, planned, full, rer) if den_khoi is not None else None
    for b, rs in blocks.items():
        st = {r['block_status'].strip() for r in rs}
        for hs in HIST_STATUS:
            if hs in st and st != {hs}:
                out.append(f'block {b}: {hs} on some rows only {sorted(st)}')
        real = rs[0]['platform'].strip().lower() == 'real'
        v0, v1 = _volts(rs) if real else (None, None)
        sagged = v0 is not None and v1 is not None and v0 - v1 > SAG_MAX_V
        if st == {'battery_rerun'} and not sagged:
            # S2P2-3 (Codex round 2): only a block whose own rest voltages sagged > 0.3 V may be set aside
            why = 'not a REAL block' if not real else f'{v0} -> {v1} V'
            out.append(f'block {b}: battery_rerun without its own sag > {SAG_MAX_V} V ({why}; P2-5)')
        if st in ({'battery_rerun'}, {'interrupted'}):
            hs = next(iter(st))
            key = (rs[0]['condition'], rs[0]['_rep'], rs[0]['controller'])
            tests = {r['test_id'] for r in rs}
            # S2P2-3, S2P3-4: one whole later block of the key runs every test of b again (its own battery checked as
            # a block, so small blocks cannot cover the tests); S02 v1.24 P2-6: the block naming b in rerun_of_block
            rbs = by_origin.get(b, [])
            if not rbs:
                why = late_ran(b, True) if den_khoi is not None else None
                if why:
                    # S2C2-2 (Sol round 2 of this branch): a later block already ran, so the re-run can no longer run
                    # in the planned order (P2-2, P2-5): not work left for a later session
                    out.append(f'block {b}: {hs}, its re-run of {key} is still due but {why} (P2-2, P2-5)')
                elif den_khoi is not None:
                    pend.append(f'block {b}: {hs}, its re-run of {key} is due in a later session (P2-5)')
                    pend_cells |= {(t, rs[0]['controller'], rs[0]['_rep']) for t in tests}
                else:
                    hint = '' if RERUN_COL in rows[0] else (f'; runs.csv has no {RERUN_COL} column: add the '
                                                             f'{RERUN_COL} column (S02 v1.24)')
                    out.append(f'block {b}: {hs} but no later block of {key} with {RERUN_COL} {b} (P2-5, P2-6{hint})')
            else:
                again = {x['test_id'] for x in blocks[rbs[0]]}
                if not tests <= again:
                    out.append(f'block {b}: the re-run block {rbs[0]} of {key} does not run again '
                               f'{sorted(tests - again)} (one whole block, P2-5)')
                if again - tests:                     # S2C3-5 (Sol round 3): the same tests, no other
                    out.append(f'block {b}: the re-run block {rbs[0]} of {key} runs {sorted(again - tests)} not in it '
                               '(the whole block again, its tests only, P2-5)')
        if not real:
            continue
        if st == {'interrupted'}:
            # S02 v1.24 P2-5: stopped part way, the rest voltage after may not have been measured
            if v0 is None:
                out.append(f'block {b}: rest voltage before the block missing (P2-5)')
            elif not V_START[0] <= v0 <= V_START[1]:
                out.append(f'block {b}: rest voltage {v0} V before the block, outside {V_START[0]}..{V_START[1]} V '
                           '(P2-5)')
            continue
        if v0 is None or v1 is None:
            out.append(f'block {b}: rest voltage before / after the block missing (P2-5)')
        elif not V_START[0] <= v0 <= V_START[1]:
            # S2C-8 (Sol round 1 of this branch): P2-5 starts a block only at a rest voltage in 12.1..12.6 V
            out.append(f'block {b}: rest voltage {v0} V before the block, outside {V_START[0]}..{V_START[1]} V (P2-5)')
        elif sagged and st != {'battery_rerun'}:
            out.append(f'block {b}: battery sagged {v0 - v1} V > {SAG_MAX_V} V: mark the block battery_rerun '
                       'and run it again (P2-5)')
    # runs (P2-4, P2-5): outside battery_rerun blocks, each cell exactly one completed or broken run
    done = {}
    live = [r for r in rows if r['block_status'].strip() not in HIST_STATUS]
    for j, r in enumerate(live):
        i = rows.index(r) + 2
        cell = (r['test_id'], r['controller'], r['_rep'])
        res = r['result'].strip()
        if res not in RESULTS:
            out.append(f'line {i} {r["run_id"]}: result {res!r} not in {RESULTS}')
            continue
        if res == 'replaced':
            if r['cause_group'].strip() not in ('1', '2', '3'):
                out.append(f'line {i} {r["run_id"]}: replaced needs cause_group 1, 2 or 3 (P2-5)')
            if not any((x['test_id'], x['controller'], x['_rep']) == cell for x in live[j + 1:]):
                why = late_ran(r['block'].strip(), False) if den_khoi is not None else None
                if why:                                   # S2C2-2: a block of a later condition already ran
                    out.append(f'line {i} {r["run_id"]}: replaced, its later run of {cell} is still due but {why} '
                               '(P2-2, P2-5)')
                elif den_khoi is not None:                # S2C-5: its later run is due in a later session
                    pend.append(f'line {i} {r["run_id"]}: replaced, its later run of {cell} is due in a later session')
                    pend_cells.add(cell)
                else:
                    out.append(f'line {i} {r["run_id"]}: replaced but no later run of {cell}')
            continue
        if res == 'broken' and not r['reason'].strip():
            out.append(f'line {i} {r["run_id"]}: broken needs a reason (P2-5)')
        if res == 'completed' and r['aborted'].strip() not in ('', '0'):
            out.append(f'line {i} {r["run_id"]}: aborted run marked completed')
        if res == 'completed':
            # S2P1-14 (Codex round 2): the P2-6 loss fields filled in (empty is not 0), finite, in range
            mp, gp = _num(r['missing_pct']), _num(r['gen_pause_n'])
            if mp is None or not 0.0 <= mp <= 100.0:
                out.append(f'line {i} {r["run_id"]}: missing_pct {r["missing_pct"]!r} not a percentage 0..100')
            if gp is None or gp != int(gp) or gp < 0:
                out.append(f'line {i} {r["run_id"]}: gen_pause_n {r["gen_pause_n"]!r} not a count >= 0')
        if cell in done:
            out.append(f'line {i} {r["run_id"]}: {cell} already has a {done[cell]} run (5 fixed runs, P2-4)')
        done[cell] = res
    # S2C-1 (Sol rounds 1, 2 of this branch): a battery_rerun history row is a run too, its result filled in;
    # S02 v1.24: an interrupted block's runs not started have an empty result, only after its last run with one
    last = {b: max((k for k, r in enumerate(rs) if (r['result'] or '').strip()), default=-1)
            for b, rs in blocks.items()}
    for i, r in enumerate(rows, start=2):
        hs = r['block_status'].strip()
        if hs not in HIST_STATUS:
            continue
        res = (r['result'] or '').strip()
        b = r['block'].strip()
        if hs == 'interrupted' and not res and blocks[b].index(r) > last[b]:
            # S2C3-3 (Sol round 3): a run not started has nothing of a run filled in (a run stopped part way is
            # broken or replaced, P2-5)
            got = [c for c in NOT_STARTED_EMPTY if (r.get(c) or '').strip() not in ('', '0' if c == 'aborted' else '')]
            if got:
                out.append(f'line {i} {r["run_id"]}: a run not started of the interrupted block {b} has '
                           f'{", ".join(got)} filled in (a run stopped part way is broken or replaced, P2-5)')
            continue
        if res in RESULTS:
            continue
        out.append(f'line {i} {r["run_id"]}: result {res!r} not in {RESULTS} (a {hs} history row, P2-5)')
    for b, rs in blocks.items():
        if {r['block_status'].strip() for r in rs} != {'interrupted'}:
            continue
        if last[b] < 0:
            out.append(f'block {b}: interrupted, but no run of it has a result (a block not started is not run '
                       'yet, P2-5)')
        elif last[b] == len(rs) - 1:
            out.append(f'block {b}: interrupted, but every run of it has a result (a whole block: rest voltage after, '
                       'P2-5)')
    # S02 v1.17 P2-5: a run replaced for a measuring system fault is group 1, on every row (S2C1-1, Codex round 1:
    # a battery_rerun block's history included); an empty or unknown group of a counted row is reported above
    # S2C2-1 (Codex round 2): cause_group read only on such a row, None (a short CSV line) as empty
    for i, r in enumerate(rows, start=2):
        if r['result'].strip() != 'replaced' or not _system_fault(r):
            continue
        g = (r['cause_group'] or '').strip()
        hist = r['block_status'].strip() in HIST_STATUS
        if g != '1' and (hist or g in ('2', '3')):
            out.append(f'line {i} {r["run_id"]}: replaced for {_system_fault(r)} needs cause_group 1 '
                       '(measuring system fault, S02 v1.17 P2-5)')
    out += _sync_fail_streaks(rows)
    if planned is not None:
        want = {(t, bl['controller'], int(bl['rep'])) for bl in planned for t in bl['tests']}
        for c in sorted(want - set(done) - pend_cells, key=str):
            out.append(f'cell {c}: planned, no completed or broken run (P2-4)')
        for c in sorted(set(done) - want, key=str):
            out.append(f'cell {c}: not in s02_plan.json')
        reps = {int(bl['rep']) for bl in full}
        if reps != set(range(1, max(reps) + 1)):
            out.append(f'planned repetitions {sorted(reps)} are not 1..N')
        elif n_reps is not None and reps != set(range(1, n_reps + 1)):
            out.append(f'planned repetitions {sorted(reps)} are not 1..{n_reps} (P2-4; a trial needs --trial)')
        if n_reps is not None:
            # S2P3-6 (Codex round 3): every planned (test, controller) has exactly the repetitions 1..n_reps
            per = {}
            for bl in full:
                for t in bl['tests']:
                    per.setdefault((t, bl['controller']), []).append(int(bl['rep']))
            for tc, rr in sorted(per.items()):
                if sorted(rr) != list(range(1, n_reps + 1)):
                    out.append(f'{tc}: planned repetitions {sorted(rr)}, not 1..{n_reps} (P2-4)')
    return out


META_SHA = re.compile(r'^\s*s02_plan_json_sha256:\s*([0-9a-fA-F]{64})\b', re.M)


def _yaml_no_dup(text):
    """yaml.safe_load that refuses a key written twice in one mapping (S2C2-3, Sol round 2 of this branch: safe_load
    keeps the later value, so a second cau_hinh.s02_plan_json_sha256 would hide the first), and a merge key (<<:
    S2C3-6, it can carry a second value too)."""
    import yaml

    class _NoDup(yaml.SafeLoader):
        def construct_mapping(self, node, deep=False):
            seen = set()
            for k, _ in node.value:
                if k.tag == 'tag:yaml.org,2002:merge':
                    # S2C3-6 (Sol round 3): a merge key can carry a second value of a key; meta.yaml needs none
                    raise yaml.constructor.ConstructorError(None, None, 'merge key << not accepted in meta.yaml',
                                                            k.start_mark)
                kv = self.construct_object(k, deep=True)
                if kv in seen:
                    raise yaml.constructor.ConstructorError(None, None, f'duplicate key {kv!r}', k.start_mark)
                seen.add(kv)
            return super().construct_mapping(node, deep=deep)

    return yaml.load(text, Loader=_NoDup)            # noqa: S506 (a SafeLoader subclass)


def _manifest_lock(run_dir, js):
    """S2K-3 (Sol rounds 1, 2): the main numbers need meta.yaml of the folder with s02_plan_json_sha256, equal to the
    sha256 of s02_plan.json as written (CRLF on the Windows laptop), or of the same bytes with LF or CRLF line ends (a
    checkout elsewhere); the manifest alone is not tamper-proof (trial flag, arguments)."""
    mp = os.path.join(run_dir, 'meta.yaml')
    if not os.path.isfile(mp):
        return ['no meta.yaml: the main numbers need it, with s02_plan_json_sha256 of s02_plan.json (S2K-3)']
    # S2C-4 (Sol round 1 of this branch): the field itself, cau_hinh.s02_plan_json_sha256, read as YAML (quoted or
    # not), never the first line that looks like it (a block scalar, a comment)
    try:
        with open(mp, encoding='utf-8') as f:
            meta = _yaml_no_dup(f.read())
    except Exception as exc:                          # noqa: BLE001 (ImportError, a YAML error: reported)
        return [f'meta.yaml cannot be read as YAML ({type(exc).__name__}: {exc})'.splitlines()[0]]
    # S2C2-4 (Sol round 2 of this branch): YAML of another type (a list, a number) is reported, not raised
    ch = meta.get('cau_hinh') if isinstance(meta, dict) else None
    val = ch.get('s02_plan_json_sha256') if isinstance(ch, dict) else None
    m = META_SHA.match(f's02_plan_json_sha256: {val}') if isinstance(val, str) else None
    if not m or len(val.strip()) != 64:
        return ['meta.yaml has no cau_hinh.s02_plan_json_sha256 (64 hex): the main numbers need it (S2K-3)']
    raw = open(js, 'rb').read()
    lf = raw.replace(b'\r\n', b'\n')
    shas = {hashlib.sha256(x).hexdigest() for x in (raw, lf, lf.replace(b'\n', b'\r\n'))}
    if m.group(1).lower() not in shas:
        return [f'meta.yaml s02_plan_json_sha256 {m.group(1)[:12]}... is not the sha256 of s02_plan.json '
                f'({hashlib.sha256(raw).hexdigest()[:12]}...): the manifest changed after it was planned (S2K-3)']
    return []


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('plan')
    p.add_argument('--platform', required=True, choices=['hil', 'real'])
    p.add_argument('--controllers', default='PID,LADRC')
    p.add_argument('--reps', type=int, default=5)
    p.add_argument('--order-seed', type=int, required=True)
    p.add_argument('--with-strafe', action='store_true', help='A-S1, A-S2 (S02 P2-7: after the S05 final check)')
    p.add_argument('--prep-s', type=float, default=3.0)
    p.add_argument('--trial', action='store_true', help=f'a trial plan (--reps other than {REPS_MAIN}): not main numbers')
    p.add_argument('--out', required=True)
    c = sub.add_parser('check')
    c.add_argument('run_dir')
    c.add_argument('--trial', action='store_true', help='check a trial folder (no plan, or a trial plan, accepted)')
    c.add_argument('--den-khoi', type=int, default=None,
                   help='check after one session: only the planned blocks 1..N (a provisional check, not the final one)')
    a = ap.parse_args(argv)
    if a.cmd == 'plan':
        path = os.path.join(a.out, 'runs.csv')
        js = os.path.join(a.out, 's02_plan.json')
        if os.path.exists(path) or os.path.exists(js):
            print(f'{a.out} already has runs.csv or s02_plan.json: use a new folder')
            return 2
        try:
            conds = ','.join(CONDITIONS)
            rows, blist = plan(a.platform, a.controllers.split(','), a.reps, a.order_seed, a.with_strafe, a.prep_s,
                               a.trial, conds)
        except ValueError as exc:
            print(exc)
            return 2
        os.makedirs(a.out, exist_ok=True)
        with open(path, 'x', newline='') as f:
            w = csv.DictWriter(f, fieldnames=COLUMNS)
            w.writeheader()
            w.writerows(rows)
        with open(js, 'x', encoding='utf-8') as f:
            json.dump(dict(argv=sys.argv, platform=a.platform, controllers=a.controllers, reps=a.reps,
                           order_seed=a.order_seed, with_strafe=a.with_strafe, prep_s=a.prep_s, trial=a.trial,
                           conditions=conds, numpy=np.__version__, blocks=blist), f, indent=1)
        print(f'{len(rows)} runs in {len(blist)} blocks, conditions {conds} -> {path}; order_seed {a.order_seed} '
              'goes into meta.yaml')
        return 0
    try:
        with open(os.path.join(a.run_dir, 'runs.csv'), newline='') as f:
            rows = list(csv.DictReader(f))
    except OSError as exc:
        print(exc)
        return 2
    planned, pre = None, []
    js = os.path.join(a.run_dir, 's02_plan.json')
    if os.path.isfile(js):
        with open(js, encoding='utf-8') as f:
            pj = json.load(f)
        planned = pj['blocks']
        if pj.get('trial') and not a.trial:
            pre.append('s02_plan.json is a trial plan: not main numbers (check --trial to check it as a trial)')
        # S2P3-6 (Codex round 3): the manifest must be the plan of its own arguments (an edited block list, e.g.
        # one cell dropped from it and from runs.csv, is refused); a manifest written before v1.22 has no
        # conditions key: floor,lifted, the only order then
        try:
            again = plan(pj['platform'], pj['controllers'].split(','), int(pj['reps']), int(pj['order_seed']),
                         bool(pj['with_strafe']), float(pj['prep_s']), trial=True,
                         conditions=pj.get('conditions', ','.join(CONDITIONS_PRE_V122)))[1]
        except (KeyError, ValueError, TypeError, AttributeError) as exc:
            again = None
            pre.append(f's02_plan.json: cannot rebuild the plan from its arguments ({exc})')
        # S2K-4 (Sol round 1): every row has the platform of the plan (a block relabelled hil on a REAL plan would
        # skip the battery check)
        plat = str(pj.get('platform', '')).strip().lower()
        # S2K2-2 (Sol round 2): a runs.csv without the column is reported by check ("lacks columns"), not here
        bad = [(i, r.get('run_id')) for i, r in enumerate(rows, start=2)
               if 'platform' in r and (r['platform'] or '').strip().lower() != plat]
        if bad:
            pre.append(f'runs.csv: {len(bad)} rows not on the platform {plat!r} of s02_plan.json (first: line '
                       f'{bad[0][0]} {bad[0][1]})')
        if again is not None and json.loads(json.dumps(again)) != planned:
            pre.append('s02_plan.json: the block list is not the plan of its own arguments (edited?)')
        conds = pj.get('conditions', ','.join(CONDITIONS_PRE_V122))
        if conds != ','.join(CONDITIONS) and not a.trial:
            pre.append(f's02_plan.json: conditions {conds}, S02 v1.22 P2-2 runs {",".join(CONDITIONS)} '
                       '(lifted blocks first): not main numbers (check --trial to check it as a trial)')
    elif a.trial:
        print('no s02_plan.json: the planned cells are not checked (trial)')
    else:
        # S2P1-8 (Codex round 2): the main numbers need the plan, or a missing cell passes
        pre.append('no s02_plan.json: the planned cells cannot be checked; main numbers need it (P2-4)')
    if not a.trial and planned is not None:
        pre += _manifest_lock(a.run_dir, js)
    pending = []
    probs = pre + check(rows, planned, None if a.trial else REPS_MAIN, a.den_khoi, pending)
    for x in pending:
        print('#cho ' + x)
    if a.den_khoi is not None:
        print(f'#den_khoi={a.den_khoi}: blocks 1..{a.den_khoi} only, a provisional check (the final check has no flag)')
    for x in probs:
        print(x)
    print(f'#ket_qua,ma={1 if probs else 0}')
    return 1 if probs else 0


if __name__ == '__main__':
    raise SystemExit(main())
