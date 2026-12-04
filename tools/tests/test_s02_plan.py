"""s02_plan.py (CODE_S02 design 12): block order grouped by condition, controllers alternating with the
first one switching per repetition, tests shuffled by the order seed, A-S only on request; the check."""
import csv
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import s02_plan as sp  # noqa: E402


def test_blocks_grouped_by_condition():
    """S02 v1.22 P2-2: every lifted block first, then every floor block."""
    b = sp.blocks(['PID', 'LADRC'], 5)
    assert len(b) == 20
    assert [x[0] for x in b] == ['lifted'] * 10 + ['floor'] * 10
    assert b[:4] == [('lifted', 1, 'PID'), ('lifted', 1, 'LADRC'), ('lifted', 2, 'LADRC'), ('lifted', 2, 'PID')]
    assert b[10:12] == [('floor', 1, 'PID'), ('floor', 1, 'LADRC')]


def test_plan_counts_and_columns():
    rows, blist = sp.plan('real', ['PID', 'LADRC'], 5, 42)
    assert len(rows) == 5 * 2 * (6 + 3)                 # A-S held back: 6 floor + 3 lifted tests
    assert not any(r['test_id'].startswith('A-S') for r in rows)
    assert all(list(r) == sp.COLUMNS for r in rows)
    assert all(r['block_status'] == '' and r['missing_pct'] == '' for r in rows)
    assert {r['env'] for r in rows if r['condition'] == 'lifted'} == {'wheels_lifted', 'ladrc_wheels_lifted'}
    assert all(r['seed'] == r['rep'] for r in rows)
    assert len({r['run_id'] for r in rows}) == len(rows)
    rows2, _ = sp.plan('real', ['PID', 'LADRC'], 5, 42, with_strafe=True)
    assert sum(r['test_id'].startswith('A-S') for r in rows2) == 20


def test_order_is_from_the_seed():
    a = [r['test_id'] for r in sp.plan('hil', ['PID', 'LADRC'], 5, 1)[0]]
    b = [r['test_id'] for r in sp.plan('hil', ['PID', 'LADRC'], 5, 1)[0]]
    c = [r['test_id'] for r in sp.plan('hil', ['PID', 'LADRC'], 5, 2)[0]]
    assert a == b and a != c
    first = sp.plan('hil', ['PID', 'LADRC'], 5, 1)[1]
    assert len({tuple(x['tests']) for x in first if x['condition'] == 'floor'}) > 1    # not one order for all


def test_commands():
    rows, _ = sp.plan('hil', ['PID', 'LADRC'], 1, 3, trial=True)
    r = next(x for x in rows if x['test_id'] == 'A-K2' and x['controller'] == 'PID')
    assert r['command'] == '--run A-K2_PID_r1="--test A-K2 --s02-prep 3 --ground traction --mu 0.436 --imu-noise 20 --seed 1"'
    assert r['file'] == 'pi/A-K2_PID_r1.csv' and r['noise_seed'] == 1
    rows, _ = sp.plan('real', ['PID', 'LADRC'], 1, 3, with_strafe=True, trial=True)
    r = next(x for x in rows if x['test_id'] == 'A-S1')
    assert r['command'].endswith('--test A-S1 --prep-s 3 --allow-strafe')


def test_refuses_sim_and_other_controllers():
    with pytest.raises(ValueError):
        sp.plan('sim', ['PID', 'LADRC'], 5, 1)
    with pytest.raises(ValueError):
        sp.plan('hil', ['PID'], 5, 1)


def _rows(*specs, platform='real', block='1', v=('12.4', '12.3'), rerun_of=''):
    base = next(r for r in sp.plan(platform, ['PID', 'LADRC'], 1, 3, trial=True)[0] if r['condition'] == 'floor')
    out = []
    for tid, rep, res, cause, reason in specs:
        r = dict(base, test_id=tid, rep=str(rep), result=res, cause_group=cause, reason=reason, block=block,
                 missing_pct='0.1', gen_pause_n='0', rerun_of_block=rerun_of)
        out.append({k: str(x) for k, x in r.items()})
    out[0]['v_batt_start'], out[-1]['v_batt_end'] = v
    return out


def test_check():
    ok = _rows(('A-L1', 1, 'replaced', '1', 'camera lost'), ('A-L1', 1, 'completed', '', ''),
               ('A-L2', 1, 'broken', '', 'controller'))
    assert sp.check(ok) == []
    assert any('cause_group' in p for p in sp.check(_rows(('A-L1', 1, 'replaced', '', 'x'), ('A-L1', 1, 'completed', '', ''))))
    assert any('no later run' in p for p in sp.check(_rows(('A-L1', 1, 'replaced', '2', 'x'))))
    assert any('needs a reason' in p for p in sp.check(_rows(('A-L1', 1, 'broken', '', ''))))
    assert any('already has' in p for p in sp.check(_rows(('A-L1', 1, 'broken', '', 'c'), ('A-L1', 1, 'completed', '', ''))))
    assert any('not in' in p for p in sp.check(_rows(('A-L1', 1, '', '', ''))))


def test_check_rep_is_a_number():
    """S2P1-8: "1" and "01" are one cell."""
    rows = _rows(('A-L1', 1, 'broken', '', 'c'), ('A-L1', '01', 'completed', '', ''))
    assert any('already has' in p for p in sp.check(rows))
    assert any('not a repetition' in p for p in sp.check(_rows(('A-L1', 'x', 'completed', '', ''))))


def test_check_against_the_plan(tmp_path):
    """S2P1-8: with s02_plan.json, every planned cell exactly once and no other; reps 1..N."""
    rows, blocks = sp.plan('hil', ['PID', 'LADRC'], 2, 7, trial=True)
    full = [{k: str(x) for k, x in dict(r, result='completed', missing_pct='0', gen_pause_n='0').items()}
            for r in rows]
    assert sp.check([dict(r) for r in full], blocks) == []
    assert any('planned, no completed' in p for p in sp.check([dict(r) for r in full[1:]], blocks))
    extra = [dict(r) for r in full] + [dict(full[0], rep='3', run_id='x')]
    assert any('not in s02_plan.json' in p for p in sp.check(extra, blocks))
    rows6, blocks6 = sp.plan('hil', ['PID', 'LADRC'], 6, 7, trial=True)
    bad = [b for b in blocks6 if b['rep'] != 4]
    assert any('not 1..N' in p for p in sp.check([{k: str(x) for k, x in dict(r, result='completed').items()}
                                                  for r in rows6 if r['rep'] != 4], bad))



def _lock(d):
    """S2K-3: meta.yaml of the folder with the sha256 of s02_plan.json (the main numbers need it)."""
    import hashlib
    sha = hashlib.sha256((d / 's02_plan.json').read_bytes()).hexdigest()
    (d / 'meta.yaml').write_text(f'spec: S02\ncau_hinh:\n  s02_plan_json_sha256: {sha}   # thu\n', encoding='utf-8')

def _filled(rows):
    return [{k: str(x) for k, x in dict(r, result='completed', missing_pct='0', gen_pause_n='0').items()}
            for r in rows]


def test_main_numbers_need_five_reps_and_the_plan(tmp_path):
    """S2P1-8 (Codex round 2): a plan of another N than 5 only as a declared trial; check of the main numbers
    refuses a 6-repetition plan and a folder without s02_plan.json."""
    with pytest.raises(ValueError):
        sp.plan('hil', ['PID', 'LADRC'], 6, 7)
    rows6, blocks6 = sp.plan('hil', ['PID', 'LADRC'], 6, 7, trial=True)
    assert any('not 1..5' in p for p in sp.check(_filled(rows6), blocks6, sp.REPS_MAIN))
    assert sp.check(_filled(rows6), blocks6, None) == []
    rows5, blocks5 = sp.plan('hil', ['PID', 'LADRC'], 5, 7)
    assert sp.check(_filled(rows5), blocks5, sp.REPS_MAIN) == []
    d = tmp_path / 'nojson'
    d.mkdir()
    with open(d / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=sp.COLUMNS)
        w.writeheader()
        w.writerows(_filled(rows5[:1]))
    assert sp.main(['check', str(d)]) == 1
    assert sp.main(['check', str(d), '--trial']) == 0
    t = tmp_path / 'trial'
    assert sp.main(['plan', '--platform', 'hil', '--order-seed', '5', '--reps', '2', '--out', str(t)]) == 2
    assert sp.main(['plan', '--platform', 'hil', '--order-seed', '5', '--reps', '2', '--trial', '--out', str(t)]) == 0
    with open(t / 'runs.csv', newline='') as f:
        rr = [dict(r, result='completed', missing_pct='0', gen_pause_n='0') for r in csv.DictReader(f)]
    with open(t / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=sp.COLUMNS)
        w.writeheader()
        w.writerows(rr)
    assert sp.main(['check', str(t)]) == 1                   # a trial plan is not main numbers
    assert sp.main(['check', str(t), '--trial']) == 0
    t5 = tmp_path / 'trial5'                                 # a trial plan of 5 repetitions: the flag alone
    assert sp.main(['plan', '--platform', 'hil', '--order-seed', '5', '--trial', '--out', str(t5)]) == 0
    with open(t5 / 'runs.csv', newline='') as f:
        rr = [dict(r, result='completed', missing_pct='0', gen_pause_n='0') for r in csv.DictReader(f)]
    with open(t5 / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=sp.COLUMNS)
        w.writeheader()
        w.writerows(rr)
    assert sp.main(['check', str(t5)]) == 1 and sp.main(['check', str(t5), '--trial']) == 0


def test_completed_needs_the_loss_fields():
    """S2P1-14 (Codex round 2): a completed run has missing_pct 0..100 and gen_pause_n >= 0; empty is not 0."""
    base = _rows(('A-L1', 1, 'completed', '', ''))
    assert sp.check([dict(r) for r in base]) == []
    for mp, gp in (('', '0'), ('nan', '0'), ('-1', '0'), ('0.2', ''), ('0.2', '1.5'), ('0.2', '-1')):
        rows = [dict(base[0], missing_pct=mp, gen_pause_n=gp)]
        assert sp.check(rows), (mp, gp)
    assert sp.check([dict(base[0], result='broken', reason='controller', missing_pct='')]) == []


def test_check_battery_block():
    """S2P1-9 (P2-5): a sag > 0.3 V needs the block marked battery_rerun and a later block run again; the old
    rows are history, not counted."""
    sag = _rows(('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''), v=('12.4', '12.0'))
    assert any('battery sagged' in p for p in sp.check(sag))
    old = [dict(r, block_status='battery_rerun') for r in sag]
    assert any('no later block' in p for p in sp.check([dict(r) for r in old]))
    new = _rows(('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''), block='2', rerun_of='1')
    assert sp.check([dict(r) for r in old] + new) == []
    assert any('rest voltage' in p for p in sp.check(_rows(('A-L1', 1, 'completed', '', ''), v=('', ''))))


def test_battery_rerun_needs_its_own_sag():
    """S2P2-3 (Codex round 2): a block without a sag > 0.3 V (here 12.4 -> 12.3 V, with a broken run) cannot be
    set aside as battery_rerun; nor a HIL block; the later block must run every test of it again."""
    keep = _rows(('A-L1', 1, 'broken', '', 'controller'), ('A-L2', 1, 'completed', '', ''), v=('12.4', '12.3'))
    old = [dict(r, block_status='battery_rerun') for r in keep]
    new = _rows(('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''), block='2', rerun_of='1')
    assert any('without its own sag' in p for p in sp.check(old + new))
    hil = [dict(r, block_status='battery_rerun') for r in _rows(('A-L1', 1, 'completed', '', ''), platform='hil')]
    hil_new = _rows(('A-L1', 1, 'completed', '', ''), platform='hil', block='2', rerun_of='1')
    assert any('not a REAL block' in p for p in sp.check(hil + hil_new))
    sag = [dict(r, block_status='battery_rerun') for r in
           _rows(('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''), v=('12.4', '12.0'))]
    part = _rows(('A-L1', 1, 'completed', '', ''), block='2', rerun_of='1')
    assert any('does not run again' in p for p in sp.check(sag + part))


def test_sag_of_exactly_0_3_v_is_not_over():
    """S2P2-4 (Codex round 2): 12.4 -> 12.1 V is a sag of exactly 0.3 V (not > 0.3 in float); 12.4 -> 12.09 is."""
    assert sp.check(_rows(('A-L1', 1, 'completed', '', ''), v=('12.4', '12.1'))) == []
    assert any('battery sagged' in p for p in sp.check(_rows(('A-L1', 1, 'completed', '', ''), v=('12.4', '12.09'))))


def test_columns_follow_p2_6():
    """S2P1-14: the P2-6 runs.csv fields (independent list, not COLUMNS itself)."""
    p2_6 = ['run_id', 'platform', 'controller', 'test_id', 'speed_mps', 'rep', 'seed', 'noise_seed', 'block',
            'v_batt_start', 'v_batt_end', 'result', 'reason', 'cause_group', 'missing_pct', 'gen_pause_n']
    assert all(c in sp.COLUMNS for c in p2_6)


def test_main_never_overwrites(tmp_path):
    assert sp.main(['plan', '--platform', 'hil', '--order-seed', '5', '--out', str(tmp_path)]) == 0
    with open(tmp_path / 'runs.csv', newline='') as f:
        assert len(list(csv.DictReader(f))) == 90
    assert sp.main(['plan', '--platform', 'hil', '--order-seed', '6', '--out', str(tmp_path)]) == 2


def test_metrics_skip_battery_rerun_and_replaced(tmp_path, monkeypatch):
    """S2P1-9: tools/s02_metrics.py does not score the rows of a battery_rerun block nor replaced runs (v3: they keep
    a status line)."""
    import s02_metrics
    (tmp_path / 'runs.csv').write_text(
        'run_id,platform,controller,test_id,speed_mps,rep,file,aborted,block_status,result\n'
        'a,real,PID,A-L2,0.5,1,a.csv,,battery_rerun,completed\n'
        'b,real,PID,A-L2,0.5,1,b.csv,,,replaced\n'
        'c,real,PID,A-L2,0.5,1,c.csv,,,completed\n', encoding='utf-8')
    monkeypatch.setattr(s02_metrics, 'load_log', lambda p: {})
    monkeypatch.setattr(s02_metrics, 'score_run', lambda log, tid, *a, **k: {'e_vx': 0.0})
    out = s02_metrics.run_dir_metrics(str(tmp_path))
    # CODE_S02 v3 (S02 v1.13 P2-6): every row has a line, only c is scored
    assert [(o['run_id'], o['status']) for o in out] == [('a', 'battery_rerun'), ('b', 'replaced'), ('c', 'ok')]
    assert 'e_vx' not in out[0] and 'e_vx' not in out[1] and out[2]['e_vx'] == 0.0


def test_battery_rerun_needs_one_whole_block():
    """S2P3-4 (Codex round 3): an old block (12.4 -> 12.0 V) re-run as two half blocks (12.4 -> 12.2, 12.2 -> 12.0 V)
    passes each sag rule but not the whole-block rule."""
    old = [dict(r, block_status='battery_rerun') for r in
           _rows(('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''), v=('12.4', '12.0'))]
    b = _rows(('A-L1', 1, 'completed', '', ''), block='2', v=('12.4', '12.2'), rerun_of='1')
    c = _rows(('A-L2', 1, 'completed', '', ''), block='3', v=('12.2', '12.0'))
    # v1.24: the re-run (rerun_of_block 1) must run the whole block again; block 3 is a replacement block
    assert any("the re-run block 2 of" in p and "does not run again ['A-L2']" in p for p in sp.check(old + b + c))
    whole = _rows(('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''), block='2', v=('12.4', '12.2'),
                  rerun_of='1')
    assert sp.check(old + whole) == []


@pytest.mark.parametrize('bad', ['inf', '-inf', '1e309'])
def test_loss_fields_infinite_are_problems_not_errors(bad):
    """S2P3-5 (Codex round 3): inf or an overflowing number is a reported problem, not an exception."""
    base = _rows(('A-L1', 1, 'completed', '', ''))
    assert sp.check([dict(base[0], gen_pause_n=bad)])
    assert sp.check([dict(base[0], missing_pct=bad)])


def test_every_cell_has_five_reps_and_the_manifest_is_its_plan(tmp_path):
    """S2P3-6 (Codex round 3): drop A-L1/PID/rep 5 from the manifest and from runs.csv: the reps of the whole
    manifest are still 1..5 but that cell has 4; and the CLI rebuilds the plan from the manifest's arguments."""
    rows, blocks = sp.plan('hil', ['PID', 'LADRC'], 5, 7)
    cut = [dict(bl, tests=[t for t in bl['tests'] if not (t == 'A-L1' and bl['controller'] == 'PID' and bl['rep'] == 5)])
           for bl in blocks]
    keep = [r for r in rows if not (r['test_id'] == 'A-L1' and r['controller'] == 'PID' and r['rep'] == 5)]
    probs = sp.check(_filled(keep), cut, sp.REPS_MAIN)
    assert any("('A-L1', 'PID'): planned repetitions [1, 2, 3, 4]" in p for p in probs)
    assert sp.main(['plan', '--platform', 'hil', '--order-seed', '7', '--out', str(tmp_path)]) == 0
    _lock(tmp_path)
    import json
    js = tmp_path / 's02_plan.json'
    pj = json.loads(js.read_text(encoding='utf-8'))
    with open(tmp_path / 'runs.csv', newline='') as f:
        rr = [dict(r, result='completed', missing_pct='0', gen_pause_n='0') for r in csv.DictReader(f)]
    def write(rows_):
        with open(tmp_path / 'runs.csv', 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=sp.COLUMNS)
            w.writeheader()
            w.writerows(rows_)
    write(rr)
    assert sp.main(['check', str(tmp_path)]) == 0
    pj['blocks'][0]['tests'] = pj['blocks'][0]['tests'][1:]           # edited manifest, one cell gone
    gone = pj['blocks'][0]['tests'] and blocks[0]['tests'][0]
    js.write_text(json.dumps(pj), encoding='utf-8')
    write([r for r in rr if not (r['block'] == '1' and r['test_id'] == gone)])
    assert sp.main(['check', str(tmp_path)]) == 1
    pj = json.loads(json.dumps(blocks))                                # a test order not from the seed: same cells
    pj[0]['tests'] = pj[0]['tests'][::-1]
    js.write_text(json.dumps(dict(json.loads(js.read_text(encoding='utf-8')), blocks=pj)), encoding='utf-8')
    write(rr)
    p = sp.check(_filled(rows), pj, sp.REPS_MAIN)                    # every cell still once; only the order
    assert len(p) == 1 and p[0].startswith('block 1: ') and 'runs before' in p[0], p   # (S2M2-3) differs
    assert sp.main(['check', str(tmp_path)]) == 1                       # but not the plan of its order_seed


def test_blocks_are_whole_together_and_follow_the_plan():
    """S2M1-6 (Codex round 1 of v3, S2P3-4): a test moved out of its planned block into a later block (the cell still
    has one live run and reps 1..5), a block mixing conditions, a test of another condition, a block split in two
    places of runs.csv: each is a problem; a replacement run in a later block of the same key is not."""
    rows, blocks = sp.plan('real', ['PID', 'LADRC'], 5, 7)
    full = _filled(rows)
    for b in {r['block'] for r in full}:
        rs = [r for r in full if r['block'] == b]
        rs[0]['v_batt_start'], rs[-1]['v_batt_end'] = '12.4', '12.3'
    F = str(next(bl['block'] for bl in blocks if bl['condition'] == 'floor'))   # first floor block (11, v1.22)
    assert F == '11' and str(blocks[0]['block']) == '1' and blocks[0]['condition'] == 'lifted'

    def with_later(moved):
        out = [dict(r) for r in full]
        i = next(j for j, r in enumerate(out) if r['block'] == F)
        out[i]['result'], out[i]['cause_group'], out[i]['reason'] = 'replaced', '3', 'operator'
        later = [dict(out[i], block='21', result='completed', cause_group='', reason='', run_id='again')]
        if moved is not None:
            k = next(j for j, r in enumerate(out) if r['test_id'] == 'A-K1' and r['controller'] == 'PID'
                     and r['rep'] == '1')
            later.append(dict(out.pop(k), block='21', **moved))
        later[0]['v_batt_start'], later[-1]['v_batt_end'] = '12.4', '12.3'
        return out + later
    assert sp.check(with_later(None), blocks, sp.REPS_MAIN) == []
    p = sp.check(with_later({}), blocks, sp.REPS_MAIN)                  # A-K1 moved, its row still 'lifted'
    assert any(x.startswith('block 21: rows of 2') for x in p), p
    assert any("planned tests ['A-K1'] have no row" in x for x in p), p
    p = sp.check(with_later(dict(condition='floor')), blocks, sp.REPS_MAIN)   # its condition edited to floor
    assert any("test 'A-K1' is not a 'floor' test" in x for x in p), p
    assert any("planned tests ['A-K1'] have no row" in x for x in p), p
    split = [dict(r) for r in full]
    k = max(j for j, r in enumerate(split) if r['block'] == '2')
    split.append(split.pop(k))
    assert any(x.startswith('block 2: its rows are not together') for x in sp.check(split, blocks, sp.REPS_MAIN))
    other = [dict(r) for r in full]
    other[0]['controller'] = 'LADRC'                                    # one row of block 1 with the other controller
    assert any(x.startswith('block 1: rows of 2') for x in sp.check(other, blocks, sp.REPS_MAIN))
    p = sp.check(with_later({}), blocks, sp.REPS_MAIN)
    assert any(f"block 21: tests ['A-K1'] not in the planned block {F}" in x for x in p), p
    into = [dict(r) for r in full]                                       # A-K1 moved into planned floor block F
    k = next(j for j, r in enumerate(into) if r['test_id'] == 'A-K1' and r['controller'] == 'PID' and r['rep'] == '1')
    row = dict(into.pop(k), block=F, condition='floor')
    into.insert(next(j for j, r in enumerate(into) if r['block'] == F) + 1, row)
    assert any(f"block {F}: tests ['A-K1'] not planned in this block" in x for x in sp.check(into, blocks, sp.REPS_MAIN))
    swap = [dict(r, controller='LADRC') if r['block'] == F else dict(r) for r in full]   # whole block relabelled
    assert any(x.startswith(f"block {F}: ('LADRC', 'floor', 1) in runs.csv, ('PID', 'floor', 1) in s02_plan.json")
               for x in sp.check(swap, blocks, sp.REPS_MAIN))
    f0 = next(r for r in full if r['block'] == F)
    later6 = [dict(r) for r in full] + [dict(f0, block='21', rep='6', run_id='x6')]   # a later block, no plan
    assert any(x.startswith("block 21: not in s02_plan.json and no planned block ('PID', 'floor', 6)")
               for x in sp.check(later6, blocks, sp.REPS_MAIN))
    floor_first = ([dict(r) for r in full if r['block'] == F] + [dict(r) for r in full if r['block'] != F])
    assert any(x.startswith('planned blocks run in the order') for x in sp.check(floor_first, blocks, sp.REPS_MAIN))
    swapped = [dict(r) for r in full]                                    # S2M2-3: two tests of block 1 swapped
    i = [k for k, r in enumerate(swapped) if r['block'] == '1'][:2]
    swapped[i[0]], swapped[i[1]] = swapped[i[1]], swapped[i[0]]
    assert any(x.startswith('block 1: ') and 'runs before' in x for x in sp.check(swapped, blocks, sp.REPS_MAIN))
    # S2M3-2: a wrong test run first by mistake, replaced (group 3), then the planned order: allowed; the first test
    # failed by an operator error and replaced at the end of the block: allowed
    b1 = [k for k, r in enumerate(full) if r['block'] == '1']
    t0, t1 = full[b1[0]]['test_id'], full[b1[1]]['test_id']
    wrong = dict(full[b1[1]], result='replaced', cause_group='3', reason='wrong test run', run_id='mistake')
    mis = [dict(r) for r in full]
    mis.insert(b1[0], wrong)
    assert sp.check(mis, blocks, sp.REPS_MAIN) == [], sp.check(mis, blocks, sp.REPS_MAIN)
    late = [dict(r) for r in full]
    late[b1[0]] = dict(late[b1[0]], result='replaced', cause_group='3', reason='operator error')
    late.insert(b1[-1] + 1, dict(full[b1[0]], run_id='again'))
    assert sp.check(late, blocks, sp.REPS_MAIN) == [], sp.check(late, blocks, sp.REPS_MAIN)
    early_done = [dict(r) for r in full]                                 # run early and kept: wrong order
    early_done.insert(b1[0], dict(full[b1[1]], run_id='early'))
    assert any('early (' + t1 + ') runs before ' + t0 in x for x in sp.check(early_done, blocks, sp.REPS_MAIN))
    gone = [dict(r) for r in full if r['block'] != '3']
    assert any(x == 'block 3: planned (s02_plan.json), no row in runs.csv' for x in sp.check(gone, blocks, sp.REPS_MAIN))


CSF = 'clock_sync_failed (corr 0.71 < 0.90)'


def test_three_clock_sync_failed_in_a_row_stop_the_test():
    """S02 v1.17 P2-5 (Liam 17/11, CODE_S02 'Nhanh nho sau khi gop', 'Them kiem nhom 1'): 3 runs in a row of one
    test and one controller replaced for clock_sync_failed -> stop the test, tell Liam."""
    two = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''))
    assert sp.check(two) == []
    three = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', 'Clock_sync_failed (edges_not_covered)'),
                  ('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''))
    p = [x for x in sp.check(three) if 'clock_sync_failed' in x]
    assert len(p) == 1 and 'stop' in p[0] and 'Liam' in p[0] and 'lines [2, 3, 4]' in p[0]
    # across repetitions of the same test and controller (rows in file order), the other tests in between do not reset
    across = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''))[:1] + \
        _rows(('A-L2', 1, 'completed', '', ''))[:1] + \
        _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''))
    for r in across:
        r['v_batt_start'] = r['v_batt_end'] = '12.4'
    assert any('stop' in x and 'A-L1' in x for x in sp.check(across))


def test_another_run_of_the_pair_resets_the_count():
    reset = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF),
                  ('A-L1', 1, 'replaced', '1', 'camera_lost'), ('A-L1', 1, 'replaced', '1', CSF),
                  ('A-L1', 1, 'completed', '', ''))
    assert not any('stop' in x for x in sp.check(reset))
    other_ctrl = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF),
                       ('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''),
                       ('A-L1', 1, 'completed', '', ''))
    other_ctrl[1]['controller'] = other_ctrl[4]['controller'] = 'LADRC'   # PID, LADRC, PID in a row: 2 + 1, no stop
    assert not any('stop' in x for x in sp.check(other_ctrl))
    not_replaced = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF),
                         ('A-L1', 1, 'broken', '', CSF))
    assert not any('stop' in x for x in sp.check(not_replaced))


def test_measuring_system_faults_need_cause_group_1():
    for why in (CSF, 'camera_lost', ' camera_lost (2 lines)'):
        bad = _rows(('A-L1', 1, 'replaced', '2', why), ('A-L1', 1, 'completed', '', ''))
        p = sp.check(bad)
        assert len(p) == 1 and 'cause_group 1' in p[0], (why, p)
    assert sp.check(_rows(('A-L1', 1, 'replaced', '1', 'camera_lost'), ('A-L1', 1, 'completed', '', ''))) == []
    assert sp.check(_rows(('A-L1', 1, 'replaced', '3', 'wrong test run'), ('A-L1', 1, 'completed', '', ''))) == []
    empty = sp.check(_rows(('A-L1', 1, 'replaced', '', CSF), ('A-L1', 1, 'completed', '', '')))
    assert len(empty) == 1 and 'cause_group 1, 2 or 3' in empty[0]


def test_streaks_across_repetitions_and_battery_history():
    """S2C1-2 (Codex round 1): the count runs across repetitions (blocks of rep 1, 2, 3, the replacements later) and
    through a battery_rerun block's history (two there, one in the re-run block)."""
    reps = []
    for b, rep in (('1', 1), ('2', 2), ('3', 3)):
        reps += _rows(('A-L1', rep, 'replaced', '1', CSF), block=b)
    for b, rep in (('4', 1), ('5', 2), ('6', 3)):
        reps += _rows(('A-L1', rep, 'completed', '', ''), block=b)
    p = sp.check(reps)
    assert len(p) == 1 and 'stop' in p[0] and 'lines [2, 3, 4]' in p[0], p
    old = [dict(r, block_status='battery_rerun') for r in
           _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF), ('A-L2', 1, 'completed', '', ''),
                 v=('12.4', '12.0'))]
    new = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''),
                block='2', rerun_of='1')
    p = sp.check(old + new)
    assert len(p) == 1 and 'stop' in p[0] and 'lines [2, 3, 5]' in p[0], p


@pytest.mark.parametrize('end', [('completed', '', ''), ('broken', '', 'controller')])
def test_a_completed_or_broken_run_resets_before_the_next_repetition(end):
    """S2C1-3 (Codex round 1): rep 1 CSF, CSF, then its completed (or broken) run; rep 2 CSF, completed: 2 + 1, no
    stop (skipping the non-replaced rows instead of resetting would count 3)."""
    rows = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1) + end) +         _rows(('A-L1', 2, 'replaced', '1', CSF), ('A-L1', 2, 'completed', '', ''), block='2')
    assert sp.check(rows) == []


@pytest.mark.parametrize('why', [CSF, 'camera_lost'])
@pytest.mark.parametrize('group', ['2', '3', ''])
def test_group_1_also_in_a_battery_rerun_history(why, group):
    """S2C1-1 (Codex round 1): the battery_rerun rows are history, not counted, but a measuring system fault there
    still needs cause_group 1."""
    old = [dict(r, block_status='battery_rerun') for r in
           _rows(('A-L1', 1, 'replaced', group, why), ('A-L1', 1, 'completed', '', ''), v=('12.4', '12.0'))]
    new = _rows(('A-L1', 1, 'completed', '', ''), block='2', rerun_of='1')
    p = sp.check(old + new)
    assert len(p) == 1 and 'cause_group 1' in p[0] and p[0].startswith('line 2 '), p
    old[0]['cause_group'] = '1'
    assert sp.check(old + new) == []


def test_a_short_csv_line_of_a_broken_run_still_checks():
    """S2C2-1 (Codex round 2): a broken row whose CSV line ends at reason (DictReader fills None) was accepted
    before the group-1 check and must still be: the check reads cause_group only on a replaced measuring fault."""
    rows = _rows(('A-L1', 1, 'broken', '', 'controller'))
    rows[0].update(cause_group=None, missing_pct=None, gen_pause_n=None)
    assert sp.check(rows) == []
    short = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''))
    old = [dict(r, block_status='battery_rerun') for r in
           _rows(('A-L1', 1, 'replaced', '1', 'camera_lost'), ('A-L1', 1, 'completed', '', ''), v=('12.4', '12.0'))]
    old[0]['cause_group'] = None
    p = sp.check(old + _rows(('A-L1', 1, 'completed', '', ''), block='2', rerun_of='1'))
    assert len(p) == 1 and 'cause_group 1' in p[0], p
    assert sp.check(short) == []


# S02 v1.22 P2-2 "Thu tu" (Liam 29/11 at CODE "Doi: ke banh truoc (Recommended)", at THESIS "Duyet, ap v1.22"):
# lifted blocks first, then floor, on HIL and the car; manifests written before v1.22 (no conditions key) were
# floor first

def _filled_for(platform, rows):
    """Every run completed; on REAL rest voltages 12.4 -> 12.3 V on each block (check needs them, P2-5)."""
    out = _filled(rows)
    if platform == 'real':
        for b in dict.fromkeys(r['block'] for r in out):
            rs = [r for r in out if r['block'] == b]
            rs[0]['v_batt_start'], rs[-1]['v_batt_end'] = '12.4', '12.3'
    return out


def _write(path, rows_):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=sp.COLUMNS)
        w.writeheader()
        w.writerows(rows_)


def test_v122_lifted_first_and_the_pre_v122_order():
    assert sp.CONDITIONS == ('lifted', 'floor') and sp.CONDITIONS_PRE_V122 == ('floor', 'lifted')
    b = sp.blocks(['PID', 'LADRC'], 5)
    old = sp.blocks(['PID', 'LADRC'], 5, sp.CONDITIONS_PRE_V122)
    assert [x[0] for x in old] == ['floor'] * 10 + ['lifted'] * 10
    assert b == old[10:] + old[:10]                   # the same blocks inside each condition, halves swapped
    assert sp.blocks(['PID', 'LADRC'], 5, 'floor,lifted') == old


@pytest.mark.parametrize('bad', [('floor', 'floor'), ('lifted',), ('floor', 'lifted', 'floor'), 'floor,wet', ''])
def test_conditions_are_floor_and_lifted_once(bad):
    with pytest.raises(ValueError):
        sp.plan('real', ['PID', 'LADRC'], 5, 1, conditions=bad)


@pytest.mark.parametrize('platform', ['hil', 'real'])
def test_plan_lifted_first_on_hil_and_the_car(platform):
    rows, blist = sp.plan(platform, ['PID', 'LADRC'], 5, 42)
    old, _ = sp.plan(platform, ['PID', 'LADRC'], 5, 42, trial=True, conditions=sp.CONDITIONS_PRE_V122)
    assert len(rows) == 90 and len(blist) == 20
    assert [bl['block'] for bl in blist] == list(range(1, 21))
    assert [bl['condition'] for bl in blist] == ['lifted'] * 10 + ['floor'] * 10
    assert [(bl['rep'], bl['controller']) for bl in blist[:4]] == [(1, 'PID'), (1, 'LADRC'), (2, 'LADRC'), (2, 'PID')]
    assert {r['run_id'] for r in rows} == {r['run_id'] for r in old}         # the same 90 cells
    assert all(r['condition'] == 'lifted' for r in rows if r['block'] <= 10)
    assert {r['env'] for r in rows if r['block'] <= 10} == {'wheels_lifted', 'ladrc_wheels_lifted'}
    assert [r['block'] for r in rows] == sorted(r['block'] for r in rows)    # rows in block order


@pytest.mark.parametrize('platform', ['hil', 'real'])
def test_cli_writes_v122_conditions_and_check_follows_them(tmp_path, platform):
    import json
    d = tmp_path / platform
    assert sp.main(['plan', '--platform', platform, '--order-seed', '9', '--out', str(d)]) == 0
    _lock(d)
    js = d / 's02_plan.json'
    pj = json.loads(js.read_text(encoding='utf-8'))
    assert pj['conditions'] == 'lifted,floor'
    assert [bl['condition'] for bl in pj['blocks'][:10]] == ['lifted'] * 10
    with open(d / 'runs.csv', newline='') as f:
        rr = _filled_for(platform, list(csv.DictReader(f)))
    _write(d / 'runs.csv', rr)
    assert sp.main(['check', str(d)]) == 0
    # floor blocks run first (the pre-v1.22 order) against this plan: refused (S2M2-3)
    swapped = [r for r in rr if r['condition'] == 'floor'] + [r for r in rr if r['condition'] == 'lifted']
    probs = sp.check([dict(r) for r in swapped], pj['blocks'], sp.REPS_MAIN)
    assert any(p.startswith('planned blocks run in the order') for p in probs), probs
    _write(d / 'runs.csv', swapped)
    assert sp.main(['check', str(d)]) == 1
    _write(d / 'runs.csv', rr)
    js.write_text(json.dumps({k: v for k, v in pj.items() if k != 'conditions'}), encoding='utf-8')
    assert sp.main(['check', str(d)]) == 1                     # key gone: rebuilt floor first, not its plan
    js.write_text(json.dumps(dict(pj, conditions='floor,floor')), encoding='utf-8')
    assert sp.main(['check', str(d)]) == 1                     # cannot rebuild: reported, not an error
    with pytest.raises(SystemExit):                            # the order is not an option
        sp.main(['plan', '--platform', platform, '--order-seed', '9', '--conditions', 'floor,lifted',
                 '--out', str(tmp_path / 'opt')])
    assert not (tmp_path / 'opt').exists()


def test_a_pre_v122_manifest_is_not_main_numbers(tmp_path, capsys):
    """A folder planned before v1.22 (floor first, no conditions key) still rebuilds and checks as a trial, but
    is not main numbers under P2-2 v1.22; the same order written with the key is refused alike."""
    import json
    d = tmp_path / 'old'
    rows, blocks = sp.plan('hil', ['PID', 'LADRC'], 5, 9, trial=True, conditions=sp.CONDITIONS_PRE_V122)
    d.mkdir()
    _write(d / 'runs.csv', _filled_for('hil', rows))
    pj = dict(argv=[], platform='hil', controllers='PID,LADRC', reps=5, order_seed=9, with_strafe=False,
              prep_s=3.0, trial=False, numpy='x', blocks=blocks)
    (d / 's02_plan.json').write_text(json.dumps(pj), encoding='utf-8')
    capsys.readouterr()
    assert sp.main(['check', str(d)]) == 1
    out = capsys.readouterr().out
    assert 'conditions floor,lifted, S02 v1.22 P2-2 runs lifted,floor' in out
    assert 'not the plan of its own arguments' not in out          # it is the plan of its own (old) arguments
    assert sp.main(['check', str(d), '--trial']) == 0
    (d / 's02_plan.json').write_text(json.dumps(dict(pj, conditions='floor,lifted')), encoding='utf-8')
    _lock(d)                                                # S2C-7: the manifest lock passes, the order alone refuses
    capsys.readouterr()
    assert sp.main(['check', str(d)]) == 1 and sp.main(['check', str(d), '--trial']) == 0
    out = capsys.readouterr().out
    assert 'conditions floor,lifted, S02 v1.22 P2-2' in out and 'S2K-3' not in out, out


# Sol round 1 (S2K-1..7, 29/11): 03_CODE/docs/review/raw/2026-11-29_Sol_s02_plan_ke_banh_truoc/tra_loi.md

@pytest.mark.parametrize('platform', ['hil', 'real'])
def test_s2k1_main_plan_only_in_the_v122_order(platform):
    for conds in ('floor,lifted', sp.CONDITIONS_PRE_V122):
        with pytest.raises(ValueError):
            sp.plan(platform, ['PID', 'LADRC'], 5, 9, conditions=conds)
        assert sp.plan(platform, ['PID', 'LADRC'], 5, 9, trial=True, conditions=conds)[1][0]['condition'] == 'floor'


def _real_plan_dir(tmp_path, name='r'):
    import json
    d = tmp_path / name
    assert sp.main(['plan', '--platform', 'real', '--order-seed', '9', '--out', str(d)]) == 0
    _lock(d)
    pj = json.loads((d / 's02_plan.json').read_text(encoding='utf-8'))
    with open(d / 'runs.csv', newline='') as f:
        rr = _filled_for('real', list(csv.DictReader(f)))
    return d, pj, rr


def test_s2k2_a_later_block_keeps_the_condition_order(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    blocks = pj['blocks']
    b1 = [dict(r) for r in rr if r['block'] == '1']                        # lifted r1 PID
    assert b1[0]['condition'] == 'lifted'
    rerun = [dict(r, block_status='battery_rerun') for r in b1]
    rerun[-1]['v_batt_end'] = '12.0'                                       # 12.4 -> 12.0 V: sagged
    again = [dict(r, block='21', run_id=r['run_id'] + '_b', rerun_of_block='1') for r in b1]   # the whole block
    rest = [dict(r) for r in rr if r['block'] != '1']
    first_floor = next(i for i, r in enumerate(rest) if r['condition'] == 'floor')
    ok = rerun + again + rest                                              # re-run before block 2 (S2C3-1)
    assert sp.check(ok, blocks, sp.REPS_MAIN) == [], sp.check(ok, blocks, sp.REPS_MAIN)
    mid = rerun + rest[:first_floor] + again + rest[first_floor:]          # after blocks 2..10: S2C3-1 refuses
    p = sp.check(mid, blocks, sp.REPS_MAIN)
    assert any(x.startswith('block 21: the re-run of block 1 runs after planned block 2') for x in p), p
    late = rerun + rest + again                                            # re-run after every floor block
    p = sp.check(late, blocks, sp.REPS_MAIN)
    assert any(x.startswith('block 21 (lifted) runs after block 11 (floor)') for x in p), p
    # a new floor block with one replaced row before every lifted block
    f0 = next(r for r in rr if r['condition'] == 'floor')
    early = [dict(f0, block='22', result='replaced', cause_group='3', reason='operator', run_id='x')]
    p = sp.check(early + [dict(r) for r in rr], blocks, sp.REPS_MAIN)
    assert any(x.startswith('block 1 (lifted) runs after block 22 (floor)') for x in p), p


def test_s2k4_rows_on_the_platform_of_the_plan(tmp_path, capsys):
    d, pj, rr = _real_plan_dir(tmp_path)
    out = [dict(r, platform='hil', v_batt_start='', v_batt_end='') if r['block'] == '3' else dict(r) for r in rr]
    _write(d / 'runs.csv', out)
    capsys.readouterr()
    assert sp.main(['check', str(d)]) == 1
    assert "not on the platform 'real' of s02_plan.json" in capsys.readouterr().out
    _write(d / 'runs.csv', rr)
    assert sp.main(['check', str(d)]) == 0


@pytest.mark.parametrize('bad', [[None, 'floor'], 5, None, ['lifted', 7], {'a': 1}])
def test_s2k5_conditions_of_another_type_reported_not_raised(tmp_path, capsys, bad):
    import json
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', rr)
    (d / 's02_plan.json').write_text(json.dumps(dict(pj, conditions=bad)), encoding='utf-8')
    capsys.readouterr()
    for extra in ([], ['--trial']):
        assert sp.main(['check', str(d)] + extra) == 1
        assert 'cannot rebuild the plan' in capsys.readouterr().out
    with pytest.raises(ValueError):
        sp.blocks(['PID', 'LADRC'], 5, bad)


def test_s2k6_a_test_run_early_only_as_group_3():
    rows, blocks = sp.plan('real', ['PID', 'LADRC'], 5, 7)
    full = _filled_for('real', rows)
    b1 = [k for k, r in enumerate(full) if r['block'] == '1']
    t0, t1 = full[b1[0]]['test_id'], full[b1[1]]['test_id']
    for group, reason in (('1', 'camera_lost'), ('2', 'bench'), ('', 'x')):
        mis = [dict(r) for r in full]
        mis.insert(b1[0], dict(full[b1[1]], result='replaced', cause_group=group, reason=reason, run_id='early'))
        p = sp.check(mis, blocks, sp.REPS_MAIN)
        assert any('early (' + t1 + ') runs before ' + t0 in x for x in p), (group, p)
    mis = [dict(r) for r in full]
    mis.insert(b1[0], dict(full[b1[1]], result='replaced', cause_group='3', reason='wrong test', run_id='early'))
    assert sp.check(mis, blocks, sp.REPS_MAIN) == []


@pytest.mark.parametrize('platform', ['hil', 'real'])
def test_s2k7_all_twenty_block_keys(platform):
    """S2K-7: the whole block sequence, so a wrong alternation at repetition 3, 4 or 5 is caught."""
    alt = lambda rep: ['PID', 'LADRC'] if rep % 2 == 1 else ['LADRC', 'PID']    # noqa: E731
    want = [(c, rep, ctrl) for c in ('lifted', 'floor') for rep in range(1, 6) for ctrl in alt(rep)]
    assert sp.blocks(['PID', 'LADRC'], 5) == want
    _, blist = sp.plan(platform, ['PID', 'LADRC'], 5, 3)
    assert [(bl['condition'], bl['rep'], bl['controller']) for bl in blist] == want
    assert [bl['env'] for bl in blist] == [sp.ENV[(k[2], k[0])] for k in want]


def test_s2k7_test_order_inside_a_floor_block():
    rows, blocks = sp.plan('real', ['PID', 'LADRC'], 5, 7)
    full = _filled_for('real', rows)
    F = str(next(bl['block'] for bl in blocks if bl['condition'] == 'floor'))
    ix = [k for k, r in enumerate(full) if r['block'] == F]
    sw = [dict(r) for r in full]
    sw[ix[0]], sw[ix[2]] = sw[ix[2]], sw[ix[0]]
    p = sp.check(sw, blocks, sp.REPS_MAIN)
    assert any(x.startswith(f'block {F}: ') and 'runs before' in x for x in p), p


# Sol round 2 (S2K2-2, -3): 03_CODE/docs/review/raw/2026-11-29_Sol_s02_plan_ke_banh_truoc_vong2/tra_loi.md

def test_s2k2_2_no_platform_column_is_reported_not_raised(tmp_path, capsys):
    d, pj, rr = _real_plan_dir(tmp_path)
    cols = [c for c in sp.COLUMNS if c != 'platform']
    with open(d / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        w.writerows(rr)
    capsys.readouterr()
    for extra in ([], ['--trial']):
        assert sp.main(['check', str(d)] + extra) == 1
        assert 'lacks columns' in capsys.readouterr().out


@pytest.mark.parametrize('bad', [['lifted'], None, 3])
def test_s2k2_3_block_condition_of_another_type_is_reported_not_raised(tmp_path, capsys, bad):
    import json
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', rr)
    pj['blocks'][0]['condition'] = bad
    (d / 's02_plan.json').write_text(json.dumps(pj), encoding='utf-8')
    capsys.readouterr()
    for extra in ([], ['--trial']):
        assert sp.main(['check', str(d)] + extra) == 1
        assert 'not the plan of its own arguments' in capsys.readouterr().out


# CODE 29/11 (Sol rounds 1, 2 deferred S2K-3, S2K2-1; Devin S02 (c) CAN QUYET 1): branch fix/s02-check-tung-buoi

def test_s2k3_main_numbers_need_meta_yaml_with_the_manifest_sha(tmp_path, capsys):
    import json
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', rr)
    assert sp.main(['check', str(d)]) == 0
    js = d / 's02_plan.json'
    raw = js.read_bytes()
    lf = raw.replace(b'\r\n', b'\n')
    for body in (lf, lf.replace(b'\n', b'\r\n')):                  # the same manifest, LF or CRLF: passes
        js.write_bytes(body)
        assert sp.main(['check', str(d)]) == 0, body[:20]
    js.write_bytes(raw)
    js.write_text(json.dumps(dict(pj, trial=False, argv=['x'])), encoding='utf-8')   # edited (Sol S2K-3)
    capsys.readouterr()
    assert sp.main(['check', str(d)]) == 1
    assert 'the manifest changed after it was planned' in capsys.readouterr().out
    js.write_bytes(raw)
    (d / 'meta.yaml').write_text('spec: S02\n', encoding='utf-8')
    assert sp.main(['check', str(d)]) == 1
    assert 'meta.yaml has no cau_hinh.s02_plan_json_sha256' in capsys.readouterr().out
    (d / 'meta.yaml').unlink()
    assert sp.main(['check', str(d)]) == 1
    assert 'no meta.yaml' in capsys.readouterr().out
    assert sp.main(['check', str(d), '--trial']) == 0                   # a trial check does not need it


def _rerun_rows(rr, order):
    """Block 1 (lifted r1 PID) sagged 12.4 -> 12.0 V, run again as block 21 right after it, tests in `order`."""
    b1 = [dict(r) for r in rr if r['block'] == '1']
    old = [dict(r, block_status='battery_rerun') for r in b1]
    old[-1]['v_batt_end'] = '12.0'
    by = {r['test_id']: r for r in b1}
    again = [dict(by[t], block='21', run_id=by[t]['run_id'] + '_b', rerun_of_block='1') for t in order]
    again[0]['v_batt_start'], again[-1]['v_batt_end'] = '12.4', '12.3'
    for r in again[1:]:
        r['v_batt_start'] = ''
    for r in again[:-1]:
        r['v_batt_end'] = ''
    return old + again + [dict(r) for r in rr if r['block'] != '1']


def test_s2k2_1_a_battery_rerun_block_keeps_the_planned_test_order(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    plan_t = pj['blocks'][0]['tests']
    ok = _rerun_rows(rr, plan_t)
    assert sp.check(ok, pj['blocks'], sp.REPS_MAIN) == [], sp.check(ok, pj['blocks'], sp.REPS_MAIN)
    bad = _rerun_rows(rr, plan_t[1:] + plan_t[:1])
    p = sp.check(bad, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 21: ') and 'runs before' in x for x in p), p
    # a later block of replacement runs (not a battery re-run) has no order rule (THESIS 29/11)
    b1 = [k for k, r in enumerate(rr) if r['block'] == '1']
    rep = [dict(r) for r in rr]
    for k in b1[:2]:
        rep[k] = dict(rep[k], result='replaced', cause_group='1', reason='camera_lost (gap)')
    later = [dict(rr[b1[1]], block='21', run_id='x1'), dict(rr[b1[0]], block='21', run_id='x0')]
    later[0]['v_batt_start'], later[-1]['v_batt_end'] = '12.4', '12.3'
    k = max(b1) + 1
    rep = rep[:k] + later + rep[k:]
    assert sp.check(rep, pj['blocks'], sp.REPS_MAIN) == [], sp.check(rep, pj['blocks'], sp.REPS_MAIN)


def _after(rr, n):
    """runs.csv after the blocks 1..n ran: their rows filled, later rows as planned (empty)."""
    out = []
    for r in rr:
        if int(r['block']) <= n:
            out.append(dict(r))
        else:
            out.append({k: ('' if k in ('v_batt_start', 'v_batt_end', 'result', 'missing_pct', 'gen_pause_n') else v)
                        for k, v in r.items()})
    return out


@pytest.mark.parametrize('n', [10, 14, 18])
def test_partial_check_after_each_session(tmp_path, capsys, n):
    d, pj, rr = _real_plan_dir(tmp_path)
    part = _after(rr, n)
    _write(d / 'runs.csv', part)
    capsys.readouterr()
    assert sp.main(['check', str(d), '--den-khoi', str(n)]) == 0
    assert f'#den_khoi={n}' in capsys.readouterr().out
    assert sp.main(['check', str(d)]) == 1                               # the final check needs every block
    filled = [dict(r) for r in part]
    j = next(i for i, r in enumerate(filled) if int(r['block']) == n + 1)
    filled[j]['result'] = 'completed'                                    # a block after N with a result
    p = sp.check(filled, pj['blocks'], sp.REPS_MAIN, n)
    assert any(f'is after --den-khoi {n} but has results' in x for x in p), p
    blank = [dict(r) for r in part]
    j = next(i for i, r in enumerate(blank) if int(r['block']) == n)
    blank[j]['result'] = ''                                              # a row of 1..N not filled in
    p = sp.check(blank, pj['blocks'], sp.REPS_MAIN, n)
    assert any("result '' not in" in x for x in p), p
    # a later block with the key of a block after N (run before its turn)
    k_next = next(bl for bl in pj['blocks'] if bl['block'] == n + 1)
    src = next(r for r in rr if int(r['block']) == n + 1)
    early = part + [dict(src, block='21', run_id='early')]
    p = sp.check(early, pj['blocks'], sp.REPS_MAIN, n)
    assert any('of a block after --den-khoi' in x for x in p), (k_next, p)


def test_partial_check_bounds_and_the_full_plan(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    assert sp.check(_after(rr, 10), None, sp.REPS_MAIN, 10) == ['--den-khoi needs s02_plan.json (the planned blocks)']
    for bad in (0, 21, -3):
        p = sp.check(_after(rr, 10), pj['blocks'], sp.REPS_MAIN, bad)
        assert any('the plan has blocks 1..20' in x for x in p), (bad, p)
    assert sp.check([dict(r) for r in rr], pj['blocks'], sp.REPS_MAIN, 20) == []   # N = last block: the full check
    assert sp.check([dict(r) for r in rr], pj['blocks'], sp.REPS_MAIN) == []


def test_metrics_den_khoi_does_not_score_rows_not_run(tmp_path):
    import s02_metrics as sm
    d, pj, rr = _real_plan_dir(tmp_path)
    part = _after(rr, 10)
    for r in part:                                                       # blocks 1..10 broken: no log needed
        if int(r['block']) <= 10:
            r['result'], r['reason'] = 'broken', 'thu'
    _write(d / 'runs.csv', part)
    res = sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    st = {}
    for o in res:
        st[o['status']] = st.get(o['status'], 0) + 1
    assert st == {'broken': 30, 'chua_chay': 60}, st
    part[0]['result'] = ''
    _write(d / 'runs.csv', part)
    res = sm.run_dir_metrics(str(d), 'm2.csv', den_khoi=10)
    assert res[0]['status'] == 'chua_dien'
    line = sm.cell_line(('A-L1', 'real', 'PID'), {'chua_chay': 5})
    assert 'not scored: chua_chay 5' in line and 'ok 0 / 5' in line


# Sol round 1 of fix/s02-check-tung-buoi (S2C-1..8): 03_CODE/docs/review/raw/2026-11-29_Sol_s02_check_tung_buoi/tra_loi.md

def test_s2c1_s2c2_metrics_scope_is_the_scope_of_check(tmp_path):
    import s02_metrics as sm
    d, pj, rr = _real_plan_dir(tmp_path)
    plan_t = pj['blocks'][0]['tests']
    rows = _after(_rerun_rows(rr, plan_t), 10)
    for r in rows:                                       # every run broken: no log is needed to score
        if r['result']:
            r['result'], r['reason'] = 'broken', 'thu'
    rows[0]['result'] = ''                               # S2C2-1: an empty battery_rerun history row is chua_dien
    i11 = next(i for i, r in enumerate(rows) if r['block'] == '11')
    rows[i11]['result'] = 'completed'                    # S2C-2: a block after N with a result: not scored
    _write(d / 'runs.csv', rows)
    res = sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    assert res[0]['status'] == 'chua_dien', res[0]
    assert res[i11]['status'] == 'chua_chay', res[i11]
    p = sp.check([dict(r) for r in rows], pj['blocks'], sp.REPS_MAIN, 10)
    assert any('is after --den-khoi 10 but has results' in x for x in p), p
    # a later block with the key of block 1, its row not filled in: in scope, chua_dien (as check reports)
    j = next(i for i, r in enumerate(rows) if r['block'] == '21')
    rows[i11]['result'] = ''
    rows[j]['result'] = ''
    _write(d / 'runs.csv', rows)
    res = sm.run_dir_metrics(str(d), 'm2.csv', den_khoi=10)
    assert res[j]['status'] == 'chua_dien', res[j]
    p = sp.check([dict(r) for r in rows], pj['blocks'], sp.REPS_MAIN, 10)
    assert any("result '' not in" in x for x in p), p


def test_s2c3_rerun_then_replacements_and_a_sagged_replacement(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    plan_t = pj['blocks'][0]['tests']
    rows = _rerun_rows(rr, plan_t)                       # block 1 sagged, block 21 its re-run in order
    j21 = [i for i, r in enumerate(rows) if r['block'] == '21']
    for i in j21[:2]:
        rows[i] = dict(rows[i], result='replaced', cause_group='1', reason='camera_lost (gap)')
    by = {rows[i]['test_id']: rows[i] for i in j21}
    rep = [dict(by[plan_t[1]], block='22', run_id='y1', result='completed', cause_group='', reason='', rerun_of_block=''),
           dict(by[plan_t[0]], block='22', run_id='y0', result='completed', cause_group='', reason='', rerun_of_block='')]
    for r in rep:
        r['v_batt_start'] = r['v_batt_end'] = ''
    rep[0]['v_batt_start'], rep[-1]['v_batt_end'] = '12.4', '12.3'
    k = j21[-1] + 1
    ok = rows[:k] + rep + rows[k:]                        # replacement block 22 in reverse order: no order rule
    assert sp.check([dict(r) for r in ok], pj['blocks'], sp.REPS_MAIN) == [], sp.check(ok, pj['blocks'], sp.REPS_MAIN)
    sag = [dict(r, block_status='battery_rerun') if r['block'] == '22' else dict(r) for r in ok]
    i22 = [i for i, r in enumerate(sag) if r['block'] == '22']
    sag[i22[-1]]['v_batt_end'] = '12.0'                   # the replacement block sagged: run it again as block 23
    # v1.24 P2-6: block 23 re-runs block 22 (rerun_of_block 22) in the order of block 22
    for order, ok in ((i22, True), (list(reversed(i22)), False)):
        again = [dict(sag[i], block='23', block_status='', run_id=sag[i]['run_id'] + '_c', rerun_of_block='22')
                 for i in order]
        for r in again:
            r['v_batt_start'] = r['v_batt_end'] = ''
        again[0]['v_batt_start'], again[-1]['v_batt_end'] = '12.4', '12.3'
        k = i22[-1] + 1
        chain = sag[:k] + again + sag[k:]
        p = sp.check(chain, pj['blocks'], sp.REPS_MAIN)
        assert (p == []) if ok else any(x.startswith('block 23: ') and 'runs before' in x for x in p), (ok, p)


def test_s2c4_the_meta_field_itself(tmp_path):
    import hashlib, json
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', rr)
    js = d / 's02_plan.json'
    good = hashlib.sha256(js.read_bytes()).hexdigest()
    (d / 'meta.yaml').write_text(f'cau_hinh:\n  s02_plan_json_sha256: "{good}"\n', encoding='utf-8')
    assert sp.main(['check', str(d)]) == 0                                 # quoted: read as YAML
    edited = json.dumps(dict(pj, argv=['x']))
    bad = hashlib.sha256(edited.encode('utf-8')).hexdigest()
    js.write_text(edited, encoding='utf-8')
    (d / 'meta.yaml').write_text(f'notes: |\n  s02_plan_json_sha256: {bad}\ncau_hinh:\n  s02_plan_json_sha256: {good}\n',
                                 encoding='utf-8')
    assert sp.main(['check', str(d)]) == 1                                 # a look-alike line above is not the field
    (d / 'meta.yaml').write_text('cau_hinh: [1, 2\n', encoding='utf-8')
    assert sp.main(['check', str(d)]) == 1                                 # not YAML: reported, no traceback


def test_s2c5_work_left_for_a_later_session(tmp_path, capsys):
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _after(rr, 14)
    b14 = [i for i, r in enumerate(rows) if r['block'] == '14']
    for i in b14:
        rows[i]['block_status'] = 'battery_rerun'
    rows[b14[-1]]['v_batt_end'] = '12.0'                                   # block 14 sagged at the end of S1
    rows[b14[0] - 1] = dict(rows[b14[0] - 1], result='replaced', cause_group='3', reason='operator')
    _write(d / 'runs.csv', rows)
    capsys.readouterr()
    assert sp.main(['check', str(d), '--den-khoi', '14']) == 0
    out = capsys.readouterr().out
    assert '#cho block 14: battery_rerun' in out and 'replaced, its later run' in out, out
    assert sp.main(['check', str(d)]) == 1                                 # the final check: still missing


def test_s2c6_partial_with_a_manifest_of_another_type(tmp_path):
    import json
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', _after(rr, 10))
    pj['blocks'][10]['condition'] = ['floor']
    (d / 's02_plan.json').write_text(json.dumps(pj), encoding='utf-8')
    assert sp.main(['check', str(d), '--den-khoi', '10']) == 1             # reported, no traceback


@pytest.mark.parametrize('v0,bad', [('12.0', True), ('12.7', True), ('12.1', False), ('12.6', False)])
def test_s2c8_a_block_starts_at_12_1_to_12_6_v(tmp_path, v0, bad):
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = [dict(r) for r in rr]
    i = next(k for k, r in enumerate(rows) if r['block'] == '1')
    rows[i]['v_batt_start'] = v0
    last = max(k for k, r in enumerate(rows) if r['block'] == '1')
    rows[last]['v_batt_end'] = str(min(float(v0), 12.6) - 0.1)
    p = sp.check(rows, pj['blocks'], sp.REPS_MAIN)
    assert any('outside 12.1..12.6 V' in x for x in p) == bad, p


# Sol round 2 of fix/s02-check-tung-buoi (S2C-1 again, S2C2-1..6): raw/2026-11-29_Sol_s02_check_tung_buoi_vong2/tra_loi.md

def test_s2c1_s2c2_1_a_battery_rerun_history_row_needs_a_result(tmp_path):
    import s02_metrics as sm
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _rerun_rows(_after(rr, 10), pj['blocks'][0]['tests'])
    for r in rows:                                       # every run broken: no log is needed to score
        if r['result']:
            r['result'], r['reason'] = 'broken', 'thu'
    rows[0]['result'] = ''                               # a history row of block 1 (battery_rerun) not filled in
    for n in (10, None):
        p = sp.check([dict(r) for r in rows], pj['blocks'], sp.REPS_MAIN, n)
        assert any(x.startswith('line 2 ') and "result '' not in" in x for x in p), (n, p)
    _write(d / 'runs.csv', rows)
    res = sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    assert res[0]['status'] == 'chua_dien', res[0]            # S2C2-1: not counted as battery_rerun history
    rows[0]['result'] = 'broken'
    assert sp.check([dict(r) for r in rows], pj['blocks'], sp.REPS_MAIN, 10) == []


def _sag(rows, b):
    """Block b marked battery_rerun, its rest voltage 12.4 -> 12.0 V."""
    ix = [i for i, r in enumerate(rows) if r['block'] == b]
    for i in ix:
        rows[i]['block_status'] = 'battery_rerun'
    rows[ix[-1]]['v_batt_end'] = '12.0'
    return ix


def test_s2c2_2_a_battery_rerun_waits_only_until_a_later_planned_block_runs(tmp_path, capsys):
    d, pj, rr = _real_plan_dir(tmp_path)
    for n, ok in ((10, True), (11, False)):
        rows = _after(rr, n)
        _sag(rows, '10')                                 # lifted block 10 sagged, not run again yet
        _write(d / 'runs.csv', rows)
        capsys.readouterr()
        assert sp.main(['check', str(d), '--den-khoi', str(n)]) == (0 if ok else 1), n
        out = capsys.readouterr().out
        if ok:
            assert '#cho block 10: battery_rerun' in out, out
        else:                                            # floor block 11 ran: block 10 can no longer run in order
            assert '#cho block 10' not in out and 'block 10: battery_rerun, its re-run' in out, out
            assert 'planned block 11 after it already ran' in out, out
    rows = _rerun_rows(_after(rr, 14), pj['blocks'][0]['tests'])
    _sag(rows, '21')                                     # the re-run of block 1 sagged too, blocks 2..14 ran after it
    p = sp.check(rows, pj['blocks'], sp.REPS_MAIN, 14)
    assert any(x.startswith('block 21: battery_rerun, its re-run') for x in p), p


def test_s2c2_2_a_replaced_run_waits_only_until_a_later_condition_runs(tmp_path, capsys):
    d, pj, rr = _real_plan_dir(tmp_path)
    for b, n, ok in (('10', 10, True), ('10', 11, False), ('11', 14, True)):
        rows = _after(rr, n)
        k = max(i for i, r in enumerate(rows) if r['block'] == b)
        rows[k] = dict(rows[k], result='replaced', cause_group='3', reason='operator')
        _write(d / 'runs.csv', rows)
        capsys.readouterr()
        assert sp.main(['check', str(d), '--den-khoi', str(n)]) == (0 if ok else 1), (b, n)
        out = capsys.readouterr().out
        assert ('#cho line' in out) == ok, out
        if not ok:                                       # a lifted run cannot be run again after a floor block
            assert 'replaced, its later run' in out and 'a floor block already ran' in out, out


def test_s2c2_3_a_duplicate_key_in_meta_yaml_is_refused(tmp_path, capsys):
    import hashlib
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', rr)
    good = hashlib.sha256((d / 's02_plan.json').read_bytes()).hexdigest()
    (d / 'meta.yaml').write_text(f'cau_hinh:\n  s02_plan_json_sha256: {"0" * 64}\n  s02_plan_json_sha256: {good}\n',
                                 encoding='utf-8')
    capsys.readouterr()
    assert sp.main(['check', str(d)]) == 1                 # the later value would hide the first one (safe_load)
    assert 'duplicate key' in capsys.readouterr().out
    (d / 'meta.yaml').write_text(f'cau_hinh: {{}}\ncau_hinh:\n  s02_plan_json_sha256: {good}\n', encoding='utf-8')
    assert sp.main(['check', str(d)]) == 1
    (d / 'meta.yaml').write_text(f'a: &x {{b: 1}}\nc:\n  <<: *x\ncau_hinh:\n  s02_plan_json_sha256: {good}\n',
                                 encoding='utf-8')
    assert sp.main(['check', str(d)]) == 1                 # S2C3-6: a merge key is refused too
    assert 'merge key' in capsys.readouterr().out


@pytest.mark.parametrize('body', ['cau_hinh: [1, 2]\n', 'cau_hinh: 7\n', '- 1\n',
                                  'cau_hinh:\n  s02_plan_json_sha256: 5\n'])
def test_s2c2_4_meta_yaml_of_another_type_is_reported_not_raised(tmp_path, capsys, body):
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', rr)
    (d / 'meta.yaml').write_text(body, encoding='utf-8')
    capsys.readouterr()
    assert sp.main(['check', str(d)]) == 1
    assert 'meta.yaml has no cau_hinh.s02_plan_json_sha256' in capsys.readouterr().out


def _broken_upto(rows, n):
    for r in rows:                                       # blocks 1..n broken: no log is needed to score
        if int(r['block']) <= n:
            r['result'], r['reason'] = 'broken', 'thu'
    return rows


def test_s2c2_5_a_later_block_with_a_key_outside_the_plan_is_not_scored(tmp_path, monkeypatch):
    import s02_metrics as sm
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _broken_upto(_after(rr, 10), 10)
    k = max(i for i, r in enumerate(rows) if r['block'] == '10')
    src = next(r for r in rows if r['block'] == '1')
    extra = dict(src, block='22', rep='6', run_id='x6', result='completed', reason='', missing_pct='0',
                 gen_pause_n='0')
    rows = rows[:k + 1] + [extra] + rows[k + 1:]
    assert sp.pham_vi(rows, pj['blocks'], 10)[k + 1] == 'ngoai_plan'
    p = sp.check([dict(r) for r in rows], pj['blocks'], sp.REPS_MAIN, 10)
    assert any(x.startswith('block 22: not in s02_plan.json and no planned block') for x in p), p
    _write(d / 'runs.csv', rows)
    monkeypatch.setattr(sm, 'load_log', lambda *a, **k: pytest.fail('the log of a block outside the plan is read'))
    res = sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    assert res[k + 1]['status'] == 'ngoai_plan', res[k + 1]
    line = sm.cell_line(('A-L1', 'real', 'PID'), {'ngoai_plan': 1})
    assert 'not scored: ngoai_plan 1' in line


def test_s2c2_6_metrics_den_khoi_reports_a_missing_manifest_or_column(tmp_path):
    import subprocess
    import s02_metrics as sm
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _broken_upto(_rerun_rows(_after(rr, 10), pj['blocks'][0]['tests']), 10)   # block 21: a later block
    _write(d / 'runs.csv', rows)
    (d / 's02_plan.json').rename(d / 'x.json')
    with pytest.raises(sm.ScopeError, match='s02_plan.json'):
        sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 's02_metrics.py')
    cp = subprocess.run([sys.executable, script, str(d), '--den-khoi', '10'], capture_output=True, text=True)
    assert cp.returncode != 0 and 'Traceback' not in cp.stderr and 's02_plan.json' in cp.stderr, cp.stderr
    (d / 's02_plan.json').write_text('{"blocks": ', encoding='utf-8')         # a manifest that is not JSON
    with pytest.raises(sm.ScopeError, match='cannot be read'):
        sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    (d / 's02_plan.json').unlink()
    (d / 'x.json').rename(d / 's02_plan.json')
    cols = [c for c in sp.COLUMNS if c != 'condition']        # no condition column: scored, not raised
    with open(d / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)
    res = sm.run_dir_metrics(str(d), 'm2.csv', den_khoi=10)
    st = {}
    for o in res:
        st[o['status']] = st.get(o['status'], 0) + 1
    # block 21 cannot be matched to a planned key without its condition: not scored (check: "lacks columns")
    assert st == {'battery_rerun': 3, 'broken': 27, 'ngoai_plan': 3, 'chua_chay': 60}, st


# S02 v1.24 P2-5, P2-6 (Liam 29/11 at CODE "lai lai ca khoi di"; THESIS a90ef8202): Sol S2C-5, S2C2-7

def _blk(src, block, run_id, v=('12.4', '12.3'), **kw):
    """Rows of a later block from the rows src (dicts), voltages on its first and last row."""
    out = [dict(r, block=block, run_id=f'{run_id}{k}', v_batt_start='', v_batt_end='', **kw) for k, r in enumerate(src)]
    out[0]['v_batt_start'], out[-1]['v_batt_end'] = v
    return out


def _s2c2_7_rows(rr, r23='21'):
    """Block 14 (floor): tests A, B replaced (camera_lost); block 21 replaces A and sags; block 22 replaces B;
    block 23 runs block 21 again (rerun_of_block r23)."""
    rows = [dict(r) for r in rr]
    i14 = [i for i, r in enumerate(rows) if r['block'] == '14']
    a, b = rows[i14[0]], rows[i14[1]]
    for i in i14[:2]:
        rows[i] = dict(rows[i], result='replaced', cause_group='1', reason='camera_lost (gap)')
    b21 = _blk([a], '21', 'a21_', v=('12.4', '12.0'), block_status='battery_rerun')
    b22 = _blk([b], '22', 'b22_')
    b23 = _blk([a], '23', 'a23_', rerun_of_block=r23)
    k = i14[-1] + 1
    return rows[:k] + b21 + b22 + b23 + rows[k:]


def test_v124_s2c2_7_a_replacement_block_and_a_rerun_of_one_key(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    ok = _s2c2_7_rows(rr)
    assert sp.check([dict(r) for r in ok], pj['blocks'], sp.REPS_MAIN) == []       # 2882d99: 22 taken as the re-run
    for r23, want in (('', 'battery_rerun but no later block'), ('22', 'block 22 is not battery_rerun or interrupted'),
                      ('25', 'rerun_of_block 25 is not a block before it')):
        p = sp.check([dict(r) for r in _s2c2_7_rows(rr, r23)], pj['blocks'], sp.REPS_MAIN)
        assert any(want in x for x in p), (r23, p)
    rep = next(r['rep'] for r in ok if r['block'] == '21')
    other = [dict(r, rep='1' if rep != '1' else '2') if r['block'] == '23' else dict(r) for r in ok]   # another key
    p = sp.check(other, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 23: rerun_of_block 21, but block 21 is') for x in p), p
    fwd = [dict(r, rerun_of_block='23') if r['block'] == '22' else dict(r) for r in ok]     # a block after it
    p = sp.check(fwd, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 22: rerun_of_block 23 is not a block before it') for x in p), p
    two = [dict(r, rerun_of_block='21') if r['block'] == '22' else dict(r) for r in ok]
    p = sp.check(two, pj['blocks'], sp.REPS_MAIN)
    assert any("block 21: run again by 2 blocks ['22', '23']" in x for x in p), p
    plan15 = [dict(r, rerun_of_block='14') if r['block'] == '15' else dict(r) for r in ok]
    p = sp.check(plan15, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 15: a planned block with rerun_of_block 14') for x in p), p
    mixed = [dict(r) for r in ok]
    mixed.insert(next(i for i, r in enumerate(mixed) if r['block'] == '23') + 1,
                 dict(next(r for r in mixed if r['block'] == '23'), run_id='m', rerun_of_block=''))
    p = sp.check(mixed, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 23: rerun_of_block') and 'differs between its rows' in x for x in p), p


def _interrupted(rows, b, ran=1):
    """Block b stopped after its first `ran` runs: every row interrupted, the runs not started empty."""
    ix = [i for i, r in enumerate(rows) if r['block'] == b]
    for k, i in enumerate(ix):
        rows[i]['block_status'] = 'interrupted'
        if k >= ran:
            rows[i].update(result='', missing_pct='', gen_pause_n='', reason='', cause_group='', aborted='')
    rows[ix[-1]]['v_batt_end'] = ''
    return ix


def test_v124_s2c5_an_interrupted_block_waits_then_runs_again_whole(tmp_path, capsys):
    import s02_metrics as sm
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _broken_upto(_after(rr, 10), 10)
    ix = _interrupted(rows, '10')                        # K stops after the first run of block 10
    _write(d / 'runs.csv', rows)
    capsys.readouterr()
    assert sp.main(['check', str(d), '--den-khoi', '10']) == 0      # 2882d99: N=10 refused (empty rows)
    assert '#cho block 10: interrupted' in capsys.readouterr().out
    res = sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    # S2C3-3 (Sol round 3): the run made is history, the runs not started are not
    assert [res[i]['status'] for i in ix] == ['interrupted'] + ['chua_chay'] * (len(ix) - 1), [res[i] for i in ix]
    gap = [dict(r) for r in rows]
    gap[ix[0]].update(result='')
    gap[ix[1]].update(result='completed', missing_pct='0', gen_pause_n='0')   # an empty run before a run made
    p = sp.check(gap, pj['blocks'], sp.REPS_MAIN, 10)
    assert any(x.startswith(f'line {ix[0] + 2} ') and "result '' not in" in x for x in p), p
    nov = [dict(r) for r in rows]
    nov[ix[0]]['v_batt_start'] = ''
    p = sp.check(nov, pj['blocks'], sp.REPS_MAIN, 10)
    assert any(x == 'block 10: rest voltage before the block missing (P2-5)' for x in p), p
    # the next session: block 21 runs block 10 again whole, in the planned order, before block 11
    full = [dict(r) for r in rr]
    _interrupted(full, '10')
    b10 = [dict(r) for r in rr if r['block'] == '10']
    for order, ok in ((b10, True), (b10[::-1], False)):
        k = max(i for i, r in enumerate(full) if r['block'] == '10') + 1
        again = full[:k] + _blk(order, '21', 'r21_', rerun_of_block='10') + full[k:]
        p = sp.check(again, pj['blocks'], sp.REPS_MAIN)
        assert (p == []) if ok else any(x.startswith('block 21: ') and 'runs before' in x for x in p), (ok, p)
    p = sp.check(full, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 10: interrupted but no later block') for x in p), p


def test_v124_a_runs_csv_planned_before_v124_has_no_column(tmp_path, capsys):
    d, pj, rr = _real_plan_dir(tmp_path)
    assert sp.COLUMNS[-1] == 'rerun_of_block' and all('rerun_of_block' in r for r in rr)
    cols = [c for c in sp.COLUMNS if c != 'rerun_of_block']
    with open(d / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        w.writerows(rr)
    capsys.readouterr()
    assert sp.main(['check', str(d)]) == 0, capsys.readouterr().out


# Sol round 3 of fix/s02-check-tung-buoi (S2C3-1..8): raw/2026-11-29_Sol_s02_check_tung_buoi_vong3/tra_loi.md

def _after_block(rows, b, new):
    k = max(i for i, r in enumerate(rows) if r['block'] == b) + 1
    return rows[:k] + new + rows[k:]


def test_s2c3_1_a_rerun_after_the_next_planned_block_is_refused(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    b14 = [dict(r) for r in rr if r['block'] == '14']
    for n in (15, None):
        rows = _after(rr, 15) if n else [dict(r) for r in rr]
        _interrupted(rows, '14')                         # floor block 14 stopped (charging)
        late = _after_block(rows, '15', _blk(b14, '21', 'r21_', rerun_of_block='14'))   # run again after 15
        p = sp.check(late, pj['blocks'], sp.REPS_MAIN, n)
        assert any(x.startswith('block 21: the re-run of block 14 runs after planned block 15') for x in p), (n, p)
        ok = _after_block(rows, '14', _blk(b14, '21', 'r21_', rerun_of_block='14'))
        assert sp.check(ok, pj['blocks'], sp.REPS_MAIN, n) == [], (n, sp.check(ok, pj['blocks'], sp.REPS_MAIN, n))


def test_s2c3_2_an_interrupted_replacement_block_waits(tmp_path, capsys):
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _after(rr, 14)
    i11 = [i for i, r in enumerate(rows) if r['block'] == '11']
    src = [dict(rows[i]) for i in i11[:2]]
    for i in i11[:2]:
        rows[i] = dict(rows[i], result='replaced', cause_group='1', reason='camera_lost (gap)')
    b21 = _blk(src, '21', 'x21_', block_status='interrupted')
    b21[1].update(result='', missing_pct='', gen_pause_n='', v_batt_end='')   # stopped after its first run
    rows = _after_block(rows, '14', b21)
    _write(d / 'runs.csv', rows)
    capsys.readouterr()
    assert sp.main(['check', str(d), '--den-khoi', '14']) == 0          # f4e6a8b: block 12 "already ran"
    assert '#cho block 21: interrupted' in capsys.readouterr().out
    again = _after_block(rows, '21', _blk(src, '22', 'x22_', rerun_of_block='21'))
    assert sp.check(again, pj['blocks'], sp.REPS_MAIN, 14) == [], sp.check(again, pj['blocks'], sp.REPS_MAIN, 14)


def test_s2c3_3_interrupted_needs_a_run_made_and_a_run_not_started(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    base = _after(rr, 10)
    for ran, want in ((0, 'no run of it has a result'), (3, 'every run of it has a result')):
        rows = [dict(r) for r in base]
        _interrupted(rows, '10', ran=ran)
        p = sp.check(rows, pj['blocks'], sp.REPS_MAIN, 10)
        assert any(x.startswith('block 10: interrupted, but ') and want in x for x in p), (ran, p)
    rows = [dict(r) for r in base]
    ix = _interrupted(rows, '10')
    rows[ix[-1]].update(aborted='1', reason='estop')     # a run stopped part way is not a run not started
    p = sp.check(rows, pj['blocks'], sp.REPS_MAIN, 10)
    assert any(x.startswith(f'line {ix[-1] + 2} ') and "aborted, reason" in x for x in p), p


def test_s2c3_4_a_run_not_started_does_not_reset_the_clock_sync_count():
    old = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'replaced', '1', CSF), ('A-L2', 1, 'completed', '', ''),
                ('A-L1', 1, '', '', ''), v=('12.4', ''))
    for r in old:
        r['block_status'] = 'interrupted'
    old[-1].update(missing_pct='', gen_pause_n='')
    new = _rows(('A-L1', 1, 'replaced', '1', CSF), ('A-L1', 1, 'completed', '', ''), ('A-L2', 1, 'completed', '', ''),
                block='2', rerun_of='1')
    p = sp.check(old + new)
    assert len(p) == 1 and 'stop' in p[0] and 'lines [2, 3, 6]' in p[0], p


def test_s2c3_5_a_rerun_runs_exactly_the_tests_of_its_block(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    ok = _s2c2_7_rows(rr)
    i23 = next(i for i, r in enumerate(ok) if r['block'] == '23')
    b22 = next(r for r in ok if r['block'] == '22')
    extra = ok[:i23] + [dict(b22, block='23', run_id='b23', rerun_of_block='21', v_batt_start='12.4', v_batt_end='')] \
        + [dict(ok[i23], v_batt_start='')] + ok[i23 + 1:]
    p = sp.check(extra, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 21: the re-run block 23 of') and f"runs {[b22['test_id']]} not in it" in x
               for x in p), p


def test_s2c3_6_a_merge_key_in_meta_yaml_is_refused(tmp_path, capsys):
    import hashlib
    d, pj, rr = _real_plan_dir(tmp_path)
    _write(d / 'runs.csv', rr)
    good = hashlib.sha256((d / 's02_plan.json').read_bytes()).hexdigest()
    for body in (f'cau_hinh:\n  <<: {{s02_plan_json_sha256: {"0" * 64}, s02_plan_json_sha256: {good}}}\n',
                 f'b: &b {{x: 1}}\ncau_hinh:\n  <<: *b\n  s02_plan_json_sha256: {good}\n'):
        (d / 'meta.yaml').write_text(body, encoding='utf-8')
        capsys.readouterr()
        assert sp.main(['check', str(d)]) == 1, body
        assert 'merge key' in capsys.readouterr().out


def test_s2c3_7_a_planned_block_without_a_number(tmp_path):
    import json
    import s02_metrics as sm
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _broken_upto(_after(rr, 10), 10)
    i11 = next(i for i, r in enumerate(rows) if r['block'] == '11')
    rows[i11].update(result='completed', missing_pct='0', gen_pause_n='0')
    _write(d / 'runs.csv', rows)
    blocks = [dict(bl) for bl in pj['blocks']]
    del blocks[10]['block']
    (d / 's02_plan.json').write_text(json.dumps(dict(pj, blocks=blocks)), encoding='utf-8')
    with pytest.raises(sm.ScopeError, match='no block number'):
        sm.run_dir_metrics(str(d), 'm.csv', den_khoi=10)
    for n in (10, None):
        p = sp.check([dict(r) for r in rows], blocks, sp.REPS_MAIN, n)
        assert any('no block number' in x for x in p), (n, p)


def test_s2c3_8_an_old_runs_csv_with_a_rerun_says_to_add_the_column(tmp_path):
    d, pj, rr = _real_plan_dir(tmp_path)
    rows = _rerun_rows(rr, pj['blocks'][0]['tests'])
    for r in rows:
        del r['rerun_of_block']
    p = sp.check(rows, pj['blocks'], sp.REPS_MAIN)
    assert any(x.startswith('block 1: battery_rerun but no later block') and 'add the rerun_of_block column' in x
               for x in p), p
