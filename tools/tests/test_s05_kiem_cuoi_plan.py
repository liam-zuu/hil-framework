"""s05_kiem_cuoi_plan (S05 4.6, KS-2): the final-session order (blocks of one repetition, label order, one
random.Random stream, sub-blocks per controller on request), the seed from the lock dossier, and next / check over
the logged final rows (replacement right after a lost run or first in the next session, stop after 3 lost runs in a
row of a cell). Every number is invented. Run: python -m pytest tools/tests/test_s05_kiem_cuoi_plan.py"""
import csv
import datetime as dt
import json
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import rq3_log as rl  # noqa: E402
import s05_fake_runs as fr  # noqa: E402
import s05_kiem_cuoi_plan as kc  # noqa: E402

N_CELLS = len(kc.OWNERS) * len(kc.CONDITIONS)
LATE = set()        # run_uids logged judged that turn hong_he_do at the clip H comparison (fake apply_after)


def fake_apply_after(tun, ds_):
    """The clip H comparison as apply_so_h leaves a run lost there (fail cause so_clip_h, SO_H_LOST), no files."""
    out = [dict(r, run_outcome='hong_he_do', fail_cause=rl.FAIL_SO_H, **{rl.SO_H_LOST: '1'})
           if r.get('run_uid') in LATE else r for r in tun]
    return rl.mark_retro_stops(out)


@pytest.fixture
def ds(tmp_path, monkeypatch):
    """A dataset folder with the four frozen sets and the two initial gain files (FAKE)."""
    d = tmp_path / 'ds'
    d.mkdir()
    (d / rl.TUNING).write_text(','.join(rl.TUNING_COLS) + '\n', encoding='utf-8')
    clock = [dt.datetime(2026, 12, 6, 8, 0, 0)]
    monkeypatch.setattr(rl, 'now', lambda: clock[0])
    for c in rl.TUNED:
        g = fr.write_gain_file(str(d / f'gain_{c}.json'), fr.sample_gain(c.split('-')[1]))
        rl.freeze(str(d), c, 'het_ung_vien', f'{c}/G1', g)
        clock[0] += dt.timedelta(seconds=1)
    fr.write_gain_file(str(d / 'gain_init_PID.json'), fr.sample_gain('PID'))
    fr.write_gain_file(str(d / 'gain_init_LADRC.json'), fr.sample_gain('LADRC'))
    LATE.clear()
    monkeypatch.setattr(rl, 'apply_after', fake_apply_after)    # no clip H / premise files in these tests
    monkeypatch.setattr(kc, 'route_problems', lambda *args: [])  # route evidence uses real files in test_s05_final_floor
    return str(d)


def init_args(d):
    return ['--init-pid', f'RQ2-INIT-PID/G0={os.path.join(d, "gain_init_PID.json")}',
            '--init-ladrc', f'RQ2-INIT-LADRC/G0={os.path.join(d, "gain_init_LADRC.json")}']


def seed_file(tmp_path, seeds, name='ho_so_khoa.json'):
    p = tmp_path / name
    p.write_text(json.dumps(seeds), encoding='utf-8')
    return str(p)


def make_plan(tmp_path, ds, platform='real', xep='khoi_con', seed=123456789, out='run'):
    sf = seed_file(tmp_path, {'seed_thu_tu_xe': seed, 'seed_thu_tu_hil': seed + 1}, f'hs_{out}.json')
    key = 'seed_thu_tu_xe' if platform == 'real' else 'seed_thu_tu_hil'
    src = ['--trial', '--order-seed', str(seed)] if xep == 'tron' else ['--seed-file', sf, '--seed-key', key]
    code = kc.main(['plan', '--platform', platform, '--xep', xep] + src + [
                    '--out', str(tmp_path / out), '--dataset', ds] + init_args(ds))
    assert code == 0
    return str(tmp_path / out)


def plan_csv(run):
    with open(os.path.join(run, kc.PLAN_CSV), encoding='utf-8') as f:
        return list(csv.DictReader(f))


def log_row(ds, plan_row, outcome, session='B1', replaces='', n=[0]):
    """One final row in m7_tuning_log.csv, as rq3_log writes the columns these tools read."""
    n[0] += 1
    r = {k: '' for k in rl.TUNING_COLS}
    r.update(run_uid=f'U{n[0]:04d}', session_id=session, platform='HW' if plan_row['stage'] == 'final' else 'HIL',
             stage=plan_row['stage'], campaign=plan_row['log_campaign'], gain_set_id=plan_row['gain_set_id'],
             trajectory=plan_row['trajectory'], speed_mps=plan_row['speed_mps'], run_outcome=outcome,
             controller=plan_row['controller'], replaces_run_uid=replaces)
    rl.append_row(os.path.join(ds, rl.TUNING), rl.TUNING_COLS, r)
    return r['run_uid']


# ── plan ────────────────────────────────────────────────────────────────────────────────────────────────────────
@pytest.mark.parametrize('xep', kc.XEP)
def test_every_block_holds_every_cell_once(tmp_path, ds, xep):
    rows = plan_csv(make_plan(tmp_path, ds, xep=xep))
    assert len(rows) == N_CELLS * kc.REPS == 150
    for b in range(1, kc.REPS + 1):
        cells = [r['cell'] for r in rows if r['block'] == str(b)]
        assert sorted(cells) == sorted(kc.cell_id(o, c) for o in kc.OWNERS for c in kc.CONDITIONS)
        assert [int(r['order_in_block']) for r in rows if r['block'] == str(b)] == list(range(1, N_CELLS + 1))
    assert [int(r['order']) for r in rows] == list(range(1, 151))


def test_same_seed_same_bytes_other_seed_other_order(tmp_path, ds):
    a = make_plan(tmp_path, ds, seed=42, out='a')
    b = make_plan(tmp_path, ds, seed=42, out='b')
    c = make_plan(tmp_path, ds, seed=43, out='c')
    raw = [open(os.path.join(x, kc.PLAN_CSV), 'rb').read() for x in (a, b, c)]
    assert raw[0] == raw[1] and raw[0] != raw[2]


def test_order_is_random_Random_shuffle_of_the_label_order():
    """KS-2: one random.Random(seed) stream, cells sorted by label, rng.shuffle block by block."""
    rng = random.Random(7)
    cells = [(o, c) for o in kc.OWNERS for c in kc.CONDITIONS]
    want = []
    for rep in range(1, 6):
        lst = list(cells)
        rng.shuffle(lst)
        want += [(rep, 0, o, c) for o, c in lst]
    assert kc.order_cells(7, 'tron') == want


def test_khoi_con_sub_blocks_one_controller_alternating(tmp_path, ds):
    rows = plan_csv(make_plan(tmp_path, ds, xep='khoi_con'))
    for b in range(1, 6):
        block = [r for r in rows if r['block'] == str(b)]
        first = 'PID' if b % 2 == 1 else 'LADRC'
        assert [r['controller'] for r in block[:15]] == [first] * 15
        assert {r['sub_block'] for r in block[:15]} == {'1'} and {r['sub_block'] for r in block[15:]} == {'2'}
        assert len({r['controller'] for r in block[15:]}) == 1 and block[15]['controller'] != first
    changes = sum(1 for x, y in zip(rows, rows[1:]) if x['controller'] != y['controller'])
    assert changes == 5          # one inside each block; blocks 1->2, 3->4 keep LADRC, 2->3, 4->5 keep PID


def test_plan_does_not_depend_on_freeze_row_order(tmp_path, ds):
    a = make_plan(tmp_path, ds, out='a')
    path = os.path.join(ds, rl.FREEZE)
    lines = open(path, encoding='utf-8').read().splitlines()
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join([lines[0]] + lines[1:][::-1]) + '\n')
    b = make_plan(tmp_path, ds, out='b')
    assert open(os.path.join(a, kc.PLAN_CSV), 'rb').read() == open(os.path.join(b, kc.PLAN_CSV), 'rb').read()


def test_seed_from_dossier_and_meta(tmp_path, ds):
    run = make_plan(tmp_path, ds, platform='hil', seed=99)
    info = json.load(open(os.path.join(run, kc.PLAN_JSON), encoding='utf-8'))
    assert info['seed'] == 100 and info['seed_source']['key'] == 'seed_thu_tu_hil' and info['stage'] == 'final_hil'
    assert len(info['seed_source']['sha256']) == 64 and info['xep'] == 'khoi_con' and info['trial'] is False
    meta = open(os.path.join(run, kc.META), encoding='utf-8').read()
    assert 'thu_tu:' in meta and '  seed: 100' in meta and info['ke_hoach_sha256'] in meta
    assert {r['log_campaign'] for r in plan_csv(run)} == {'RQ2'}       # final_hil runs are account RQ2


@pytest.mark.parametrize('seeds,why', [({'x': 1}, 'no top-level key'), ({'seed_thu_tu_xe': -1}, 'not an integer'),
                                       ({'seed_thu_tu_xe': 2 ** 32}, 'not an integer'),
                                       ({'seed_thu_tu_xe': True}, 'not an integer'),
                                       ({'seed_thu_tu_xe': '5'}, 'not an integer')])
def test_bad_seed_refused(tmp_path, ds, seeds, why, capsys):
    sf = seed_file(tmp_path, seeds)
    code = kc.main(['plan', '--platform', 'real', '--seed-file', sf, '--seed-key', 'seed_thu_tu_xe',
                    '--out', str(tmp_path / 'r'), '--dataset', ds] + init_args(ds))
    assert code == 2 and why in capsys.readouterr().out


def test_yaml_dossier(tmp_path, ds):
    p = tmp_path / 'hs.yaml'
    p.write_text('spec_sha256: abc\nseed_thu_tu_xe: 3141592653\n', encoding='utf-8')
    assert kc.read_seed(str(p), 'seed_thu_tu_xe')[0] == 3141592653


def test_typed_seed_only_in_trial(tmp_path, ds, capsys):
    base = ['plan', '--platform', 'real', '--xep', 'tron', '--dataset', ds] + init_args(ds)
    assert kc.main(base + ['--order-seed', '5', '--out', str(tmp_path / 'r1')]) == 2
    assert '--order-seed only with --trial' in capsys.readouterr().out
    assert kc.main(base + ['--trial', '--order-seed', '5', '--out', str(tmp_path / 'r2')]) == 0
    assert json.load(open(tmp_path / 'r2' / kc.PLAN_JSON, encoding='utf-8'))['trial'] is True


def test_missing_freeze_and_wrong_init_refused(tmp_path, ds, capsys):
    sf = seed_file(tmp_path, {'seed_thu_tu_xe': 1})
    lines = open(os.path.join(ds, rl.FREEZE), encoding='utf-8').read().splitlines()
    open(os.path.join(ds, rl.FREEZE), 'w', encoding='utf-8', newline='\n').write('\n'.join(lines[:-1]) + '\n')
    assert kc.main(['plan', '--platform', 'real', '--seed-file', sf, '--seed-key', 'seed_thu_tu_xe',
                    '--out', str(tmp_path / 'r'), '--dataset', ds] + init_args(ds)) == 2
    assert 'not frozen' in capsys.readouterr().out
    with pytest.raises(kc.PlanError, match='ctrl ADRC'):
        kc.parse_init(f'RQ2-INIT-PID/G0={os.path.join(ds, "gain_init_LADRC.json")}', 'RQ2-INIT-PID', ds)
    with pytest.raises(kc.PlanError, match='RQ2-INIT-PID/<id>'):
        kc.parse_init(f'A-PID/G0={os.path.join(ds, "gain_init_PID.json")}', 'RQ2-INIT-PID', ds)


def test_frozen_gain_sha_checked(tmp_path, ds, capsys):
    with open(os.path.join(ds, 'gain_A-PID.json'), 'a', encoding='utf-8') as f:
        f.write(' ')
    sf = seed_file(tmp_path, {'seed_thu_tu_xe': 1})
    assert kc.main(['plan', '--platform', 'real', '--seed-file', sf, '--seed-key', 'seed_thu_tu_xe',
                    '--out', str(tmp_path / 'r'), '--dataset', ds] + init_args(ds)) == 2
    assert 'gain_sha256' in capsys.readouterr().out


def test_never_over_an_existing_plan(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    before = open(os.path.join(run, kc.PLAN_CSV), 'rb').read()
    sf = seed_file(tmp_path, {'seed_thu_tu_xe': 9})
    assert kc.main(['plan', '--platform', 'real', '--seed-file', sf, '--seed-key', 'seed_thu_tu_xe',
                    '--out', run, '--dataset', ds] + init_args(ds)) == 2
    assert 'never written over' in capsys.readouterr().out
    assert open(os.path.join(run, kc.PLAN_CSV), 'rb').read() == before


# ── next, check ─────────────────────────────────────────────────────────────────────────────────────────────────
def run_next(run, ds, capsys, session=''):
    code = kc.main(['next', run, '--dataset', ds] + (['--session', session] if session else []))
    out = capsys.readouterr().out
    return code, out


def test_next_follows_plan_and_replacement_right_after(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds, platform='hil')
    plan = plan_csv(run)
    code, out = run_next(run, ds, capsys)
    assert code == 0 and 'luot moi: order 1,' in out
    log_row(ds, plan[0], 'dat')
    u = log_row(ds, plan[1], 'hong_he_do')
    code, out = run_next(run, ds, capsys)
    assert 'LUOT THAY: order 2,' in out and f'replaces_run_uid {u}' in out
    log_row(ds, plan[1], 'khong_dat', replaces=u)
    code, out = run_next(run, ds, capsys)
    assert code == 0 and 'luot moi: order 3,' in out


def test_loss_seen_at_clip_H_runs_first_next_session(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    LATE.add(log_row(ds, plan[0], 'dat', session='B1'))   # became hong_he_do at the end-of-session clip H comparison
    log_row(ds, plan[1], 'dat', session='B1')
    code, out = run_next(run, ds, capsys)
    assert code == 2 and '--session' in out               # KC1-2: the answer depends on the session
    code, out = run_next(run, ds, capsys, 'B2')
    assert 'LUOT THAY: order 1,' in out
    assert kc.main(['check', run, '--dataset', ds]) == 0
    capsys.readouterr()
    log_row(ds, plan[2], 'dat', session='B2')            # wrong: the replacement opens session B2
    assert kc.main(['check', run, '--dataset', ds]) == 1
    assert 'session B2 runs' in (out := capsys.readouterr().out) and 'replacements are pending' in out


def test_replacement_first_in_next_session_passes_check(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    u = log_row(ds, plan[0], 'dat', session='B1')
    LATE.add(u)
    log_row(ds, plan[1], 'dat', session='B1')
    log_row(ds, plan[0], 'dat', session='B2', replaces=u)
    log_row(ds, plan[2], 'dat', session='B2')
    assert kc.main(['check', run, '--dataset', ds]) == 0
    assert '3/150 planned runs done' in capsys.readouterr().out


def test_three_lost_in_a_row_drop_the_cell(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds, platform='hil')
    plan = plan_csv(run)
    first = plan[0]
    u = ''
    for _ in range(3):
        u = log_row(ds, first, 'hong_he_do', replaces=u)
    code, out = run_next(run, ds, capsys)
    assert 'luot moi: order 2,' in out                    # the cell of order 1 is stopped, no replacement
    rest = [p for p in plan[1:] if p['cell'] == first['cell']]
    assert len(rest) == 4
    kc.main(['check', run, '--dataset', ds])
    out = capsys.readouterr().out
    assert f"khong thu du luot: {first['cell']}" in out and '5 dropped in stopped cells' in out


def test_two_lost_then_valid_resets_the_count(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds, platform='hil')
    plan = plan_csv(run)
    first = plan[0]
    u = log_row(ds, first, 'hong_he_do')
    u = log_row(ds, first, 'hong_he_do', replaces=u)
    log_row(ds, first, 'dat', replaces=u)
    nxt = next(p for p in plan[1:] if p['cell'] == first['cell'])
    for p in plan[1:int(nxt['order']) - 1]:            # every run before nxt (order is 1-based)
        log_row(ds, p, 'dat')
    log_row(ds, nxt, 'hong_he_do')
    code, out = run_next(run, ds, capsys)
    assert code == 0 and 'PROBLEM' not in out
    assert f"LUOT THAY: order {nxt['order']}," in out       # 1 lost after a valid run: not stopped


def test_out_of_order_and_unplanned_reported(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    log_row(ds, plan[5], 'dat')
    other = dict(plan[0], gain_set_id='A-PID/G9')
    assert kc.main(['check', run, '--dataset', ds]) == 1
    out = capsys.readouterr().out
    assert 'plan order broken' in out
    log_row(ds, dict(plan[0], trajectory='O1-F01'), 'dat')
    kc.main(['check', run, '--dataset', ds])
    assert 'is not in the plan' in capsys.readouterr().out
    assert other['gain_set_id'] == 'A-PID/G9'


def test_more_than_five_valid_is_reported_by_rq3_rules(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds, xep='tron')
    plan = plan_csv(run)
    cell = plan[0]['cell']
    for p in plan:
        if p['cell'] == cell:
            log_row(ds, p, 'dat')
    log_row(ds, plan[0], 'dat')
    assert kc.main(['check', run, '--dataset', ds]) == 1
    out = capsys.readouterr().out
    assert 'every planned run done already' in out and 'more than 5 valid runs' in out


def test_binary_change_announced(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds, xep='khoi_con')
    plan = plan_csv(run)
    for p in plan[:15]:
        log_row(ds, p, 'dat')
    code, out = run_next(run, ds, capsys)
    assert 'doi binary ESP32: PID -> LADRC (env ladrc)' in out


def test_open_run_blocks_next(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    with open(os.path.join(ds, rl.OPEN_RUN), 'w', encoding='utf-8') as f:
        json.dump({'run_uid': 'X'}, f)
    code, out = run_next(run, ds, capsys)
    assert code == 1 and 'a run is open' in out


def test_plan_csv_tamper_refused(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    with open(os.path.join(run, kc.PLAN_CSV), 'a', encoding='utf-8') as f:
        f.write('\n')
    assert kc.main(['next', run, '--dataset', ds]) == 2
    assert 'differs from the SHA-256' in capsys.readouterr().out


def test_default_is_khoi_con(tmp_path, ds):
    """Liam 30/11 at CODE: shuffle inside each controller (khoi_con) is the session order."""
    sf = seed_file(tmp_path, {'seed_thu_tu_xe': 11})
    assert kc.main(['plan', '--platform', 'real', '--seed-file', sf, '--seed-key', 'seed_thu_tu_xe',
                    '--out', str(tmp_path / 'r'), '--dataset', ds] + init_args(ds)) == 0
    info = json.load(open(tmp_path / 'r' / kc.PLAN_JSON, encoding='utf-8'))
    assert info['xep'] == 'khoi_con'
    assert [r['sub_block'] for r in plan_csv(str(tmp_path / 'r'))][:16] == ['1'] * 15 + ['2']


# ── Sol lock round 2 (Liam 01/12 at CODE "Cho sua luon") ─────────────────────────────────────────────────────────
def test_ks2_1_first_cell_stopped_then_next_cell_is_in_order(tmp_path, ds, capsys):
    """KS2-1: the cell of item 1 runs in order and is lost 3 times in a row (stops there, N = 3); item 2 then runs.
    The stop counts from its third lost run on, so the plan order holds."""
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    u = ''
    u = log_row(ds, plan[0], 'hong_he_do')
    for p in plan[1:15]:
        log_row(ds, p, 'dat')
    for _ in range(2):
        u = log_row(ds, plan[0], 'hong_he_do', replaces=u)
    code, out = run_next(run, ds, capsys)
    assert code == 0 and 'luot moi: order 16,' in out and 'PROBLEM' not in out
    log_row(ds, plan[15], 'dat')
    assert kc.main(['check', run, '--dataset', ds]) == 0
    out = capsys.readouterr().out
    assert f"khong thu du luot: {plan[0]['cell']}" in out and 'PROBLEM' not in out


def test_ks2_2_late_loss_keeps_its_item_and_rep2_keeps_its_own(tmp_path, ds, capsys):
    """KS2-2: a cell runs repetition 1 and then repetition 2 in one session; repetition 1 turns lost only at the
    clip H comparison. The replacement of repetition 1 opens the next session; repetition 2 is not run again."""
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    cell = plan[0]['cell']
    rep2 = next(p for p in plan[1:] if p['cell'] == cell)
    uids = [log_row(ds, p, 'dat') for p in plan[:int(rep2['order'])]]
    LATE.add(uids[0])                                     # lost only at the clip H comparison
    code, out = run_next(run, ds, capsys, 'B2')           # a late loss: next judges the begin of the session to run
    assert code == 0 and 'LUOT THAY: order 1,' in out and f'replaces_run_uid {uids[0]}' in out
    log_row(ds, plan[0], 'dat', session='B2', replaces=uids[0])
    code, out = run_next(run, ds, capsys, 'B2')
    assert f"luot moi: order {int(rep2['order']) + 1}," in out
    assert kc.main(['check', run, '--dataset', ds]) == 0
    capsys.readouterr()


def test_ks2_2_replacement_without_replaces_run_uid_reported(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    log_row(ds, plan[0], 'hong_he_do')
    log_row(ds, plan[0], 'dat')                         # a replacement typed without replaces_run_uid
    assert kc.main(['check', run, '--dataset', ds]) == 1
    assert 'plan order broken' in capsys.readouterr().out


def test_ks2_2_replaces_must_point_to_a_lost_planned_run(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    u = log_row(ds, plan[0], 'dat')
    log_row(ds, plan[0], 'dat', replaces=u)
    assert kc.main(['check', run, '--dataset', ds]) == 1
    assert 'not waiting for a replacement' in capsys.readouterr().out


def test_ks2_7_tron_only_in_trial_and_seed_key_of_platform(tmp_path, ds, capsys):
    sf = seed_file(tmp_path, {'seed_thu_tu_xe': 5, 'seed_thu_tu_hil': 6})
    base = ['plan', '--seed-file', sf, '--dataset', ds] + init_args(ds)
    assert kc.main(base + ['--platform', 'real', '--xep', 'tron', '--out', str(tmp_path / 'a')]) == 2
    assert '--xep tron only with --trial' in capsys.readouterr().out
    assert kc.main(base + ['--platform', 'real', '--seed-key', 'seed_thu_tu_hil', '--out', str(tmp_path / 'b')]) == 2
    assert 'does not match --platform real' in capsys.readouterr().out
    assert kc.main(base + ['--platform', 'hil', '--out', str(tmp_path / 'c')]) == 0       # key from the platform
    info = json.load(open(tmp_path / 'c' / kc.PLAN_JSON, encoding='utf-8'))
    assert info['seed'] == 6 and info['seed_source']['key'] == 'seed_thu_tu_hil'



# ── Sol lock round 3 (KS3-1, KS3-3, KS3-6; Liam 01/12 ~19:3x at CODE "Dong y") ─────────────────────────────────────
def test_ks3_1_replacement_opening_a_session_lost_at_its_own_clip_H(tmp_path, ds, capsys):
    """KS3-1 (Sol): session B2 opens with the replacement of a run lost at the clip H comparison of B1; it is logged
    dat, so B2 goes on with new items; at the comparison closing B2 the replacement turns lost too. The runs after it
    in B2 are in order (chosen on what was known); its own replacement opens B3."""
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    u1 = log_row(ds, plan[0], 'dat', session='B1')
    log_row(ds, plan[1], 'dat', session='B1')
    LATE.add(u1)                                          # comparison closing B1
    u2 = log_row(ds, plan[0], 'dat', session='B2', replaces=u1)
    log_row(ds, plan[2], 'dat', session='B2')
    log_row(ds, plan[3], 'dat', session='B2')
    LATE.add(u2)                                          # comparison closing B2
    assert kc.main(['check', run, '--dataset', ds]) == 0
    assert 'PROBLEM' not in capsys.readouterr().out
    code, out = run_next(run, ds, capsys, 'B3')
    assert code == 0 and 'LUOT THAY: order 1,' in out and f'replaces_run_uid {u2}' in out
    log_row(ds, plan[4], 'dat', session='B3')             # wrong: the replacement of u2 opens B3
    assert kc.main(['check', run, '--dataset', ds]) == 1
    out = capsys.readouterr().out
    assert 'session B3 runs' in out and 'replacements are pending' in out and f'({u2})' in out


def test_ks3_1_replacement_opening_b3_passes(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    u1 = log_row(ds, plan[0], 'dat', session='B1')
    LATE.add(u1)
    u2 = log_row(ds, plan[0], 'dat', session='B2', replaces=u1)
    log_row(ds, plan[1], 'dat', session='B2')
    LATE.add(u2)
    log_row(ds, plan[0], 'dat', session='B3', replaces=u2)
    log_row(ds, plan[2], 'dat', session='B3')
    assert kc.main(['check', run, '--dataset', ds]) == 0
    assert '3/150 planned runs done' in capsys.readouterr().out


def test_ks3_1_loss_known_at_once_is_replaced_right_after(tmp_path, ds, capsys):
    """S05 4.6: a run lost at once (logged hong_he_do) is replaced by the very next run of the session."""
    run = make_plan(tmp_path, ds, platform='hil')
    plan = plan_csv(run)
    log_row(ds, plan[0], 'hong_he_do')
    log_row(ds, plan[1], 'dat')                           # wrong: the replacement of order 1 comes first
    assert kc.main(['check', run, '--dataset', ds]) == 1
    assert 'replacements are pending' in capsys.readouterr().out


def test_ks3_3_replaces_run_uid_must_be_the_last_lost_run(tmp_path, ds, capsys):
    """KS3-3 (Sol): A lost, B replaces A and is lost, C names A again instead of B."""
    run = make_plan(tmp_path, ds, platform='hil')
    plan = plan_csv(run)
    a = log_row(ds, plan[0], 'hong_he_do')
    b = log_row(ds, plan[0], 'hong_he_do', replaces=a)
    code, out = run_next(run, ds, capsys)
    assert f'replaces_run_uid {b}' in out
    log_row(ds, plan[0], 'dat', replaces=a)
    assert kc.main(['check', run, '--dataset', ds]) == 1
    assert f'replaces_run_uid {a} is not the last lost run of its item (order 1): that is {b}' in \
        capsys.readouterr().out


def test_ks3_3_late_loss_pointer_is_the_late_run(tmp_path, ds, capsys):
    """KS3-3 with KS3-1: the last lost run of the item is the replacement that turned lost at the clip H comparison."""
    run = make_plan(tmp_path, ds)
    plan = plan_csv(run)
    u1 = log_row(ds, plan[0], 'dat', session='B1')
    LATE.add(u1)
    u2 = log_row(ds, plan[0], 'dat', session='B2', replaces=u1)
    LATE.add(u2)
    log_row(ds, plan[0], 'dat', session='B3', replaces=u1)    # wrong pointer
    assert kc.main(['check', run, '--dataset', ds]) == 1
    assert f'that is {u2}' in capsys.readouterr().out


def test_ks3_6_plan_noise_seed_is_the_repetition_on_hil_only(tmp_path, ds):
    hil = plan_csv(make_plan(tmp_path, ds, platform='hil', out='h'))
    real = plan_csv(make_plan(tmp_path, ds, platform='real', out='r'))
    assert all(p['noise_seed'] == p['rep'] for p in hil)
    assert {p['noise_seed'] for p in hil} == {'1', '2', '3', '4', '5'}
    assert all(p['noise_seed'] == '' for p in real)
    info = json.load(open(tmp_path / 'h' / kc.PLAN_JSON, encoding='utf-8'))
    assert 'noise_seed = rep' in info['noise_seed_rule']
    for cond in kc.CONDITIONS:                            # every gain set shares the seed of (condition, repetition)
        for rep in '12345':
            assert len({p['noise_seed'] for p in hil if p['trajectory'] == cond and p['rep'] == rep}) == 1


def test_ks3_6_next_prints_the_seed_and_a_replacement_keeps_it(tmp_path, ds, capsys):
    run = make_plan(tmp_path, ds, platform='hil')
    plan = plan_csv(run)
    code, out = run_next(run, ds, capsys)
    assert f"run_hil.py --seed {plan[0]['rep']} " in out
    rep2 = next(p for p in plan if p['rep'] == '2')
    uids = [log_row(ds, p, 'dat') for p in plan[:int(rep2['order']) - 1]]
    u = log_row(ds, rep2, 'hong_he_do')
    code, out = run_next(run, ds, capsys)
    assert f"LUOT THAY: order {rep2['order']}," in out and f'replaces_run_uid {u}' in out
    assert 'run_hil.py --seed 2 ' in out and 'the seed of the run it replaces' in out
    assert uids
    code, out = run_next(make_plan(tmp_path, ds, platform='real', out='r'), ds, capsys)
    assert 'run_hil.py' not in out


def _score_dir(ds, uid, seed):
    """A HIL score file as hil_o1_score writes imu_noise (ImuNoise.describe), under the run folder."""
    d = os.path.join(ds, 'runs', uid)
    os.makedirs(d)
    noise = None if seed is None else dict(model='replay', rate_hz=20.0, seed=seed, start_row=0)
    p = os.path.join(d, 'hil_score.json')
    with open(p, 'w', encoding='utf-8') as f:
        json.dump({'imu_noise': noise}, f)
    return os.path.join('runs', uid), rl.sha256_file(p)


@pytest.mark.parametrize('seed, want', [(1, None), (3, 'noise seed 3, planned 1'),
                                        (None, 'no imu_noise: the noise model was off')])
def test_ks3_6_seed_of_the_score_file_checked(tmp_path, ds, seed, want):
    run = make_plan(tmp_path, ds, platform='hil')
    _, plan = kc.load_plan(run)
    rd, sha = _score_dir(ds, 'X1', seed)
    rows = [dict(run_uid='X1', run_outcome='dat', results_dir=rd, gate_json_sha256=sha)]
    got = kc.seed_problems(plan, rows, {'X1': plan[0]['order']}, ds)
    assert (got == []) if want is None else (len(got) == 1 and want in got[0])


def test_ks3_6_judged_hil_run_without_score_file_reported(tmp_path, ds):
    run = make_plan(tmp_path, ds, platform='hil')
    _, plan = kc.load_plan(run)
    rows = [dict(run_uid='X1', run_outcome='dat'), dict(run_uid='X2', run_outcome='hong_he_do')]
    got = kc.seed_problems(plan, rows, {'X1': plan[0]['order'], 'X2': plan[1]['order']}, ds)
    assert len(got) == 1 and got[0].startswith('X1: judged HIL run without a score file')


def test_ks3_6_check_reads_the_seed_of_a_lost_hil_run(tmp_path, ds, capsys):
    """Through check: a HIL run lost to the tool keeps its score file (gate_json_sha256 only); its seed is checked."""
    run = make_plan(tmp_path, ds, platform='hil')
    plan = plan_csv(run)
    rd, sha = _score_dir(ds, 'H1', 4)
    r = {k: '' for k in rl.TUNING_COLS}
    r.update(run_uid='H1', session_id='B1', platform='HIL', stage='final_hil', campaign='RQ2',
             gain_set_id=plan[0]['gain_set_id'], trajectory=plan[0]['trajectory'], speed_mps=plan[0]['speed_mps'],
             run_outcome='hong_he_do', controller=plan[0]['controller'], results_dir=rd, gate_json_sha256=sha)
    rl.append_row(os.path.join(ds, rl.TUNING), rl.TUNING_COLS, r)
    kc.main(['check', run, '--dataset', ds])
    assert 'H1: noise seed 4, planned 1' in capsys.readouterr().out
