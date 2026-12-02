"""tools/s06_t2_check.py (S06 T2) on synthetic step logs in the format of rpi5/step_log.py."""
import json
import os
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'rpi5')]
import s06_t2_check as t2  # noqa: E402
from step_log import CSV_HEADER, format_row  # noqa: E402

N_OK = 620_000            # 620 s: 10 s discarded + 610 s scored


def write(tmp_path, n=N_OK, late=(), end_late=(), skip=(), overflow=0, lost=0, name='steps.csv', meta=True,
          argv=None, near=(), cut_last=0, res_s=1e-9, t_base=5_000_000_000):
    """CSV + .json as run_hil --step-log writes them (counters of the whole drained ring); cut_last drops
    that many rows from the CSV only (as a truncated copy)."""
    p = tmp_path / name
    with open(p, 'w', newline='\n') as f:
        f.write(CSV_HEADER + '\n')
        for k in range(n - cut_last):
            if k in skip:
                continue
            ts = t_base + k * 1_000_000
            td = ts + (1_200_000 if k in late else (1_000_500 if k in near else 400_000))
            te = ts + (1_100_000 if k in end_late else 600_000)
            if k in late:
                te = max(te, td + 1000)
            if k in near:
                te = td + 100                       # 1000.6 µs: also within 1 µs of the next deadline
            f.write(format_row((k, ts, ts + 20_000, td, te)) + '\n')
    if meta:
        m = dict(rows=n - len(skip), first_step=0, steps_written=n, overflow=overflow, lost_or_torn=lost,
                 monotonic_resolution_s=res_s)
        if argv is not None:
            m['argv'] = argv
        json.dump(m, open(str(p) + '.json', 'w'))
    return str(p)


@pytest.mark.parametrize('argv, want', [(None, None), (['run_hil.py', '--step-log', 's.csv'], False),
                                        (['run_hil.py', '--frame-log', 'f.npz', '--step-log', 's.csv'], True)])
def test_frame_log_flag_reported(tmp_path, argv, want):
    r = t2.check_run(write(tmp_path, argv=argv))
    assert r['frame_log'] is want and r['status'] == 'pass'
    assert (argv is None) == any('dòng lệnh' in n for n in r['notes'])


def test_clean_run_passes(tmp_path):
    r = t2.check_run(write(tmp_path))
    assert r['status'] == 'pass' and r['misses'] == 0 and r['t_end_late'] == 0
    assert r['steps_discarded'] == 10_000 and r['steps_scored'] == N_OK - 10_000
    assert abs(r['done_max_us'] - 400) < 1e-6 and abs(r['start_max_us'] - 20) < 1e-6
    assert t2.main([write(tmp_path, name='b.csv')]) == 0


def test_miss_and_clusters(tmp_path):
    late = {20_000, 20_050, 300_000}         # two clusters (gap 50 <= 100), one apart
    r = t2.check_run(write(tmp_path, late=late))
    assert r['status'] == 'fail' and r['misses'] == 3 and r['miss_clusters'] == 2
    assert r['cluster_spacing_steps'] == [300_000 - 20_050]
    assert r['miss_col_mismatch'] == 0


def test_miss_in_first_10_s_not_scored(tmp_path):
    r = t2.check_run(write(tmp_path, late={5_000}))
    assert r['status'] == 'pass' and r['misses'] == 0


def test_t_end_after_next_deadline_fails(tmp_path):
    r = t2.check_run(write(tmp_path, end_late={100_000}))
    assert r['status'] == 'fail' and r['t_end_late'] == 1 and r['misses'] == 0


@pytest.mark.parametrize('kw', [dict(overflow=1), dict(lost=2), dict(skip={50_000}), dict(meta=False)])
def test_data_loss_is_failure(tmp_path, kw):
    r = t2.check_run(write(tmp_path, **kw))
    assert r['status'] == 'fail_data_loss'


def test_too_short_and_exit_codes(tmp_path, capsys):
    short = write(tmp_path, n=300_000, name='s.csv')
    assert t2.check_run(short)['status'] == 'too_short'
    assert t2.main([short]) == 3
    assert '#ket_qua,ma=3,ly_do=khong_du_dieu_kien' in capsys.readouterr().out
    assert t2.main([short, write(tmp_path, late={400_000}, name='f.csv')]) == 1
    assert '#ket_qua,ma=1' in capsys.readouterr().out
    assert t2.main([write(tmp_path, near={300_000}, res_s=1e-6, name='n.csv')]) == 3
    assert 'ly_do=chua_ket_luan' in capsys.readouterr().out


@pytest.mark.parametrize('bad', ['nan', 'inf'])
def test_c1_10_non_finite_row_is_data_loss(tmp_path, bad):
    # a late step whose t_done is NaN: `lat > 1000` is False, it would count as met
    p = write(tmp_path)
    lines = open(p).read().splitlines()
    f = lines[300_000].split(',')
    f[3] = bad
    lines[300_000] = ','.join(f)
    open(p, 'w', newline='\n').write('\n'.join(lines) + '\n')
    r = t2.check_run(p)
    assert r['status'] == 'fail_data_loss' and r['non_finite_rows'] == 1


def test_c2_5_all_rows_non_finite_is_data_loss(tmp_path, capsys):
    # every row NaN: a failure of that run, and the runs scored with it keep their result
    p = write(tmp_path, name='nan.csv')
    lines = open(p).read().splitlines()
    open(p, 'w', newline='\n').write('\n'.join(lines[:1] + [','.join(['nan'] * 6)] * 3) + '\n')
    r = t2.check_run(p)
    assert r['status'] == 'fail_data_loss' and r['non_finite_rows'] == 3
    good = write(tmp_path, name='ok.csv')
    assert t2.main([good, p]) == 1
    out = capsys.readouterr().out
    assert 'ok.csv: pass' in out and 'nan.csv: fail_data_loss' in out and out.splitlines()[-1] == '#ket_qua,ma=1'
    assert t2.main([p]) == 1


def test_c1_10_non_finite_resolution_is_data_loss(tmp_path):
    p = write(tmp_path)
    m = json.load(open(p + '.json'))
    m['monotonic_resolution_s'] = float('nan')
    json.dump(m, open(p + '.json', 'w'))
    assert t2.check_run(p)['status'] == 'fail_data_loss'


def test_x8_uname_reported(tmp_path):
    p = write(tmp_path)
    assert any('uname' in x for x in t2.check_run(p)['notes'])
    m = json.load(open(p + '.json'))
    m['uname'] = 'Linux thesis-hil 6.18'
    json.dump(m, open(p + '.json', 'w'))
    r = t2.check_run(p)
    assert r['uname'] == 'Linux thesis-hil 6.18' and not any('uname' in x for x in r['notes'])


def test_x7_step_log_cost(tmp_path):
    import step_log_cost as c
    out = tmp_path / 'cost.json'
    assert c.main(['--n', '3000', '--no-pace', '--out', str(out)]) == 0
    r = json.load(open(out))
    assert r['n'] == 3000 and r['overflow'] == 0 and 0 <= r['median_us'] <= r['p999_us'] <= r['max_us']
    assert set(r['rt']) == {'sched_fifo', 'cpu_pinned'} and r['uname']


def test_rule_of_three(tmp_path, capsys):
    out = tmp_path / 'sum.json'
    t2.main([write(tmp_path, name=f'r{i}.csv') for i in range(3)] + ['--out', str(out)])
    tot = json.load(open(out))['total']
    assert tot['steps_scored'] == 3 * (N_OK - 10_000)
    assert abs(tot['rule_of_three_upper_95'] - 3 / tot['steps_scored']) < 1e-15
    # S14: with misses the rule of three is no upper bound: not reported, the observed rate is
    t2.main([write(tmp_path, name='m.csv', late={100_000, 200_000}), '--out', str(out)])
    tot = json.load(open(out))['total']
    assert tot['rule_of_three_upper_95'] is None and tot['misses'] == 2
    assert abs(tot['miss_rate_observed'] - 2 / (N_OK - 10_000)) < 1e-15


def test_s4_csv_cut_against_json(tmp_path):
    # the last row cut from the CSV: still continuous and long enough, but the .json counted it
    r = t2.check_run(write(tmp_path, cut_last=1))
    assert r['status'] == 'fail_data_loss' and r['meta_mismatch']
    p = write(tmp_path, name='old.csv')
    m = json.load(open(p + '.json'))
    del m['steps_written']                               # .json of an older run_hil: not checkable
    json.dump(m, open(p + '.json', 'w'))
    assert t2.check_run(p)['status'] == 'fail_data_loss'


def test_s13_last_step_and_resolution(tmp_path):
    # t_end of the last step after its next deadline (= own deadline + 1 ms) fails
    assert t2.check_run(write(tmp_path, end_late={N_OK - 1}))['status'] == 'fail'
    # done 0.5 µs after the deadline with a 1 µs clock: cannot tell, not concluded
    r = t2.check_run(write(tmp_path, near={300_000}, res_s=1e-6, name='n.csv'))
    assert r['status'] == 'inconclusive' and r['misses'] == 0 and r['near_deadline'] == 2   # done + end
    assert t2.main([write(tmp_path, near={300_000}, res_s=1e-6, name='n2.csv')]) == 3


def s02_argv(i, extra=()):
    """argv of one S02 P2-HIL block-1 run as hil_bench_session runs it (s02_plan.command, HIL_ARGS, seed 1)."""
    return ['run_hil.py', '--test', 'A-C1', '--s02-prep', '3', '--ground', 'traction', '--mu', '0.436',
            '--imu-noise', '20', '--seed', '1', '--step-log', f'/home/pi/s02/r{i}_steps.csv', '--finite-run', *extra]


def chain(tmp_path, sizes, **kw):
    return [write(tmp_path, n=n, name=f'r{i}.csv', argv=s02_argv(i), t_base=5_000_000_000 + i * 10**12, **kw)
            for i, n in enumerate(sizes)]


def test_s02_chain_min_total(tmp_path, capsys):
    # Z9 lượt cấu hình S02 (THESIS 3899e4853): three block-1 runs of 210 s, 10 s dropped in each -> 600 s scored in
    # total with --min-scored-s 0; --min-total-s 600 passes, 601 is too short (mã 3). Claude CODE_S06 29/11.
    runs = chain(tmp_path, [210_000] * 3)
    out = tmp_path / 't2.json'
    assert t2.main([*runs, '--min-scored-s', '0', '--min-total-s', '600', '--out', str(out)]) == 0
    tot = json.load(open(out, encoding='utf-8'))['total']
    assert tot['steps_scored'] == 3 * 200_000 and tot['scored_s'] == pytest.approx(600.0, abs=0.01)
    assert t2.main([*runs, '--min-scored-s', '0', '--min-total-s', '601']) == 3
    assert 'ly_do=khong_du_dieu_kien' in capsys.readouterr().out
    # a miss in one run still fails the chain
    bad = write(tmp_path, n=210_000, late={150_000}, name='bad.csv', argv=s02_argv(9))
    assert t2.main([runs[0], runs[1], bad, '--min-scored-s', '0', '--min-total-s', '600']) == 1


def test_s02_chain_whole_steps(tmp_path):
    # S6G-15 (Codex): 61 982 + 530 940 + 7 078 = 600 000 scored steps is 600 s exactly; a float sum of seconds gives
    # 599.9999999999999 and refused it
    runs = chain(tmp_path, [71_982, 540_940, 17_078])
    out = tmp_path / 't2.json'
    assert t2.main([*runs, '--min-scored-s', '0', '--min-total-s', '600', '--out', str(out)]) == 0
    tot = json.load(open(out, encoding='utf-8'))['total']
    assert tot['total_steps_scored'] == 600_000 == tot['min_total_steps']


def test_s02_chain_same_run_twice(tmp_path):
    # S6G-15 (Codex): one 210 s run given three times must not reach 600 s: the same path, a copy (same SHA-256) or
    # another file of the same --step-log is a command error (mã 2, CB1)
    a = chain(tmp_path, [210_000] * 3)
    assert t2.main([a[0], a[0], a[0], '--min-scored-s', '0', '--min-total-s', '600']) == 2
    cp = tmp_path / 'copy.csv'
    cp.write_bytes(open(a[0], 'rb').read())
    (tmp_path / 'copy.csv.json').write_bytes(open(a[0] + '.json', 'rb').read())
    assert t2.main([a[0], str(cp), a[1], '--min-scored-s', '0', '--min-total-s', '600']) == 2
    other = write(tmp_path, n=210_000, name='o.csv', argv=s02_argv(0), t_base=7 * 10**12)
    assert t2.main([a[0], other, a[1], '--min-scored-s', '0', '--min-total-s', '600']) == 2
    assert t2.main([a[0], a[0], '--min-scored-s', '0']) == 0          # without --min-total-s: as before


@pytest.mark.parametrize('argv', [None, s02_argv(2, ('--mock',)), s02_argv(2, ('--fixed-omega', '1,1,1,1')),
                                  [x if x != '0.436' else '0.5' for x in s02_argv(2)],
                                  [x if x != 'A-C1' else 'T5' for x in s02_argv(2)],
                                  [x for x in s02_argv(2) if x not in ('--s02-prep', '3')],
                                  s02_argv(2, ('--imu-static', '0,0,0,9.81,0'))])
def test_s02_chain_identity(tmp_path, capsys, argv):
    # S6G-15 (Codex): a run that is not an S02 P2-HIL block-1 run (no argv, mock plant, wrong mu, not a group A
    # test, no --s02-prep) is not counted, and the chain is mã 3 khong_du_dieu_kien
    runs = chain(tmp_path, [210_000] * 2) + [write(tmp_path, n=210_000, name='x.csv', argv=argv,
                                                  t_base=9 * 10**12)]
    assert t2.main([*runs, '--min-scored-s', '0', '--min-total-s', '400']) == 3
    assert 'ly_do=khong_du_dieu_kien' in capsys.readouterr().out


def test_s02_chain_identity_by_value(tmp_path):
    # S6G-15 (round 3, Codex): --mu 0.4360 is the same configuration as 0.436 (values, not spelling)
    runs = chain(tmp_path, [210_000] * 2) + [write(tmp_path, n=210_000, name='x.csv', t_base=9 * 10**12,
                                                  argv=[x if x != '0.436' else '0.4360' for x in s02_argv(2)])]
    assert t2.main([*runs, '--min-scored-s', '0', '--min-total-s', '600']) == 0


def test_s6k03_fixed_scoring_window(tmp_path, capsys):
    # S6K-03 (v3.7 K21): schedule 625 s, --score-s 600 scores steps 10 000..609 999 only; a miss after the
    # window is outside the ESP32 log and is not scored, a miss on the last scored step is
    after = write(tmp_path, n=625_000, late={615_000}, name='a.csv')
    assert t2.check_run(after)['status'] == 'fail'                           # no window: the whole tail counts
    r = t2.check_run(after, score_s=600)
    assert r['status'] == 'pass' and r['steps_scored'] == 600_000 and r['steps_after_window'] == 15_000
    assert r['score_steps_wanted'] == 600_000 and r['misses'] == 0
    assert t2.main([after, '--score-s', '600']) == 0
    edge = write(tmp_path, n=625_000, late={609_999}, name='e.csv')
    assert t2.check_run(edge, score_s=600)['misses'] == 1
    assert t2.main([edge, '--score-s', '600']) == 1
    capsys.readouterr()


def test_s6k03_window_too_short_and_bad_flag(tmp_path, capsys):
    short = write(tmp_path, n=609_999, name='s.csv')                          # one step short of the window
    r = t2.check_run(short, score_s=600)
    assert r['status'] == 'too_short' and any('--score-s' in x for x in r['notes'])
    assert t2.main([short, '--score-s', '600']) == 3
    ok = write(tmp_path, n=625_000, name='o.csv')
    assert t2.check_run(ok, score_s=300)['status'] == 'too_short'           # window below --min-scored-s 600
    assert t2.main([ok, '--score-s', '0']) == 2
    capsys.readouterr()


@pytest.mark.parametrize('key', ['overflow', 'lost_or_torn'])
def test_s6k17_missing_counter_is_data_loss(tmp_path, key):
    # S6K-17: a .json without the ring counters cannot show the ring did not overflow
    p = write(tmp_path)
    m = json.load(open(p + '.json'))
    del m[key]
    json.dump(m, open(p + '.json', 'w'))
    r = t2.check_run(p)
    assert r['status'] == 'fail_data_loss' and f'.json thiếu {key}' in r['meta_mismatch']
    assert t2.main([p]) == 1


@pytest.mark.parametrize('key', ['overflow', 'lost_or_torn'])
@pytest.mark.parametrize('val', [None, -1, 1.5, '0'])
def test_s6k5_16_counter_that_is_not_a_count_is_data_loss(tmp_path, key, val):
    # S6K5-16 (Sol round 5): "lost_or_torn": null passed as no loss; a counter must be an integer >= 0
    p = write(tmp_path)
    m = json.load(open(p + '.json'))
    m[key] = val
    json.dump(m, open(p + '.json', 'w'))
    r = t2.check_run(p)
    assert r['status'] == 'fail_data_loss' and any(x.startswith(f'.json {key} = ') for x in r['meta_mismatch'])
    assert t2.main([p]) == 1


def _esp_run(tmp_path, t0_us, t1_us, off=-2e6, rate=1.00002):
    """esp32_events.txt with #run_start/#run_end at Pi times t0_us, t1_us (ESP32 clock = (t_pi - off) / rate) and
    the clock.json of s06_clock_sync for it."""
    to_esp = lambda t: (t - off) / rate                                             # noqa: E731
    ev = tmp_path / 'esp32_events.txt'
    ev.write_text(f'{int(t0_us)}\t#run_start,run=1,timestamp_us={int(to_esp(t0_us))},qseq=0\n'
                  f'{int(t1_us)}\t#run_end,run=1,timestamp_us={int(to_esp(t1_us))},qseq=1\n')
    cj = tmp_path / 'clock.json'
    cj.write_text(json.dumps(dict(offset_us=off, rate=rate, ma=0, esp32_events_abs=os.path.abspath(ev),
                                  frames_abs='x')))
    return str(ev), str(cj)


def test_s6k5_11_scored_steps_inside_the_esp32_run(tmp_path):
    # S6K5-11 (Sol round 5): the scored steps of a s06_load run lie inside #run_start..#run_end of the ESP32 log
    p = write(tmp_path, n=40_000)
    r = t2.check_run(p, min_scored_s=0)
    s0, s1 = r['scored_span_us']
    assert s0 == pytest.approx(5_000_000 + 10_000_000.0) and s1 == pytest.approx(5_000_000 + 40_000_000.0)
    ev, cj = _esp_run(tmp_path, 5_000_000 + 2e6, s1 + 5e6)
    assert t2.main([p, '--min-scored-s', '0', '--esp32-events', ev, '--clock-json', cj]) == 0
    ev, cj = _esp_run(tmp_path, 5_000_000 + 2e6, s1 - 5e6)                           # ESP32 run ends before
    out = str(tmp_path / 'o.json')
    assert t2.main([p, '--min-scored-s', '0', '--esp32-events', ev, '--clock-json', cj, '--out', out]) == 3
    assert json.load(open(out, encoding='utf-8'))['total']['esp32_cover']['ok'] is False
    assert t2.main([p, '--min-scored-s', '0', '--esp32-events', ev]) == 2                # both or none
    assert t2.main([p, p, '--min-scored-s', '0', '--esp32-events', ev, '--clock-json', cj]) == 2
