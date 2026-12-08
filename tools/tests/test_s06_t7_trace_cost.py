"""Hiệu chuẩn bàn với gói ghép accel + gyro + game RV và log tổng kết cùng lượt."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import s06_t7_check as t7
import s06_t7_trace_cost as cost
from test_s06_t7_check import ELF, RIDS, Trace, advert, write_run


def make_pair(root, hz, problem=''):
    period = 1_000_000 // hz
    env = f'imu_trace_{hz}'
    phase = t7.BOOT_PHASE[env]
    tr = Trace('ban', period, {})
    meta = dict(board='hil', h7_firmware='5ccbd4a', ready_env=env, expect_env=env,
                ready_fw='abc1234', ready_elf=ELF, reset='gpio27', cold_boot=False,
                firmware_bin_matches_ready=True, firmware_bin_sha256='12' * 32,
                firmware_bin_elf_sha256=ELF, trace_format='v2', capture_tool_commit='123abc',
                pi_mono_ns_ready=1000, pi_mono_ns_done=10**12, frames_sha256=None)
    tr.lines.append(f'TRACE READY v2 fw=abc1234 dirty=0 env={env} elf={ELF} '
                    f'period_us={period} boot_s=65 start=go')
    tr.begin(phase)
    tr.chip(0, advert(tr.lengths()))
    tr.input_packet(RIDS)  # report trước MK_INIT_DONE
    start = tr.t
    tr.mark(t7.MK_INIT_DONE, 1 if problem == 'trace_init' else 0)
    for i in range(257):
        tr.t = start + 200 + i * period
        rids = RIDS
        if problem == 'trace_missing' or (i == 0 and problem == 'trace_short'):
            rids = (1, 8)
        tr.input_packet(rids)
    # Chỉ độ rộng CS cuối thay đổi 256 us: chu kỳ theo CS lên tăng đúng 1 us.
    tr.lines[-2] = tr.lines[-2].replace(',60,', ',316,', 1)
    tr.t = start + 65_000_000 - 100
    tr.input_packet(RIDS)  # CS xuống trước hạn, CS lên đúng hạn: ngoài [start,end)
    tr.end(phase)
    tr.begin('S3')
    tr.input_packet(RIDS)
    tr.end('S3')
    tr.lines.append('TRACE DONE')
    traced = root / env
    if problem == 'trace_bin':
        meta['firmware_bin_matches_ready'] = False
    write_run(traced, tr.lines, meta)

    noenv = f'imu_notrace_{hz}'
    ready_env = 'imu_notrace_100' if problem == 'env' else noenv
    rows = [f'COST WAIT v2 env={noenv} period_us={period}',
            f'COST READY fw=abc1234 dirty=0 env={ready_env} elf={ELF} period_us={period} boot_s=65 start=go']
    for kind, delta in [('accel', 1), ('gyro', -10), ('game_rv', 4)]:
        if problem == 'missing' and kind == 'gyro':
            continue
        n = 256 if problem == 'short' and kind == 'game_rv' else 257
        mean = period + delta
        first = 5100
        rows.append(f'COST REPORT kind={kind} n={n} first_us={first} last_us={first + (n-1)*mean} '
                    f'mean_us={mean}.000 start_us=5000 end_us=65005000')
    if problem == 'mean':
        rows[-1] = rows[-1].replace(f'mean_us={period + 4}', 'mean_us=1')
    untraced = root / noenv
    meta.update(expect_env=noenv, ready_env=noenv, trace_format='', firmware_bin_matches_ready=True)
    if problem == 'elf':
        meta['firmware_bin_elf_sha256'] = 'ef' * 32
    write_run(untraced, rows, meta)
    if problem == 'sha':
        with (untraced / 'raw.txt').open('a', encoding='utf-8') as f:
            f.write('\n')
    return traced, untraced


def args_for(root, problem=''):
    args = ['--out', str(root / 'cost.json')]
    for hz in (20, 100):
        traced, untraced = make_pair(root, hz, problem if hz == 20 else '')
        args.extend([f'--with-{hz}', str(traced), f'--without-{hz}',
                     str(untraced / 'raw.txt' if hz == 20 else untraced)])
    return args


def test_cost_two_rates_and_checker_cli(tmp_path, capsys):
    assert cost.main(args_for(tmp_path)) == 0
    assert '#ket_qua,ma=0' in capsys.readouterr().out
    data = json.loads((tmp_path / 'cost.json').read_text())
    detail = json.loads((tmp_path / 'cost_details.json').read_text())
    assert data == {'imu_trace_20': {'with_us': 50001, 'without_us': 49990},
                    'imu_trace_100': {'with_us': 10001, 'without_us': 9990}}
    for env, period in t7.ENVS.items():
        pair = detail['runs'][env]
        assert pair['selected_kind'] == 'gyro'
        for key in ('with_trace', 'without_trace'):
            run = pair[key]
            raw = Path(run['raw'])
            assert run['raw_sha256'] == t7.sha256_file(raw)
            assert run['meta_sha256'] == t7.sha256_file(raw.parent / 'meta.yaml')
            assert run['esp32_fw'] == 'abc1234' and run['h7_fw'] == '5ccbd4a'
            for kind in t7.KIND_ID:
                stats = run['reports'][kind]
                assert stats['n'] == 257 and stats['span_us'] == stats['last_us'] - stats['first_us']
                if key == 'with_trace':
                    assert stats['first_us'] == run['window']['start_us'] + 300
                    assert stats['mean_us'] == period + 1
    # Một lượt bàn tổng hợp chỉ đủ để thử đường đọc hiệu chuẩn của CLI.
    score = tmp_path / 'score'
    rc = t7.main(['--ban', str(tmp_path / 'imu_trace_20'), '--trace-cost', str(tmp_path / 'cost.json'),
                  '--out', str(score)])
    assert rc in (1, 3)
    assert json.loads((score / 'T7_summary.json').read_text(encoding='utf-8'))['trace_cost'] == data


@pytest.mark.parametrize('problem', ['trace_missing', 'trace_short', 'trace_init', 'trace_bin',
                                     'missing', 'short', 'env', 'elf', 'sha', 'mean'])
def test_bad_input_is_2(tmp_path, capsys, problem):
    assert cost.main(args_for(tmp_path, problem)) == 2
    cap = capsys.readouterr()
    assert cap.err and '#ket_qua' not in cap.err + cap.out
    assert not (tmp_path / 'cost.json').exists() and not (tmp_path / 'cost_details.json').exists()
