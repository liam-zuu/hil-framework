"""Hiệu chuẩn chi phí ghi vết T7 trên bàn, S06 §4.1 / TS-14."""
import argparse
import json
import math
import re
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import s06_t7_check as t7


def provenance(raw, raw_sha, meta, ready, env, period_us):
    """Đối chiếu định danh trong log với kết quả collector đã kiểm trên file .bin."""
    if meta.get('board') != 'hil' or raw_sha != meta.get('raw_sha256'):
        raise t7.InputError(f'{raw}: sai phía bàn hoặc SHA-256 log khác meta.yaml')
    if ready.get('env') != env or meta.get('expect_env') != env or meta.get('ready_env') != env:
        raise t7.InputError(f'{raw}: cần {env}, READY env={ready.get("env")}, '
                            f'meta expect_env={meta.get("expect_env")}, ready_env={meta.get("ready_env")}')
    if 'ready' in meta and meta['ready'] != ready:
        raise t7.InputError(f'{raw}: READY trong meta.yaml khác log')
    if int(ready['period_us']) != period_us or ready.get('start') != 'go':
        raise t7.InputError(f'{raw}: READY period_us/start không khớp lượt {env} chờ G')
    fw, elf = ready.get('fw'), ready.get('elf', '')
    bin_sha = meta.get('firmware_bin_sha256')
    if (not fw or fw != meta.get('ready_fw') or not re.fullmatch('[0-9a-f]{64}', elf)
            or meta.get('ready_elf') != elf or meta.get('firmware_bin_elf_sha256') != elf
            or meta.get('firmware_bin_matches_ready') is not True
            or not isinstance(bin_sha, str) or not re.fullmatch('[0-9a-f]{64}', bin_sha)):
        raise t7.InputError(f'{raw}: binary/ELF/commit khác READY hoặc thiếu SHA-256 binary')
    return dict(raw=str(raw), raw_sha256=raw_sha, meta_sha256=t7.sha256_file(raw.parent / 'meta.yaml'),
                firmware_bin_sha256=bin_sha, ready=ready, esp32_fw=fw, h7_fw=meta.get('h7_firmware'),
                frames_sha256_from_meta=meta.get('frames_sha256'),
                capture_tool_commit=meta.get('capture_tool_commit'),
                capture_tool_sha256=meta.get('capture_tool_sha256'))


def window(start, end, boot_s):
    # wait_s dùng vTaskDelay ở tick 100 Hz. MK_END có thể sớm dưới một tick,
    # hoặc muộn do lịch task. Dừng ở mốc đến trước trong MK_END và hạn danh định.
    limit = start + boot_s * 1_000_000
    if start < 0 or boot_s <= 0 or end < limit - 10_000:
        raise t7.InputError(f'cửa sổ [{start}, {end}) không đủ boot_s={boot_s}')
    return dict(start_us=start, end_us=min(limit, end), boot_s=boot_s)


def report_stats(kind, n, first, last, win):
    if n < t7.WRAP + 1:
        raise t7.InputError(f'{kind}: {n} report, cần ít nhất 257')
    if not win['start_us'] <= first < last < win['end_us']:
        raise t7.InputError(f'{kind}: đầu/cuối {first}, {last} ngoài cửa sổ hoặc sai thứ tự')
    span = last - first
    return dict(n=n, first_us=first, last_us=last, span_us=span, mean_us=span / (n - 1))


def with_trace(directory, env):
    run = t7.Run(directory, 'ban')
    phase = t7.BOOT_PHASE[env]
    ready = run.p['ready']
    info = provenance(directory / 'raw.txt', run.raw_sha256, run.meta, ready, env, t7.ENVS[env])
    errors, _ = t7.stream_check(run, phases=(phase,))
    if errors or run.p['version'] != 2:
        raise t7.InputError(f'{directory}: vết v2 không đủ: {", ".join(errors)}')
    analysis = t7.Analysis(run)
    init = analysis.phase_marks(phase, t7.MK_INIT_DONE)
    end = analysis.phase_marks(phase, t7.MK_END)
    if len(init) != 1 or init[0]['b'] != 0 or len(end) != 1 or end[0]['k'] <= init[0]['k']:
        raise t7.InputError(f'{directory}: {phase} thiếu mốc init thành công hoặc mốc kết thúc')
    if any(p == phase for p, _, _ in analysis.f2_bad) or any(s.startswith(phase + ':') for s in analysis.loss):
        raise t7.InputError(f'{directory}: thiếu byte hoặc không tách được report {phase}')
    win = window(init[0]['t'], end[0]['t'], int(ready['boot_s']))
    times = {kind: [] for kind in t7.KIND_ID}
    for rep in analysis.reports:
        if rep['phase'] == phase:
            rd = run.recs[rep['k']]
            rx_us = rd['t'] + rd['a']  # CS lên của lần RD mang report (t = CS xuống, a = độ rộng CS)
            if win['start_us'] <= rx_us < win['end_us']:
                times[rep['kind']].append(rx_us)
    reports = {}
    for kind, ts in times.items():
        if not ts:
            raise t7.InputError(f'{directory}: thiếu {kind} trong {phase} sau imu_init')
        reports[kind] = report_stats(kind, len(ts), ts[0], ts[-1], win)
    return dict(**info, window=win, reports=reports)


def without_trace(path, env, period_us):
    raw = path / 'raw.txt' if path.is_dir() else path
    meta = t7.read_meta(raw.parent / 'meta.yaml')
    ready, rows = None, {}
    for line in raw.read_text(encoding='utf-8').splitlines():
        if line.startswith('COST READY '):
            if ready is not None:
                raise t7.InputError(f'{raw}: lặp COST READY')
            ready = t7.kv(line)
        elif line.startswith('COST REPORT '):
            fields = t7.kv(line)
            kind = fields.get('kind')
            if ready is None or kind not in t7.KIND_ID or kind in rows:
                raise t7.InputError(f'{raw}: COST REPORT sai thứ tự, lặp hoặc sai loại {kind}')
            rows[kind] = fields
        elif line.startswith(('COST ERROR', 'TRACE READY')):
            raise t7.InputError(f'{raw}: {line}')
    if ready is None or rows.keys() != t7.KIND_ID.keys():
        raise t7.InputError(f'{raw}: cần COST READY và đủ ba loại report, có {list(rows)}')
    info = provenance(raw, t7.sha256_file(raw), meta, ready, env, period_us)
    bounds = {(int(r['start_us']), int(r['end_us'])) for r in rows.values()}
    if len(bounds) != 1:
        raise t7.InputError(f'{raw}: ba dòng tổng kết khác cửa sổ')
    start, end = bounds.pop()
    win = window(start, end, int(ready['boot_s']))
    reports = {}
    for kind, r in rows.items():
        stats = report_stats(kind, int(r['n']), int(r['first_us']), int(r['last_us']), win)
        if not math.isclose(float(r['mean_us']), stats['mean_us'], rel_tol=0, abs_tol=0.000501):
            raise t7.InputError(f'{raw}: {kind} mean_us khác (last_us-first_us)/(n-1)')
        reports[kind] = stats
    return dict(**info, window=win, reports=reports)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    for hz in (20, 100):
        ap.add_argument(f'--with-{hz}', type=Path, required=True, metavar='DIR',
                        help=f'lượt bàn imu_trace_{hz} của bno_trace_capture.py')
        ap.add_argument(f'--without-{hz}', type=Path, required=True, metavar='LOG',
                        help=f'raw.txt hoặc thư mục imu_notrace_{hz}, có meta.yaml cạnh log')
    ap.add_argument('--out', type=Path, required=True, help='file cost.json, file chi tiết cạnh nó')
    args = ap.parse_args(argv)
    costs = {}
    details = dict(tool_commit=t7.tool_commit(), tool_sha256=t7.sha256_file(__file__),
                   method='(last_us-first_us)/(n-1); with: SPI CS rising; without: SH-2 RX; '
                          'select the same kind on both sides with maximum abs(with_us/without_us-1)',
                   runs={})
    try:
        for env, period in t7.ENVS.items():
            hz = env.rsplit('_', 1)[1]
            with_run = with_trace(getattr(args, f'with_{hz}'), env)
            without_run = without_trace(getattr(args, f'without_{hz}'), f'imu_notrace_{hz}', period)
            if with_run['window']['boot_s'] != without_run['window']['boot_s']:
                raise t7.InputError(f'{env}: boot_s hai lượt khác nhau')
            if with_run['h7_fw'] != without_run['h7_fw']:
                raise t7.InputError(f'{env}: hai lượt bàn khác firmware H7')
            periods = {kind: dict(with_us=with_run['reports'][kind]['mean_us'],
                                  without_us=without_run['reports'][kind]['mean_us']) for kind in t7.KIND_ID}
            # Một bất định dùng chung cho cả ba loại. Giữ cặp có độ lệch lớn nhất.
            selected = max(periods, key=lambda k: abs(periods[k]['with_us'] / periods[k]['without_us'] - 1))
            costs[env] = periods[selected]
            details['runs'][env] = dict(selected_kind=selected, with_trace=with_run, without_trace=without_run)
        detail_path = args.out.with_name(args.out.stem + '_details.json')
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=args.out.parent) as staging:
            cost_tmp = Path(staging) / 'cost.json'
            detail_tmp = Path(staging) / 'details.json'
            cost_tmp.write_text(json.dumps(costs, indent=2) + '\n', encoding='utf-8')
            detail_tmp.write_text(json.dumps(details, indent=2) + '\n', encoding='utf-8')
            detail_tmp.replace(detail_path)
            cost_tmp.replace(args.out)
    except (t7.InputError, OSError, ValueError, KeyError, TypeError, OverflowError) as ex:
        print(f'lỗi đầu vào hoặc ghi file: {ex}', file=sys.stderr)
        return 2
    print(f'{args.out}\n{detail_path}')
    return t7.stm.report_result(0)


if __name__ == '__main__':
    sys.exit(main())
