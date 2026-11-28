"""J5-9 option A. Join captures in receive order and run the campaign clock check and ledger."""
import base64
import csv
import hashlib
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import c8b_gio as G
import rq3_log as rl

REAL = Path('D:/CLAUDE_THESIS/05_DATA/results/C8/2026-11-20_run02')
OLD = REAL / 'pi/C8-L-F02-1.csv'
NEW = REAL / 'pi/C8-P-F02-2.csv'
FRAMES = REAL / 'track33_cuoi/doan3/C8-L-F02-1/frames.csv'
requires_c8 = pytest.mark.skipif(not OLD.exists(), reason='C8 run02 capture unavailable')


def sidecar(path, suffix):
    return path.with_name(path.name + suffix)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def joined(folder, cutoff_s, *, new_rows=True, marker=True, transcript=False):
    """Use the real old prefix and the new capture's gain packet and data, restarting its ESP clock."""
    log = folder / 'esp32.csv'
    raw = sidecar(log, '.raw.jsonl')
    event_file = sidecar(log, '.events.txt')
    with OLD.open(encoding='utf-8') as source:
        lines = [source.readline().strip()]
    packets, events, offsets = [], [], []
    with sidecar(OLD, '.raw.jsonl').open(encoding='utf-8') as source:
        for record in source:
            packet = json.loads(record)
            line = base64.b64decode(packet['b64']).decode().strip()
            if line.startswith('#'):
                events.append(line)
                if transcript and 'boot=' in line:
                    continue  # old ID available only in the transcript
            else:
                stamp = int(line.split(',', 1)[0])
                if stamp > cutoff_s * 1e6:
                    break
                offsets.append(packet['t_mono_ns'] - stamp * 1000)
                lines.append(line)
            packets.append(packet)
    last_old = int(lines[-1].split(',', 1)[0]) / 1e6
    old_count = len(lines) - 1
    # A 200 ms delay (within the observed 217 ms maximum) puts B across the short case's window end.
    event_ns = packets[-1]['t_mono_ns'] + 200_000_000
    first_new = next(s.split(' ', 1)[1] for s in sidecar(NEW, '.events.txt').read_text().splitlines() if 'boot=' in s)
    if not marker:
        first_new = first_new.replace('eb77128d', 'a8b0e9d6')
    events.append(first_new)

    def packet_at(line, ns):
        return dict(t_mono_ns=ns, ip=packets[0]['ip'], b64=base64.b64encode((line + '\n').encode()).decode())

    packets.append(packet_at(first_new, event_ns))
    if new_rows:
        with NEW.open(encoding='utf-8') as src:
            next(src)
            for i in range(4):
                _, values = next(src).strip().split(',', 1)
                line = f'{10000 * (i + 1)},{values}'
                lines.append(line)
                packets.append(packet_at(line, event_ns + (i + 1) * 10_000_000))
    log.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    with sidecar(OLD, '.segments.csv').open(encoding='utf-8') as src:
        segments = [src.readline().strip() for _ in range(old_count + 1)]
    with sidecar(NEW, '.segments.csv').open(encoding='utf-8') as src:
        for i, mark in enumerate(csv.DictReader(src)):
            if i >= len(lines) - 1 - old_count:
                break
            segments.append(f'{old_count + i + 1},{mark["log_seq"]},{10000 * (i + 1)},1,{mark["status"]}')
    sidecar(log, '.segments.csv').write_text('\n'.join(segments) + '\n', encoding='utf-8')
    raw.write_text(''.join(json.dumps(p) + '\n' for p in packets), encoding='utf-8')
    event_file.write_text('\n'.join(events) + '\n', encoding='utf-8')
    return log, last_old, (event_ns - min(offsets)) / 1e9


def slipped_frames(folder):
    # Advance only camera speed by six frames so D(speed_cnt) exceeds the upper IMU bound.
    with FRAMES.open(encoding='utf-8', newline='') as f:
        rows = list(csv.DictReader(f))
    speed = [r['speed'] for r in rows]
    path = folder / 'frames.csv'
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        for i, r in enumerate(rows):
            writer.writerow(dict(r, speed=speed[min(i + 6, len(rows) - 1)]))
    return path


def clock_file(log, frames, ops=('boot',)):
    score = log.parent / 'score.json'
    score.write_text(json.dumps(dict(esp32_sha256=sha(log), thao_tac=list(ops))))
    path = log.parent / 'gio.json'
    rc = G.main(['--frames', str(frames), '--esp32', str(log), '--score', str(score), '--task', 'O1-F02',
                 '--out', str(path)])
    assert rc == 0
    return path, json.loads(path.read_bytes())


@requires_c8
@pytest.mark.parametrize('transcript', [False, True], ids=['raw', 'events-and-raw'])
def test_x3_boot_counts_once_and_rehashes_capture(tmp_path, transcript):
    log, last, upper = joined(tmp_path, 100, transcript=transcript)
    clock, g = clock_file(log, slipped_frames(tmp_path))
    tb = g['kiem_gio_d1']['truoc_boot']
    assert g['kiem']['t_boot_log_s'] == tb['t_boot_log_s'] == last
    assert g['kiem']['t_boot_pi_tren_s'] == upper > last > g['cua_so_ghep_log_s'][1]
    assert tb['du_cua_so'] and g['L_s'] > g['U_s'] and g['dem_truot_kiem_gio']
    raw, events = sidecar(log, '.raw.jsonl'), sidecar(log, '.events.txt')
    assert g['sha256']['boot_raw'] == sha(raw)
    assert dict(file=raw.name, sha256=sha(raw)) in g['nguon']
    if transcript:
        assert g['sha256']['boot_events'] == sha(events)
    ds = str(tmp_path / 'ds')
    Path(ds).mkdir()
    rl.migrate(ds)
    rl.begin(ds, 'S', 'A-LADRC', 'HW', 'LADRC', 'O1-F02', '0.2', 'screen', gain_set='A-LADRC/G01')
    before, _ = rl.fake_queries(boot='a8b0e9d6')
    _, after = rl.fake_queries(boot='eb77128d')
    def end():
        return rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), queries=(before, after),
                      fail_cause=rl.BOOT_FAIL, c8b_gio=str(clock), esp32_log=log.name)

    original = clock.read_bytes()
    if transcript:
        # Both boot-time fields agree with each other, but claim the Pi upper bound.
        tb['t_boot_log_s'] = g['kiem']['t_boot_log_s'] = upper
    else:
        score = tmp_path / 'score.json'
        score_bytes = score.read_bytes()
        score.write_text(json.dumps(dict(esp32_sha256=sha(log), thao_tac=[])), encoding='utf-8')
        g['thao_tac_nguon']['sha256'] = sha(score)
    clock.write_text(json.dumps(g), encoding='utf-8')
    with pytest.raises(rl.LogError, match='boot time' if transcript else 'score'):
        end()
    clock.write_bytes(original)
    if not transcript:
        score.write_bytes(score_bytes)
    row = end()
    assert row['fail_cause'] == rl.BOOT_FAIL and row['dem_truot_kiem_gio'] == 'true'
    assert next(r for r in rl.summary(ds) if r['campaign'] == 'A-LADRC')['san_gio_c8b_n'] == '1'
    # Same decoded evidence, different bytes. Check replay against the named sidecar even with a spare copy.
    bound = events if transcript else raw
    (tmp_path / 'spare').write_bytes(bound.read_bytes())
    bound.write_bytes((b'\n' if transcript else b' ') + bound.read_bytes())
    with pytest.raises(rl.LogError):
        rl.summary(ds)


@requires_c8
@pytest.mark.parametrize('cutoff', [96.6, 59.0], ids=['straddles', 'before-motion'])
def test_x3_boot_incomplete_window_has_no_bound(tmp_path, cutoff):
    log, last, upper = joined(tmp_path, cutoff)
    _, g = clock_file(log, slipped_frames(tmp_path))
    if cutoff > 90:
        assert last < g['cua_so_ghep_log_s'][1] < upper and g['kiem_gio_d1']['trang_thai'] == 'truot'
    tb = g['kiem_gio_d1']['truoc_boot']
    assert g['kiem']['t_boot_log_s'] is None and tb['t_boot_log_s'] is None
    assert tb['ly_do'] and not tb['du_cua_so'] and not g['dem_truot_kiem_gio']


@requires_c8
def test_x3_boot_requires_marker_and_score(tmp_path):
    frames = slipped_frames(tmp_path)
    log, last, _ = joined(tmp_path, 100, new_rows=False)
    clock, g = clock_file(log, frames)
    assert g['kiem']['t_boot_log_s'] == last and g['dem_truot_kiem_gio']
    clock.unlink()
    joined(tmp_path, 100, marker=False, new_rows=False)
    for case in ['one-id', 'no-ids', 'score-only']:
        if case == 'no-ids':
            raw = sidecar(log, '.raw.jsonl')
            packets = [json.loads(line) for line in raw.read_bytes().splitlines()]
            for p in packets:
                payload = base64.b64decode(p['b64']).replace(b'boot=', b'noboot=')
                p['b64'] = base64.b64encode(payload).decode()
            raw.write_text(''.join(json.dumps(p) + '\n' for p in packets), encoding='utf-8')
            ev = sidecar(log, '.events.txt')
            ev.write_bytes(ev.read_bytes().replace(b'boot=', b'noboot='))
        if case == 'score-only':
            for suffix in ('.raw.jsonl', '.events.txt'):
                sidecar(log, suffix).unlink()
        clock, g = clock_file(log, frames)
        assert g['kiem_gio_d1']['trang_thai'] == 'truot'
        assert g['kiem']['t_boot_log_s'] is None and not g['dem_truot_kiem_gio']
        assert g['kiem_gio_d1']['truoc_boot']['ly_do']
        clock.unlink()
    log, _, _ = joined(tmp_path, 100)
    with pytest.raises(G.GioError, match='timestamp_us does not increase'):
        G.analyse(str(frames), str(log), 'O1-F02', thao_tac=())
    sidecar(log, '.raw.jsonl').unlink()  # the two event IDs alone cannot place a CSV row in receive order
    with pytest.raises(G.GioError, match='timestamp_us does not increase'):
        G.analyse(str(frames), str(log), 'O1-F02', thao_tac=['boot'])


@requires_c8
def test_x3_boot_coverage_uses_bounding_rows_and_checks_the_old_prefix(tmp_path):
    log, last, _ = joined(tmp_path, 100)
    _, g = clock_file(log, FRAMES)
    assert g['kiem_gio_d1']['trang_thai'] == 'dat' and not g['dem_truot_kiem_gio']
    rows, dropped = G.read_log(str(log), thao_tac=['boot'])
    times = [int(r['timestamp_us']) / 1e6 for r in rows]
    assert dropped == 0 and times[-1] == last
    # The final old sample can bracket the window end, but equality is outside the strict rule.
    middle = (times[-2] + last) / 2
    assert G.covered_boot_time(rows, [times[-2], middle]) == last
    assert G.covered_boot_time(rows, [times[-2], last]) is None
    assert G.covered_boot_time(rows, [times[0] - 0.01, middle]) is None
    assert G.covered_boot_time(rows[:-30] + rows[-2:], [times[-31], middle]) is None
    # Move the new-ID packet past a restarted data line. That line now belongs to the
    # prefix in receive order and must fail the old clock's monotonicity check.
    raw = sidecar(log, '.raw.jsonl')
    packets = raw.read_bytes().splitlines(keepends=True)
    packets[-5], packets[-4] = packets[-4], packets[-5]
    raw.write_bytes(b''.join(packets))
    with pytest.raises(G.GioError, match='timestamp_us does not increase'):
        G.read_log(str(log), thao_tac=['boot'])
