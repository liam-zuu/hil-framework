"""Joined captures in receive order (a firmware boot inside the run) through the campaign clock check and the
ledger. J5-9 option A is replaced by P-A (Liam 29/11, X3 M2 direction (i)): a run with a boot ID change never
counts; the boot evidence of the capture is still read and hashed."""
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


def copied(folder):
    """The whole real capture C8-L-F02-1 (CSV and its sidecars) as folder/esp32.csv: no boot change and no operation
    (thao_tac_of; a joined capture cut at 100 s has an ultrasonic summary that no longer ties: khoa_sieu_am)."""
    log = folder / 'esp32.csv'
    for suffix in ('', '.events.txt', '.raw.jsonl', '.segments.csv'):
        src = sidecar(OLD, suffix)
        if src.exists():
            sidecar(log, suffix).write_bytes(src.read_bytes())
    return log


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
    score.write_text(json.dumps(dict(esp32_sha256=sha(log), frames_sha256=sha(Path(frames)), thao_tac=list(ops))))
    path = log.parent / 'gio.json'
    rc = G.main(['--frames', str(frames), '--esp32', str(log), '--score', str(score), '--task', 'O1-F02',
                 '--out', str(path)])
    assert rc == 0
    return path, json.loads(path.read_bytes())


@requires_c8
@pytest.mark.parametrize('transcript', [False, True], ids=['raw', 'events-and-raw'])
def test_x3_boot_never_counts_and_keeps_the_boot_hashes(tmp_path, transcript):
    # P-A (M2R-1): was test_x3_boot_counts_once_and_rehashes_capture (J5-9: counted once)
    log, last, upper = joined(tmp_path, 100, transcript=transcript)
    # the capture cut at 100 s also has an untied ultrasonic summary: the operations of the run (score.json) are both
    ops = ['boot', 'khoa_sieu_am']
    assert G.thao_tac_capture(str(log))[0] == ops
    clock, g = clock_file(log, slipped_frames(tmp_path), ops=ops)
    tb = g['kiem_gio_d1']['truoc_boot']
    assert g['kiem']['t_boot_log_s'] is None and tb['t_boot_log_s'] is None
    assert g['kiem']['t_boot_pi_tren_s'] == upper > last > g['cua_so_ghep_log_s'][1]
    assert g['L_s'] > g['U_s'] and g['kiem_gio_d1']['trang_thai'] == 'truot'
    assert tb['co_boot'] and not tb['du_cua_so'] and g['dem_truot_kiem_gio'] is False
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
    row = rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), queries=(before, after),
                 fail_cause=rl.BOOT_FAIL, c8b_gio=str(clock), esp32_log=log.name)
    assert row['fail_cause'] == rl.BOOT_FAIL and row['dem_truot_kiem_gio'] == 'false'
    assert 'san_gio_c8b_n' not in next(r for r in rl.summary(ds) if r['campaign'] == 'A-LADRC')
    # the gate recomputes the slip from the capture: a boot, so not counted, as the file says
    rl.gate_c8._m2(g, ops, 'file_gio', root=str(tmp_path), log_path=str(log))
    with pytest.raises(rl.gate_c8.GateFileError, match='M2R-2'):
        rl.gate_c8._m2(dict(g, dem_truot_kiem_gio=True), ops, 'file_gio', root=str(tmp_path), log_path=str(log))


@pytest.fixture
def open_boot_run(tmp_path):
    ds = str(tmp_path / 'ds')
    Path(ds).mkdir()
    rl.migrate(ds)
    rl.begin(ds, 'S', 'A-LADRC', 'HW', 'LADRC', 'O1-F02', '0.2', 'screen', gain_set='A-LADRC/G01')
    return ds


@requires_c8
@pytest.mark.parametrize('side', ['before', 'after'])
def test_x3v2_5_query_ids_of_a_boot_run(tmp_path, open_boot_run, side):
    # P-A: a boot run never counts, so its replies are not matched to the capture IDs any more; the saved replies
    # are still read again by the summary (R134 (1))
    log, _, _ = joined(tmp_path, 100, transcript=side == 'after')
    clock, g = clock_file(log, slipped_frames(tmp_path))
    assert not g['dem_truot_kiem_gio']
    ds = open_boot_run
    before, _ = rl.fake_queries(boot='a8b0e9d6')
    _, after = rl.fake_queries(boot='eb77128d')
    bad_before, bad_after = rl.fake_queries(boot='cafebabe')
    row = rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), fail_cause=rl.BOOT_FAIL,
                 queries=(bad_before, after) if side == 'before' else (None, bad_after), c8b_gio=str(clock),
                 esp32_log=log.name)
    assert row['dem_truot_kiem_gio'] == 'false'
    good = (before if side == 'before' else after)['boot']
    row[f'boot_{side}'] = good
    with pytest.raises(rl.LogError, match=f'M2: boot_{side} differs from the saved query'):
        rl.check_c8b_rows([row], ds)


@requires_c8
def test_x3v2_5_after_reply_of_a_boot_run(tmp_path, open_boot_run):
    # P-A: whatever the after reply, a boot run is not counted
    log, last_old, _ = joined(tmp_path, 100)
    raw = sidecar(log, '.raw.jsonl')
    packet = json.loads(raw.read_bytes().splitlines()[-1])
    with raw.open('a', encoding='utf-8') as f:
        for ip, boot in [(packet['ip'], '00000abc'), ('192.0.2.99', 'cafebabe')]:
            payload = base64.b64encode(f'#gain,boot={boot}'.encode()).decode()
            packet.update(ip=ip, t_mono_ns=packet['t_mono_ns'] + 1, b64=payload)
            f.write(json.dumps(packet) + '\n')
    frames = tmp_path / 'frames.csv'
    frames.write_bytes(FRAMES.read_bytes())
    clock, g = clock_file(log, frames)
    assert g['kiem']['t_boot_log_s'] is None and not g['dem_truot_kiem_gio']
    args = dict(results_dir=str(tmp_path), fail_cause=rl.BOOT_FAIL, c8b_gio=str(clock), esp32_log=log.name)
    before, _ = rl.fake_queries(boot='A8B0E9D6')
    _, after = rl.fake_queries(boot='AbC')
    row = rl.end(open_boot_run, 'hong_he_do', queries=(before, after), **args)
    assert row['dem_truot_kiem_gio'] == 'false'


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
@pytest.mark.parametrize('change', ['flag', 'frames'])
def test_x3v2_3_boot_run_recomputed(tmp_path, change):
    # P-A: was the pre-boot replay; a BOOT_FAIL row is never counted, and the gate recomputes a reported slip
    log, _, _ = joined(tmp_path, 100)
    clock, g = clock_file(log, slipped_frames(tmp_path))
    if change == 'frames':
        frames = tmp_path / 'frames.csv'
        frames.write_bytes(FRAMES.read_bytes())
        g['sha256']['frames'] = sha(frames)
    else:
        g['dem_truot_kiem_gio'] = True
    clock.write_text(json.dumps(g), encoding='utf-8')
    row = dict(trajectory='O1-F02', run_uid='S:1', platform='HW', run_outcome='hong_he_do', fail_cause=rl.BOOT_FAIL,
               esp32_log=log.name, results_dir=str(tmp_path), c8b_gio_sha256=sha(clock), dem_truot_kiem_gio='true',
               gain_set_id='G01')
    with pytest.raises(rl.LogError, match='P-A'):
        rl.check_c8b_rows([row])
    with pytest.raises(rl.gate_c8.GateFileError, match='M2R-2'):
        rl.gate_c8._m2(g, ['boot'], 'file_gio', root=str(tmp_path), log_path=str(log))


@requires_c8
@pytest.mark.parametrize('score_kind', ['omitted', 'empty_ops', 'other_log'])
def test_x3v2_4_plain_d1_cannot_bypass_boot(tmp_path, score_kind):
    log, last, _ = joined(tmp_path, 96.6, new_rows=False)
    frames = slipped_frames(tmp_path)
    boot_clock, boot = clock_file(log, frames)
    assert boot['cua_so_ghep_log_s'][1] > last and not boot['dem_truot_kiem_gio']
    if score_kind == 'empty_ops':
        boot_clock.unlink()
        clock, g = clock_file(log, frames, ops=())
        sidecar(log, '.events.txt').unlink()  # the transition is visible in raw alone
    else:
        clock = tmp_path / 'plain.json'
        assert G.main(['--frames', str(frames), '--esp32', str(log), '--task', 'O1-F02', '--out', str(clock)]) == 0
        g = json.loads(clock.read_bytes())
        if score_kind == 'other_log':
            score = tmp_path / 'other_score.json'
            score.write_text(json.dumps(dict(esp32_sha256='0' * 64, thao_tac=[])))
            g['thao_tac_nguon'] = dict(file=score.name, sha256=sha(score))
            clock.write_text(json.dumps(g), encoding='utf-8')
            for suffix in ('.raw.jsonl', '.events.txt'):
                sidecar(log, suffix).unlink()  # the score's foreign ESP32 SHA alone must be refused
    # X3V5-1: the CLI writes the boot of the capture whatever the score says: never a counted slip (P-A); the
    # logged run is refused all the same (sidecars removed after, a foreign score, no boot queries)
    assert not g['dem_truot_kiem_gio'] and g['kiem_gio_d1']['truoc_boot']['co_boot']
    ds = str(tmp_path / 'ds')
    Path(ds).mkdir()
    rl.migrate(ds)
    rl.begin(ds, 'S', 'A-LADRC', 'HW', 'LADRC', 'O1-F02', '0.2', 'screen', gain_set='A-LADRC/G01')
    with pytest.raises(rl.LogError, match='M2'):
        rl.end(ds, 'hong_he_do', completed=1, results_dir=str(tmp_path), fail_cause=rl.C8B_GIO_FAIL, c8b_gio=str(clock))
    assert not rl.read_rows(str(Path(ds) / rl.TUNING))


@requires_c8
def test_x3v2_4_plain_recount_checks_raw_and_refuses_a_blank_flag(tmp_path):
    log = copied(tmp_path)
    clock, g = clock_file(log, slipped_frames(tmp_path), ops=())
    assert g['dem_truot_kiem_gio']
    ds = str(tmp_path / 'ds')
    Path(ds).mkdir()
    rl.migrate(ds)
    rl.begin(ds, 'S', 'A-LADRC', 'HW', 'LADRC', 'O1-F02', '0.2', 'screen', gain_set='A-LADRC/G01')
    qb, qa = rl.fake_queries(boot='a8b0e9d6')                           # M2R-5: a counted slip has both replies
    row = rl.end(ds, 'hong_he_do', results_dir=str(tmp_path), fail_cause=rl.C8B_GIO_FAIL, c8b_gio=str(clock),
                 queries=(qb, qa))
    assert rl.check_c8b_rows([row], ds)[rl.map_key(row)] == 1
    raw = sidecar(log, '.raw.jsonl')
    packet = json.loads(raw.read_bytes().splitlines()[-1])
    packet['b64'] = base64.b64encode(b'#gain,boot=eb77128d\n').decode()
    with raw.open('a', encoding='utf-8') as f:
        f.write(json.dumps(packet) + '\n')
    with pytest.raises(rl.LogError, match='M2'):
        rl.summary(ds)
    # M2R-8: a flag taken off the row is refused (no row of an older writer counts)
    for blank in (dict(row, dem_truot_kiem_gio=''), {k: v for k, v in row.items() if k != 'dem_truot_kiem_gio'}):
        with pytest.raises(rl.LogError, match='M2R-8'):
            rl.check_c8b_rows([blank], ds)


@requires_c8
def test_x3_boot_requires_marker_and_score(tmp_path):
    frames = slipped_frames(tmp_path)
    log, last, _ = joined(tmp_path, 100, new_rows=False)
    clock, g = clock_file(log, frames)
    assert g['kiem']['t_boot_log_s'] is None and not g['dem_truot_kiem_gio']        # P-A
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


@requires_c8
@pytest.mark.parametrize('missing', ['raw', 'transition'])
def test_x3v2_6_unlocated_clock_restart_writes_null(tmp_path, open_boot_run, missing, capsys):
    log, _, _ = joined(tmp_path, 100, marker=missing != 'transition')
    if missing == 'raw':
        sidecar(log, '.raw.jsonl').unlink()  # events alone cannot place the cut among CSV rows
    frames = slipped_frames(tmp_path)
    plain = tmp_path / 'plain.json'
    assert G.main(['--frames', str(frames), '--esp32', str(log), '--task', 'O1-F02', '--out', str(plain)]) == 2
    assert 'timestamp_us does not increase' in capsys.readouterr().err and not plain.exists()
    clock, g = clock_file(log, frames)
    tb = g['kiem_gio_d1']['truoc_boot']
    assert g['kiem']['t_boot_log_s'] is None and tb['t_boot_log_s'] is None
    assert tb['co_boot'] and not tb['du_cua_so'] and tb['ly_do']
    assert tb['trang_thai'] is None and g['dem_truot_kiem_gio'] is False                # P-A: no pre-boot result
    assert g['ket_luan'] == 'chua_ket_luan' and g['cua_so_ghep_log_s'] is None
    row = rl.end(open_boot_run, 'hong_he_do', results_dir=str(tmp_path), fail_cause=rl.BOOT_FAIL,
                 c8b_gio=str(clock), esp32_log=log.name)
    assert row['dem_truot_kiem_gio'] == 'false'
    assert rl.check_c8b_rows([row], open_boot_run).get(rl.map_key(row), 0) == 0


@requires_c8
def test_x3v2_6_missing_raw_before_motion_has_no_window(tmp_path):
    log, _, _ = joined(tmp_path, 59, new_rows=False)
    sidecar(log, '.raw.jsonl').unlink()
    _, g = clock_file(log, FRAMES)
    tb = g['kiem_gio_d1']['truoc_boot']
    assert g['cua_so_ghep_log_s'] is None and tb['t_boot_log_s'] is None
    assert tb['ly_do'] and tb['trang_thai'] is None and g['dem_truot_kiem_gio'] is False  # P-A


@requires_c8
def test_x3_boot_old_prefix_is_checked(tmp_path):
    # P-A: covered_boot_time is gone (no pre-boot count); the receive-order cut of the old prefix is still checked
    log, last, _ = joined(tmp_path, 100)
    _, g = clock_file(log, FRAMES)
    assert g['kiem_gio_d1']['trang_thai'] == 'dat' and not g['dem_truot_kiem_gio']
    rows, dropped = G.read_log(str(log), thao_tac=['boot'])
    times = [int(r['timestamp_us']) / 1e6 for r in rows]
    assert dropped == 0 and times[-1] == last
    # Move the new-ID packet past a restarted data line. That line now belongs to the
    # prefix in receive order and must fail the old clock's monotonicity check.
    raw = sidecar(log, '.raw.jsonl')
    packets = raw.read_bytes().splitlines(keepends=True)
    packets[-5], packets[-4] = packets[-4], packets[-5]
    raw.write_bytes(b''.join(packets))
    with pytest.raises(G.GioError, match='timestamp_us does not increase'):
        G.read_log(str(log), thao_tac=['boot'])