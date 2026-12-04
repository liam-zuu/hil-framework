"""tools/s02_buoi.py: the S02 session-plan rules K1..K15, classification hints and floor-mark reports.

All runs, clips, sizes, hashes, drift shifts and metric numbers here are made-up values; they only exercise the
rules, never a real measurement.
"""
import csv
import hashlib
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import s02_buoi as sb  # noqa: E402
import s02_plan as sp  # noqa: E402


def _write_runs(run_dir, rows):
    with open(run_dir / 'runs.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=sp.COLUMNS)
        w.writeheader()
        w.writerows([{k: str(x) for k, x in r.items()} for r in rows])


def buoi(tmp_path, n_doan=1, same_test=False, thu_tu_file=True):
    """A valid session fixture: (plan dict, paths dict). Everything is tiny and made up."""
    run_dir = tmp_path / 'run'
    buoi_dir = run_dir / 'buoi1'
    goc = tmp_path / 'goc_c8'
    rows, _blocks = sp.plan('real', ['PID', 'LADRC'], 5, 7)
    rows = [{k: str(x) for k, x in r.items()} for r in rows]
    run_dir.mkdir(parents=True)
    (buoi_dir / 'video').mkdir(parents=True)
    goc.mkdir()
    _write_runs(run_dir, rows)
    for name in ('moc.json', 'hang_de_xuat.json', 'hang_khoa.json', 'a6.json', 'xoay.json', 'xoay_hc.json', 'gate.json'):
        (goc / name).write_text('{}', encoding='utf-8')
    (goc / 'khoa_s7.json').write_text('{"commit_hil": "0"}', encoding='utf-8')

    floor = [r for r in rows if r['condition'] == 'floor']
    if same_test:
        first = floor[0]
        sel = [r for r in floor if r['test_id'] == first['test_id'] and r['controller'] == first['controller']]
    else:
        sel = floor
    lift = next(r for r in rows if r['condition'] == 'lifted')

    plan_rows, clips, clip_ten, manifest, order_rows, luot = [], {}, {}, [], [], []
    nclip = 0

    def add_clip(name, thu_id):
        nonlocal nclip
        nclip += 1
        src = f'TEST{nclip:04d}'
        rel = f'video/{name}_{src}.MOV'
        data = (f'clip {name} {src}\n').encode()
        (buoi_dir / rel).write_bytes(data)
        clips[name] = rel
        clip_ten[name] = src
        digest = hashlib.sha256(data).hexdigest()
        manifest.append(dict(n=nclip, src_folder='usb', src_name=src, bytes=len(data), sha256=digest,
                             created_utc='2026-12-01T00:00:00Z', copied_local='x', copy_s=0, dest=rel,
                             frame_check='ok', measure_rc=0))
        order_rows.append(dict(clip=src, buoc=len(order_rows) + 1, thu_id=thu_id, gio_pc_bam_quay='',
                               gio_pc_dung_quay='', created_utc='', log_pi='', ghi_chu=''))

    doan = {}
    used = 0
    for nd in range(1, n_doan + 1):
        d = f'doan{nd}'
        ha, hb, hm, hz = f'H{nd}a', f'H{nd}b', f'H{nd}m', f'H{nd}z'
        rs = []
        for _ in range(3):
            r = dict(sel[used % len(sel)])
            used += 1
            rs.append(r)
        names = [ha, hb]
        if nd == 1:
            hc = f'HC_goc_s02_{nd}'
            names.append(hc)
        for j, r in enumerate(rs):
            names.append(r['run_id'])
            if j == 0:
                names.append(hm)
        names.append(hz)
        doan[d] = dict(H_a=ha, H_b=hb, H_m=hm, H_z=hz, thu_tu=names)
        for t in names:
            add_clip(t, t)
        for r in rs:
            luot.append(dict(luot=r['run_id'], run_id=r['run_id'], doan=d, log=r['file']))
            p = run_dir / r['file']
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text('dummy log\n', encoding='utf-8')
    lp = run_dir / lift['file']
    lp.parent.mkdir(parents=True, exist_ok=True)
    lp.write_text('dummy lifted log\n', encoding='utf-8')
    (buoi_dir / 'pi' / 'HC_goc_s02_1').mkdir(parents=True)

    with open(buoi_dir / 'video' / 'manifest_usb.csv', 'w', newline='', encoding='utf-8') as f:
        cols = ['n', 'src_folder', 'src_name', 'bytes', 'sha256', 'created_utc', 'copied_local', 'copy_s', 'dest',
                'frame_check', 'measure_rc']
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(manifest)
    if thu_tu_file:
        with open(buoi_dir / 'thu_tu_clip.csv', 'w', newline='', encoding='utf-8') as f:
            cols = ['clip', 'buoc', 'thu_id', 'gio_pc_bam_quay', 'gio_pc_dung_quay', 'created_utc', 'log_pi', 'ghi_chu']
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows(order_rows)

    k = dict(format=sb.FORMAT, buoi='buoi1', ngay='2026-12-01', khoa_s7='khoa_s7.json', moc='moc.json',
             hang_so_de_xuat='hang_de_xuat.json', hang_so_khoa='hang_khoa.json',
             calib=dict(zc=2.632, plumb='-0.4802,-0.0329', car_side=0.1445, tag_h=0.124175),
             chung=dict(a6='a6.json', xoay_hc='xoay_hc.json', xoay='xoay.json'), gate_c8='gate.json',
             thu_tu_clip='thu_tu_clip.csv', doan=doan, clip=clips, clip_ten=clip_ten, luot=luot,
             luot_ke_banh=[dict(run_id=lift['run_id'], log=lift['file'])],
             hc=[dict(ten='HC_goc_s02_1', doan='doan1', pi='pi/HC_goc_s02_1', goc_a=True)],
             moc_bao=[10])
    kp = tmp_path / 'ke_hoach.json'
    kp.write_text(json.dumps(k), encoding='utf-8')
    return k, dict(run_dir=run_dir, buoi_dir=buoi_dir, goc_c8=goc, ke_hoach=kp, rows=rows)


def kiem(k, p, sha=False):
    return sb.kiem_ke_hoach(k, str(p['run_dir']), str(p['buoi_dir']), str(p['goc_c8']), sha)


def test_valid_plan_and_two_segments(tmp_path):
    k, p = buoi(tmp_path)
    assert kiem(k, p) == []
    k2, p2 = buoi(tmp_path / 'two', n_doan=2)
    assert kiem(k2, p2) == []


def test_k1_format(tmp_path):
    k, p = buoi(tmp_path)
    k['format'] = 'khac'
    assert kiem(k, p) == [f'format is not {sb.FORMAT}']


def test_k2_structure(tmp_path):
    k, p = buoi(tmp_path)
    k['ngay'] = ''
    out = kiem(k, p)
    assert len(out) == 1 and 'ngay' in out[0]


def test_k3_roles(tmp_path):
    for change in ('missing', 'empty', 'same'):
        k, p = buoi(tmp_path / change)
        x = k['doan']['doan1']
        if change == 'missing':
            del x['H_m']
        elif change == 'empty':
            x['H_m'] = ''
        else:
            x['H_m'] = x['H_b']
        x['thu_tu'] = [t for t in x['thu_tu'] if t != 'H1m']
        out = kiem(k, p)
        assert len(out) == 1 and 'doan doan1' in out[0] and 'H_a, H_b, H_m, H_z' in out[0]


def test_k4_order(tmp_path):
    k, p = buoi(tmp_path)
    x = k['doan']['doan1']
    x['thu_tu'][1], x['thu_tu'][2] = x['thu_tu'][2], x['thu_tu'][1]
    out = kiem(k, p)
    assert len(out) == 2 and 'thu_tu order' in out[0] and 'do not strictly increase' in out[1]


def test_k5_names(tmp_path):
    k, p = buoi(tmp_path)
    x = k['doan']['doan1']
    x['thu_tu'].insert(2, x['H_a'])
    assert any('twice in thu_tu' in q for q in kiem(k, p))
    k, p = buoi(tmp_path / 'unknown')
    k['doan']['doan1']['thu_tu'].insert(2, 'CLIP_LA')
    out = kiem(k, p)
    assert len(out) == 3 and 'unknown clip CLIP_LA' in out[0]
    assert 'no clip path' in out[1] and 'exactly one needed' in out[2]


def test_k6_luot_entries(tmp_path):
    k, p = buoi(tmp_path)
    k['luot'][0]['run_id'] = ''
    out = kiem(k, p)
    assert any('run_id missing' in q for q in out)
    k, p = buoi(tmp_path / 'twice')
    k['luot'][1]['luot'] = k['luot'][0]['luot']
    assert any('luot name twice' in q for q in kiem(k, p))


def test_k7_hc(tmp_path):
    k, p = buoi(tmp_path)
    k['hc'][0]['goc_a'] = False
    assert kiem(k, p) == ['hc: exactly one entry needs goc_a true']
    k, p = buoi(tmp_path / 'pi')
    k['hc'][0]['pi'] = 'pi/khong_co'
    assert any('is not a directory' in q for q in kiem(k, p))
    k, p = buoi(tmp_path / 'lifted')
    k['doan'] = {}
    k['luot'] = []
    k['hc'] = []
    assert kiem(k, p) == []


def test_k8_runs_csv(tmp_path):
    k, p = buoi(tmp_path)
    rows = list(csv.DictReader(open(p['run_dir'] / 'runs.csv', newline='', encoding='utf-8')))
    rows[0]['file'] = 'logs/khac.csv'
    _write_runs(p['run_dir'], rows)
    out = kiem(k, p)
    assert len(out) == 1 and 'exactly one' in out[0]



def test_k8_log_of_another_controller_or_test(tmp_path):
    """SC1-5 (Sol 02/12): a log whose '#gain' ctrl or sender '#s02_end' test is not the runs.csv row's (two logs
    swapped in runs.csv) is a K8 problem; the run's own files pass; no events/sender file: not checked here."""
    k, p = buoi(tmp_path)
    rows = list(csv.DictReader(open(p['run_dir'] / 'runs.csv', newline='', encoding='utf-8')))
    row = next(r for r in rows if r['run_id'] == k['luot'][0]['run_id'])
    log = p['run_dir'] / row['file']
    ctrl_fw = {'PID': 'PID', 'LADRC': 'ADRC'}[row['controller']]
    nl = '\n'
    (log.parent / (log.name + '.events.txt')).write_text(
        f'2026-12-02T10:00:00 #gain,id=0,ctrl={ctrl_fw},kp_xy=1{nl}', encoding='utf-8')
    (log.parent / (log.stem + '_sender.txt')).write_text(
        f"#s02_end,test={row['test_id']},complete=1{nl}", encoding='utf-8')
    assert kiem(k, p) == []
    other = 'ADRC' if ctrl_fw == 'PID' else 'PID'
    (log.parent / (log.name + '.events.txt')).write_text(f'x #gain,id=0,ctrl={other}{nl}', encoding='utf-8')
    (log.parent / (log.stem + '_sender.txt')).write_text(f'#s02_end,test=A-K9,complete=1{nl}', encoding='utf-8')
    out = kiem(k, p)
    assert len(out) == 2 and all(q.startswith('K8: ') for q in out)
    assert any('#gain ctrl=' in q for q in out) and any('test=A-K9' in q for q in out)


def test_k9_recording_order(tmp_path):
    k, p = buoi(tmp_path)
    rows = list(csv.DictReader(open(p['run_dir'] / 'runs.csv', newline='', encoding='utf-8')))
    i0 = next(i for i, r in enumerate(rows) if r['run_id'] == k['luot'][0]['run_id'])
    i1 = next(i for i, r in enumerate(rows) if r['run_id'] == k['luot'][1]['run_id'])
    rows[i0], rows[i1] = rows[i1], rows[i0]
    _write_runs(p['run_dir'], rows)
    assert any('do not strictly increase' in q for q in kiem(k, p))


def test_k10_clips_manifest(tmp_path):
    k, p = buoi(tmp_path)
    mp = p['buoi_dir'] / 'video' / 'manifest_usb.csv'
    rows = list(csv.DictReader(open(mp, newline='', encoding='utf-8')))
    rows[0]['bytes'] = str(int(rows[0]['bytes']) + 1)
    with open(mp, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    assert any('manifest bytes' in q for q in kiem(k, p))
    assert kiem(k, p, sha=True)


def test_k11_thu_tu_clip(tmp_path):
    k, p = buoi(tmp_path)
    tp = p['buoi_dir'] / 'thu_tu_clip.csv'
    rows = list(csv.DictReader(open(tp, newline='', encoding='utf-8')))
    rows[0], rows[1] = rows[1], rows[0]
    with open(tp, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    assert any('do not strictly increase' in q for q in kiem(k, p))


def test_k12_files_exist(tmp_path):
    k, p = buoi(tmp_path)
    k['moc'] = 'khong_co.json'
    assert any('moc: missing file' in q for q in kiem(k, p))


def test_k13_video_them(tmp_path):
    k, p = buoi(tmp_path)
    k['video_them'] = ['--x', '{khong_co}']
    assert kiem(k, p) == [f'video_them placeholder {{khong_co}} not in {list(sb.THEM_KEYS)}']
    k, p = buoi(tmp_path / 'xoay')
    del k['chung']['xoay']
    k['video_them'] = ['--xoay', '{xoay}']
    assert kiem(k, p) == ['video_them placeholder {xoay} needs chung.xoay']


def test_k14_moc_bao(tmp_path):
    k, p = buoi(tmp_path)
    k['moc_bao'] = [10, True]
    assert kiem(k, p) == ['moc_bao: not a non-empty list of ints']


def test_k15_dung_lai(tmp_path):
    k, p = buoi(tmp_path)
    k['dung_lai'] = {'track2': 'x'}
    assert kiem(k, p) == ['dung_lai: the only allowed key is track1, a non-empty string']


def test_cli_kiem_exit_codes(tmp_path, capsys):
    k, p = buoi(tmp_path)
    args = ['kiem', '--ke-hoach', str(p['ke_hoach']), '--run-dir', str(p['run_dir']), '--buoi-dir', str(p['buoi_dir']),
            '--goc-c8', str(p['goc_c8'])]
    assert sb.main(args) == 0
    assert capsys.readouterr().out.strip().endswith('#ket_qua,ma=0')
    k['ngay'] = ''
    p['ke_hoach'].write_text(json.dumps(k), encoding='utf-8')
    assert sb.main(args) == 1
    assert capsys.readouterr().out.strip().endswith('#ket_qua,ma=1')
    p['ke_hoach'].write_text('{', encoding='utf-8')
    assert sb.main(args) == 2
    assert capsys.readouterr().out.strip().endswith('#ket_qua,ma=2')


def test_goi_y_luot_rules():
    base = dict(status='ok', status_reason='', r_reason='')
    assert sb.goi_y_luot(base, 'sai bai')['cause_group'] == '3'
    assert sb.goi_y_luot({'loi': 'ValueError: x'})['ghi_chu'] == 'not scored: ValueError: x'
    both = sb.goi_y_luot(dict(base, status='broken', status_reason='mat mau', r_reason='clock_sync_failed (x)'))
    assert both['result'] == '' and 'operator decides' in both['ghi_chu']
    broken = sb.goi_y_luot(dict(base, status='broken', status_reason='mat mau'))
    assert (broken['result'], broken['reason']) == ('broken', 'mat mau')
    fault = sb.goi_y_luot(dict(base, r_reason='camera_lost'))
    assert (fault['result'], fault['reason'], fault['cause_group']) == ('replaced', 'camera_lost', '1')
    done = sb.goi_y_luot(base)
    assert done['result'] == 'completed' and done['ghi_chu'] == ''
    other = sb.goi_y_luot(dict(base, r_reason='no_video_file'))
    assert other['result'] == 'completed' and 'not a listed measuring fault' in other['ghi_chu']


def _read_rows(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def test_goi_y_suggestions_warnings_and_runs_csv_untouched(tmp_path, monkeypatch, capsys):
    k, p = buoi(tmp_path, same_test=True)
    before = hashlib.sha256((p['run_dir'] / 'runs.csv').read_bytes()).hexdigest()
    monkeypatch.setattr(sb, '_cham_mot', lambda rd, row: dict(status='ok', status_reason='',
                                                              r_reason='clock_sync_failed (fake)', missing_pct=0.25,
                                                              gen_pause_n=2))
    out = tmp_path / 'hints.csv'
    assert sb.main(['goi_y', '--ke-hoach', str(p['ke_hoach']), '--run-dir', str(p['run_dir']), '--out', str(out)]) == 0
    txt = capsys.readouterr().out
    assert 'CANH BAO:' in txt and 'stop this test' in txt
    rows = _read_rows(out)
    assert len(rows) == 4                                   # three floor runs + one lifted run
    assert all(r['goi_y_result'] == 'replaced' and r['goi_y_cause_group'] == '1' for r in rows)
    assert rows[0]['missing_pct'] == '0.25' and rows[0]['gen_pause_n'] == '2'
    assert hashlib.sha256((p['run_dir'] / 'runs.csv').read_bytes()).hexdigest() == before
    assert sb.main(['goi_y', '--ke-hoach', str(p['ke_hoach']), '--run-dir', str(p['run_dir']), '--out', str(out)]) == 2


def test_goi_y_an_already_filled_row_is_not_overwritten(tmp_path, monkeypatch, capsys):
    k, p = buoi(tmp_path, same_test=True)
    rows = _read_rows(p['run_dir'] / 'runs.csv')
    rid = k['luot'][0]['run_id']
    row = next(r for r in rows if r['run_id'] == rid)
    row['result'], row['reason'], row['cause_group'] = 'completed', 'operator already decided', ''
    _write_runs(p['run_dir'], rows)
    monkeypatch.setattr(sb, '_cham_mot', lambda rd, row: dict(status='ok', r_reason='clock_sync_failed (fake)'))
    out = tmp_path / 'hints.csv'
    assert sb.main(['goi_y', '--ke-hoach', str(p['ke_hoach']), '--run-dir', str(p['run_dir']), '--out', str(out)]) == 0
    got = next(r for r in _read_rows(out) if r['run_id'] == rid)
    assert got['result_hien_co'] == 'completed' and got['reason_hien_co'] == 'operator already decided'
    # If rows2 had overwritten it with replaced/clock_sync_failed, the three matching rows would have triggered the stop warning.
    assert 'CANH BAO' not in capsys.readouterr().out


def test_goi_y_end_to_end_with_the_real_scorer(tmp_path):
    import c7_measure
    import s02_video_metrics as V
    from test_s02_video_metrics import frames_of, hang_so, run_of, _write_log

    k, p = buoi(tmp_path)
    first = k['luot'][0]
    row = next(r for r in p['rows'] if r['run_id'] == first['run_id'])
    test = row['test_id']
    log, tr = run_of(test)
    lp = p['run_dir'] / first['log']
    _write_log(str(lp), log)
    c7_measure.write_frames(str(tmp_path / 'frames.csv'), frames_of(log, tr))
    (tmp_path / 'track.json').write_text('{}', encoding='utf-8')
    hs = hang_so(tmp_path)
    assert V.main(['--frames', str(tmp_path / 'frames.csv'), '--log', str(lp), '--hang-so', hs,
                   '--out', str(p['run_dir'] / 'logs' / (row['run_id'] + '_plant.csv'))]) == 0
    out = tmp_path / 'hints_good.csv'
    assert sb.main(['goi_y', '--ke-hoach', str(p['ke_hoach']), '--run-dir', str(p['run_dir']), '--out', str(out)]) == 0
    got = next(r for r in _read_rows(out) if r['run_id'] == row['run_id'])
    assert got['goi_y_result'] == 'completed' and got['missing_pct'] != '' and got['gen_pause_n'] != ''

    k2, p2 = buoi(tmp_path / 'bad')
    first = k2['luot'][0]
    row = next(r for r in p2['rows'] if r['run_id'] == first['run_id'])
    test = row['test_id']
    log, tr = run_of(test)
    lp = p2['run_dir'] / first['log']
    _write_log(str(lp), log)
    import numpy as np
    rng = np.random.default_rng(4)
    c7_measure.write_frames(str(tmp_path / 'frames_bad.csv'),
                            frames_of(log, tr, speed=lambda t: rng.uniform(0, 0.3, len(t))))
    (tmp_path / 'baddir').mkdir()
    # read_frames only needs the csv; the missing sibling track.json is recorded as None, so no extra file is needed.
    assert V.main(['--frames', str(tmp_path / 'frames_bad.csv'), '--log', str(lp), '--hang-so', hs,
                   '--out', str(p2['run_dir'] / 'logs' / (row['run_id'] + '_plant.csv'))]) == 1
    out = tmp_path / 'hints_bad.csv'
    assert sb.main(['goi_y', '--ke-hoach', str(p2['ke_hoach']), '--run-dir', str(p2['run_dir']), '--out', str(out)]) == 0
    got = next(r for r in _read_rows(out) if r['run_id'] == row['run_id'])
    assert got['goi_y_result'] == 'replaced' and got['goi_y_cause_group'] == '1'
    assert got['goi_y_reason'].startswith('clock_sync_failed')


def _drift():
    return dict(shift_px=dict(per_mark={'10': 1.534, '11': 4.59, '12': 0.2}, median=1.94, max=4.59, max_id=11),
                marks_grown=[dict(id=10, px=2.4)], missing_in_h1=[12], missing_in_h0=[], mark_px=2.0,
                h0_video='h0', h1_video='h1')


def test_bao_moc_fields():
    d = sb.bao_moc(_drift(), [10, 12, 99])
    a, b, c = d['moc']
    assert a['dich_px'] == 1.534 and a['hang'] == 2 and a['du_tang_px'] == 2.4
    assert b['thieu_o_h1'] is True and b['hang'] == 3
    assert c['dich_px'] is None and c['hang'] is None
    assert d['dich_trung_vi_px'] == 1.94 and d['dich_lon_nhat_id'] == 11


def test_cli_moc_writes_and_never_overwrites(tmp_path):
    drift = tmp_path / 'drift.json'
    drift.write_text(json.dumps(_drift()), encoding='utf-8')
    out = tmp_path / 'moc.json'
    args = ['moc', '--drift', str(drift), '--id', '10', '--out', str(out)]
    assert sb.main(args) == 0
    rep = json.loads(out.read_text(encoding='utf-8'))
    assert rep['drift_sha256'] == hashlib.sha256(drift.read_bytes()).hexdigest()
    assert rep['moc'][0]['id'] == 10
    assert sb.main(args) == 2
    bad = tmp_path / 'bad.json'
    bad.write_text('{"vuot": true}', encoding='utf-8')
    assert sb.main(['moc', '--drift', str(bad), '--id', '10', '--out', str(tmp_path / 'x.json')]) == 2


def _write_table(path, rows, cols=None):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cols or list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def test_k6_doan_and_thu_tu_membership(tmp_path):
    k, p = buoi(tmp_path)
    k['luot'][0]['doan'] = 'doan_khong_co'
    assert any('doan doan_khong_co does not exist' in q for q in kiem(k, p))
    k, p = buoi(tmp_path / 'ten')
    k['luot'][0]['luot'] = 'LUOT_KHONG_CO_TRONG_THU_TU'
    assert any('not in thu_tu of doan' in q for q in kiem(k, p))


def test_k7_hc_membership_count_and_lifted_only(tmp_path):
    k, p = buoi(tmp_path)
    k['hc'][0]['ten'] = 'HC_KHONG_CO_TRONG_THU_TU'
    assert any('hc HC_KHONG_CO_TRONG_THU_TU: not in thu_tu' in q for q in kiem(k, p))
    k, p = buoi(tmp_path / 'hai_goc')
    k['hc'].append(dict(k['hc'][0]))
    assert any('exactly one entry needs goc_a true' in q for q in kiem(k, p))
    k, p = buoi(tmp_path / 'lifted_hc')
    hc = k['hc']
    k['doan'] = {}
    k['luot'] = []
    k['hc'] = hc
    assert any('hc must be empty in a lifted-only session' in q for q in kiem(k, p))
    k, p = buoi(tmp_path / 'lifted_luot')
    k['doan'] = {}
    k['hc'] = []
    assert any('luot must be empty in a lifted-only session' in q for q in kiem(k, p))


def test_k8_platform_condition_row_reuse_and_columns(tmp_path):
    k, p = buoi(tmp_path)
    rows = _read_rows(p['run_dir'] / 'runs.csv')
    row = next(r for r in rows if r['run_id'] == k['luot'][0]['run_id'])
    row['platform'] = 'hil'
    _write_runs(p['run_dir'], rows)
    assert any('platform' in q and 'is not real' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'condition')
    rows = _read_rows(p['run_dir'] / 'runs.csv')
    row = next(r for r in rows if r['run_id'] == k['luot'][0]['run_id'])
    row['condition'] = 'lifted'
    _write_runs(p['run_dir'], rows)
    assert any('condition' in q and 'is not floor' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'reuse')
    k['luot_ke_banh'].append(dict(k['luot_ke_banh'][0]))
    assert any('claimed by both' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'columns')
    rows = _read_rows(p['run_dir'] / 'runs.csv')
    cols = [c for c in sp.COLUMNS if c != 'condition']
    rows = [{c: r[c] for c in cols} for r in rows]
    _write_table(p['run_dir'] / 'runs.csv', rows, cols)
    assert any('lacks columns run_id, file, platform, condition' in q for q in kiem(k, p))


def test_k10_missing_clip_src_and_manifest_details(tmp_path):
    k, p = buoi(tmp_path)
    first = next(iter(k['clip']))
    k['clip'][first] = 'video/khong_co.MOV'
    assert any(f'clip {first}: missing file' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'src')
    k['clip_ten'][first] = 'SRC_KHONG_CO'
    assert any('not in manifest_usb.csv' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'hash_rows')
    mp = p['buoi_dir'] / 'video' / 'manifest_usb.csv'
    rows = _read_rows(mp)
    dup = dict(rows[0])
    dup['sha256'] = '0' * 64
    rows.append(dup)
    _write_table(mp, rows)
    assert any('rows disagree on sha256 or bytes' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'reuse_src')
    names = list(k['clip_ten'])
    k['clip_ten'][names[1]] = k['clip_ten'][names[0]]
    assert any('serves both' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'sha')
    rel = k['clip'][first]
    fp = p['buoi_dir'] / rel
    data = bytearray(fp.read_bytes())
    data[0] = ord('A') if data[0] != ord('A') else ord('B')
    fp.write_bytes(bytes(data))
    assert kiem(k, p, sha=False) == []
    assert any('sha256 does not match' in q for q in kiem(k, p, sha=True))

    k, p = buoi(tmp_path / 'no_manifest')
    p2 = dict(p, buoi_dir=tmp_path / 'no_manifest' / 'empty_buoi')
    assert any('missing manifest' in q for q in sb.kiem_ke_hoach(k, str(p['run_dir']), str(p2['buoi_dir']), str(p['goc_c8'])))


def test_k11_thu_id_absent_and_optional_file(tmp_path):
    k, p = buoi(tmp_path)
    tp = p['buoi_dir'] / 'thu_tu_clip.csv'
    rows = _read_rows(tp)
    run_names = [r['luot'] for r in k['luot']]
    row = next(r for r in rows if r['thu_id'] == run_names[0])
    row['thu_id'] = run_names[1]
    _write_table(tp, rows)
    assert any('is neither run_id' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'hc')
    rows = _read_rows(tp if False else p['buoi_dir'] / 'thu_tu_clip.csv')
    hc_src = k['clip_ten']['HC_goc_s02_1']
    row = next(r for r in rows if r['clip'] == hc_src)
    row['thu_id'] = 'KHONG_PHAI_HC'
    _write_table(p['buoi_dir'] / 'thu_tu_clip.csv', rows)
    assert any('hc clip HC_goc_s02_1: thu_id' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'absent')
    rows = _read_rows(p['buoi_dir'] / 'thu_tu_clip.csv')
    rows[0]['clip'] = 'SRC_KHONG_CO_TRONG_BANG'
    _write_table(p['buoi_dir'] / 'thu_tu_clip.csv', rows)
    assert any('exactly one needed' in q for q in kiem(k, p))

    k, p = buoi(tmp_path / 'optional', thu_tu_file=False)
    del k['thu_tu_clip']
    assert kiem(k, p) == []


def test_k12_relative_paths_and_missing_log(tmp_path):
    k, p = buoi(tmp_path)
    out = sb.kiem_ke_hoach(k, str(p['run_dir']), str(p['buoi_dir']), None)
    rel = [q for q in out if 'relative path without --goc-c8' in q]
    assert len(rel) == 8 and len(out) == 8

    k, p = buoi(tmp_path / 'log')
    missing = 'logs/khong_co_log.csv'
    k['luot'][0]['log'] = missing
    rows = _read_rows(p['run_dir'] / 'runs.csv')
    row = next(r for r in rows if r['run_id'] == k['luot'][0]['run_id'])
    row['file'] = missing
    _write_runs(p['run_dir'], rows)
    assert any('log of' in q and 'missing file' in q for q in kiem(k, p))


def test_cli_moc_prints_mark_px_and_none_values(tmp_path, capsys):
    d = _drift()
    d['mark_px'] = 3.5
    drift = tmp_path / 'drift.json'
    drift.write_text(json.dumps(d), encoding='utf-8')
    assert sb.main(['moc', '--drift', str(drift), '--id', '10', '--out', str(tmp_path / 'moc1.json')]) == 0
    assert 'du tang > 3.5 px' in capsys.readouterr().out
    d['shift_px']['median'] = None
    d['shift_px']['max'] = None
    drift.write_text(json.dumps(d), encoding='utf-8')
    assert sb.main(['moc', '--drift', str(drift), '--id', '10', '--out', str(tmp_path / 'moc2.json')]) == 0
    line = capsys.readouterr().out.splitlines()[0]
    assert 'trung vi -' in line and 'lon nhat -' in line
