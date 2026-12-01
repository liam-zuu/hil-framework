"""Synthetic X3CD-1 campaign. Every scoring, scoring ID, manifest, U and premise comes from its producer."""
import base64
import csv
import hashlib
import json
import math
from pathlib import Path

import pytest

import test_c7_score as camera
import test_c7_tuong_doi as relative
from test_gate_c8 import BANG_CHUNG, build_c8
from test_c7_calib_drift import DRIFT_OK, DRIFT_OVER, _run_dir, sc
from test_c7_kiem_cheo import _doan, _td_inputs

import c7_calib_drift as drift
import c7_chuoi_khung as chain
import c7_kiem_cheo as kc
import c7_score
import c7_u_moc as um
import c8b_gio
import c8b_luoi
import gate_c8
import rq3_log as log
import s05_fake_runs as fake


TASK = 'O1-F05'


def put(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False), encoding='utf-8')
    return path


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ref(path):
    return dict(duong_dan=str(path), sha256=sha(path))


def cli(module, *args):
    return module.main(list(map(str, args)))


def make_log(d):
    p = d / 'esp32.csv'
    camera.make_log(p, TASK, cmd_real=True)
    def capture_columns(rows, edge):
        rows[0]['motor_on'] = '0'
        # Straight wheel motion during the figure eight makes the H1 clock match fail.
        count = 0
        for row in rows:
            count += 10 * int(row['run_active'])
            row.update(fl_count=count, fr_count=count, rl_count=count, rr_count=count, gz_fused=row['gz'])
    relative.latch_cols(str(p), capture_columns)
    # agv_logger writes the CSV header first and puts events in the sidecar.
    header, body = p.read_bytes().split(b'\n', 1)
    assert header.startswith(b'# synthetic log')
    p.write_bytes(body)
    with p.open(encoding='utf-8') as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith('#')))
    first, last = int(rows[1]['log_seq']), int(rows[-1]['log_seq'])
    gain = fake.sample_gain()
    fake.write_gain_file(d / 'gain.json', gain)
    events = [fake.gain_line(gain, first, boot=fake.BOOT),
              f'#us,ev=start,boot={fake.BOOT},on=0,swb=0,first_seq={first},line_drop=0',
              f'#us_end,boot={fake.BOOT},on=0,swb=0,changes=0,blk_ticks=0,cut_ticks=0,'
              f'ticks={last-first+1},last_data_seq={last},line_drop=0']
    (d / 'esp32.csv.events.txt').write_text('\n'.join(fake.stamp(events, '2026-11-20T10:00:00')), encoding='utf-8')
    # M2R-4, X3V5-4: agv_logger also writes the raw receive-order file next to the CSV (events and data datagrams)
    data = [ln for ln in p.read_text(encoding='utf-8').splitlines()[1:] if ln and not ln.startswith('#')]
    (d / 'esp32.csv.raw.jsonl').write_text(''.join(json.dumps(dict(t_mono_ns=i, ip='192.0.2.1', b64=base64.b64encode(
        (e + '\n').encode()).decode())) + '\n' for i, e in enumerate(events[:1] + data + events[1:])), encoding='utf-8')


def camera_inputs(d, root, session):
    d.mkdir()
    origin = relative.P_TC if d.name == 'H0' else (0.301, -0.2)
    rows, poses = relative.to_floor(TASK, camera.make_frames(TASK), p_tc=origin)
    kcr = read(root / 'kiem_cheo.json')
    marks = ';'.join(map(str, kc.ID_KHOA))
    anchors = {f'moc_neo_{c}': marks for c in kc.comparators(kcr['nhom'])}
    for row in rows:
        row.update(moc_thay=marks, **anchors)
    checks = d / 'kiem_cheo_khung.csv'
    checks.write_text('khung,moc,nhom,ex,ey\n' + ''.join(f'{r["idx"]},1,0,0.0001,0\n' for r in rows))
    frames = d / 'frames.csv'
    camera.cm.write_frames(frames, rows)
    gates = dict(camera.cm.DEFAULT_GATES)
    hs = camera.hs_file(d, trang_thai='khoa_c8', duong_lenh=dict(cond2_m=0.02, cond3_ms=50., cond4_m=0.03),
                        cong_khung=gates, gia_dinh_nghi_vi_tri='dung', nhanh_tick='giu',
                        khung_tc=dict(relative.ctd.KHUNG_TC_DE_XUAT, nguon='synthetic'),
                        man_trap=dict(nguon='synthetic', nhanh={lv: 'mot_khung' for lv in c7_score.MAN_TRAP_KEYS}),
                        tuoi_yaw_max_ms=125., imu=dict(mien_dong={lv: dict(goc_quay_deg=720., wz_dps=200.,
                            alpha_dps2=2000.) for lv in (*c7_score.FIG8, *c7_score.FINAL_SET)}))
    tap = put(d / 'tap_moc.json', dict(moc=[]))
    lock = read(root / 'gate.json')['camera']['c8b']['moc_dich']['nguon']
    lich = put(d / 'lich.json', dict(**lock['luat_lich'], hoi_tu=True,
                                     tap_moc_file_sha256=sha(tap), session_sha256=sha(session)))
    put(d / 'track.json', dict(frames_sha256=sha(frames), frames=len(rows), gates=gates, decoded_shapes=[[1080, 1920]],
                               session=str(session), session_sha256=sha(session), video_sha256=sha(root / 'clip'),
                               tag_offset=[0., 0., 0.], lich_file=str(lich), lich_file_sha256=sha(lich),
                               thu=False, cham_lai=2, ket_luan='ket_luan', model_khoa=kcr['model'], nhom=kcr['nhom'],
                               hang_so_sha256=kcr['hang_so_sha256'], kiem_cheo_khung_sha256=sha(checks),
                               nguong_dung={c: {k: v[k] for k in ('nguong_m', 'nguong_tho_m')}
                                            for c, v in read(root / 'u_so.json')['chuoi'].items()},
                               u_so_sha256=sha(root / 'u_so.json')))
    clock = dict(format='c8b_gio_v1', task=TASK, moc_mau=True, ok=True, nodes_s=[camera.OFFSET], cua_so_ghep_log_s=[19., 21.],
                 sha256=dict(esp32=sha(root / 'esp32.csv'), frames=sha(frames)), session_sha256=sha(session))
    preliminary = put(d / 'so_bo.json', clock)
    pre, ids = relative.ref_of(rows, poses)
    pre.update(loai='pre', luot_id='R1', cho='goc', frames_sha256=sha(frames), esp32_sha256=sha(root / 'esp32.csv'),
               gio_sha256=sha(preliminary), nguong=hs['khung_tc'], cong_khung=c7_score.window_gates(hs, read(d / 'track.json'), sha(frames))[0],
               hang_so_dung={k: hs[k] for k in c7_score.HANG_SO_F2},
               khung=[dict(id=i, pts_s=rows[i]['t_s']) for i in ids])
    window = put(d / 'cua_so.jsonl', pre)
    put(d / 'gio.json', dict(clock, luoi_so_bo_sha256=sha(preliminary), cua_so_v1_sha256=sha(window)))
    a6 = put(d / 'a6.json', dict(schema='c8b_a6_v2', tam_id='T', trang_thai=dict(a6='dat'),
             H_m=chain.ZC_16_11, plumb_xy_m=list(chain.PLUMB_16_11), h_m=0.2, side_m=0.1445,
             g_b=[0., 0.], eps_g=0., e_bc_rad=0., mien=dict(rho_max_m=5.)))
    xoay = put(d / 'xoay.json', dict(schema='xoay_v1', q_tag_m=[0., 0.], u_q_m=0., trang_thai='dat',
                                      a6_sha256=sha(a6)))
    ll = put(d / 'lan_lap.json', relative.ll_of(TASK, ids, luot_id='R1', tam_id='T', cua_so_v1_sha256=sha(window)))
    axis = put(d / 'truc_xe.json', relative.tx_of(TASK, math.degrees(relative.PHI0 - relative.BETA)))
    put(d / 'khoa.json', dict(u_beta_cam_trang_thai='dat', u_beta_cam_deg=dict(goc=0.02)))
    calibration = ['--cua-so', window, '--lan-lap', ll, '--a6', a6, '--xoay', xoay, '--truc-xe', axis]
    tc = d / 'tham_chieu.json'
    assert cli(c7_score, 'tham-chieu', '--frames', frames, '--task', TASK, '--hang-so', d / 'hang_so.json',
               '--out', tc, *calibration) == 0
    dets = put(d / 'dets.json', {'synthetic': True})
    header = dict(format=um.FORMAT_KHUNG, luot_id='R1', bo_lay_mau=lock['bo_lay_mau'],
                  car_pose=dict(side_m=0.1445, kappa=0., phien_ban=read(session)['car_pose_version']),
                  nguon={key: ref(p) for key, p in dict(lich=lich, session=session, frames=frames, a6=a6, dets=dets,
                           hang_so=d / 'hang_so.json', u_so=root / 'u_so.json').items()})
    moved = dict(dx=0.0001, dy=0., dpsi_p=0.)
    with (d / 'khung.jsonl').open('w', encoding='utf-8') as f:
        print(json.dumps(header), file=f)
        for row, pose in zip(rows, poses):
            rec = dict(idx=row['idx'], psi_p=pose['psi_ma_p'], doi_cong_cuc_dai=[], S_t_m=0.0002,
                       C_t_m=0.0001, S_sin=0., S_psi_rad=0.0001, C_psi_rad=0.0001, xau_xy=moved, xau_psi=moved)
            print(json.dumps(rec), file=f)
    return [*calibration, '--tham-chieu', tc, '--c8b-khoa', d / 'khoa.json', '--luot-id', 'R1', '--tuong-doi']


def grid(d, root, scorer_args, name, extra):
    out = d / name
    args = ['--gio', d / 'gio.json', '--out-dir', out, '--frames', d / 'frames.csv', '--esp32', root / 'esp32.csv',
            '--hang-so', d / 'hang_so.json', '--sender', root / 'esp32.csv_sender.txt', '--gate-file', root / 'gate.json']
    code = cli(c8b_luoi, *args, *(f'--scorer-arg={v}' for v in [*scorer_args, *extra]))
    assert code == 0
    assert read(out / 'luoi.json')['n_nut_cham'] == 1, (out / 'nut_000_stdout.txt').read_text(encoding='utf-8')
    return out / 'luoi.json'


def premise_cli(d, td, *manifests):
    args = [a for path in manifests for a in ('--manifest', path)]
    return cli(kc, 'tien_de', '--session-id', 'S1', '--ngay', log.now().date().isoformat(),
               '--kiem-cheo', d / 'kiem_cheo.json', '--u-so', d / 'u_so.json',
               '--tung-khung', d / 'tung_khung.json', *args, '--out', td)


def premise(d, name, *manifests):
    td = d / name
    assert premise_cli(d, td, *manifests) == 0
    assert read(td)['ket_qua'] == 'dat', read(td)['ly_do']
    return td


@pytest.fixture(scope='module')
def campaign(tmp_path_factory):
    d = tmp_path_factory.mktemp('campaign')
    _, goc = build_c8(d, levels=[TASK])
    evidence = [arg for k, path in BANG_CHUNG.items() for arg in ('--bang-chung', f'{k}={path}')]
    assert cli(gate_c8, 'ghep', '--goc', goc, '--ke-hoach', 'ke_hoach_c8.json', '--thu-tu-clip', 'thu_tu_clip.csv',
               '--khoa-c8b', 'c8b_khoa_v5.json', '--tien-de', 'tien_de_c8.json', '--kiem-cheo', 'kiem_cheo.json',
               '--ho-so', 'chuan_u/ho_so_cli.json', '--out', d / 'gate.json', *evidence) == 0
    pose = read(d / 'gate.json')['camera']['c8b']['moc_dich']['nguon']['car_pose']
    make_log(d)
    put(d / 'clip', 'synthetic run video')
    kcr, us, tk = _td_inputs()
    _doan(kcr, us, tk)
    for k in kc.vai_tro(kcr):
        video = put(d / f'{k}.mov', k)
        session = put(d / f'{k}.json', dict(video_sha256=sha(video), car_side_m=pose['side_m'], kappa=pose['kappa'],
                                            tag_h_m=pose['h_m'], car_pose_version=pose['phien_ban']))
        kcr['sessions'][k] = dict(file=str(session), sha256=sha(session), video=str(video), video_sha256=sha(video))
    groups = kc.make_groups(kc.ID_KHOA)
    for c, comparators in kc.comparators(groups).items():
        us['chuoi'][c]['tap_tinh'] = [dict(nhom_dich=t, tap=sorted(i for i in kc.ID_KHOA if
             not any(i in groups[e] for e in excluded))) for t, excluded in comparators.items()]
    put(d / 'u_so.json', us)
    kcr.update(id_khoa=list(kc.ID_KHOA), nhom=groups, u_so_sha256=sha(d / 'u_so.json'),
               theo_thoi_gian={k: dict(rieng_m={str(i): 0.0002 for i in kc.ID_KHOA}) for k in kcr['sessions']})
    put(d / 'kiem_cheo.json', kcr)
    (d / 'plan.txt').write_text('H_a\nH_b\nR1\nH_z\n')
    return d


def scoring(root, lan):
    d = root / lan
    args = camera_inputs(d, root, root / ('H_a.json' if lan == 'H0' else 'H_z.json'))
    if lan == 'H0':
        assert cli(kc, 'tung_khung', '--buoi', 'S1', '--kiem-cheo', root / 'kiem_cheo.json', '--u-so', root / 'u_so.json',
                   '--ke-hoach', root / 'plan.txt', '--luot', f'R1={d}', '--out', root / 'tung_khung.json') == 0
    luoi = grid(d, root, args, 'grid', ['--lan-cham', lan, '--cung-buoi-12b', 'true', '--u-so', root / 'u_so.json',
                                        '--doan-buoi', root / 'kiem_cheo.json', root / 'tung_khung.json'])
    moved = []
    for kind in ('xy', 'psi'):
        p = grid(d, root, args, kind, ['--khung-nhieu', d / 'khung.jsonl', '--khung-nhieu-loai', kind])
        moved += ['--nhieu', f'{kind}={p}']
    man, u = d / 'manifest.json', d / 'u.json'
    manifest_args = ['manifest', '--khung', d / 'khung.jsonl', '--luoi', luoi, '--lan-cham', lan]
    assert cli(um, *manifest_args, '--out', man, '--u-out', u, *moved) == 0
    return luoi, man, u, manifest_args, moved


@pytest.fixture(scope='module')
def h0(campaign):
    return scoring(campaign, 'H0')


@pytest.fixture(scope='module')
def h1(campaign, h0):
    return scoring(campaign, 'H1')


@pytest.fixture(scope='module')
def td(campaign, h0):
    return premise(campaign, 'tien_de.json', h0[1])


def ledger_result(ds, luoi, u_files, final, so, td, stage='screen'):
    d = ds.parent
    ds.mkdir()

    def ledger(*argv):
        assert cli(log, '--dataset', ds, *argv) == 0

    ledger('begin', '--session', 'S1', '--campaign', 'A-PID', '--controller', 'PID', '--platform', 'HW',
           '--task', TASK, '--speed', '0.5', '--stage', stage, '--gain-set', 'A-PID/G01')
    qb, qa = fake.write_queries(str(d))
    outcome = read(luoi)['outcome']
    assert outcome in ('dat', 'khong_dat')
    ledger('end', '--outcome', outcome, '--gate-json', luoi, '--gate-file', d / 'gate.json',
           '--gain-file', d / 'gain.json', '--esp32-log', d / 'esp32.csv', '--results-dir', d,
           '--query-before', qb, '--query-after', qa)
    uid = log.read_rows(str(ds / log.TUNING))[0]['run_uid']
    ledger('so-h', '--run-uid', uid, '--score-final', final, '--drift', so)
    for lan, u in u_files.items():
        ledger('u-moc', '--run-uid', uid, '--lan', lan, '--file', u, '--gate-file', d / 'gate.json')
    ledger('tien-de', '--session', 'S1', '--file', td)
    row, = log.apply_after(log.live_rows(log.read_rows(str(ds / log.TUNING))), str(ds))
    return row


def test_x3cd_1_cli_chain(campaign, h0, td):
    d = campaign
    luoi, man, u, args, _ = h0
    block = read(luoi)['khung_tuong_doi_v1']
    sid = block['lan_cham_id']
    assert sid == log._scoring_id(block) == read(man)['lan_cham_id']
    assert read(man)['file_cham_sha256'] == sha(luoi)
    data = read(u)
    assert data['manifest_sha256'] == sha(man)
    assert {r['vai_tro']: r['sha256'] for r in data['nguon']}['gio'] == sha(d / 'H0/gio.json')
    assert data['ok'] and data['truoc_le'] and all(data[k] == read(man)[k] for k in log.U_FIELDS)
    assert read(td)['sha256']['luot']['R1']['lan_cham_id'] == sid
    final = d / 'score_final.json'
    so = put(d / 'drift.json', dict(DRIFT_OK, s0_session_sha256=sha(d / 'H_a.json'), s1_session_sha256=sha(d / 'H_z.json')))
    assert cli(drift, 'gop', '--drift', so, '--s0-score', luoi, '--s0-track', d / 'H0/track.json', '--out', final) == 0
    row = ledger_result(d / 'ledger', luoi, {'H0': u}, final, so, td)
    assert (row['run_outcome'], row['moc_flags']) == (read(luoi)['outcome'], '')
    bad, bad_u = d / 'incomplete.json', d / 'incomplete_u.json'
    assert cli(um, *args, '--out', bad, '--u-out', bad_u) == 3
    assert read(bad_u)['ok'] is False and read(bad_u)['ly_do'] == read(bad)['ly_do'] != []
    assert read(bad_u)['manifest_sha256'] == sha(bad)


def test_x3v2_1_cli_h0_h1_dat(campaign, h0, h1, td):
    d = campaign
    grid0, _, u0, _, _ = h0
    grid1, man, u, args, moved = h1
    only = d / 'H1/manifest_only.json'
    assert cli(um, *args, '--out', only, *moved) == 0
    so = put(d / 'over.json', dict(DRIFT_OVER, s0_session_sha256=sha(d / 'H_a.json'), s1_session_sha256=sha(d / 'H_z.json')))
    final = d / 'over_final.json'
    assert cli(drift, 'gop', '--drift', so, '--s0-score', grid0, '--s0-track', d / 'H0/track.json',
               '--s1-score', grid1, '--s1-track', d / 'H1/track.json', '--out', final) == 0
    cd = read(final)['calib_drift']
    canonical = json.dumps(read(grid1), ensure_ascii=False, separators=(',', ':'), sort_keys=True).encode('utf-8')
    assert cd['h1_score'] == read(grid1)
    assert cd['h1_score_sha256'] == hashlib.sha256(canonical).hexdigest() == read(man)['file_cham_sha256']
    assert read(only)['file_cham_sha256'] == read(man)['file_cham_sha256']
    assert read(man)['file_cham']['sha256'] == sha(grid1)
    assert read(man)['lan_cham_id'] == read(grid1)['khung_tuong_doi_v1']['lan_cham_id']
    assert read(man)['lan_cham_id'] != read(grid0)['khung_tuong_doi_v1']['lan_cham_id']
    assert read(u)['manifest_sha256'] == sha(man)
    assert read(grid1)['outcome'] == read(grid0)['outcome'] == 'dat'
    segment = dict(h_mo_sha256=sha(d / 'H_a.mov'), h_dong_sha256=sha(d / 'H_z.mov'))
    for score in (grid0, grid1):
        assert read(score)['khung_tuong_doi_v1']['luot']['doan_buoi'] == segment
    assert not read(td)['h1_ho_tro']
    # Liam 01/12 (rq3_log._moc_mien): a tune run needs no premise covering H1; a run under the rule (explore) does
    row = ledger_result(d / 'ledger_h1_tune', grid0, {'H0': u0, 'H1': u}, final, so, td)
    assert (row['run_outcome'], row['moc_flags']) == ('dat', '')
    row = ledger_result(d / 'ledger_h1', grid0, {'H0': u0, 'H1': u}, final, so, td, stage='explore')
    assert (row['run_outcome'], row['moc_flags']) == ('chua_ket_luan', 'tien_de_khong_phu_h1')
    both = premise(d, 'tien_de_h1.json', man, h0[1])
    data = read(both)
    assert data['h1_ho_tro'] is True
    assert data['sha256']['luot']['R1@H1'] == dict(lan_cham='H1', lan_cham_id=read(man)['lan_cham_id'],
            track=sha(d / 'H1/track.json'), frames=sha(d / 'H1/frames.csv'), kiem_cheo_khung=sha(d / 'H1/kiem_cheo_khung.csv'))
    assert data['sha256']['luot']['R1@H1']['frames'] != data['sha256']['luot']['R1']['frames']
    row = ledger_result(d / 'ledger_both', grid0, {'H0': u0, 'H1': u}, final, so, both, stage='explore')
    assert (row['run_outcome'], row['moc_flags']) == ('dat', '')


def test_x3v3_1_cli_h1_clock_loss(campaign, h0, td):
    d = campaign
    h = d / 'lost_H1'
    args = camera_inputs(h, d, d / 'H_z.json')
    clock = h / 'lost.json'
    assert cli(c8b_gio, '--frames', h / 'frames.csv', '--esp32', d / 'esp32.csv', '--task', TASK, '--out', clock) == 0
    assert read(clock)['ket_luan'] == 'hong_he_do'
    args += ['--lan-cham', 'H1', '--cung-buoi-12b', 'true', '--u-so', d / 'u_so.json',
             '--doan-buoi', d / 'kiem_cheo.json', d / 'tung_khung.json']
    assert cli(c8b_luoi, '--gio', clock, '--frames', h / 'frames.csv', '--esp32', d / 'esp32.csv',
               '--sender', d / 'esp32.csv_sender.txt', '--hang-so', h / 'hang_so.json', '--gate-file', d / 'gate.json',
               '--out-dir', h / 'grid', *(f'--scorer-arg={v}' for v in args)) == 0
    grid = h / 'grid/luoi.json'
    lost = read(grid)
    assert lost['outcome'] == 'hong_he_do' and lost['n_nut_cham'] == 0 and lost['nguon_nut'] == []
    so = put(h / 'over.json', dict(DRIFT_OVER, s0_session_sha256=sha(d / 'H_a.json'),
                                   s1_session_sha256=sha(d / 'H_z.json')))
    final = h / 'final.json'

    def gop(h1_grid, out):
        return cli(drift, 'gop', '--drift', so, '--s0-score', h0[0], '--s0-track', d / 'H0/track.json',
                   '--s1-score', h1_grid, '--s1-track', h / 'track.json', '--out', out)

    assert read(h0[0])['outcome'] == 'dat' and gop(grid, final) == 0
    block = lost['khung_tuong_doi_v1']
    assert block['lan_cham_id'] == log.written_scoring_id(block)
    cd = read(final)['calib_drift']
    assert cd['h1_score'] == lost and cd['h1_score_sha256'] == sha(grid)
    assert cd['offset_s_h1'] is None and cd['offset_s_h0'] == camera.OFFSET
    ds = d / 'ledger_lost'
    replay = ledger_result(ds, h0[0], {'H0': h0[2]}, final, so, td)
    assert (replay['run_outcome'], replay['fail_cause'], replay[log.SO_H_LOST]) == ('hong_he_do', log.FAIL_SO_H, '1')
    row, = log.read_rows(str(ds / log.SO_H))
    assert (row['outcome_tam'], row['vuot'], row['outcome_sau'], row['flags']) == (
        'dat', 'true', 'hong_he_do', 'calib_drift')

    refused = h / 'refused.json'
    assert gop(put(h / 'anonymous.json', {k: v for k, v in lost.items() if k != 'khung_tuong_doi_v1'}), refused) == 2
    # A new digest of a different clock is internally consistent, but that clock did not report a loss.
    good_clock = h / 'gio.json'
    next(r for r in block['nguon'] if r['vai_tro'] == 'gio').update(ref(good_clock))
    lost['gio_sha256'] = sha(good_clock)
    block['gio_sha256'] = sha(good_clock)
    del block['lan_cham_id']
    block['lan_cham_id'] = log._scoring_id(block)
    assert gop(put(h / 'wrong_clock.json', lost), refused) == 2
    assert not refused.exists()
    with clock.open('ab') as f:
        f.write(b'\n')
    with pytest.raises(log.LogError, match='H1 clock loss'):
        log.apply_so_h(log.live_rows(log.read_rows(str(ds / log.TUNING))), str(ds))


@pytest.mark.parametrize('fault', ['segment', 'missing-segment', 'session-path', 'frames-path', 'opening-track',
                                   'canonical-hash', 'duplicate', 'short-coverage'])
def test_x3v2_1_premise_checks_h1_evidence(campaign, h0, h1, tmp_path, fault):
    grid, man = map(read, h1[:2])
    block = grid['khung_tuong_doi_v1']
    if fault == 'segment':
        block['luot']['doan_buoi']['h_dong_sha256'] = sha(campaign / 'H_b.mov')
    elif fault == 'missing-segment':
        del block['luot']['doan_buoi']
    elif fault in ('session-path', 'frames-path'):
        role, path = ('session', 'H_b.json') if fault == 'session-path' else ('frames', 'H0/frames.csv')
        next(r for r in block['nguon'] if r['vai_tro'] == role)['duong_dan'] = str(campaign / path)
    elif fault in ('opening-track', 'short-coverage'):
        track = campaign / 'H0/track.json'
        if fault == 'short-coverage':
            (tmp_path / 'frames.csv').write_bytes((campaign / 'H1/frames.csv').read_bytes())
            checks = tmp_path / 'kiem_cheo_khung.csv'
            checks.write_text('khung,moc,nhom,ex,ey\n')
            track = put(tmp_path / 'track.json', dict(read(campaign / 'H1/track.json'), kiem_cheo_khung_sha256=sha(checks)))
        next(r for r in block['nguon'] if r['vai_tro'] == 'track').update(ref(track))
    del block['lan_cham_id']
    block['lan_cham_id'] = man['lan_cham_id'] = log._scoring_id(block)
    p = put(tmp_path / 'grid.json', grid)
    man.update(file_cham=ref(p), file_cham_sha256=sha(p) if fault == 'canonical-hash' else log.canonical_sha256(grid))
    manifest = put(tmp_path / 'manifest.json', man)
    out = tmp_path / 'premise.json'
    code = premise_cli(campaign, out, h0[1], manifest, *([manifest] if fault == 'duplicate' else []))
    if fault == 'short-coverage':
        assert code == 0 and read(out)['luot_thieu_kiem'] == ['R1@H1']
    else:
        assert code == 2 and not out.exists()


def test_x3cd_1_gop_hashes_the_embedded_score(tmp_path):
    s0, s1 = (put(tmp_path / f's{i}.json', i) for i in (0, 1))
    dr = put(tmp_path / 'drift.json', dict(DRIFT_OVER, s0_session_sha256=sha(s0), s1_session_sha256=sha(s1)))
    p0, t0 = _run_dir(tmp_path, 'r0', s0, sc('dat'))
    p1, t1 = _run_dir(tmp_path, 'r1', s1, dict(sc('khong_dat'), ghi_chu='tư thế'))
    final = tmp_path / 'score_final.json'
    assert cli(drift, 'gop', '--drift', dr, '--s0-score', p0, '--s0-track', t0, '--s1-score', p1,
               '--s1-track', t1, '--out', final) == 0
    cd = read(final)['calib_drift']
    raw = json.dumps(cd['h1_score'], sort_keys=True, separators=(',', ':'), ensure_ascii=False).encode()
    assert cd['h1_score_sha256'] == hashlib.sha256(raw).hexdigest()


@pytest.mark.parametrize('window', [[99], []], ids=['reference-only-frame', 'empty-window'])
def test_x3cd_3_campaign_grid_includes_reference_only_frame(tmp_path, window):
    tc = put(tmp_path / 'reference.json', dict(ids=window, ids_sha256=gate_c8.sha256_ids(window)))
    run = dict(task=TASK, lan_cham='H0', t0_log_us=1, cung_buoi_12b=True,
               frames_sha256='a' * 64, esp32_sha256='b' * 64, video_sha256='c' * 64)
    node = dict(luot=run, gio_sha256='e' * 64, cau_hinh_cham_sha256='d' * 64, car_pose={},
                nguon_chien_dich=[dict(vai_tro='tham_chieu', **ref(tc))],
                mien_phai_phu=dict(nut=0, D_s=0, id_khung=[1], id_khung_sha256=gate_c8.sha256_ids([1])))
    res = dict(task=TASK, nodes_ok=[True], nodes_s=[0], gio_sha256=node['gio_sha256'])
    nodes = [dict(khung_tuong_doi_v1=node)]
    if not window:
        with pytest.raises(c8b_luoi.LuoiError, match='reference'):
            c8b_luoi.campaign_grid(nodes, res, tmp_path, None, None)
        return
    grid = c8b_luoi.campaign_grid(nodes, res, tmp_path, None, None)
    ids = next(r for r in grid['nguon'] if r['vai_tro'] == 'id_khung')
    path = Path(ids['duong_dan'])
    assert sha(path) == ids['sha256'] == grid['mien_phai_phu']['id_khung']
    assert read(path) == [1, 99]
