"""Synthetic X3CD-1 campaign. Every scoring, scoring ID, manifest, U and premise comes from its producer."""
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
    def motor_edge(rows, edge):
        rows[0]['motor_on'] = '0'
    relative.latch_cols(str(p), motor_edge)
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


def camera_inputs(d, root, session):
    d.mkdir()
    rows, poses = relative.to_floor(TASK, camera.make_frames(TASK, lat_fn=lambda t: 0.25 * min(1.0, max(t, 0))))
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


def premise(d, kcr, tk, man):
    _doan(kcr, None, tk)
    sessions = {k: d / f'{k}.json' for k in kc.vai_tro(kcr)}
    for k, path in sessions.items():
        video = put(d / f'{k}.mov', k)
        kcr['sessions'][k] = dict(file=str(path), sha256=sha(path), video=str(video), video_sha256=sha(video))
    groups = kc.make_groups(kc.ID_KHOA)
    kcr.update(id_khoa=list(kc.ID_KHOA), nhom=groups, u_so_sha256=sha(d / 'u_so.json'),
               theo_thoi_gian={k: dict(rieng_m={str(i): 0.0002 for i in kc.ID_KHOA}) for k in sessions})
    kc_path = put(d / 'kiem_cheo.json', kcr)
    plan = ['H_a', 'H_b', 'R1', 'H_z']
    plan_path = d / 'plan.txt'
    plan_path.write_text('\n'.join(plan), encoding='utf-8')
    tk.update(nhom=groups, u_so_sha256=kcr['u_so_sha256'], session_sha256=sha(sessions['H_a']),
              kiem_cheo_sha256=sha(kc_path), ke_hoach=dict(file=str(plan_path), sha256=sha(plan_path), luot=['R1'], su_kien=plan))
    tk['luot'].pop('R2')
    r = tk['luot']['R1']
    for role, path in dict(track=d / 'H0/track.json', frames=d / 'H0/frames.csv', kiem_cheo_khung=put(d / 'kc_khung.json', {})).items():
        r.setdefault('duong_dan', {})[role] = str(path)
        r['nguon'][role + '_sha256'] = sha(path)
    tk_path = put(d / 'tung_khung.json', tk)
    td = d / 'tien_de.json'
    assert cli(kc, 'tien_de', '--session-id', 'S1', '--ngay', log.now().date().isoformat(), '--kiem-cheo', kc_path,
               '--u-so', d / 'u_so.json', '--tung-khung', tk_path, '--manifest', man, '--out', td) == 0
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
    for k in kc.CLIPS_REQUIRED:
        put(d / f'{k}.json', dict(name=k, car_side_m=pose['side_m'], kappa=pose['kappa'],
                                  tag_h_m=pose['h_m'], car_pose_version=pose['phien_ban']))
    kcr, us, tk = _td_inputs()
    groups = kc.make_groups(kc.ID_KHOA)
    for c, comparators in kc.comparators(groups).items():
        us['chuoi'][c]['tap_tinh'] = [dict(nhom_dich=t, tap=sorted(i for i in kc.ID_KHOA if
             not any(i in groups[e] for e in excluded))) for t, excluded in comparators.items()]
    put(d / 'u_so.json', us)
    return d, kcr, tk


def scoring(root, lan):
    d = root / lan
    args = camera_inputs(d, root, root / ('H_a.json' if lan == 'H0' else 'H_z.json'))
    luoi = grid(d, root, args, 'grid', ['--lan-cham', lan, '--cung-buoi-12b', 'true', '--u-so', root / 'u_so.json'])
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
    return scoring(campaign[0], 'H0')


@pytest.fixture(scope='module')
def td(campaign, h0):
    return premise(*campaign, h0[1])


def ledger_result(ds, luoi, u_files, final, so, td):
    d = ds.parent
    ds.mkdir()

    def ledger(*argv):
        assert cli(log, '--dataset', ds, *argv) == 0

    ledger('begin', '--session', 'S1', '--campaign', 'A-PID', '--controller', 'PID', '--platform', 'HW',
           '--task', TASK, '--speed', '0.5', '--stage', 'screen', '--gain-set', 'A-PID/G01')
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
    return row['run_outcome'], row['moc_flags']


def test_x3cd_1_cli_chain(campaign, h0, td):
    d, _, _ = campaign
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
    assert ledger_result(d / 'ledger', luoi, {'H0': u}, final, so, td) == (read(luoi)['outcome'], '')
    bad, bad_u = d / 'incomplete.json', d / 'incomplete_u.json'
    assert cli(um, *args, '--out', bad, '--u-out', bad_u) == 3
    assert read(bad_u)['ok'] is False and read(bad_u)['ly_do'] == read(bad)['ly_do'] != []
    assert read(bad_u)['manifest_sha256'] == sha(bad)


def test_x3cd_1_h1_manifest_and_gop(campaign, h0, td):
    d, _, _ = campaign
    grid0, _, u0, _, _ = h0
    h1, man, u, args, moved = scoring(d, 'H1')
    only = d / 'H1/manifest_only.json'
    assert cli(um, *args, '--out', only, *moved) == 0
    so = put(d / 'over.json', dict(DRIFT_OVER, s0_session_sha256=sha(d / 'H_a.json'), s1_session_sha256=sha(d / 'H_z.json')))
    final = d / 'over_final.json'
    assert cli(drift, 'gop', '--drift', so, '--s0-score', grid0, '--s0-track', d / 'H0/track.json',
               '--s1-score', h1, '--s1-track', d / 'H1/track.json', '--out', final) == 0
    cd = read(final)['calib_drift']
    canonical = json.dumps(read(h1), ensure_ascii=False, separators=(',', ':'), sort_keys=True).encode('utf-8')
    assert cd['h1_score'] == read(h1)
    assert cd['h1_score_sha256'] == hashlib.sha256(canonical).hexdigest() == read(man)['file_cham_sha256']
    assert read(only)['file_cham_sha256'] == read(man)['file_cham_sha256']
    assert read(man)['file_cham']['sha256'] == sha(h1)
    assert read(man)['lan_cham_id'] == read(h1)['khung_tuong_doi_v1']['lan_cham_id']
    assert read(man)['lan_cham_id'] != read(grid0)['khung_tuong_doi_v1']['lan_cham_id']
    assert read(u)['manifest_sha256'] == sha(man)
    assert not read(td)['h1_ho_tro']
    assert ledger_result(d / 'ledger_h1', grid0, {'H0': u0, 'H1': u}, final, so, td) == (
        'chua_ket_luan', 'tien_de_khong_phu_h1,h1_khac_doan_buoi')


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
