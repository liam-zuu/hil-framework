"""The vehicle pose of the S02 family R of the car on the floor (tools/s02_video_metrics.py --truc-xe, --xoay, --a6;
request (a) of CODE_HIEUCHUAN 29/11/2026, CLAUDE_THESIS 03_CODE/docs/2026-11-29_Yeu_cau_code_S02_tu_the_xe_ho_R_v1.md;
spec S02 v1.21 P2-3 line 170). The made-up car of test_s02_video_metrics.py, seen as the C8 camera chain sees it: the
roof TAG, whose heading is the body heading + a and whose centre is the vehicle centre + R(tag heading) q, with the
heading error of the tilted plate (A6) on top. Every a, q, g_b, session id below is MADE UP (not a measurement); the
A6 file is a made-up c8b_a6_v2 read by the real c8b_a6 module. The last test runs on the real 12b clip HC_goc_2 of C8
session 2 (files named with their SHA-256; skipped on a machine without them)."""
import csv
import json
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import c7_chuoi_khung as ck  # noqa: E402
import c7_measure  # noqa: E402
import c8b_a6  # noqa: E402
import s02_compare as C  # noqa: E402
import s02_metrics as M  # noqa: E402
from test_s02_metrics_v3 import T0  # noqa: E402
from test_s02_video_metrics import D_TRUE, T_MAT, T_TRONG, expected, frames_of, hang_so, log_rows  # noqa: E402
from test_s02_video_metrics import plant_dict, run_of  # noqa: E402
import s02_ref as R  # noqa: E402
import s02_video_metrics as V  # noqa: E402

A_DEG = (0.3, 1.0, -0.5)               # deg, made up: tag heading minus body heading (the sizes the request names)
Q_TAG = (0.012, -0.005)                # m, made up: rotation centre -> tag centre in the tag frame (xoay_v1 q_tag_m)
G_B = (-0.018, 0.0034)                 # made up plate tilt, about the size of g_b of the session-2 A6 file
TAM = 'tam_gia_lap'
SES, SES_KHAC = 'a' * 64, 'b' * 64     # made-up session_sha256 of this camera session / of another session
TRACK = dict(tag_offset=[0.0, 0.0, 0.0], session_sha256=SES)        # track.json of a C8-chain track: the TAG pose
FLOOR = ['A-L2', 'A-L1', 'A-C2', 'A-C1', 'A-S2', 'A-F2']


def _dump(path, obj):
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(obj, f)
    return str(path)


def a6_file(d, rho_max=10.0, name='a6.json', **over):
    """A made-up c8b_a6_v2 file the real c8b_a6.load_a6 accepts (set-up of 16/11, A6 'dat', tilt G_B); rho_max 10 m:
    every frame of the made-up floor is inside the A6 domain unless a test says otherwise. Returns its path."""
    obj = dict(schema='c8b_a6_v2', tam_id=TAM, plumb_xy_m=list(ck.PLUMB_16_11), H_m=ck.ZC_16_11, h_m=0.124175,
               side_m=0.1445, mien=dict(rho_max_m=rho_max), g_b=list(G_B), eps_g=0.02, e_bc_rad=0.0003,
               trang_thai=dict(a6='dat'))
    obj.update(over)
    return _dump(os.path.join(str(d), name), obj)


def xoay_file(d, a6_path, q=Q_TAG, name='xoay.json', st='dat', cho='goc'):
    """A made-up xoay_v1 file (per place, contract F4) fitted on psi' after the A6 file a6_path; returns its path."""
    return _dump(os.path.join(str(d), name),
                 dict(schema='xoay_v1', a6_sha256=V.sha256(a6_path),
                      cho={cho: dict(trang_thai=st, q_tag_m=list(q), u_q_m=0.0005)}))


def f7_file(d, a_deg, a6_path, name='truc_xe.json', **over):
    """A made-up truc_xe_v1 file (F7 of c8_hc_a tinh --cho goc): 'khoa', place goc, camera session SES, computed on
    the A6 file a6_path; over replaces top-level keys. Returns its path."""
    obj = dict(schema='truc_xe_v1', cho='goc', mien_hieu_luc=dict(cho='goc', thu_id_cap='HC_goc_gia'),
               trang_thai='khoa', a_k_deg=a_deg, do_tan_deg=0.08, session_sha256=SES,
               session_sha256_luot={'HC_goc_gia': SES}, nguon=[dict(vai_tro='c8b_a6_v2', sha256=V.sha256(a6_path))])
    obj.update(over)
    return _dump(os.path.join(str(d), name), obj)


def tag_frames(rows, a_deg, q=Q_TAG, a6_path=None):
    """What the camera of the C8 chain gives for the car of test_s02_video_metrics.frames_of (whose x, y, psi are the
    TRUE vehicle pose): the tag heading psi_ma = psi_than + a (c8_hc_a: a_l = arg E - arg C, so psi_than = psi_ma - a);
    the tag centre = vehicle centre + R(psi_ma) q, written to x, y and tag_x, tag_y (a track with tag_offset 0); and,
    with an A6 file, the heading car_pose measures, psi_do, with psi_do - dpsi_A6(tag centre, psi_do) = psi_ma (the
    correction c7_chuoi_khung subtracts; fixed point, 4 steps: the error left is below 1e-9 rad). speed, wz and the
    frames without a pose are left as they are."""
    a = math.radians(a_deg)
    obj = c8b_a6.load_a6(a6_path) if a6_path else None
    out = []
    for r in rows:
        r = dict(r)
        if math.isfinite(r['x']) and math.isfinite(r['y']) and math.isfinite(r['psi']):
            pm = r['psi'] + a
            tx = r['x'] + math.cos(pm) * q[0] - math.sin(pm) * q[1]
            ty = r['y'] + math.sin(pm) * q[0] + math.cos(pm) * q[1]
            pd = pm
            if obj is not None:
                for _ in range(4):
                    pd = pm + float(c8b_a6.dpsi_model(obj['g_b'], np.array([tx, ty]), pd, obj['plumb_xy_m'],
                                                      obj['H_m'], obj['h_m']))
            r.update(x=tx, y=ty, tag_x=tx, tag_y=ty, psi=float(R.wrap(pd)))
        out.append(r)
    return out


# ---------------------------------------------------------------- made-up car
_RUNS = {}


def table_xe(rows, cols):
    """A plant-like table of rows written in cols order, as s02_metrics.load_plant gives."""
    data = np.array([[float(c) if c != '' else np.nan for c in r] for r in rows]).reshape(len(rows), len(cols))
    t = {c: data[:, i] for i, c in enumerate(cols)}
    t['_row'] = {int(x): i for i, x in enumerate(t['timestamp_us'])}
    return t


def plant_xe(out, cam, info):
    """plant_dict for the XE_COLUMNS rows of the vehicle mode."""
    pl = table_xe(out, V.XE_COLUMNS)
    pl['_cam'] = table_xe(cam, V.CAM_COLUMNS)
    pl['_cam']['t_miss_s'] = info['t_miss_s']
    return pl


def built(test, off=None):
    """(log, truth, true-pose frames) of one made-up run, built once per test and start pose."""
    key = (test, off)
    if key not in _RUNS:
        kw = {} if off is None else dict(off=off)
        log, tr = run_of(test, **kw)
        _RUNS[key] = (log, tr, frames_of(log, tr))
    return _RUNS[key]


def score_mode(mode, test, a_deg, a6, xoay, f7, tmp_path, off=None, change_xe=None):
    """(info, plant, metrics, tk) of one made-up run in one of three modes: 'that' feeds the TRUE vehicle pose to
    the legacy mapper (the baseline of the same pipeline); 'ma' feeds the TAG pose to the legacy mapper (what
    f5b67e4 does on a C8 track); 'xe' goes through the A6/q/a vehicle pose of this change."""
    log, tr, base = built(test, off)
    _, rows = log_rows(log, tmp_path)
    if mode == 'that':
        info, out, cam = V.map_video(base, rows, T_MAT, T_TRONG)
        pl = plant_dict(out, cam, info)
        tk = None
    elif mode == 'ma':
        info, out, cam = V.map_video(tag_frames(base, a_deg), rows, T_MAT, T_TRONG)
        pl = plant_dict(out, cam, info)
        tk = None
    else:
        a6d = ck.doc_a6(a6)
        tx = V.doc_truc_xe(f7, SES, a6d['sha256'])
        assert tx['reason'] == ''
        fr = tag_frames(base, a_deg, a6_path=a6)
        xe, tk = V.tu_the_xe(fr, a6d, xoay, tx['a_rad'], track=TRACK)
        if change_xe is not None:
            xe = change_xe(xe)
        info, out, cam = V.map_video(fr, rows, T_MAT, T_TRONG, xe=xe)
        pl = plant_xe(out, cam, info)
    m = M.score_run(log, test, 'real', plant=pl)
    return info, pl, m, tk


def cli_run(tmp_path, test='A-L2', a_deg=0.3, track=None, args=(), frames=None, off=None):
    """Write frames.csv, track.json, the log and constants in tmp_path, run V.main and return its outputs."""
    log, tr, base = built(test, off)
    lp, _ = log_rows(log, tmp_path, 'r.csv')
    c7_measure.write_frames(str(tmp_path / 'frames.csv'), base if frames is None else frames)
    if track is not None:
        (tmp_path / 'track.json').write_text(json.dumps(track), encoding='utf-8')
    hs = hang_so(tmp_path)
    out = str(tmp_path / 'r_plant.csv')
    code = V.main(['--frames', str(tmp_path / 'frames.csv'), '--log', lp, '--hang-so', hs, '--out', out] + list(args))
    jf = tmp_path / 'r_plant_video.json'
    info = json.loads(jf.read_text(encoding='utf-8')) if jf.exists() else None
    return code, info, log, tr, lp, out


def add_runs_csv(d, test='A-L2'):
    (d / 'runs.csv').write_text('run_id,platform,controller,test_id,speed_mps,rep,file\n'
                                f'r,real,PID,{test},0.5,1,r.csv\n', encoding='utf-8')


def vehicle_cli_files(d, a_deg, rho_max=10.0, f7_over=None):
    """Made-up A6, F4 and F7 files of one CLI case."""
    a6 = a6_file(d, rho_max=rho_max)
    xoay = xoay_file(d, a6)
    f7 = f7_file(d, a_deg, a6, **(f7_over or {}))
    return a6, xoay, f7


def window_truth_distance(test, log, tr, t0_us):
    """Largest true distance from the start over the metric window lines, in the test frame."""
    tm = (log['timestamp_us'] - t0_us) * 1e-6
    win = (tm >= M.WINDOW_SKIP_S - M.WINDOW_EPS_S) & (tm <= M.r_t_end(test) + M.WINDOW_EPS_S)  # family R window
    tt = (log['timestamp_us'][win] - T0) * 1e-6
    x, y = (np.interp(tt, tr['t'], tr[k]) for k in ('xt', 'yt'))
    return float(np.max(np.hypot(x, y)))


@pytest.mark.parametrize('test', FLOOR)
@pytest.mark.parametrize('a_deg', A_DEG)
def test_the_vehicle_pose_gives_the_family_r_of_the_true_motion(tmp_path, test, a_deg):
    """Frames WITH the A6 error, the tag displaced by q and rotated by a: the vehicle pose pipeline scores like the
    same pipeline fed the true vehicle pose, and e_p stays within 0.5 mm of the truth (spec P2-3 line 170)."""
    a6 = a6_file(tmp_path)
    xoay = xoay_file(tmp_path, a6)
    f7 = f7_file(tmp_path, a_deg, a6)
    d = tmp_path / str(a_deg).replace('-', 'm').replace('.', '_')
    d.mkdir()
    info, pl, m, tk = score_mode('xe', test, a_deg, a6, xoay, f7, d)
    _, _, base, _ = score_mode('that', test, a_deg, a6, xoay, f7, d)
    log, tr, _ = built(test)
    assert info['ok'], info['reason']
    assert m['r_reason'] == '' and m['e_est_reason'] == ''
    assert np.all(pl['a6_lost'][pl['cam_lost'] == 0] == 0)
    for k in M.R_THEO_A:
        assert abs(m[k] - base[k]) <= 0.0005, (k, m[k], base[k])
    for k in ('e_psi_rms', 'e_psi_max', 'e_est_psi_rms', 'e_est_psi_max'):
        assert abs(m[k] - base[k]) <= 1e-5, (k, m[k], base[k])
    ex = expected(test, log, tr, m['t0_metric_us'])
    assert abs(m['e_p_rms'] - ex['e_p_rms']) <= 0.0005, (m['e_p_rms'], ex['e_p_rms'])
    assert abs(m['e_p_max'] - ex['e_p_max']) <= 0.0005, (m['e_p_max'], ex['e_p_max'])
    assert m['e_est_p_max'] < 0.003


def test_without_the_correction_e_p_is_off_by_a_times_the_distance_and_e_psi_is_not(tmp_path):
    """A-L2, a = 1 deg: the legacy mapper on the tag pose has e_est_p_max about 2 sin(a/2) times the largest true
    distance, while e_psi is unchanged (the constant angle cancels at the rest pose). Removing a restores the four
    a-dependent numbers; a wrong F7 a leaves the residual angle."""
    test, a_deg = 'A-L2', 1.0
    a6 = a6_file(tmp_path)
    xoay = xoay_file(tmp_path, a6)
    f7 = f7_file(tmp_path, a_deg, a6)
    _, _, base, _ = score_mode('that', test, a_deg, a6, xoay, f7, tmp_path)
    log, tr, _ = built(test)
    d_max = window_truth_distance(test, log, tr, base['t0_metric_us'])
    _, _, ma, _ = score_mode('ma', test, a_deg, a6, xoay, f7, tmp_path)
    want = 2 * math.sin(math.radians(a_deg) / 2) * d_max
    assert ma['e_est_p_max'] == pytest.approx(want, abs=0.003)
    assert ma['e_est_p_max'] > 0.040   # 2 sin(0.5 deg) x 2.46 m (family R window cut at t_cat, S02 v1.23) = 0.043
    for k in ('e_psi_rms', 'e_psi_max', 'e_est_psi_max'):
        assert ma[k] == pytest.approx(base[k], abs=1e-6)
    _, _, xe, _ = score_mode('xe', test, a_deg, a6, xoay, f7, tmp_path)
    for k in M.R_THEO_A:
        assert abs(xe[k] - base[k]) <= 0.0005
    f7bad = f7_file(tmp_path, 0.3, a6, name='truc_xe_03.json')
    _, _, wrong, _ = score_mode('xe', test, a_deg, a6, xoay, f7bad, tmp_path)
    for k in ('e_psi_rms', 'e_psi_max', 'e_est_psi_max'):
        assert wrong[k] == pytest.approx(xe[k], abs=1e-9)
    want = 2 * math.sin(math.radians(0.7) / 2) * d_max
    assert wrong['e_est_p_max'] == pytest.approx(want, abs=0.003)


def test_the_a_of_another_session_is_refused(tmp_path):
    """The F7 belongs to one camera session: another session is no_truc_xe, a session source entry can prove the
    session, and a run whose track has no session cannot be verified. Through the CLI the clock is still reported,
    no pose row is written, and run_dir_metrics keeps family E only."""
    a6 = a6_file(tmp_path)
    a6d = ck.doc_a6(a6)
    f7 = f7_file(tmp_path, 0.3, a6)
    assert V.doc_truc_xe(f7, SES, a6d['sha256'])['reason'] == ''
    other = f7_file(tmp_path, 0.3, a6, name='other.json', session_sha256=SES_KHAC,
                    session_sha256_luot={'x': SES_KHAC})
    assert V.doc_truc_xe(other, SES, a6d['sha256'])['reason'].startswith('no_truc_xe (truc_xe_khac_buoi')
    with_session = f7_file(tmp_path, 0.3, a6, name='with_session.json', session_sha256=SES_KHAC,
                           session_sha256_luot={'x': SES_KHAC},
                           nguon=[dict(vai_tro='c8b_a6_v2', sha256=V.sha256(a6)),
                                  dict(vai_tro='session', sha256=SES)])
    assert V.doc_truc_xe(with_session, SES, a6d['sha256'])['reason'] == ''
    assert V.doc_truc_xe(f7, None, a6d['sha256'])['reason'].startswith('no_truc_xe (khong_xac_minh_cung_buoi')
    d = tmp_path / 'cli'
    d.mkdir()
    a6c, xoay, _ = vehicle_cli_files(d, 0.3)
    badf7 = f7_file(d, 0.3, a6c, name='bad_session.json', session_sha256=SES_KHAC,
                    session_sha256_luot={'x': SES_KHAC})
    fr = tag_frames(built('A-L2')[2], 0.3, a6_path=a6c)
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', 0.3, track=TRACK,
                                           args=('--truc-xe', badf7, '--xoay', xoay, '--a6', a6c), frames=fr)
    assert code == 1 and info['ok'] is False and info['reason'].startswith('no_truc_xe')
    assert info['sync']['ok'] is True and info['offset_s'] == pytest.approx(D_TRUE, abs=0.002)
    with open(out, newline='') as f:
        rows = list(csv.reader(f))
    assert len(rows) == 1
    add_runs_csv(d)
    m = M.run_dir_metrics(str(d))[0]
    assert m['r_reason'].startswith('no_truc_xe') and math.isnan(m['e_p_rms']) and math.isfinite(m['e_vx'])


def test_an_f7_of_another_place_is_truc_xe_sai_cho(tmp_path):
    """A truc_xe of K1, or one whose validity domain names another place than its top-level place, is refused:
    only place goc is the wheel-centre convention of the S02 floor tests."""
    a6 = a6_file(tmp_path)
    a6d = ck.doc_a6(a6)
    for name, over in (('k1.json', dict(cho='K1', mien_hieu_luc=dict(cho='K1'))),
                       ('mixed.json', dict(cho='goc', mien_hieu_luc=dict(cho='K1')))):
        f7 = f7_file(tmp_path, 0.3, a6, name=name, **over)
        assert V.doc_truc_xe(f7, SES, a6d['sha256'])['reason'].startswith('truc_xe_sai_cho')
    d = tmp_path / 'cli'
    d.mkdir()
    a6c, xoay, _ = vehicle_cli_files(d, 0.3)
    f7 = f7_file(d, 0.3, a6c, name='wrong_place.json', cho='K1', mien_hieu_luc=dict(cho='K1'))
    fr = tag_frames(built('A-L2')[2], 0.3, a6_path=a6c)
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', 0.3, track=TRACK,
                                           args=('--truc-xe', f7, '--xoay', xoay, '--a6', a6c), frames=fr)
    assert code == 1
    add_runs_csv(d)
    assert M.run_dir_metrics(str(d))[0]['r_reason'].startswith('truc_xe_sai_cho')


def test_a_tag_pose_track_without_f7_is_no_truc_xe_never_a_zero(tmp_path):
    """A track declaring tag_offset 0 is a TAG pose: without --truc-xe it is refused as no_truc_xe rather than
    silently scored with a = 0; incomplete or invalid correction files are input errors and write nothing."""
    d = tmp_path / 'case1'
    d.mkdir()
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', track=TRACK)
    assert code == 1 and info['reason'].startswith('no_truc_xe') and info['sync']['ok'] is True
    with open(out, newline='') as f:
        assert len(list(csv.reader(f))) == 1
    d = tmp_path / 'case2'
    d.mkdir()
    a6, xoay, f7 = vehicle_cli_files(d, 0.3)
    code, info, *_ = cli_run(d, 'A-L2', track={}, args=('--xoay', xoay, '--a6', a6))
    assert code == 1 and info['reason'].startswith('no_truc_xe')
    d = tmp_path / 'case3'
    d.mkdir()
    a6, xoay, f7 = vehicle_cli_files(d, 0.3)
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', track=TRACK, args=('--truc-xe', f7))
    assert code == 2 and not os.path.exists(out)
    assert not os.path.exists(os.path.splitext(out)[0] + '_cam.csv')
    assert not os.path.exists(os.path.splitext(out)[0] + '_video.json')
    bad = _dump(d / 'bad_schema.json', dict(schema='x'))
    d = tmp_path / 'case4'
    d.mkdir()
    a6, xoay, f7 = vehicle_cli_files(d, 0.3)
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', track=TRACK,
                                           args=('--truc-xe', bad, '--xoay', xoay, '--a6', a6))
    assert code == 2 and not os.path.exists(out)
    d = tmp_path / 'case5'
    d.mkdir()
    trk = dict(TRACK, frames_sha256='0' * 64)
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', track=trk)
    assert code == 2 and not os.path.exists(out)


def test_an_f7_that_is_not_khoa_is_scored_and_labelled_chan_doan(tmp_path):
    """An F7 that is not khoa but has a finite a is still used; its rows keep the numbers, labelled chan_doan in the
    json and metrics.csv. A missing a or a different A6 are refused."""
    d = tmp_path / 'cli'
    d.mkdir()
    a6, xoay, _ = vehicle_cli_files(d, 0.3)
    f7 = f7_file(d, 0.3, a6, name='chua.json', trang_thai='chua_ket_luan')
    fr = tag_frames(built('A-C2')[2], 0.3, a6_path=a6)
    code, info, log, tr, lp, out = cli_run(d, 'A-C2', 0.3, track=TRACK,
                                           args=('--truc-xe', f7, '--xoay', xoay, '--a6', a6), frames=fr)
    assert code == 0
    tx = info['tu_the_xe']
    assert tx['r_nhan'] == 'chan_doan' and tx['truc_xe_trang_thai'] == 'chua_ket_luan'
    assert tx['a_k_deg'] == pytest.approx(0.3) and tx['truc_xe_sha256'] == V.sha256(f7)
    add_runs_csv(d, 'A-C2')
    m = M.run_dir_metrics(str(d))[0]
    assert m['r_reason'] == '' and m['r_nhan'] == 'chan_doan' and m['a_k_deg'] == pytest.approx(0.3)
    assert m['truc_xe_trang_thai'] == 'chua_ket_luan' and m['truc_xe_sha256'] == V.sha256(f7)
    ex = expected('A-C2', log, tr, m['t0_metric_us'])
    assert m['e_p_max'] == pytest.approx(ex['e_p_max'], abs=0.0005)
    with open(d / 'metrics.csv', newline='') as f:
        head = next(csv.reader(f))
    for c in ('r_nhan', 'a_k_deg', 'truc_xe_trang_thai', 'truc_xe_sha256'):
        assert c in head
    cols = json.loads((d / 'metrics_columns.json').read_text(encoding='utf-8'))['columns']
    assert all(cols[c]['family'] == 'info' for c in ('r_nhan', 'a_k_deg', 'truc_xe_trang_thai', 'truc_xe_sha256'))
    a6d = ck.doc_a6(a6)
    assert V.doc_truc_xe(f7, SES, a6d['sha256'])['r_nhan'] == 'chan_doan'
    khoa = f7_file(tmp_path, 0.3, a6, name='khoa.json')
    assert V.doc_truc_xe(khoa, SES, a6d['sha256'])['r_nhan'] == ''
    noa = f7_file(tmp_path, 0.3, a6, name='noa.json', a_k_deg=None)
    assert V.doc_truc_xe(noa, SES, a6d['sha256'])['reason'].startswith('no_truc_xe (truc_xe_khong_co_a_k_deg')
    othera6 = f7_file(tmp_path, 0.3, a6, name='othera6.json',
                      nguon=[dict(vai_tro='c8b_a6_v2', sha256='c' * 64)])
    assert V.doc_truc_xe(othera6, SES, a6d['sha256'])['reason'].startswith('no_truc_xe (truc_xe_khac_a6')
    empty = f7_file(tmp_path, 0.3, a6, name='emptynguon.json', nguon=[])
    assert V.doc_truc_xe(empty, SES, a6d['sha256'])['reason'].startswith('no_truc_xe (truc_xe_khac_a6')


def test_a6_enters_e_psi(tmp_path):
    """A-C2, a = 0.3 deg, frames with the A6 error: removing A6 in the vehicle chain keeps e_psi at the baseline;
    the legacy heading on the same frames (A6 not removed) does not. The measured differences are reported in the
    implementation handoff."""
    test, a_deg = 'A-C2', 0.3
    a6 = a6_file(tmp_path)
    xoay = xoay_file(tmp_path, a6)
    f7 = f7_file(tmp_path, a_deg, a6)
    _, _, base, _ = score_mode('that', test, a_deg, a6, xoay, f7, tmp_path)
    _, _, xe, _ = score_mode('xe', test, a_deg, a6, xoay, f7, tmp_path)
    for k in ('e_psi_rms', 'e_psi_max'):
        assert abs(xe[k] - base[k]) <= 1e-5
    log, tr, base_frames = built(test)
    _, rows = log_rows(log, tmp_path, 'ma.csv')
    info, out, cam = V.map_video(tag_frames(base_frames, a_deg, a6_path=a6), rows, T_MAT, T_TRONG)
    pl = plant_dict(out, cam, info)
    ma = M.score_run(log, test, 'real', plant=pl)
    diffs = {k: abs(ma[k] - base[k]) for k in ('e_psi_rms', 'e_psi_max')}
    assert max(diffs.values()) > 0.001, diffs


def test_frames_outside_the_a6_domain_have_no_vehicle_pose(tmp_path):
    """A-L2 from the spec P2-1 start pose with the session-2 A6 radius: frames whose tag corners may leave the A6
    domain have no vehicle pose; plant rows there are a6_lost 1 while cam_lost stays 0. Spec S02 v1.23 P2-3: the
    family R of A-L is taken only up to t_cat (path 5 cm inside A6), so the run scores on that window (before the
    cut, merge feat/s02-chuoi-gop: refused as a6_ngoai_mien); a smaller A6 disc that the path leaves before t_cat
    still refuses it as a6_ngoai_mien (family E remains)."""
    off = (-1.5, 0.25, 0.0)
    test, a_deg = 'A-L2', 0.3
    a6 = a6_file(tmp_path, rho_max=1.6151795602565655)
    xoay = xoay_file(tmp_path, a6)
    f7 = f7_file(tmp_path, a_deg, a6)
    info, pl, m, tk = score_mode('xe', test, a_deg, a6, xoay, f7, tmp_path, off=off)
    assert tk['n_xe_frames'] < tk['n_valid_frames'] and 'a6_khung:ngoai_mien' in tk['ly_do_khung']
    log, tr, _ = built(test, off)
    tt = (pl['timestamp_us'] - T0) * 1e-6
    truex = np.interp(tt, tr['t'], tr['X'])
    inside_cam = np.isfinite(pl['cam_lost'])
    far = (truex > 1.05) & inside_cam
    near = (truex < 0.95) & (tt >= -0.5) & inside_cam
    assert np.any(far) and np.all(pl['a6_lost'][far] == 1) and np.all(pl['cam_lost'][far] == 0)
    assert np.all(np.isnan(pl['x'][far]))
    assert np.any(near) and np.all(pl['a6_lost'][near] == 0) and np.all(np.isfinite(pl['x'][near]))
    t_cat = M.R_T_CAT_S[test]
    tm = (pl['timestamp_us'] - m['t0_metric_us']) * 1e-6
    assert np.any(far & (tm > t_cat))                               # leaves A6 only after the cut
    assert m['r_t_cat_s'] == t_cat and m['r_doan_m'] == pytest.approx(2.456, abs=0.002)
    assert m['r_reason'] == '' == m['e_est_reason']
    assert math.isfinite(m['e_p_rms']) and math.isfinite(m['e_psi_max']) and math.isfinite(m['e_vx'])
    d2 = tmp_path / 'nho'
    d2.mkdir()
    a6n = a6_file(d2, rho_max=1.40)
    xn, fn = xoay_file(d2, a6n), f7_file(d2, a_deg, a6n)
    _, pln, mn, _ = score_mode('xe', test, a_deg, a6n, xn, fn, d2, off=off)
    tmn = (pln['timestamp_us'] - mn['t0_metric_us']) * 1e-6
    assert np.any((pln['a6_lost'] == 1) & (tmn >= 1.0) & (tmn <= t_cat))   # leaves A6 inside the family R window
    assert mn['r_reason'] == 'a6_ngoai_mien' == mn['e_est_reason']
    assert math.isnan(mn['e_p_rms']) and math.isfinite(mn['e_vx'])


def test_a_short_stretch_without_vehicle_pose_is_interpolated_a_long_one_is_a6_lost(tmp_path):
    """Vehicle frames missing over 0.5 s are interpolated across (a6_lost 0, the run scores); over 0.9 s the gap is
    longer than t_mat, the lines inside are a6_lost 1 with cam_lost 0 and the family R is a6_ngoai_mien."""
    test, a_deg = 'A-L1', 0.3
    a6 = a6_file(tmp_path)
    xoay = xoay_file(tmp_path, a6)
    f7 = f7_file(tmp_path, a_deg, a6)

    def blind(lo, hi):
        def change(xe):
            out = []
            for r in xe:
                r = dict(r)
                trel = r['t_s'] + D_TRUE - T0 * 1e-6
                if lo <= trel < hi:
                    r.update(valid=False, x=float('nan'), y=float('nan'), psi=float('nan'))
                out.append(r)
            return out
        return change

    info, pl, m, tk = score_mode('xe', test, a_deg, a6, xoay, f7, tmp_path, change_xe=blind(5.0, 5.5))
    tt = (pl['timestamp_us'] - T0) * 1e-6
    inside = (tt > 5.05) & (tt < 5.45)
    assert np.any(inside) and np.all(np.isfinite(pl['x'][inside]))
    assert np.all(pl['a6_lost'][inside] == 0) and np.all(pl['cam_lost'][inside] == 0)
    assert m['r_reason'] == ''
    d = tmp_path / 'long'
    d.mkdir()
    info, pl, m, tk = score_mode('xe', test, a_deg, a6, xoay, f7, d, change_xe=blind(5.0, 5.9))
    tt = (pl['timestamp_us'] - T0) * 1e-6
    inside = (tt > 5.05) & (tt < 5.85)
    assert np.any(inside) and np.all(np.isnan(pl['x'][inside]))
    assert np.all(pl['a6_lost'][inside] == 1) and np.all(pl['cam_lost'][inside] == 0)
    assert m['r_reason'] == 'a6_ngoai_mien' and info['n_a6_lost'] > 0


def test_no_frame_with_a_vehicle_pose_is_no_tu_the_xe(tmp_path):
    """When no frame gets a vehicle pose from the chain (an F4 that is not 'dat', or a q fitted on another A6), the
    run is refused as no_tu_the_xe with the reason of the chain; it is not scored on the tag pose instead."""
    _, _, base = built('A-L2')
    d = tmp_path / 'xoay_chua'
    d.mkdir()
    a6 = a6_file(d)
    xoay = xoay_file(d, a6, st='chua_ket_luan')
    f7 = f7_file(d, 0.3, a6)
    frames = tag_frames(base, 0.3, a6_path=a6)
    args = ('--truc-xe', f7, '--xoay', xoay, '--a6', a6)
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', track=TRACK, args=args, frames=frames)
    assert code == 1 and info['ok'] is False
    assert info['reason'].startswith('no_tu_the_xe (xoay_trang_thai_chua_ket_luan')
    assert info['tu_the_xe']['n_xe_frames'] == 0
    with open(out, newline='') as f:
        rows = list(csv.reader(f))
    assert rows == [V.XE_COLUMNS]
    add_runs_csv(d)
    m = M.run_dir_metrics(str(d))[0]
    assert m['r_reason'].startswith('no_tu_the_xe') and math.isfinite(m['e_vx'])

    d = tmp_path / 'xoay_a6_khac'
    d.mkdir()
    a6 = a6_file(d)
    a6_khac = a6_file(d, name='a6_khac.json', g_b=[0.01, 0.0])
    xoay = xoay_file(d, a6_khac)
    f7 = f7_file(d, 0.3, a6)
    frames = tag_frames(base, 0.3, a6_path=a6)
    args = ('--truc-xe', f7, '--xoay', xoay, '--a6', a6)
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', track=TRACK, args=args, frames=frames)
    assert code == 1 and info['ok'] is False
    assert info['reason'].startswith('no_tu_the_xe (xoay_a6_khac_a6_dang_dung')


def test_a_clock_failure_and_a_missing_f7_are_both_named(tmp_path):
    """A clock failure and the vehicle-pose refusal are both named, clock first; with a good clock the fit and its
    offset stay in the json even though the absent vehicle pose means there are no plant or camera rows."""
    log, tr, _ = built('A-L1')
    _, rows = log_rows(log, tmp_path)
    rng = np.random.default_rng(5)
    bad = frames_of(log, tr, speed=lambda t: rng.uniform(0, 0.3, len(t)))
    info, out, cam = V.map_video(bad, rows, T_MAT, T_TRONG, xe_why='no_truc_xe (thu)')
    assert info['ok'] is False and out == [] and cam == []
    assert info['reason'].startswith('clock_sync_failed (') and info['reason'].endswith('; no_truc_xe (thu)')

    frames = frames_of(log, tr)
    info, out, cam = V.map_video(frames, rows, T_MAT, T_TRONG, xe_why='no_truc_xe (thu)')
    assert info['reason'] == 'no_truc_xe (thu)'
    assert info['offset_s'] == pytest.approx(D_TRUE, abs=0.002)
    assert info['sync']['ok'] is True and out == [] and cam == []


def test_command_line_writes_the_sources_and_the_vehicle_pose(tmp_path):
    """A-C2, a = -0.5 deg through the command line: the json binds the SHA-256 of truc_xe, xoay and a6, carries the
    chain version, q, plate and session; the plant csv has XE_COLUMNS and run_dir_metrics scores it."""
    test, a_deg = 'A-C2', -0.5
    a6, xoay, f7 = vehicle_cli_files(tmp_path, a_deg)
    fr = tag_frames(built(test)[2], a_deg, a6_path=a6)
    c7_measure.write_frames(str(tmp_path / 'frames.csv'), fr)
    trk = dict(TRACK, frames_sha256=V.sha256(str(tmp_path / 'frames.csv')))
    (tmp_path / 'track.json').write_text(json.dumps(trk), encoding='utf-8')
    log, tr, _ = built(test)
    lp, _ = log_rows(log, tmp_path, 'r.csv')
    hs = hang_so(tmp_path)
    out = str(tmp_path / 'r_plant.csv')
    code = V.main(['--frames', str(tmp_path / 'frames.csv'), '--log', lp, '--hang-so', hs, '--out', out,
                   '--truc-xe', f7, '--xoay', xoay, '--a6', a6])
    assert code == 0
    info = json.loads((tmp_path / 'r_plant_video.json').read_text(encoding='utf-8'))
    inp = info['inputs']
    for key, path in (('truc_xe', f7), ('xoay', xoay), ('a6', a6)):
        assert inp[key] == os.path.abspath(path) and inp[key + '_sha256'] == V.sha256(path)
    tx = info['tu_the_xe']
    assert tx['a_k_deg'] == pytest.approx(-0.5) and tx['r_nhan'] == '' and tx['truc_xe_trang_thai'] == 'khoa'
    assert tx['q_tag_m'] == pytest.approx(Q_TAG) and tx['tam_id'] == TAM and tx['session_sha256'] == SES
    assert tx['n_xe_frames'] == tx['n_valid_frames'] and tx['chuoi_khung'] == ck.PHIEN_BAN
    with open(out, newline='') as f:
        assert next(csv.reader(f)) == V.XE_COLUMNS
    add_runs_csv(tmp_path, test)
    m = M.run_dir_metrics(str(tmp_path))[0]
    ex = expected(test, log, tr, m['t0_metric_us'])
    assert m['r_reason'] == '' and m['r_nhan'] == ''
    assert m['e_p_max'] == pytest.approx(ex['e_p_max'], abs=0.0005)
    assert m['e_p_rms'] == pytest.approx(ex['e_p_rms'], abs=0.0005)


def test_compare_keeps_chan_doan_out_of_the_main_e_p_lines(tmp_path):
    """s02_compare: chan_doan rows do not enter the main lines of the a-dependent metrics; they are summarised on a
    separate label=chan_doan line. e_psi does not depend on a and stays in the main line."""

    def write_cmp(d, rows):
        os.makedirs(d, exist_ok=True)
        base = ['run_id', 'platform', 'controller', 'test_id', 'speed_mps', 'rep', 'status', 'status_reason']
        keys = base + [k for k in rows[0] if k not in base]
        with open(os.path.join(d, 'metrics.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            for r in rows:
                w.writerow({k: r.get(k, '') for k in keys})
        with open(os.path.join(d, 'metrics_columns.json'), 'w', encoding='utf-8') as f:
            json.dump(dict(columns={k: M.column_info(k) for k in keys}), f)
        return d

    def runs_cmp(platform, vals, chan=(), no_label=False):
        out = []
        for i, v in enumerate(vals):
            r = dict(run_id=f'{platform}{i}', platform=platform, controller='PID', test_id='A-L2', speed_mps='0.5',
                     rep=str(i + 1), status='ok', status_reason='', e_p_rms=repr(v),
                     e_psi_rms=repr(0.01 + i * 0.001), r_t_cat_s=repr(M.R_T_CAT_S['A-L2']))
            if not no_label:
                r['r_nhan'] = 'chan_doan' if i in chan else ''
            out.append(r)
        return out

    simv, realv = [0.010, 0.011, 0.012], [0.020, 0.021, 0.022, 0.100, 0.110]
    rows, info = C.load([write_cmp(str(tmp_path / 's'), runs_cmp('sim', simv)),
                         write_cmp(str(tmp_path / 'r'), runs_cmp('real', realv, chan=(3, 4)))])
    lines = C.compare(rows, info)
    main = next(x for x in lines if x['metric'] == 'e_p_rms' and x['platform_a'] == 'sim'
                and x['platform_b'] == 'real' and x.get('label') != 'chan_doan')
    assert main['n_b'] == 3 and main['mean_b'] == pytest.approx(np.mean(realv[:3]))
    cd = next(x for x in lines if x['metric'] == 'e_p_rms' and x.get('label') == 'chan_doan')
    assert cd['n_b'] == 2 and cd['mean_b'] == pytest.approx(np.mean(realv[3:])) and 'delta' not in cd
    ps = [x for x in lines if x['metric'] == 'e_psi_rms']
    assert next(x for x in ps if x.get('label') != 'chan_doan')['n_b'] == 5
    assert not any(x.get('label') == 'chan_doan' for x in ps)
    rows, info = C.load([write_cmp(str(tmp_path / 's2'), runs_cmp('sim', simv)),
                         write_cmp(str(tmp_path / 'r2'), runs_cmp('real', realv, chan=(0, 1, 2, 3, 4)))])
    lines = C.compare(rows, info)
    main = next(x for x in lines if x['metric'] == 'e_p_rms' and x.get('label') != 'chan_doan')
    assert main['label'] == 'insufficient' and main['n_b'] == 0
    assert next(x for x in lines if x['metric'] == 'e_p_rms' and x.get('label') == 'chan_doan')['n_b'] == 5
    rows, info = C.load([write_cmp(str(tmp_path / 's3'), runs_cmp('sim', simv, no_label=True)),
                         write_cmp(str(tmp_path / 'r3'), runs_cmp('real', realv, no_label=True))])
    lines = C.compare(rows, info)
    assert next(x for x in lines if x['metric'] == 'e_p_rms')['n_b'] == 5
    assert not any(x.get('label') == 'chan_doan' for x in lines if x['metric'] == 'e_p_rms')


def test_no_new_file_on_a_track_that_declares_nothing_is_scored_as_before(tmp_path):
    """Compatibility case, passes on f5b67e4 too: no new file and a track.json that declares no tag_offset means the
    frames are used as they are, with the legacy header and no tu_the_xe block."""
    d = tmp_path / 'cli'
    d.mkdir()
    code, info, log, tr, lp, out = cli_run(d, 'A-L2', track={})
    assert code == 0 and info.get('tu_the_xe') is None
    with open(out, newline='') as f:
        assert next(csv.reader(f)) == V.COLUMNS
    add_runs_csv(d)
    m = M.run_dir_metrics(str(d))[0]
    ex = expected('A-L2', log, tr, m['t0_metric_us'])
    assert m['r_reason'] == '' and m['e_p_max'] == pytest.approx(ex['e_p_max'], abs=0.002)


# ---------------------------------------------------------------- real data: sign of a
R2 = 'D:/CLAUDE_THESIS/05_DATA/results/C8/2026-11-20_run02'
REAL = dict(                                           # C8 session 2, 12b clip HC_goc_2 (F7 'khoa'); file, SHA-256
    frames=(R2 + '/track33_cuoi/doan1/HC_goc_2/frames.csv',
            'da8e159f6a94c3e38d8df33013c94651ddf75460ae640eb22b49661e32a0e23d'),
    track=(R2 + '/track33_cuoi/doan1/HC_goc_2/track.json',
           'aa652766450b65a0ddee085c022870435a17f4cae7f7753fb1d6c1bd1e86ff0c'),
    a6=(R2 + '/c8b/T7_a6_rho/c8b_a6_v2_rho.json', '5f6a1fdd82751f3cac8c73184a4d78e3688a5eb6783cce83fe61904c15b1e343'),
    xoay=(R2 + '/c8b/T7b_xoay_rho/xoay_v1.json', '85c8cf9f221988e00a0cd0ed0184e541140cab28140066b55081bb674a1cd346'),
    f7=(R2 + '/HC/chuoi_97823b4/F7_e_hieu_l4/goc/truc_xe_v1.json',
        'a9bdee9a6eb0b475911dd676ff26d2a7f5286cdb6e872fbffed1c80df8fd1b98'),
    f2=(R2 + '/HC/chuoi_97823b4/T9b_l2/HC_goc_2/cua_so_v1.jsonl',
        '1869f1648b1398e25b13395691625586460ad9a4fb2edb0ad10bc45ad59986f9'))


F7_RUN07 = ('D:/CLAUDE_THESIS/05_DATA/results/C8/2026-11-25_run07/HC/chuoi_2953411/F7_goc/HC_goc_8/truc_xe_v1.json',
            'a1631dd54d7315241c3b504974d396c5d74cd3c65b14646bbc5a207e15f5cda7')    # session run07: 'chua_ket_luan'
SES_RUN02 = '2a967d47d4461de557fdd6f0e7f26f56505546256c48a7576cbe038dbb4012e3'    # track.json of HC_goc_2 (H0a)
SES_RUN07 = '8b497a5c2d8da77be8bd704398d424a5667ab7e6b858ef98ddd28f49e999e782'    # session of the F7 of run07 (H8a)


@pytest.mark.skipif(not (os.path.isfile(REAL['f7'][0]) and os.path.isfile(F7_RUN07[0])),
                    reason='the F7 files of C8 sessions run02 and run07 are not on this machine')
def test_real_f7_files_serve_their_own_session_only():
    """The two real F7 of place goc (both computed on the session-2 A6): the one of run02 is 'khoa' (a 0.3007 deg),
    the one of run07 'chua_ket_luan' with an a (0.4324 deg): it is read, labelled chan_doan. Each serves a run of its
    own camera session only: the a of the other session is no_truc_xe (truc_xe_khac_buoi), never used."""
    a6 = REAL['a6'][1]
    for p, sha in (REAL['f7'], F7_RUN07):
        assert V.sha256(p) == sha, p
    r02 = V.doc_truc_xe(REAL['f7'][0], SES_RUN02, a6)
    assert (r02['reason'], r02['r_nhan'], r02['trang_thai'], r02['a_k_deg']) == ('', '', 'khoa', 0.30071481969931135)
    r07 = V.doc_truc_xe(F7_RUN07[0], SES_RUN07, a6)
    assert (r07['reason'], r07['r_nhan'], r07['trang_thai']) == ('', 'chan_doan', 'chua_ket_luan')
    assert r07['a_k_deg'] == 0.43240528195103123 and r07['cho'] == ['goc']
    for p, ses in ((F7_RUN07[0], SES_RUN02), (REAL['f7'][0], SES_RUN07)):
        assert V.doc_truc_xe(p, ses, a6)['reason'].startswith('no_truc_xe (truc_xe_khac_buoi'), p
    assert V.doc_truc_xe(F7_RUN07[0], SES_RUN07, 'c' * 64)['reason'].startswith('no_truc_xe (truc_xe_khac_a6')


def _goc(v):
    return math.atan2(v[1], v[0])


def _wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def leg_c(pose, wins, ia, ib):
    """C of c8_hc_a.leg_cam on pose rows (dicts idx, t_s, x, y, psi, valid): the displacement of the centre summed in
    the frame turning with the heading, sum R(-psi_mid) dp, from the mean of the stop window ia through every usable
    frame between the middles of the two windows to the mean of the stop window ib. wins: {chi_so: [frame ids]} of
    the F2 rows (cua_so_v1)."""
    ok = np.array([bool(r['valid']) for r in pose])
    fid = np.array([int(r['idx']) for r in pose])
    t, x, y, ps = (np.array([float(r[k]) for r in pose]) for k in ('t_s', 'x', 'y', 'psi'))

    def win(k):
        m = ok & np.isin(fid, wins[k])
        c = math.atan2(float(np.mean(np.sin(ps[m]))), float(np.mean(np.cos(ps[m]))))
        return dict(p=(float(x[m].mean()), float(y[m].mean())), psi=c + float(np.mean(_wrap(ps[m] - c))),
                    t=float(np.median(t[m])))
    wa, wb = win(ia), win(ib)
    mk = ok & (t >= wa['t']) & (t <= wb['t'])
    p = np.unwrap(ps[mk])
    pa = p[0] + _wrap(wa['psi'] - p[0])
    pb = p[-1] + _wrap(wb['psi'] - p[-1])
    dx = np.diff(np.r_[wa['p'][0], x[mk], wb['p'][0]])
    dy = np.diff(np.r_[wa['p'][1], y[mk], wb['p'][1]])
    pm = 0.5 * (np.r_[pa, p] + np.r_[p, pb])
    c, s = np.cos(pm), np.sin(pm)
    return np.array([float(np.sum(c * dx + s * dy)), float(np.sum(-s * dx + c * dy))])


@pytest.mark.skipif(not all(os.path.isfile(p) for p, _ in REAL.values()),
                    reason='C8 session 2 HC_goc_2 files not on this machine')
def test_real_12b_long_legs_follow_the_encoder_displacement_after_minus_a():
    """A property of real data, and the check of the SIGN of a (not a thesis number). The tool's conversion on the
    final track of the 12b clip HC_goc_2 (F7 'khoa', a = 0.3007 deg): for each of the four long legs, the camera
    displacement in the frame turning with the heading (c8_hc_a.leg_cam) against the encoder displacement of the F7.
    With the heading of the chain (psi' after A6, a not taken off) it is the dc of the F7 (same chain, to 1 um) and
    lies a_l before E: about a, positive. With the VEHICLE heading psi' - a it lies along E within do_tan_deg of the
    F7 (E compensated for the diagonal slip, as the a_l of the F7 whose spread do_tan_deg is), and along the raw E
    within do_tan_tho_deg. E itself is 1.05-1.24 deg off the body x axis in this run (its y part), so 'along the body
    axis' is tested as 'along E'. With + a instead of - a the difference would be about 0.6 deg."""
    for k, (p, sha) in REAL.items():
        assert V.sha256(p) == sha, k
    with open(REAL['f7'][0], encoding='utf-8') as f:
        f7 = json.load(f)
    with open(REAL['track'][0], encoding='utf-8') as f:
        track = json.load(f)
    with open(REAL['f2'][0], encoding='utf-8') as f:
        wins = {w['chi_so']: [c['id'] for c in w['khung']] for w in (json.loads(ln) for ln in f if ln.strip())}
    frames = c7_measure.read_frames(REAL['frames'][0])
    a6 = ck.doc_a6(REAL['a6'][0])
    tx = V.doc_truc_xe(REAL['f7'][0], track['session_sha256'], a6['sha256'])
    assert tx['reason'] == '' and tx['r_nhan'] == '' and tx['trang_thai'] == 'khoa'
    assert tx['a_k_deg'] == f7['a_k_deg'] and tx['a_rad'] == pytest.approx(math.radians(0.30071481969931135))
    xe, tk = V.tu_the_xe(frames, a6, REAL['xoay'][0], tx['a_rad'], track=REAL['track'][0])
    ma, _ = V.tu_the_xe(frames, a6, REAL['xoay'][0], 0.0, track=REAL['track'][0])      # the chain alone: psi' after A6
    assert tk['n_xe_frames'] == tk['n_valid_frames'] == track['n_valid'] == 12476
    a, tan, tan_tho = (math.radians(f7[k]) for k in ('a_k_deg', 'do_tan_deg', 'do_tan_tho_deg'))
    sig = f7['truot_cheo']['sigma']
    longs = [lg for lg in next(x for x in f7['luot_thu'] if x['cap'])['doan'] if lg['dai']]
    assert len(longs) == 4
    for lg in longs:
        c_ma, c_xe = leg_c(ma, wins, lg['a'], lg['b']), leg_c(xe, wins, lg['a'], lg['b'])
        ds = np.array(lg['ds'])
        e_bu = np.array([ds[0] - sig * abs(ds[0]), ds[1] + sig * abs(ds[0])])       # c8_hc_a.slip_compensate
        assert np.hypot(*(c_ma - np.array(lg['dc']))) < 1e-6, lg['i']               # the chain of the F7
        lech_ma, lech_xe = _wrap(_goc(e_bu) - _goc(c_ma)), _wrap(_goc(e_bu) - _goc(c_xe))
        assert lech_ma == pytest.approx(math.radians(lg['a_l_deg']), abs=1e-6), lg['i']
        assert lech_ma > 0 and abs(lech_ma - a) <= tan, (lg['i'], math.degrees(lech_ma))     # not taken off: about a
        assert abs(lech_xe) <= tan, (lg['i'], math.degrees(lech_xe))                         # taken off: along E
        assert abs(_wrap(_goc(ds) - _goc(c_xe))) <= tan_tho, lg['i']
        assert abs(lech_xe) < 0.25 * abs(lech_ma), lg['i']
