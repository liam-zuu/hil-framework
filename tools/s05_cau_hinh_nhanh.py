"""s05_cau_hinh_nhanh.py: cau_hinh.json of `c7_nhanh.py cham` for one floor tuning or final run (S05 v3.53 4.3
"Cham nhanh"; campaign A guide 03_CODE/docs/2026-12-03_Huong_dan_chien_dich_A_v2.md item T1).

python tools/s05_cau_hinh_nhanh.py --gate-file GATE --hang-so HS --luot-dir RUN/luot/<id> --task O1-F05
    --clip RUN/video/<clip>.MOV --session <H dau>/calib33_v2/session.json --mau-clip RUN/video/<H dau>.MOV
    [--final] [--luot-id <id>] [--out RUN/luot/<id>/cau_hinh.json]

The config of the fast path validated on C8 (C7_VIDEO/2026-11-26_kiem_dinh_cham_nhanh, e.g. run07 C8-L-F08-2_lai1
cham_lai_52b0ea5) with the per-session parts of a campaign session:
  - locked C8 inputs taken from the gate file, never typed: khoa_gop = gate.khoa_c8b (sha256 of the gate); A6, xoay,
    truc_xe = the single 'a6', 'xoay', 'truc_xe' sources of khoa_gop.khoa_truoc.nguon (sha256 of the lock). The C8
    constants file is passed (--hang-so): the gate does not name it, so only its sha256 is recorded.
  - F8 empty, as every session after session 2 (Chot_F8_rong_buoi2 items 1, 1b, 4; C8B run03-run07
    nhac_tam/f8_rong/chay_f8_rong.sh): the placeholder anchor boxes NEO_RONG with no --kiem-r give hieu_chuan
    chua_ket_luan ['thieu_neo'] without reading the video, which c7_nhanh cham lets through; tam_id of the C8 plate;
    template = frame 500 of the opening clip H of the camera segment (design 2.2 v1.2: the run clip was refused).
  - the run: <id>.csv, <id>_sender.txt (and <id>.csv.events.txt) under its results_dir as luot.sh a_chep copies them.
  - so_do (01/12): the conditions of the level decided by q on the floor (gate_c8 run_so_do 'HW') and the gate SHA-256,
    passed by c7_nhanh to the scored node (--so-do, --so-do-sha): the node record then carries the level and the gate
    file SHA that rq3_log end checks (S05 6.3, O1 v11.33 OG2-7). Without it end refused the node (run06 trial, 01/12).
Checks against using a wrong file (L183): run id of a campaign with the task in it, task a gate level, session made
from the template clip (session.video_sha256), run clip not the template clip, every file present; the written
config is read back by c7_nhanh.load_config. Exit 0 written, 2 refused (nothing written).
"""
import argparse
import hashlib
import json
import os
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gate_c8  # noqa: E402

NEO_RONG = 'A:100,100,20,20;B:200,100,20,20;oc1:150,200,20,20'
TAM_ID = 'tam_c8_1'
MAU_N = 500
CAMPAIGNS = ('A-PID', 'A-LADRC', 'B-PID', 'B-LADRC')
# <campaign>_G<nn>_<task>_<n>[_lai<k>] (guide 4b; reruns after a lost run, S05 4.2)
RUN_ID = re.compile(r'^(?P<cd>[AB]-(?:PID|LADRC))_G\d{2}_(?P<task>O1-F\d{2})_\d+(?:_lai\d+)?$')
FINAL_ID = re.compile(r'^(?P<cd>(?:[AB]|RQ2-INIT)-(?:PID|LADRC))_[A-Za-z0-9][\w.-]*_'
                      r'(?P<task>O1-(?:F02|F05|F08|K1|K2))_\d+(?:_lai\d+)?$')
LOCKED_ROLES = ('a6', 'xoay', 'truc_xe')
# H4 (CODE_KIEMCUOI 08/12; CODE "lam dung nhu chuoi day du", Liam "Sua di"): the car axis of a K2 run is the locked
# 'truc_xe K2' source, as the full chain (05_DATA/results/C8/_quy_trinh/chay_c8.py _sc: K1 none, K2 truc_xe_K2, F goc);
# written to the config as truc_xe_K2, for an O1-K2 run only
K2_ROLE = 'truc_xe K2'


class Refused(Exception):
    pass


def sha256(path) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def read_json(path, what):
    try:
        with open(path, encoding='utf-8') as f:
            d = json.load(f)
    except (OSError, ValueError) as exc:
        raise Refused(f'{what} {path}: {exc}')
    if not isinstance(d, dict):
        raise Refused(f'{what} {path}: not a JSON object')
    return d


def need_file(path, what) -> str:
    p = Path(path)
    if not p.is_file() or p.stat().st_size == 0:
        raise Refused(f'{what}: no file (or empty) {p}')
    return str(p.resolve())


def locked_inputs(gate_path, task=None):
    """(levels, gate sha256, {khoa_gop, a6, xoay, truc_xe[, truc_xe_K2 for O1-K2]: absolute path}) from the locked C8
    gate."""
    try:
        gf = gate_c8.read_gate_c8(str(gate_path))
    except gate_c8.GateFileError as exc:
        raise Refused(f'--gate-file: {exc}')
    if gf.fake or gf.fake_sign:
        raise Refused('--gate-file: a FAKE gate (tests, demo), not the locked C8 gate')
    d = gf.data
    # the gate references are relative to its C8 folder: results/<c8_dir>, the gate being results/C8_gate/<x>/gate_c8.json
    goc = Path(gate_path).resolve().parent.parent.parent / d['c8_dir']
    ref = d['khoa_c8b']
    khoa = (goc / ref['duong_dan']).resolve()
    if not khoa.is_file() or sha256(khoa) != ref['sha256']:
        raise Refused(f'khoa_c8b of the gate: {khoa} missing or sha256 differs from the gate')
    nguon = read_json(khoa, 'khoa_gop').get('khoa_truoc', {}).get('nguon')
    if not isinstance(nguon, list):
        raise Refused(f'{khoa}: no khoa_truoc.nguon')
    roles = LOCKED_ROLES + ((K2_ROLE,) if task == 'O1-K2' else ())
    return list(gf.levels), gf.sha256, dict(khoa_gop=str(khoa), **check_sources(nguon, str(khoa), roles))


def check_sources(nguon, what, roles=LOCKED_ROLES) -> dict:
    """{a6, xoay, truc_xe[, truc_xe_K2]: absolute path}: the single source of each role in the lock, rehashed against
    the lock (a role with a space is written with '_': 'truc_xe K2' -> truc_xe_K2)."""
    out = {}
    for role in roles:
        hits = [e for e in nguon if isinstance(e, dict) and e.get('vai') == role]
        if len(hits) != 1 or not isinstance(hits[0].get('duong_dan'), str):
            raise Refused(f'{what}: expected one source {role!r} with duong_dan, found {len(hits)}')
        p = Path(hits[0]['duong_dan'])
        if not p.is_file() or sha256(p) != hits[0].get('sha256'):
            raise Refused(f'{role} of the lock: {p} missing or sha256 differs from khoa_gop')
        out[role.replace(' ', '_')] = str(p.resolve())
    return out


def build(a) -> dict:
    luot_dir = Path(a.luot_dir)
    rid = a.luot_id or luot_dir.resolve().name
    m = (FINAL_ID if a.final else RUN_ID).fullmatch(rid)
    if not m and a.final:
        raise Refused(f'{rid!r}: expected <owner>_<gain id>_<final task>_<n>[_lai<k>]')
    if not m:
        raise Refused(f'run id {rid!r}: expected <A-PID|A-LADRC|B-PID|B-LADRC>_G<nn>_<task>_<n>[_lai<k>]')
    if m['task'] != a.task:
        raise Refused(f'run id {rid!r} names task {m["task"]}, --task is {a.task}')
    levels, gate_sha, locked = locked_inputs(a.gate_file, a.task)
    if not a.final and a.task not in levels:
        raise Refused(f'--task {a.task}: not a level of the C8 gate {levels}')
    esp32 = need_file(luot_dir / f'{rid}.csv', 'ESP32 log')
    need_file(luot_dir / f'{rid}.csv.events.txt', 'ESP32 events')
    sender = need_file(luot_dir / f'{rid}_sender.txt', 'sender output')
    clip = need_file(a.clip, '--clip')
    mau = need_file(a.mau_clip, '--mau-clip')
    session = need_file(a.session, '--session')
    hang_so = need_file(a.hang_so, '--hang-so')
    s = read_json(session, '--session')
    sha_mau, sha_clip = sha256(mau), sha256(clip)
    if s.get('kind') != 'c7_session' or s.get('video_sha256') != sha_mau:
        raise Refused('--session is not the calibration of --mau-clip (kind c7_session, video_sha256 of the clip H)')
    if sha_clip == sha_mau:
        raise Refused('--clip is the clip H of the template, not the run clip')
    gf = gate_c8.read_gate_c8(str(a.gate_file))
    if gf.sha256 != gate_sha:
        raise Refused('--gate-file changed while the config was built')
    so_do = dict(dieu=list(gf.run_so_do(a.task, 'HW', 'final' if a.final else 'screen', m['cd'])), sha256=gate_sha)   # floor: stage moot
    cfg = dict(task=a.task, luot_id=rid, esp32=esp32, sender=sender, clip=clip, session=session,
               f8=dict(neo=NEO_RONG, mau_n=MAU_N, tam_id=TAM_ID, mau_clip=mau),
               hang_so=hang_so, a6=locked['a6'], xoay=locked['xoay'], truc_xe=locked['truc_xe'],
               **({'truc_xe_K2': locked['truc_xe_K2']} if 'truc_xe_K2' in locked else {}),
               khoa_gop=locked['khoa_gop'], so_do=so_do,
               nguon=dict(cong=dict(duong_dan=str(Path(a.gate_file).resolve()), sha256=gate_sha),
                          sha256={k: sha256(cfg_path) for k, cfg_path in
                                  dict(clip=clip, mau_clip=mau, session=session, hang_so=hang_so, esp32=esp32,
                                       sender=sender, **locked).items()},
                          f8='rong (Chot_F8_rong_buoi2 muc 1, 1b, 4)'))
    return cfg


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--gate-file', required=True, help='locked C8 gate (bien.sh $GATE)')
    p.add_argument('--hang-so', required=True, help='C8 constants file (05_DATA/results/C8/c7_hang_so_khoa_c8_v1.json)')
    p.add_argument('--luot-dir', required=True, help='results_dir of the run ($RUN/luot/<id>)')
    p.add_argument('--luot-id', default=None, help='run id (default: name of --luot-dir)')
    p.add_argument('--task', required=True)
    p.add_argument('--final', action='store_true', help='final session, all six owners and five planned tasks')
    p.add_argument('--clip', required=True, help='video of the run')
    p.add_argument('--session', required=True, help='calib33_v2/session.json of the opening clip H of the segment')
    p.add_argument('--mau-clip', required=True, help='opening clip H of the segment (F8 template, frame 500)')
    p.add_argument('--out', default=None, help='default <luot-dir>/cau_hinh.json; never overwritten')
    a = p.parse_args(argv)
    out = Path(a.out) if a.out else Path(a.luot_dir) / 'cau_hinh.json'
    try:
        if out.exists():
            raise Refused(f'{out} exists: not overwritten')
        cfg = build(a)
        tmp = out.with_name(out.name + '.tmp')
        with open(tmp, 'x', encoding='utf-8') as f:
            json.dump(cfg, f, ensure_ascii=False, indent=1)
            f.write('\n')
        try:
            import c7_nhanh                       # the reader of cham; heavy imports (cv2) only here
            c7_nhanh.load_config(str(tmp))
        except (ValueError, OSError) as exc:
            os.remove(tmp)
            raise Refused(f'c7_nhanh.load_config refuses the config: {exc}')
        os.replace(tmp, out)
    except Refused as exc:
        print(f'TU CHOI: {exc}', file=sys.stderr)
        return 2
    print(f'{out} sha256={sha256(out)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
