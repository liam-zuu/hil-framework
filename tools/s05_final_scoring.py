"""Primary H0 route of a floor final (S05 4.3, 6.3). Quantities in node files use metres and degrees."""
import hashlib
import json
import math
from decimal import Decimal
from pathlib import Path


def read_score(path, digest=''):
    p = Path(path)
    raw = p.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    if digest and digest != sha:
        raise ValueError(f'{p}: SHA differs from the recorded score')
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError(f'{p}: expected a score object')
    return data, sha


def near_gate(gate, thresholds):
    for c in ('g2', 'g3', 'g4', 'g5'):
        b = gate[c]
        if 'q_so_do' in b:
            values = [b['q_so_do'][key] for key in ('q', 'q_chung')]
        else:
            values = [b['q'], b['chung']['q']]
        threshold = Decimal(str(thresholds['g5'] if c == 'g5' else thresholds.get(c, thresholds['g2'])))
        margin = Decimal('0.16' if c == 'g5' else '0.0021')
        for q in values:
            if q is not None and math.isfinite(q) and abs(Decimal(str(q)) - threshold) <= margin:
                return True
    return False


def lost_track(score):
    """The fast H0 lost the car (G-6): a tracking error or a long gap (c7_score t1_kind), or no valid frame at all."""
    return (score.get('t1_kind') in ('loi_theo_doi', 'khoang_trong') or score.get('fail_cause') == 'mat_dau'
            or any('no valid camera frame' in v for v in score.get('outcome_reasons', [])))


def fast_facts(score, path, gate_file):
    gate = score.get('gate_v3')
    if gate and 'luoi' in gate and not all('q_so_do' in gate[c] for c in ('g2', 'g3', 'g4', 'g5')):
        # K has no so_do fields. The aggregate maxima can belong to a different node.
        from c8b_luoi import nut_giua
        k = nut_giua(score['nodes_s'], score['nodes_ok'])
        ref = next((n for n in score['nguon_nut'] if n['nut'] == k), None)
        if ref is None:
            raise ValueError(f'{path}: missing middle node {k}')
        score, _ = read_score(Path(path).parent / ref['duong_dan'], ref['sha256'])
        gate = score.get('gate_v3')
    elif gate is None and score.get('nguon_nut'):
        # A grid without a scored node (c8b_luoi F11) has no t1_kind of its own: the node files tell.
        nodes = [read_score(Path(path).parent / n['duong_dan'], n['sha256'])[0] for n in score['nguon_nut']]
        return any(map(lost_track, nodes)), False
    if gate is None:
        return lost_track(score), False
    if gate_file is None:
        raise ValueError('--gate-file required for the fast H0 threshold D')
    if gate.get('gate_file_sha256') and gate['gate_file_sha256'] != gate_file.sha256:
        raise ValueError(f'{path}: fast H0 used a different gate file')
    return lost_track(score), near_gate(gate, gate_file.data['dieu_2b']['thresholds'])


SPEC_K2 = {'xy_max_mm': 0.5, 'psi_max_deg': 0.05, 'goc_max_px': 0.1, 'hop_le_mot_ben_pct': 1.0, 'lien_tiep': 6}
SPEC_K3 = {'m': 0.0021, 'deg': 0.16}


def _short(v):
    return f'{v:.10f}' if isinstance(v, float) else str(v)


def _number(v):
    return not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)


# K3a cells of c7_nhanh so (compare_verdict): run outcome, G1-G5 states, G1 t_done, G2-G5 q / lo / hi
K3_KEYS = (('outcome',) + tuple(f'g{i}_state' for i in range(1, 6)) + ('g1_t_done_1_s', 'g1_t_done_2_s')
           + tuple(f'{g}_{k}_m' for g in ('g2', 'g3', 'g4') for k in ('q', 'lo', 'hi'))
           + tuple(f'g5_{k}_deg' for k in ('q', 'lo', 'hi')))


def comparison(path):
    """S05 4.3 (2) on a c7_nhanh so file. Reviewer decision Q1 (a), 06/12: K2 and the K3a cells without a spec number
    (outcome, G1-G5 states, G1 t_done within one real frame) as the file judged them, the K2 thresholds being the
    spec's; the G2-G4 |dq|, |dlo|, |dhi| <= 2.1 mm and G5 <= 0.16 deg cells judged again from their gia_tri on these
    fixed numbers, whatever threshold the file used (c7_nhanh: 5 % of the node's U). A cell without a value (a side
    without the number) keeps the file's verdict. so_nguong reports the file's K3 thresholds and verdict."""
    data, sha = read_score(path)
    k2, k3 = data.get('K2'), data.get('K3')
    if not all(isinstance(k, dict) and type(k.get('dat')) is bool for k in (k2, k3)):
        raise ValueError(f'{path}: need both K2 and K3a of c7_nhanh so')
    if data.get('dat') is not (k2['dat'] and k3['dat']):
        raise ValueError(f'{path}: dat disagrees with K2 and K3a')
    for key, spec in SPEC_K2.items():
        got = (k2.get(key) or {}).get('nguong')
        if not _number(got) or not math.isclose(got, spec, rel_tol=1e-9):
            raise ValueError(f'{path}: K2 {key} threshold {got!r}, S05 4.3 (2) gives {spec}')
    ok, used = k2['dat'], {'m': set(), 'deg': set()}
    for key in K3_KEYS:
        cell = k3.get(key)
        if not isinstance(cell, dict) or type(cell.get('dat')) is not bool:
            raise ValueError(f'{path}: K3 cell {key} missing')
        unit = key.rsplit('_', 1)[1] if key[:2] in ('g2', 'g3', 'g4', 'g5') and 'state' not in key else ''
        v = cell.get('gia_tri')
        if unit and v is not None:
            if not _number(v):
                raise ValueError(f'{path}: K3 {key} value {v!r}')
            if cell.get('nguong') is not None:
                used[unit].add(_short(cell['nguong']))
            ok = ok and v <= SPEC_K3[unit]
        else:
            ok = ok and cell['dat']
    note = '; '.join(f'K3 {"g2-g4" if u == "m" else "g5"} nguong file {", ".join(sorted(used[u])) or "-"} {u}'
                     for u in ('m', 'deg')) + f'; dat file {str(data["dat"]).lower()}'
    return sha, str(ok).lower(), note


def make_route(row, route, reason, primary, gate_file, fast, compare, ds):
    uid = row['run_uid']
    k_task = row['trajectory'] in ('O1-K1', 'O1-K2')
    allowed = {'nhanh': {'K_dat' if k_task else 'F'}, 'day_du': {'sat_nguong', 'mat_dau'}}
    if k_task:
        allowed['day_du'].update(('doi_chung_K', 'luat_lui'))
    if reason not in allowed.get(route, ()):
        raise ValueError(f'{uid}: duong cham / ly do {route!r}, {reason!r} for {row["trajectory"]}')
    rd = Path(row.get('results_dir') or '.')
    if not rd.is_absolute() and (Path(ds) / rd).is_dir():
        rd = Path(ds) / rd
    rd = rd.resolve()
    def run_file(name):
        p = Path(name).resolve()
        if not p.is_relative_to(rd):
            raise ValueError(f'{uid}: {p} outside results_dir {rd}')
        return str(p)

    main_sha = row.get('gate_json_sha256', '')
    if primary:
        obj, _ = read_score(run_file(primary), main_sha)
        verdict = Path(primary).resolve().parent.parent / 'ket_luan_nhanh.json'
        if Path(primary).parent.name == 'mot_nut' and verdict.is_file():
            fast_report, _ = read_score(verdict)
            if fast_report.get('sha256', {}).get('mot_nut') != main_sha or route != 'nhanh':
                raise ValueError(f'{uid}: primary file is the fast H0 node, check duong_cham')
        if obj.get('task', row['trajectory']) != row['trajectory']:
            raise ValueError(f'{uid}: primary score of a different task')
    elif reason in ('doi_chung_K', 'sat_nguong', 'mat_dau'):
        raise ValueError(f'{uid}: missing full H0 score (--gate-json)')
    if route == 'nhanh':
        fast = fast or primary
    if reason == 'sat_nguong' and not fast:
        raise ValueError(f'{uid}: --diem-nhanh required for sat_nguong')
    fast_sha = ''
    if fast:
        fast = run_file(fast)
        obj, fast_sha = read_score(fast)
        if obj.get('task', row['trajectory']) != row['trajectory']:
            raise ValueError(f'{uid}: fast score of a different task')
        if (route == 'nhanh') != (fast_sha == main_sha):
            raise ValueError(f'{uid}: primary and fast H0 score do not match the selected route')
        lost, near = fast_facts(obj, fast, gate_file)
        if route == 'nhanh' and (lost or near):
            raise ValueError(f'{uid}: day_du required ({"mat_dau" if lost else "sat_nguong"})')
        if reason == 'sat_nguong' and not near:
            raise ValueError(f'{uid}: fast H0 is outside sat_nguong')
    so_sha = so_dat = so_nguong = ''
    if compare:
        if reason != 'doi_chung_K':
            raise ValueError(f'{uid}: only comparable K block 1 runs take --file-so')
        # The comparison may be in the common plan directory (S05 6.3).
        compare = str(Path(compare).resolve())
        so_sha, so_dat, so_nguong = comparison(compare)
    return dict(run_uid=uid, duong_cham=route, ly_do=reason, gate_json_sha256=main_sha, diem_nhanh=fast,
                nhanh_sha256=fast_sha, file_so=compare, so_sha256=so_sha, so_dat=so_dat, so_nguong=so_nguong,
                gate_file=str(Path(gate_file.path).resolve()) if gate_file and gate_file.path else '')

