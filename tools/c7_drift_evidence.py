"""Clip H comparison fields shared by drift.json and the calib_drift block of gop."""
import math


V1 = 'c7_calib_drift_v1'
V2 = 'c7_calib_drift_v2'
BASE_FIELDS = ('D_H_mm', 'eps_H_mm', 'thieu_H1', 'vuot')
SESSIONS = ('s0_session_sha256', 's1_session_sha256')
V2_FIELDS = ('D_H_vi_tri_mm', 'D_H_huong_deg', 'eps_H_huong_deg', 'trang_thai_vi_tri',
             'trang_thai_huong', 'vuot_do_thieu')


def _number(value, name, positive=False):
    try:
        finite = type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        finite = False
    if not finite or value < 0 or (positive and value == 0):
        raise ValueError(f'{name}: expected a finite number {">" if positive else ">="} 0')
    return value


def pose_triple(values, name):
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError(f'{name}: 3 numbers expected ({values!r})')
    try:
        values = [float(v) for v in values]
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{name}: expected three finite numbers') from exc
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f'{name}: expected three finite numbers')
    return values


def check_file(d, allowed_tasks):
    """Additional fields of the original so output (not included in the combined score)."""
    if not isinstance(d, dict) or d.get('kind') != 'c7_calib_drift':
        raise ValueError('not a c7_calib_drift file')
    for k in (*SESSIONS, 'tasks', 'k_start', 'tag_offset'):
        if k not in d:
            raise ValueError(f'drift: missing {k}')
    tasks = d['tasks']
    if not isinstance(tasks, list) or not tasks or any(t not in allowed_tasks for t in tasks):
        raise ValueError(f'drift: invalid tasks {tasks!r}')
    if d['k_start'] is not None or any(t.startswith('O1-K') for t in tasks):
        pose_triple(d['k_start'], 'drift k_start')
    pose_triple(d['tag_offset'], 'drift tag_offset')
    if 'version' not in d and any(k in d for k in V2_FIELDS):
        raise ValueError('drift: position and heading require the v2 version')
    return check(d)


def check_score_scope(score, drift, name):
    task = score.get('task')
    if task not in drift['tasks']:
        raise ValueError(f'{name} score is task {task!r}, drift.json covers {drift["tasks"]}')
    if task in ('O1-K1', 'O1-K2'):
        ks = pose_triple(score.get('k_start'), f'{name} score k_start')
        if isinstance(score.get('khung_tuong_doi_v1'), dict):
            # H4 (CODE_KIEMCUOI 08/12; CODE: "lam dung nhu chuoi day du", Liam "Sua di"): a relative-frame score
            # (c7_score --tuong-doi, fast node or grid node) lays the K lane at the run's own start, k_start (0, 0, 0)
            # by construction (c7_score.score refuses --k-start with it). The full chain does not compare it with the
            # nominal pose of the clip H comparison (gate_c8._drift_file: task in drift.tasks, sessions, segment);
            # neither does this check. The relative lane itself is still required at the origin.
            if any(abs(v) > 1e-9 for v in ks):
                raise ValueError(f'{name} score k_start {ks}: a relative-frame K score has its lane at (0, 0, 0)')
            return
        dk = pose_triple(drift['k_start'], 'drift.json k_start')
        if max(abs(a - b) for a, b in zip(ks, dk)) > 1e-9:
            raise ValueError(f'{name} score k_start {ks} is not the k_start of drift.json {dk}')


def check(d):
    """Validate the recorded decision and return its schema version. Older gop blocks lack a version."""
    has_heading = any(k in d for k in V2_FIELDS)
    version = d.get('version', V2 if has_heading else V1)
    if version not in (V1, V2) or (version == V1 and has_heading):
        raise ValueError(f'inconsistent drift version {version!r}')
    fields = BASE_FIELDS + (V2_FIELDS if version == V2 else ())
    for k in fields:
        if k not in d:
            raise ValueError(f'drift: missing {k}')
    if type(d['thieu_H1']) is not bool or type(d['vuot']) is not bool:
        raise ValueError('thieu_H1 and vuot must be true/false')
    no_clip = d['thieu_H1']
    if 'version' in d or has_heading or any(k in d for k in SESSIONS):
        for key in SESSIONS:
            if key == 's1_session_sha256' and no_clip:
                if key not in d or d[key] is not None:
                    raise ValueError(f'thieu_H1 requires {key} null')
            elif not isinstance(d.get(key), str) or not d[key]:
                raise ValueError(f'drift: missing {key}')

    limit = _number(d['eps_H_mm'], 'eps_H_mm', positive=True)
    position = d['D_H_mm']
    if version == V2:
        heading = d['D_H_huong_deg']
        missing = position is None or heading is None
        if d['vuot_do_thieu'] is not missing:
            raise ValueError('vuot_do_thieu must indicate a missing quantity')
        for state, value in (('trang_thai_vi_tri', position), ('trang_thai_huong', heading)):
            if d[state] != ('thieu' if value is None else 'so'):
                raise ValueError(f'{state} disagrees with the measured value')
        if isinstance(d['D_H_vi_tri_mm'], bool) or d['D_H_vi_tri_mm'] != position:
            raise ValueError('D_H_vi_tri_mm differs from D_H_mm')
        if no_clip and heading is not None:
            raise ValueError('thieu_H1 requires D_H_huong_deg null')
        if heading is not None:
            _number(heading, 'D_H_huong_deg')
        heading_limit = d['eps_H_huong_deg']  # null until the heading threshold is locked
        if heading_limit is not None:
            _number(heading_limit, 'eps_H_huong_deg', positive=True)
        over = missing or (heading_limit is not None and heading > heading_limit)
    else:
        if position is None and not no_clip:
            raise ValueError('v1: D_H_mm required when H1 is present')
        over = no_clip
    if no_clip and position is not None:
        raise ValueError('thieu_H1 requires D_H_mm null')
    if position is not None:
        over = (_number(position, 'D_H_mm') > limit) or over
    if d['vuot'] != over:
        raise ValueError(f'vuot {d["vuot"]} differs from {over} by the measured drift and thresholds')
    return version


def outcome(o0, o1, vuot, thieu):
    """J v6 §5: combine the two judgments only when the comparison calls for H1."""
    if thieu or not vuot:
        if o1 is not None:
            raise ValueError('unexpected outcome_h1 without a second scoring')
        if thieu:
            return ('hong_he_do' if o0 == 'hong_he_do' else 'chua_ket_luan'), ['thieu_H1']
        return o0, []
    if o1 not in ('dat', 'khong_dat', 'chua_ket_luan', 'hong_he_do'):
        raise ValueError(f'vuot requires an H1 outcome, got {o1!r}')
    if 'hong_he_do' in (o0, o1):
        return 'hong_he_do', ['calib_drift']
    if o0 == o1:
        return o0, ['calib_drift']
    return 'chua_ket_luan', ['calib_drift', 'calib_drift_split']
