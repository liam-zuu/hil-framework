"""
s04_ga.py: spec S04 (CLAUDE_THESIS 06_SPECS/2026-11-05_Spec_S04_GA_chon_gain.md), NSGA-II
(pymoo) on fwsim choosing the 7 gains of one controller, objective B of L54 on the figure 8 of
O1 v7 (o1_feasibility.evaluate_v7 on the true plant pose, the same runs as S03: s03_doe.run_one).

Section numbers refer to S04.
  2   variables: the 7 S03 factors of the controller (s03_doe.FACTORS); fixed parameters as
      S03 2.1 (s03_doe.sim_kwargs: kd = 0, limits, b0, out_limit from the firmware). Domain =
      the S03 levels [L, H] (S04 v6.7 section 9 item 6: sealed/levels_sangloc.csv of the S03
      v8.5 screening, never the public levels.csv), not widened; a factor coded log in S03 is
      searched on log(gain). A chosen gain within 5 % of the coded width from a bound is flagged.
      S04 v6.8: every candidate is checked against the range table of the campaign binary
      (tools/gain_table.py, float32) before it runs; an ADRC candidate outside the triangle
      omega_c + 2 omega_o < 200 is not run (penalty, status ngoai_bang).
  3   one candidate = every gate speed (v) x mu level of the evaluation: middle mu only when
      the mu rule holds on every middle-feasible S1, S2 and S2b set and gate speed,
      else the three mu levels, worst of. f1 = max e_perp_max (m); f2 = max over mu of the
      mean over v of tv_duty (1/s). g1 = number of runs not completed, inconclusive or with a
      track error or penalised tv_duty; g2 = (f1 - D) / D; pymoo G <= 0. A run_error is run once more in a new
      process for diagnosis (attempt 2, column 'cause' left for CODE); the candidate then
      gets g1 = number of runs, f1 = f2 = 1e6, status run_error; the GA goes on.
      S04 v6.2-v6.3 (gate G1-G5, CS-23, SC-8, RS2-8; SC3-3; Liam 14/11 CODE_R134 local_eb9f3b5c
      "duyet goi sua code fix/r134-answers"): three more constraints g3 = (max e_trk_max - D) / D,
      g4 = (max e_bao_max - D) / D, g5 = (max e_theta_cmd_max_deg - 7.5) / 7.5, max over every run of
      the evaluation; e_bao_max from fwsim/o1_gate_eval.evaluate_fig8 (it calls evaluate_v7
      unchanged, so every older field keeps its value). A run_error run, or a run whose e_perp_max,
      e_trk_max, e_bao_max, e_theta_cmd_max_deg or tv_duty is missing or not finite, takes 1e6 for that
      quantity, flagged per run in evals.csv (pen_<quantity> = 1). A flagged tv_duty sets f2 to 1e6.
      A flagged run counts once as a run error and retains its gate status (S04 v6.10 section 3).
  4.2 GA seeds 1-5, plant seed 1 (s03_doe.SEED). Hypervolume per generation on the feasible
      non-dominated set of that generation's population, reference (D; 800 1/s) (v6.8),
      points on or beyond the reference counted, HV 0 when none.
  4.3 (v6.10) Each controller's trial times one level-0 seed. One main invocation runs
      PID then LADRC at each level against the shared T_GA. Levels 0 and 1 are mandatory
      after preflight. Later levels double the nominal candidates for controllers still
      unconverged. The hill climbs use the time left on the same deadline.
  5   selection, on a feasible non-dominated set: f1* = min f1; keep f1 <= f1* + 0.01 m;
      smallest f2, then smaller f1, then the gain vector in lexicographic order (then the
      smaller seed). per_seed rows on each seed's final feasible non-dominated set;
      hill start on the union of those sets over the feasible seeds, filtered again. A seed
      with no feasible point in its final population is 'infeasible': not in the median, IQR
      or union; more than half infeasible: no send_to_HIL, report to Liam.
  5b  The hill winner is the send_to_HIL row. After a failed HIL/vehicle attempt, run
      --phase retry_hil --controller PID|ADRC --failed-attempt N on the same folder, then post.
      The combined CSVs include later attempts. The main per-controller files retain attempt one.
  6   --phase post: in a NEW process with the gains read back from selected.csv, every
      evaluation run compared bit for bit with the GA run (log SHA-256); b0 x 0.7..1.3 (LADRC)
      and motor R x 0.8..1.2 (both, R only, plant parameters dumped before and after) with
      the 7 chosen gains, same speeds and mu as the GA, criterion of B0_SENS/2026-11-05_run01
      plus the tv_duty change in %; the three mu levels when the GA used the middle one only;
      the report-only measures. S04 v6.8: the selected gains against the range table /
      triangle before HIL, plus the spectral radius of the linear sub-model of one
      translation axis (tools/mo_hinh_con.py; report only, not a GA constraint); G1-G5 read
      from the gate state columns; --phase sens_after: loop-delay variant (io_delay_ms) and
      the four plant variants of S04 v6.1 section 6, report only.
  7   K1, K2 are never run; nothing here runs on the car.
  8   outputs in --out (columns controller, ga_seed): history.csv, evals.csv (key controller,
      ga_seed, gen, cand_id, v, mu, attempt), hv.csv, pareto.csv (the non-dominated points of
      the feasible and, separately, of the infeasible points; column feasible), final_population.csv, selected.csv, meta.yaml (whole folder, written before the GA and after
      every phase), meta_<controller>.yaml, phases.json, lock.yaml (one mode and one source
      fingerprint for the folder), trial/ (the trial phase), post_checks/.

L56: the mu rule reads sealed/runs.csv of the S03 run, so --phase trial / main need
--s03-unsealed (campaign A finished, the S03 results may be looked at). S04 v6.7 section 9
item 6: the domain and the S03 design come from the sealed files of the S03 v8.5 screening
(sealed/levels_sangloc.csv, sealed/design.csv); they are read in every mode, so --tool-check
(tool test, never main numbers) takes an S03 --trial run (one mu, the mu rule is not applied),
any budget and seeds, no preconditions.

  python fwsim/s04_ga.py --phase trial --controller PID --s03 <S03 run> --s03-unsealed \\
      --preconditions <json> --t-ga-hours <hours> --t-s3-hours <hours> --out <dir>
  python fwsim/s04_ga.py --phase trial --controller ADRC --s03 <S03 run> --s03-unsealed \\
      --preconditions <json> --out <same dir>
  python fwsim/s04_ga.py --phase main --s03 <S03 run> --s03-unsealed --out <same dir>
  python fwsim/s04_ga.py --phase post --out <same dir>
  python fwsim/s04_ga.py --phase sens_after --out <same dir> [--io-delay-ms <measured ms>]
  python fwsim/s04_ga.py --tool-check --phase trial --controller PID --s03 <S03 trial run> \\
      --pop 6 --gen-base 4 --gen-max 6 --t-ga-hours <hours> --out <dir>
Interpretations of this script, not written in S04 v5, are in meta.yaml 'interpretations'.
"""
from __future__ import annotations

import argparse
import bisect
from collections import Counter
from contextlib import nullcontext
import csv
import hashlib
import io
import itertools
import json
import math
import os
import pickle
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fwsim                 # noqa: E402
import o1_feasibility as o1  # noqa: E402
import s03_doe as s3         # noqa: E402
import s03_jobs              # noqa: E402
import o1_gate as og         # noqa: E402  (THETA_MAX_DEG of G5)
import o1_gate_eval as oge   # noqa: E402  (G4 e_bao_max; evaluate_v7 inside, unchanged)
from plant_blob import git_blob, same_plant   # noqa: E402  (rpi5/ is on sys.path through fwsim)

_TOOLS = os.path.join(HERE, '..', 'tools')
if _TOOLS not in sys.path:
    sys.path.insert(0, _TOOLS)
import gain_table            # noqa: E402  (tools/: range table of the campaign binary, LADRC triangle)
import mo_hinh_con           # noqa: E402  (tools/: S04 v6.8 section 6 sub-model spectral radius, report only)

D = o1.D                      # m, O1 v7 (temporary)
F1_TOL = 0.01                 # m, section 3 / 5 (convention, same as S03 5.2)
MU_Y2_TOL = 0.01              # m, mu rule (section 3)
MU_Y3_TOL = 0.4               # 1/s, mu rule (section 3, v6.8): the absolute Y3 threshold of S03 5.2
HV_REF_F2 = 800.0             # 1/s, section 4.2 (v6.8): upper bound of f2 on a log with one sample per 10 ms tick
HV_EXT_REL = 0.01             # section 4.3
from s03_v88 import GENERATIONS as GEN_BASE, POPULATION as POP
GEN_MAX = 40  # compatibility with the tool-check CLI
SEEDS = (1, 2, 3, 4, 5)
PENALTY = 1e6                 # section 3: replacement for a missing quantity or a run error
SEED_ERR_LIMIT = 0.10         # section 3
EDGE_FRAC = 0.05              # section 2
SPEC = 'S04 v6.10 (06_SPECS/2026-11-05_Spec_S04_GA_chon_gain.md)'   # S83-2: one version line for every meta.yaml
B0_FACTORS = (0.7, 0.85, 1.0, 1.15, 1.3)
R_FACTORS = (0.8, 0.9, 1.0, 1.1, 1.2)
REL_LIMIT = 0.5               # B0_SENS criterion: e_perp_max change > 50 %
PRECONDITIONS = ('s03_run_and_locked', 'final_test_set_locked', 'ctrl_imu_checked_on_board', 'x3_compared')
SCREEN_SETS = ('S1', 'S2', 'S2b')
MU_FILES = tuple(f'sealed/sangloc/{kind}_{sample}.csv' for sample in SCREEN_SETS
                 for kind in ('score', 'evals'))


PYMOO_CHECKED = '0.6.2'
PYMOO_CV = ("core/individual.py:29 cv_ieq default func=np.sum, eps 0, no scale, no pow; "
            "core/individual.py:600-633 constr_to_cv: c = max(0, g_i - eps), CV = func(c) = sum (line 633) over "
            "the inequality constraints; core/survival.py:59-80 Survival.do: feasible (CV = 0) individuals ranked "
            "by RankAndCrowding first, the rest filled by increasing CV; algorithms/moo/nsga2.py:23-77 binary "
            "tournament: if either is infeasible the smaller CV wins (random on a tie, 39-48), else dominance "
            "then crowding (50-75)")
THETA_MAX_DEG = og.THETA_MAX_DEG    # deg, G5 (O1 v11.8 3.5; S04 v6.2 g5)
# Liam 07/12 (CODE local_91e14c3f, phuong an C of the Fable review, "lề riêng, giữ leo đồi theo bạn"): HIL B 07/12
# gave G5 7.64-8.73 at O1-F08 for candidates with fwsim G5 7.11-7.19. The GA (lan_thu 1) is not rerun; the next
# candidate after a HIL failure (retry_hil, section 5b) must have G5 <= THETA_MAX_DEG - RETRY_G5_MARGIN_DEG[ctrl]
# (g1..g4 <= 0 as before); the gate, post, HIL and floor keep THETA_MAX_DEG. Margin per controller = the largest
# G5 rise (timing replay - nominal fwsim) of the candidates sent to HIL B 07/12 over the 12 HIL timing traces,
# plus the largest G5 residual HIL - replay at O1-F08 (tools/hil_timing_margin.py ->
# fwsim/data/hil_timing_2026-12-07_margin.json; the replay is fwsim.simulate(timing=...), not used in S04 runs).
# Values: the larger of (i) the project replay above: PID 1.880 + 0.919 -> 2.80, ADRC 0.490 + 0.919 -> 1.45 and
# (ii) the Fable review (03_CODE/docs/2026-12-07_Phan_tich_lech_G5_fwsim_HIL/fable_pa2/bao_cao.md, thA.py, thB.py:
# its replay also shifts the scorer clock by the offsets measured on 3/12 runs, -5.5 / -9 / -21 ms, which the
# project replay does not model): PID 2.52 + 1.27 = 3.8, ADRC 0.71 + 1.27 = 2.0. Liam 07/12: "phuong an C fable".
RETRY_G5_MARGIN_DEG = {'PID': 3.8, 'ADRC': 2.0}
GATE_QUANTITIES = ('e_perp_max', 'e_trk_max', 'e_bao_max', 'e_theta_cmd_max_deg')
PEN_KEYS = GATE_QUANTITIES + ('tv_duty',)
PEN_COLS = ['pen_' + k for k in PEN_KEYS]
N_CONSTR = 5                  # g1 .. g5 (S04 v6.2)
KEP_FRAC_COLS = ['kep_frac_vx', 'kep_frac_vy', 'kep_frac_wz']   # S03 v8.6 section 11 item 6: PID clamp, report only
MU_RULE_GATE = ('g3', 'g4', 'g5')
NO_FRAME_STATES = {c + '_state': og.cond_state(None, None, 0, og.THRESHOLDS[c]) for c in MU_RULE_GATE}
EVAL_COLS = ['controller', 'budget_level', 'ga_seed', 'gen', 'cand_id', 'v', 'mu', 'attempt', 'status', 'completed', 'e_perp_max',
             'tv_duty', 'sat_frac', 't_end', 'e_theta_lane_max_deg', 'e_theta_cmd_max_deg', 'ds_absmax', 'e_trk_max',
             'e_bao_max'] + ['pen_' + k for k in GATE_QUANTITIES] + KEP_FRAC_COLS + [
                 'kep_note', 'log_sha256', 'cause', 'error'] + [c + '_state' for c in MU_RULE_GATE] + ['pen_tv_duty',
                                                                                    'log_sha256_full']
GATE_STATE_COLS = [f'{c}_state' for c in og.CONDS]   # g1_state .. g5_state of the gate scorer (o1_gate.gate)
GA_IO_DELAY_MS = 0            # S04 v6.8 section 6 / S03 v8.6 section 8 condition 12: the GA condition
GA_SLIP_OMEGA_S = 0.33        # S04 v6.14 / S03 v8.12 (L196, Liam 03/12): omega_s 0.33 (was 0.1), slip_nsub fixed 7
GA_SLIP_NSUB = 7
SENS_AFTER_DIR = 'sens_after'  # S04 v6.8 section 6: sensitivity check after selection, its own folder
DELAY_DEFAULT_MS = (1, 2)     # S04 v6.8 section 6: no measured bench loop delay yet
DELAY_INT_TOL = 1e-9          # ms: a measured delay this close to a whole number of 1 ms steps is that number
SENS_AFTER_COLS = ['tool_check', 'controller', 'variant', 'io_delay_ms', 'baseline', 'v', 'mu', 'status',
                   'completed', 'e_perp_max', 'e_trk_max', 'e_bao_max', 'e_theta_cmd_max_deg'] + GATE_STATE_COLS + \
    ['tv_duty']
# S04 v6.1 section 6 (RB-1): the plant variants of --phase sens_after (report only; K = motor_K and
# motor_u0 are never changed). S01 basis: matlab/identification/s01_identify.m lines 23-24, 97
# (J = K tau V / (R s), b = J / tau_coast), s01_derive_plant_params.py lines 13-16, 28
# (Tc = (Tc/J) J; u0 = u_int - Tc R / (K V) so u0 does not change; Ts = K/R V (u_start - u0)),
# rpi5/params.py lines 94-95.
PLANT_COUPLED = ('J_wheels', 'motor_b', 'motor_Tc', 'motor_Ts')   # arrays scaled 1/k with motor_R x k
PLANT_DERIVED = ('M_eff', 'M_eff_inv', 'traction_lam_max', 'adrc')   # recomputed by update_physical
PLANT_VARIANTS = ('R0.8_JbTcTs', 'R1.25_JbTcTs', 'R0.82_only', 'Vbatt11.1')
PLANT_VARIANTS_DEFS = {'R0.8_JbTcTs': 'motor_R x 0.8 and J_wheels, motor_b, motor_Tc, motor_Ts / 0.8',
                       'R1.25_JbTcTs': 'motor_R x 1.25 and J_wheels, motor_b, motor_Tc, motor_Ts / 1.25',
                       'R0.82_only': 'motor_R x 0.82, nothing else',
                       'Vbatt11.1': 'V_batt = 11.1 V, nothing else'}
PLANT_BASIS = ('S01 basis: matlab/identification/s01_identify.m lines 23-24, 97 (J = K tau V / (R s), '
               'b = J / tau_coast); s01_derive_plant_params.py lines 13-16, 28 (Tc = (Tc/J) J; '
               'u0 = u_int - Tc R / (K V) so u0 does not change; Ts = K/R V (u_start - u0)); '
               'rpi5/params.py lines 94-95')
PLANT_SENS_COLS = ['tool_check', 'controller', 'variant', 'baseline', 'v', 'mu', 'status', 'completed',
                   'e_perp_max', 'e_trk_max', 'e_bao_max', 'e_theta_cmd_max_deg'] + GATE_STATE_COLS + \
    ['tv_duty', 'plant_changed']
# S04 v6.7 section 9 item 6 / section 8: the sealed files of the S03 v8.5 screening the fingerprint locks
S03_SEALED_LOCK = ('sealed/W/W.json', 'sealed/levels_sangloc.csv', 'sealed/design.csv', 'sealed/sangloc/ket_qua.json',
                   'sealed/sangloc_thu/so_dem.json')
S03_PUBLIC_LOCK = ('meta.yaml', 'levels.csv', 'sweep.csv')   # the public S03 files the fingerprint locks
S03_MANIFEST = 'sealed/manifest.json'      # raw-byte sha256 of every sealed file, written by S03 (C3-41)
S03_KET_QUA = 'sealed/sangloc/ket_qua.json'   # the screening result/state per controller (C3-41)
S03_RUNS = 'sealed/runs.csv'
S03_DONE = 'hoan_tat'                      # trang_thai of a screening that ran to its end (C3-41)
SO_GOC_META_KEY = 'sang_loc'   # S03 v8.5 section 8 condition 9: meta.yaml line of the S03 screening plan
SO_GOC_FIELD = 'file_so'       # its record of the root number file (fwsim/s03_doe.py meta.yaml, D2a 13d0a76)
S03_SCREEN_SCRIPT = 'fwsim/s03_sangloc.py'   # the S03 screening script (written in parallel), compared too


# ── small helpers ────────────────────────────────────────────────────────────────────

def meta_value(text, key):
    """Value of a 'key: <json>' line of a meta.yaml written by these scripts (comment dropped)."""
    for line in text.splitlines():
        if line.startswith(key + ':'):
            v = line[len(key) + 1:].split('  #')[0].strip()
            try:
                return json.loads(v)
            except ValueError:
                return v.strip('"')
    raise KeyError(key)


def s03_is_trial(meta_text, where):
    """C3-44: exactly the JSON bool true -> True; exactly false, or no trial line -> False (as before);
    any other value (1, 0, "true", null, ...) -> sys.exit (1 == True in Python: `in (True, 'true')` took
    trial: 1)."""
    try:
        v = meta_value(meta_text, 'trial')
    except KeyError:
        return False
    if v is True or v is False:
        return v
    sys.exit(f'{where}: meta.yaml trial is {v!r}; it must be the bool true or false (C3-44): nothing under '
             f'sealed/ is read')


def _s03_entry(s03_dir, rel, closed_dirs=()):
    """C3-44 (S04 v6.6, L56): the directory entry <s03_dir>/<rel>, checked BEFORE anything is opened:
    a link, a junction, a path that resolves elsewhere, a non-regular file or a file with more than one
    name is refused. closed_dirs names phase directories the caller may not read (C3-53).
    Returns (path, lstat) or (None, None) when there is no entry."""
    p = os.path.join(s03_dir, *rel.split('/'))
    absolute = os.path.normcase(os.path.abspath(p))
    if closed_dirs and set(closed_dirs).intersection(absolute.split(os.sep)[:-1]):
        sys.exit(f'{p}: target belongs to a sealed phase that is still closed (C3-53)')
    if not os.path.lexists(p):
        return None, None
    real = os.path.normcase(os.path.realpath(p))
    if (os.path.islink(p) or getattr(os.path, 'isjunction', lambda q: False)(p)
            or real != absolute):
        sys.exit(f'{p} is a link or resolves to {real}: refused (C3-44; S04 v6.6, L56)')
    st = os.lstat(p)
    if not stat.S_ISREG(st.st_mode) or st.st_nlink > 1:
        sys.exit(f'{p}: not a plain file with one name ({st.st_nlink} links): refused (C3-44; S04 v6.6, L56)')
    return p, st


def s03_path(s03_dir, rel):
    """The guarded path of an S03 run file (checked from its directory entries, BEFORE anything is
    opened); None when there is no directory entry (C3-44)."""
    return _s03_entry(s03_dir, rel)[0]


def s03_read(s03_dir, rel, *, closed_dirs=()):
    """The bytes of an S03 run file, or None when there is no directory entry (C3-44). The OPENED
    target is re-checked by fstat: still a regular file with exactly one name and the same identity
    the path check saw."""
    p, before = _s03_entry(s03_dir, rel, closed_dirs)
    if p is None:
        return None
    with open(p, 'rb') as f:
        st = os.fstat(f.fileno())               # the OPENED target, not the name
        if not stat.S_ISREG(st.st_mode) or st.st_nlink != 1 or not os.path.samestat(before, st):
            sys.exit(f'{p}: the file opened is not the plain single-name file that was checked '
                     f'({st.st_nlink} links): refused (C3-44, L56)')
        return f.read()


def s03_text(s03_dir, rel, *, closed_dirs=()):
    """utf-8 text of an S03 run file via s03_read, or None (C3-44)."""
    raw = s03_read(s03_dir, rel, closed_dirs=closed_dirs)
    return None if raw is None else raw.decode('utf-8')


def s03_csv(s03_dir, rel):
    """Rows (csv.DictReader) of an S03 run file via s03_read, or None (C3-44)."""
    raw = s03_read(s03_dir, rel)
    if raw is None:
        return None
    return list(csv.DictReader(io.StringIO(raw.decode('utf-8'), newline='')))


def digest_sha(digest):
    """SHA-256 of json.dumps({k: digest[k] for k in digest if k in fwsim.BIT_EXACT_KEYS}, sort_keys=True)
    (S03 v8.6 section 11 item 6: the kep channel is not in the compared bits); a key that is neither in
    BIT_EXACT_KEYS nor 'kep' -> ValueError."""
    bad = [k for k in digest if k not in fwsim.BIT_EXACT_KEYS and k != 'kep']
    if bad:
        raise ValueError(f'log digest keys {bad} are not fwsim.BIT_EXACT_KEYS (or kep)')
    return hashlib.sha256(json.dumps({k: digest[k] for k in digest if k in fwsim.BIT_EXACT_KEYS},
                                     sort_keys=True).encode()).hexdigest()


def digest_sha_full(digest):
    """X5S-14 (S04 v6.11 6, S03 v8.10 3.4): SHA-256 of the whole log digest, kep included, for a replay
    on the same DLL (the bit-exact-keys hash digest_sha stays for checks across two DLLs)."""
    return hashlib.sha256(json.dumps(digest, sort_keys=True).encode()).hexdigest()


def log_shas(log):
    """(log_sha, full-log SHA-256) of one run; ('', '') when there is no log."""
    if log is None:
        return '', ''
    digest = s3.log_digest(log)
    return digest_sha(digest), digest_sha_full(digest)


def log_sha(log):
    """'' for None else digest_sha(s3.log_digest(log)): hashed on fwsim.BIT_EXACT_KEYS only, so a log of a DLL
    with the kep channel and of an older DLL without it give the same value (for a log without 'kep' it is
    the value the old code gave); comparisons with runs of the old DLL are on those keys."""
    if log is None:
        return ''
    return digest_sha(s3.log_digest(log))


def write_rows(path, rows, cols=None):
    s3.write_csv(path, rows, cols)


def read_csv(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def nondominated(points):
    """Points (dicts with f1, f2) not dominated by another in the list (equal points are kept)."""
    out = []
    for p in points:
        if not any((q['f1'] <= p['f1'] and q['f2'] <= p['f2']) and (q['f1'] < p['f1'] or q['f2'] < p['f2'])
                   for q in points):
            out.append(p)
    return out


def gain_key(x):
    return tuple(map(gain_table._f32, x))


def select(points, incumbent=None, f32=False, band_max=None):
    """Section 5 on a list of feasible points (dicts f1, f2, x (gain list), ga_seed): the chosen one,
    after a non-dominated filter, or None. With an incumbent (5b, §13 item 4) it comes first on ties.
    CQ-1 (THESIS 29/11, X5 fix round): f1, f2, the 0.01 m band and every tie on them are binary64,
    bit-exact, no epsilon; the lexicographic order of the gains is always on the float32 vector (its
    values converted exactly to binary64), for the GA pick, the hill climb, the retry_hil start and the
    replays alike. f32 is kept for callers; it no longer changes the order."""
    nd = nondominated(points)
    if not nd:
        return None
    if band_max is not None:                   # Liam 07/12 (retry_hil): the fixed band of the hill start
        keep = [p for p in nd if p['f1'] <= band_max]
        if not keep:
            return None
    else:
        f1s = min(p['f1'] for p in nd)
        keep = [p for p in nd if p['f1'] <= f1s + F1_TOL]
    return min(keep, key=lambda p: (p['f2'], p['f1'], p is not incumbent, gain_key(p['x']), p['ga_seed']))


def hil_rows(rows, attempt=None):
    """Select one send per controller. A file predating lan_thu contains attempt one."""
    sends = [r for r in rows if r['kind'] == 'send_to_HIL']
    latest = {}
    for r in sends:
        n = int(r.get('lan_thu', 1))
        latest[r['controller']] = max(n, latest.get(r['controller'], 0))
    return [r for r in sends if int(r.get('lan_thu', 1)) == (attempt or latest[r['controller']])]


def hypervolume(points, ref):
    """HV of the feasible non-dominated points strictly inside the reference (section 4.2); also the
    number of feasible non-dominated points on or beyond it."""
    nd = nondominated(points)
    inside = sorted((p['f1'], p['f2']) for p in nd if p['f1'] < ref[0] and p['f2'] < ref[1])
    out = len(nd) - len(inside)
    hv, f2_prev = 0.0, ref[1]
    for f1, f2 in inside:                       # sweep in f1, staircase of the 2-D front
        if f2 < f2_prev:
            hv += (ref[0] - f1) * (f2_prev - f2)
            f2_prev = f2
    return hv, out


# ── domain and mu rule ───────────────────────────────────────────────────────────────

def _domain_rows(s03_dir, ctrl):
    """Levels rows of one controller from <s03>/sealed/levels_sangloc.csv (S04 v6.7 section 9 item 6: the
    sealed levels file of the S03 v8.5 screening, the columns of levels.csv plus nguon_mien and ly_do; the
    public levels.csv is never read for the DOMAIN — C3-42 reads only its sweep levels, below). sys.exit
    when the file is missing (an S03 run before v8.5 cannot be used), when nguon_mien of the controller's
    rows is not one identical value in ('sang_loc', 'du_phong'), or when the controller does not have
    exactly one row for each of its gains (C3-42: a missing factor, a factor twice, a row whose factor is
    not a gain)."""
    rel = 'sealed/levels_sangloc.csv'
    p = os.path.join(s03_dir, 'sealed', 'levels_sangloc.csv')
    rows = s03_csv(s03_dir, rel)                                    # C3-44: the guarded reader
    if rows is None:
        sys.exit(f'{p} missing: no sealed/levels_sangloc.csv (the S03 v8.5 screening levels): an S03 run '
                 f'before v8.5 cannot be used (S04 v6.7 section 9 item 6)')
    rows = [r for r in rows if r['controller'] == ctrl]
    nguon = {(r.get('nguon_mien') or '') for r in rows}
    if len(nguon) != 1 or next(iter(nguon)) not in ('sang_loc', 'du_phong'):
        sys.exit(f'{p}: nguon_mien of every {ctrl} row must be the same value, one of (sang_loc, du_phong); '
                 f'got {sorted(nguon)} (S04 v6.7 section 9 item 6)')
    have = [r['factor'] for r in rows]                              # C3-42: exactly one row per gain
    want = list(s3.FACTORS[ctrl])
    for n in want:
        if n not in have:
            sys.exit(f'{s03_dir}/sealed/levels_sangloc.csv has no level for {ctrl} {n}')
    dup = sorted({n for n in have if have.count(n) > 1})
    extra = sorted(set(have) - set(want))
    if dup or extra:
        sys.exit(f'{p}: {ctrl} needs exactly one row for each gain; twice {dup}, not a gain of {ctrl} '
                 f'{extra} (C3-42)')
    return rows


def domain_source(s03_dir, ctrl):
    """dict(nguon_mien=..., ly_do=...) of the controller domain (S04 v6.7 section 9 item 6): the identical
    nguon_mien of its sealed levels rows, and the unique non-empty ly_do values joined by ' | ' ('' when
    none). Same rows and refusals as read_domain (one shared helper)."""
    rows = _domain_rows(s03_dir, ctrl)
    ly = sorted({(r.get('ly_do') or '') for r in rows} - {''})
    return dict(nguon_mien=rows[0]['nguon_mien'], ly_do=' | '.join(ly))


# Historical v8.6/v8.7 sweep schema (AGV 1882010), solely for reading pre-v8.8 RSM runs.
V87_CEILINGS = {'PID': (41., 1500., 4.6, 230., 200., 5500., 50.),
                'ADRC': (200., 100., 200., 100., 200., 40000., 50.)}


def _du_phong_tran_exception(s03_dir, ctrl, name, row, H):
    """S03 v8.6 section 3.1 rule (2), Codex C3-7 / C3-26: inside the du_phong refusal of read_domain, H above
    the original grid end b is accepted exactly when ALL hold: H == b_n == T as binary64 (T = s3.ceiling; a
    factor without a ceiling is not accepted), the H level source is TABLE_CEILING_SOURCE, b <= T and
    b within s3.TRAN_RTOL of T, and the PUBLIC <s03>/sweep.csv holds at least one row of this controller and
    factor with float(value) == H and every such row has tran == 'true' (rows with an empty value are
    skipped; no sweep.csv = not accepted)."""
    if (row.get('H_nguon') or '') != TABLE_CEILING_SOURCE:
        return False
    try:
        T = V87_CEILINGS[ctrl][s3.FACTORS[ctrl].index(name)]
    except (KeyError, ValueError):
        return False
    try:
        b, b_n = float(row.get('b')), float(row.get('b_n'))
    except (TypeError, ValueError):
        return False
    if not (H == b_n == T and b <= T and math.isclose(b, T, rel_tol=1e-9)):
        return False
    sweep = s03_csv(s03_dir, 'sweep.csv')                           # C3-44: the guarded reader
    if sweep is None:
        return False
    hit = [r for r in sweep
           if r['controller'] == ctrl and r['factor'] == name and (r.get('value') or '') != ''
           and float(r['value']) == H]
    return bool(hit) and all((r.get('tran') or '') == 'true' for r in hit)


def _level(row, key, ctrl, name):
    """C3-42: one numeric column of a sealed levels row -> a finite float, else sys.exit."""
    v = _finite(row.get(key))
    if v is None:
        sys.exit(f'{ctrl} {name}: {key} = {row.get(key)!r} in sealed/levels_sangloc.csv is not a finite '
                 f'number (C3-42)')
    return v


def _sweep_levels(s03_dir, ctrl):
    """C3-42: {factor: (L_q, H_q)} of the PUBLIC <s03>/levels.csv for one controller — the levels the
    out-of-range check measured ('sweep levels'; this is the only thing the public file is used for).
    A missing file gives {}; a row whose L or H is not finite is left out; a factor present twice is
    left out."""
    rows = s03_csv(s03_dir, 'levels.csv')                           # C3-44: the guarded reader
    if rows is None:
        return {}
    rows = [r for r in rows if r['controller'] == ctrl]
    have = [r['factor'] for r in rows]
    out = {}
    for r in rows:
        L, H = _finite(r.get('L')), _finite(r.get('H'))
        if L is None or H is None or have.count(r['factor']) > 1:
            continue
        out[r['factor']] = (L, H)
    return out


W_END_TEXT = {      # S04 v6.11 section 2: the sentence of a flagged W end, by its source in W.json
    'phep_tim': 'ở nút kề ngoài, phép tìm cùng ngân sách không tìm thấy bộ đạt; vùng ngoài W chưa khảo sát bằng GA',
    'dung_T_W': 'phép tìm W dừng vì hết T_W ở đầu này',
    'hoa_giai': 'đầu dời tới nút chứa chứng kiến của một đầu khác',
    'noi': 'đầu nới để hộp có bề rộng, không có bằng chứng khả thi ở nút này',
}


def _w_end_note(ctrl, name, axis, side):
    """X5S-5 (S04 v6.11 section 2): the evidence of one W end that the edge report needs, from W.json:
    the source sentence, the result of the check at the adjacent outer node (hoa_giai), the F result at a
    widened node (noi) and the witness position ('tại nút' / 'trong ô nút')."""
    import s03_w
    end = axis[side]
    source, parts = end['source'], []
    if source in W_END_TEXT:
        parts.append(W_END_TEXT[source])
    if source == 'hoa_giai':
        grid = s3.w_nodes(ctrl, name, axis['default'])
        i = grid.index(end['value']) + (-1 if side == 'L' else 1)
        if not 0 <= i < len(grid):
            parts.append('nút kề ngoài: hết bảng chặn')
        else:
            done = [c['result'] for c in end['checks'] if c['node'] == grid[i]]
            parts.append('nút kề ngoài: ' + ('tìm thấy bộ đạt' if done and done[-1] else
                                             'không tìm thấy bộ đạt' if done else
                                             end.get('adjacent_status') or s03_w.NOT_RUN))
    if source == 'noi' and any(c['node'] == end['value'] and not c['result'] for c in end['checks']):
        parts.append('phép F ở nút nới không tìm thấy bộ đạt')
    position = end.get('witness_position')
    if position is None and end.get('witness') is not None:
        position = ('tại nút' if gain_table._f32(end['witness'][name]) == gain_table._f32(end['value'])
                    else 'trong ô nút')
    if position:
        parts.append(f'chứng kiến {position}')
    return '; '.join(parts)


def read_domain(s03_dir, ctrl):
    """Read only the node bounds and endpoint sources from the verified W commitment, with the evidence
    of each end the section 2 edge report needs (L_bao, H_bao; X5S-5)."""
    import s03_w
    try:
        box = s03_w.read_locked(s03_dir)[ctrl]
        nodes = s03_w.selected_nodes(ctrl, box)
        axes = box['gains']
        return [dict(name=n, L=ns[0], H=ns[-1], scale='log',
                     L_src=axes[n]['L']['source'], H_src=axes[n]['H']['source'],
                     zero=axes[n]['L']['zero'], nodes=ns,
                     integral_floor=gain_table.lower(ctrl, n) == 0 and ns[0] == gain_table.positive_lower(ctrl, n),
                     L_kiem='', H_kiem='',
                     L_bao=_w_end_note(ctrl, n, axes[n], 'L'), H_bao=_w_end_note(ctrl, n, axes[n], 'H'))
                for n, ns in nodes.items()]
    except (ValueError, KeyError, TypeError) as exc:
        sys.exit(f'S03 W.json: {exc}')


def read_rsm_domain(s03_dir, ctrl):
    """[(name, L, H, scale, L_src, H_src, L_kiem, H_kiem)] of the controller from the S03
    sealed/levels_sangloc.csv (S04 v6.7 section 9 item 6; S03 order of FACTORS)."""
    rows = _domain_rows(s03_dir, ctrl)
    by = {r['factor']: r for r in rows}
    nguon = rows[0]['nguon_mien']
    kiem = read_out_of_range(s03_dir, ctrl)
    sweep = _sweep_levels(s03_dir, ctrl) if nguon == 'sang_loc' and kiem else {}   # C3-42
    out = []
    for n in s3.FACTORS[ctrl]:
        row = by[n]
        L, H = _level(row, 'L', ctrl, n), _level(row, 'H', ctrl, n)              # C3-42
        if not L < H:
            sys.exit(f'{ctrl} {n}: L = {L} is not below H = {H} (S03 3.1 (ii))')
        want = s3.scale_of(L, H)[0]
        if row['scale'] != want:                                                # C3-42
            sys.exit(f'{ctrl} {n}: scale {row["scale"]!r} is not {want!r}, the scale of S03 3.1 for '
                     f'[{L}, {H}] (C3-42)')
        if 'T' in row:
            a, T = _level(row, 'a', ctrl, n), _level(row, 'T', ctrl, n)
            if (a, T) != (gain_table.positive_lower(ctrl, n), gain_table.upper(ctrl, n)):
                sys.exit(f'{ctrl} {n}: recorded a, T differ from the gain table')
            floor = a if nguon == 'sang_loc' else gain_table.lower(ctrl, n)
            if not floor <= L < H <= T:
                sys.exit(f'{ctrl} {n}: RSM levels outside [{floor}, {T}]')
        elif nguon == 'sang_loc':
            # Historical S03 files through v8.7.
            # C3-42 (S03 v8.6 3.1b item 2): [L, H] inside the reference box W = [a, b_n], a > 0, binary64
            a, b_n = _level(row, 'a', ctrl, n), _level(row, 'b_n', ctrl, n)
            if not (0.0 < a <= L and H <= b_n):
                sys.exit(f'{ctrl} {n}: [L, H] = [{L}, {H}] is not inside the reference box W = [a, b_n] = '
                         f'[{a}, {b_n}] with a > 0 (S03 v8.6 3.1b item 2; C3-42)')
            if n.startswith('omega_o') and H > 48.0:                    # C3-42 (S03 2.1)
                sys.exit(f'{ctrl} {n}: H = {H} is above the omega_o cap {48.0} (S03 2.1; C3-42)')
        # S04 v6.6: the GA domain is [L, H] of the ORIGINAL grid (S03 v8.4 3.1); levels of S03 v8.3 (set on
        # the extension) are refused. S04 v6.7 section 9 item 6: the refusal applies only to the 'du_phong'
        # source (for 'sang_loc' H may exceed b, up to b_n); the C3-7 / C3-26 exception accepts H = T.
        if 'T' not in row and nguon == 'du_phong' and (
                (row.get('H_nguon') or '') == 'hết lưới nối'
                or ((row.get('b') or '') != '' and H > float(row['b'])
                    and not _du_phong_tran_exception(s03_dir, ctrl, n, row, H))):
            sys.exit(f'{ctrl} {n}: H = {H} is set on the extension of the S03 grid (S03 v8.3 levels): S04 v6.6 needs '
                     f'the levels of S03 v8.4 (original grid only)')
        # S04 v6.4 (C14-2): the source of each level, from the S03 levels file ('' for an S03 run before v8.3);
        # v6.6: with the result of the out-of-range check on each side (S03 v8.4 kiem_ngoai_mien.csv, '' without
        # it). C3-42 ('same point only'): for sang_loc the check result of a side is attached only when the
        # sealed bound equals the sweep level of that side (the check was measured there).
        if nguon == 'sang_loc':
            L_q, H_q = sweep.get(n, (None, None))
            L_kiem = kiem.get((n, 'L'), '') if L_q == L else ''
            H_kiem = kiem.get((n, 'H'), '') if H_q == H else ''
        else:
            L_kiem, H_kiem = kiem.get((n, 'L'), ''), kiem.get((n, 'H'), '')
        out.append(dict(name=n, L=L, H=H, scale=row['scale'], L_src=row.get('L_nguon') or '',
                        H_src=row.get('H_nguon') or '', L_kiem=L_kiem, H_kiem=H_kiem))
    return out


KIEM_FILE = 'kiem_ngoai_mien.csv'      # S03 v8.4 section 3.1


def kiem_file(s03_dir):
    """S84-3: the path of the S03 v8.4 check file, None when the S03 run has none. Refused before it is opened or
    hashed when it is a link or junction, resolves anywhere else (a link on its path), is not a plain file or has
    a second hard link: it must never alias a sealed file (L56; every caller of read_domain and fingerprint, the
    RSM script too, goes through here)."""
    return s03_path(s03_dir, KIEM_FILE)


def read_out_of_range(s03_dir, ctrl):
    """S04 v6.6 section 2: {(factor, 'L' | 'H'): summary} of the S03 v8.4 kiem_ngoai_mien.csv for one controller,
    e.g. '4 điểm: không cờ 4, chưa kết luận 0, cờ 0' (a side without points: '0 điểm'), with '(lượt kiểm: <total>)'
    when the total of the controller is not 'đã kiểm đủ'. {} when the S03 run has no such file (before v8.4)."""
    if s03_path(s03_dir, KIEM_FILE) is None:                        # C3-44: the guarded path first
        return {}
    rows = s03_csv(s03_dir, KIEM_FILE)
    rows = [r for r in rows if r['controller'] == ctrl]
    tot = [r['ket_qua'] for r in rows if r['dong'] == 'tong']
    tail = '' if tot == ['đã kiểm đủ'] else f' (lượt kiểm: {" ".join(tot) or "không có dòng tổng"})'
    out = {}
    for n in s3.FACTORS[ctrl]:
        for side in ('L', 'H'):
            res = [r['ket_qua'] for r in rows if r['dong'] == 'diem' and r['factor'] == n and r['can'] == side]
            out[(n, side)] = (f'{len(res)} điểm' + (': ' + ', '.join(f'{k} {res.count(k)}' for k in s3.KIEM_POINT)
                                                    if res else '') + tail)
    return out


def ga_bounds(dom):
    lo = [math.log(d['L']) if d['scale'] == 'log' else d['L'] for d in dom]
    hi = [math.log(d['H']) if d['scale'] == 'log' else d['H'] for d in dom]
    return np.array(lo), np.array(hi)


def decode(dom, x):
    """GA vector -> gains {name: value} (exp on log factors; a coordinate at a bound gives exactly L
    or H, exp(log H) can be one ULP off; clipped to [L, H] against rounding)."""
    lo, hi = ga_bounds(dom)
    g = {}
    for d, xi, a_, b_ in zip(dom, x, lo, hi):
        xi = float(xi)
        if xi <= a_:
            v = d['L']
        elif xi >= b_:
            v = d['H']
        else:
            v = math.exp(xi) if d['scale'] == 'log' else xi
        g[d['name']] = min(max(v, d['L']), d['H'])
    return g


def edge_flags(dom, x):
    """Factors within EDGE_FRAC of the coded width from a bound (section 2: reported as a limit)."""
    lo, hi = ga_bounds(dom)
    return [d['name'] for d, xi, a, b in zip(dom, x, lo, hi) if min(xi - a, b - xi) <= EDGE_FRAC * (b - a)]


GRID_END_SOURCES = ('hết lưới', 'hết lưới dưới')   # S03 v8.4 level sources: the original grid ended there (v6.6)
TABLE_CEILING_SOURCE = 'trần bảng chặn'   # S03 v8.6 3.1 level source: H = T, the range-table ceiling of the gain
EDGE_LIMIT_TABLE = 'vùng ngoài bảng chặn không thuộc thí nghiệm (DUT từ chối gain đó)'   # S04 v6.8 section 2


def edge_sides(dom, x):
    """[(name, 'L' | 'H')] of the factors flagged by edge_flags (same formula), with the side of the bound
    they are near (S04 v6.4 section 2)."""
    lo, hi = ga_bounds(dom)
    out = []
    for d, xi, a, b in zip(dom, x, lo, hi):
        w = EDGE_FRAC * (b - a)
        if xi - a <= w:
            out.append((d['name'], 'L'))
        elif b - xi <= w:
            out.append((d['name'], 'H'))
    return out


def edge_report(dom, x):
    """selected.csv edge columns (S04 v6.4 section 2, C14-2; v6.6): edge = the flagged factors (unchanged);
    edge_side = factor:side; edge_src = factor:side:source of that bound (S03 levels.csv, '?' when the S03 run
    has none); edge_limit = the flagged factors whose bound on that side is a grid end ('hết lưới',
    'hết lưới dưới'): the limit 'vùng ngoài biên chưa khảo sát bằng GA', each with the result of the S03 v8.4
    out-of-range check on that side ('?' when the S03 run has no check file). A flagged bound whose source is
    'trần bảng chặn' adds EDGE_LIMIT_TABLE (no out-of-range result: the grid is cut at T); the two kinds are
    joined by ' | '. No flag, no limit, whatever the sources. The four keys are fixed (rsm_compare.py writes
    them for the RSM candidates, section 12)."""
    by = {d['name']: d for d in dom}
    sides = edge_sides(dom, x)
    src = [(n, s, by[n].get('L_src' if s == 'L' else 'H_src') or '') for n, s in sides]
    lim = [f'{n}:{s} [kiểm ngoài miền: {by[n].get(s + "_kiem") or "?"}]' for n, s, c in src if c in GRID_END_SOURCES]
    tab = [f'{n}:{s}' for n, s, c in src if c in (TABLE_CEILING_SOURCE, 'đáy bảng chặn', 'can_bang')]
    limits = ((['vùng ngoài biên chưa khảo sát bằng GA: ' + ' '.join(lim)] if lim else [])
              + ([EDGE_LIMIT_TABLE + ': ' + ' '.join(tab)] if tab else []))
    for n, side, source in src:
        bao = by[n].get(side + '_bao') or ''
        if source in W_END_TEXT:                # X5S-5: every W source of section 2, with its evidence
            limits.append(f'{n}:{side} ' + (bao or W_END_TEXT[source]))
        elif bao:                               # X5S-5 (Sol round 2): e.g. a can_bang end with its witness position
            limits.append(f'{n}:{side} {bao}')
        if side == 'L' and by[n].get('integral_floor'):
            limits.append(f'{n}: 0 và (0, a_i) không thuộc miền GA; F(i,0)={by[n]["zero"]}')
    # X5S-5 (Sol round 2): the zero sentence only for a gain whose table floor is 0; the controller is the one
    # whose seven factors the domain holds (another domain keeps the sentence, as before)
    ctrl = next((c for c in s3.CONTROLLERS if set(by) == set(s3.FACTORS[c])), None)
    integral = [f'{n}:{side}' for n, side, c in src if side == 'L' and c == 'biên W'
                and (ctrl is None or gain_table.lower(ctrl, n) == 0)]
    if integral:
        limits.append('0 và (0, a_i) không thuộc miền GA: ' + ' '.join(integral))
    return dict(edge=' '.join(edge_flags(dom, x)), edge_side=' '.join(f'{n}:{s}' for n, s in sides),
                edge_src=' | '.join(f'{n}:{s}:{c or "?"}' for n, s, c in src),
                edge_limit=' | '.join(limits))


def gate_state_of(r, c, where):
    """State of gate condition c ('g3' ...) of one screening row, read from the gate's state column
    <c>_state (o1_gate.gate: undefined frames counted; S03 v8.2 section 7), never derived from a maximum against
    its threshold (S04 v6.7 section 9 item 7). An error or flagged run already fails the mu rule."""
    x = r.get(c + '_state')
    if x in og.STATES:
        return x
    if run_error_or_missing(r):
        return x or ''
    sys.exit(f'{where}: {c}_state is {x!r}, not one of {og.STATES}: no gate state column of the S03 run '
             f'(S03 v8.2 section 7; S04 v6.7 section 9 item 7)')


def mu_within(x, ref, thr):
    """S04 section 3 (C3-6): |x - ref| <= thr with the comparison convention of S03 (s03_doe.exact, not_above_by:
    inclusive, exact on the decimal of each number as written in runs.csv, no tolerance). A value that is not
    finite is not within (not comparable, as s03_doe.comparable)."""
    return (math.isfinite(x) and math.isfinite(ref)
            and s3.not_above_by(x, ref, thr) and s3.not_above_by(ref, x, thr))


def mu_rule(s03_dir, ctrl, gate, mu_levels):
    """B3: compare first attempts of the middle-feasible S1, S2 and S2b sets."""
    result = json.loads(s03_text(s03_dir, S03_KET_QUA))[ctrl]
    by = {}
    design = set()
    if result['nhanh'] != 'khong_chay_sang_loc':
        for sample in SCREEN_SETS:
            stats = result['che_do']['giua']['tap'][sample]
            if not stats['n_bo_gain']:
                continue
            prefix = 'sealed/sangloc/'
            scores = s03_csv(s03_dir, prefix + f'score_{sample}.csv')
            evals = s03_csv(s03_dir, prefix + f'evals_{sample}.csv')
            if scores is None or evals is None:
                sys.exit(f'{ctrl} {sample}: missing screening scores or evaluations')
            mid_scores = [r for r in scores if r['controller'] == ctrl and r['che_do'] == 'giua']
            ids = {r['row'] for r in mid_scores}
            if len(mid_scores) != stats['n_bo_gain'] or len(ids) != len(mid_scores):
                sys.exit(f'{ctrl} {sample}: missing or duplicate screening scores')
            feasible = {r['row'] for r in mid_scores if r['kha_thi'] == 'true'}
            if len(feasible) != stats['n_kha_thi']:
                sys.exit(f'{ctrl} {sample}: feasible set count differs from ket_qua.json')
            design.update((sample, i) for i in feasible)
            for r in evals:
                if r['controller'] != ctrl or r['attempt'] != '1' or float(r['v']) not in gate:
                    continue
                pid = r['row']
                if pid not in ids or r['set'] != sample:
                    sys.exit(f'{ctrl} {sample}: evaluation has unknown screening row {pid}')
                if pid not in feasible:
                    continue
                rs = by.setdefault((sample, pid, float(r['v'])), {})
                m = float(r['mu'])
                if m in rs:
                    sys.exit(f'{ctrl} {sample} {pid}: duplicate first attempt')
                rs[m] = r
    lo, mid, hi = mu_levels
    bad = []
    for (box, pid), v in itertools.product(sorted(design), gate):
        rs = by.get((box, pid, v), {})
        why = []
        if set(rs) != {lo, mid, hi}:
            why.append('missing mu')
        else:
            if any(run_error_or_missing(r) for r in rs.values()):
                why.append('run_error or penalised quantity')
            if any(r['status'] not in ('ok', 'run_error') for r in rs.values()):
                why.append('track_err or other non-ok status')
            if any(r['completed'] not in ('true', 'false') for r in rs.values()):
                why.append('y1 inconclusive')
            if len({r['completed'] for r in rs.values()}) > 1:
                why.append('y1 differs over mu')
            for key, tol, text in (('e_perp_max', MU_Y2_TOL, 'dY2 > 0.01 m'),
                                   ('tv_duty', MU_Y3_TOL, 'dY3 > 0.4 1/s')):
                y = {m: _finite(r.get(key)) for m, r in rs.items()}
                if None in y.values():
                    why.append(f'{key} not finite')
                elif not (mu_within(y[lo], y[mid], tol) and mu_within(y[hi], y[mid], tol)):
                    why.append(text)                # C3-6: the S03 convention, no tolerance of its own
            for c in MU_RULE_GATE:
                st = {gate_state_of(r, c, f'{s03_dir}/sealed/sangloc/evals_{box}.csv: {ctrl} row {pid} v = {v} mu = {m}')
                      for m, r in rs.items()}
                if len(st) > 1:
                    why.append(f'{c} state differs over mu')
        if why:
            bad.append(dict(point_id=pid, box=box, v=v, why=why))
    return ('mid' if design and not bad else 'all'), dict(
        gain_sets_checked=len(design), points_checked=len(design) * len(gate),
        points_failing=len(bad), first=bad[:5])


# ── one candidate ────────────────────────────────────────────────────────────────────

def require_classify():
    """C3-25: the candidate check needs the classify() Verdict of tools/gain_table.py (the check() text
    fallback is removed: the wording of a message is never a violation class). S03Stop when the module has
    no callable classify; the callers that simulate turn it into sys.exit: nothing is simulated without
    classify()."""
    if not callable(getattr(gain_table, 'classify', None)):
        raise s3.S03Stop('tools/gain_table.py has no callable classify(): the range-table / triangle check '
                         'needs its Verdict (C3-25); nothing may be simulated without it')


def gain_check(ctrl, g):
    """S04 v6.8 section 2 (S03 v8.6 2.1, 3.1b item 4): one gain set against the range table of the campaign
    binary and the LADRC triangle, on the float32 values the firmware gets. The check itself is in
    tools/gain_table.py (never recomputed here; its warnings are not violations): the classify() Verdict,
    required (C3-25, no text fallback). Returns (table, triangle): the violations of one gain against its
    own bounds and the other violations (ADRC: omega_c + 2 omega_o of an axis not below 200). S03Stop for a
    gain set the table cannot read and for a PID violation that is not a bound (PID has no triangle)."""
    require_classify()
    try:
        v = gain_table.classify(ctrl, dict(g))
        table = list(v.vi_pham_bang) or ([] if v.trong_bang else ['outside the range table'])
        other = list(v.vi_pham_tam_giac) or ([] if v.trong_tam_giac or not v.trong_bang
                                             else ['outside the LADRC triangle'])
    except ValueError as e:
        raise s3.S03Stop(f'{ctrl}: gain set {g!r} refused by tools/gain_table ({e})') from None
    if other and ctrl != 'ADRC':
        raise s3.S03Stop(f'{ctrl}: tools/gain_table reports {other}: not a bound of one gain (tool error)')
    return table, other


class ClampStop(s3.S03Stop):
    """The PID clamp channel is unavailable or failed validation."""


def check_attempt_clamp(ctrl, row, row_no=None, *, require_fractions=True):
    if ctrl != 'PID':
        return
    note = row.get('kep_note')
    if (require_fractions and not note and row.get('status') not in ('run_error', 'not_run')
            and any(row.get(k) in ('', None) for k in KEP_FRAC_COLS)):
        note = 'no kep_frac value'
    if note:
        if row_no is not None:
            note = f'{ctrl} row {row_no}: {note}'
        raise ClampStop(note)


def validate_attempt_one(ctrl, row, row_no=None, *, require_fractions=True):
    """Check the clamp first, then prepare the gate row for scoring and recording."""
    check_attempt_clamp(ctrl, row, row_no, require_fractions=require_fractions)
    return apply_run_penalties(row)


def _gate_attempt(fw, path, key, gains):
    ctrl, _, _, _, mu, v, _ = key
    row, log = safe_run_gate(fw, path, ctrl, gains, v, mu)
    return row, log_shas(log)


def _worker_gate(task):
    key, gains = task
    return key, _gate_attempt(s03_jobs.firmware, s03_jobs.path, key, gains)


class Evaluator:
    """Scores candidates in GA order and keeps their attempts in evals.csv order."""

    def __init__(self, fw, dll, ctrl, speeds, mus, work, jobs=s03_jobs.DEFAULT_JOBS):
        self.fw, self.dll, self.ctrl, self.speeds, self.mus, self.work = fw, dll, ctrl, list(speeds), list(mus), work
        self.jobs = jobs
        self.path = o1.Path8()
        self.evals = []

    def _rec(self, key, row, sha):
        ctrl, ga_seed, gen, cand, mu, v, attempt = key
        sha, full = sha if isinstance(sha, tuple) else (sha, '')          # X5S-14: (bit-exact keys, full log)
        r = dict(controller=ctrl, ga_seed=ga_seed, gen=gen, cand_id=cand, v=v, mu=mu, attempt=attempt,
                 log_sha256=sha, cause='', **{k: row.get(k, '') for k in EVAL_COLS if k in row},
                 log_sha256_full=full)
        self.evals.append(r)
        return r

    def _run_keys(self, g, ga_seed, gen, cand):
        table, tri = gain_check(self.ctrl, g)          # S04 v6.8 section 2: before any run of the candidate
        if table:
            raise s3.S03Stop(f'{self.ctrl} candidate (ga_seed {ga_seed}, gen {gen}, cand {cand}): gain outside '
                             f'the range table of the campaign binary ({"; ".join(table)}): tool error, the GA '
                             f'domain lies inside the table (S04 v6.8 section 2)')
        if tri:
            return None
        return [(self.ctrl, ga_seed, gen, cand, mu, v, 1) for mu in self.mus for v in self.speeds]

    def _score_candidate(self, g, keys, results):
        if keys is None:
            return score_ngoai_bang(len(self.mus) * len(self.speeds))
        rows = []
        for key in keys:
            ctrl, ga_seed, gen, cand, mu, v, _ = key
            row, sha = _gate_attempt(self.fw, self.path, key, g) if results is None else results[key]
            row = validate_attempt_one(ctrl, row, require_fractions=False)
            self._rec(key, row, sha)
            rows.append((mu, v, row))
            if row['status'] == 'run_error':
                retry = (ctrl, ga_seed, gen, cand, mu, v, 2)
                try:                     # section 3: once more in a new process, for diagnosis only
                    again = s3.run_in_new_process(self.dll, [(ctrl, g, v, mu)], self.work)[0]
                    sha = ((digest_sha(again['digest']), digest_sha_full(again['digest']))
                           if again.get('digest') else '')
                    self._rec(retry, apply_run_penalties(again['row']), sha)
                except Exception as exc:  # noqa: BLE001
                    retry_row = dict(status='diagnosis_failed', error=f'{type(exc).__name__}: {exc}')
                    self._rec(retry, apply_run_penalties(retry_row), '')
        return score(rows, False)

    def candidate(self, g, ga_seed, gen, cand):
        return self._score_candidate(g, self._run_keys(g, ga_seed, gen, cand), None)

    def generation(self, gains, ga_seed, gen, ordered):
        keys = [self._run_keys(g, ga_seed, gen, cand) for cand, g in enumerate(gains)]
        results = None
        if ordered is not None:
            tasks = ((key, g) for g, runs in zip(gains, keys) if runs is not None for key in runs)
            results = dict(ordered(_worker_gate, tasks))
        return [self._score_candidate(g, runs, results) for g, runs in zip(gains, keys)]


def kep_fields(ctrl, log, t_end):
    """Validate the clamp indicator as in S03. S03 screening records a failed check in its
    attempt row before stopping. The GA evaluator stops as soon as it sees the failure."""
    try:
        return dict(s3.kep_frac_fields(ctrl, {'t_end': t_end}, log), kep_note='')
    except s3.S03Stop as e:
        return dict(dict.fromkeys(KEP_FRAC_COLS, ''), kep_note=str(e))


def run_gate(fw, path, ctrl, g, v, mu):
    """s03_doe.run_one with the gate evaluator (S04 v6.2: G4 needs e_bao_max): the same simulation,
    checks and fields, the summary of o1_gate_eval.evaluate_fig8, which runs evaluate_v7 unchanged and
    adds e_bao_max. Returns (row, log); raises on a DLL / NaN error, as run_one."""
    sch = o1.Schedule(v)
    p = fwsim.plant_params(argparse.Namespace(ground='traction', mu=mu))
    if p.slip_omega_s != GA_SLIP_OMEGA_S or getattr(p, 'slip_nsub', None) != GA_SLIP_NSUB:
        # S04 v6.14 section 6 / S03 v8.12 section 8 condition 12 (v6.8 / v8.6: slip_omega_s 0.1, nsub from the bound)
        raise s3.S03Stop(f'plant slip_omega_s {p.slip_omega_s!r}, slip_nsub {getattr(p, "slip_nsub", None)!r} is not '
                         f'{GA_SLIP_OMEGA_S}, {GA_SLIP_NSUB}: the GA runs with slip_omega_s = {GA_SLIP_OMEGA_S}, '
                         f'slip_nsub = {GA_SLIP_NSUB} and io_delay_ms = {GA_IO_DELAY_MS}')
    log = fwsim.simulate(fw, sch.setpoint, sch.Tcmd + o1.T_LATE, p, seed=s3.SEED, mode=ctrl, imu=dict(s3.IMU),
                         io_delay_ms=GA_IO_DELAY_MS, **s3.sim_kwargs(fw, ctrl, g))
    for k in ('pose', 'v_true', 'duty', 'pwm'):
        if not np.all(np.isfinite(log[k])):
            raise FloatingPointError(f'non-finite {k} in the log')
    res, _, frames = oge.evaluate_fig8(log, path, sch, lsum=p.lx + p.ly)
    val = fwsim.run_validity(log)
    if val['run_bad'] == 1:
        raise RuntimeError(f"pose reset mid-run in fwsim ({val['run_bad_reason']})")
    row = {k: res[k] for k in s3.RUN_COLS[5:] if k in res}
    row.update(pos_reset_mid=val['pos_reset_mid'],
               **gate_states(res, frames, sch),
               **kep_fields(ctrl, log, res['t_end']))
    return row, log


def safe_run_gate(fw, path, ctrl, g, v, mu):
    """run_gate, or a 'run_error' row (S03 section 4, S04 section 3) with the reason. S03Stop (a tool or
    configuration error, s03_doe.sim_kwargs) goes up as in s03_doe.safe_run (Codex R134C-7)."""
    try:
        return run_gate(fw, path, ctrl, g, v, mu)
    except s3.S03Stop:
        raise
    except Exception as exc:                 # noqa: BLE001 (any DLL / numeric / evaluator failure)
        return dict(status='run_error', completed='', error=f'{type(exc).__name__}: {exc}', **NO_FRAME_STATES), None


def _finite(x):
    """float(x) when it is a finite number, else None ('' and None are missing)."""
    try:
        f = float(x)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _flag_set(value):
    """Read a penalty flag from an in-memory row or its CSV representation."""
    return str(value).strip().lower() in ('1', '1.0', 'true')


def apply_run_penalties(row):
    """Copy a safe_run_gate row for scoring and CSV output, preserving its status.
    A run_error penalises all five quantities. Other runs keep each finite, unflagged value.
    A stored flag still applies when the replacement value is read back from CSV.
    """
    prepared = row.copy()
    status = row.get('status')
    if status in ('run_error', 'diagnosis_failed'):
        # A failed worker or diagnosis can return before the gate has any scored frames.
        for col, state in NO_FRAME_STATES.items():
            prepared[col] = row.get(col) or state
    for key, flag in zip(PEN_KEYS, PEN_COLS):
        missing = status == 'run_error' or _flag_set(row.get(flag)) or _finite(row.get(key)) is None
        prepared[flag] = int(missing)
        if missing:
            prepared[key] = PENALTY
    return prepared


def run_values(row):
    """Numeric quantities and penalty flags of one run, including for RSM readers."""
    r = apply_run_penalties(row)
    return {k: float(r[k]) for k in PEN_KEYS}, {k: r[k] for k in PEN_COLS}


def run_error_or_missing(row):
    """Count a prepared or recorded run once if it failed or carries any penalty flag (S03 §3.1a)."""
    return row.get('status') == 'run_error' or any(_flag_set(row.get(k)) for k in PEN_COLS)


def score_ngoai_bang(n):
    """S04 v6.8 section 2 (G-Q2): a candidate outside the LADRC triangle is not run; it gets the penalty of a
    run_error candidate of section 3 (g1 = n, the number of runs of the evaluation mode; f1, f2 and the gate
    quantities 1e6) with status 'ngoai_bang'. Same keys as score(); no run was made (n_runs 0, no evals row), so
    it is in neither part of the seed error rate (CC1-3)."""
    return dict(f1=PENALTY, f2=PENALTY, g1=float(n), g2=(PENALTY - D) / D, g3=(PENALTY - D) / D,
                g4=(PENALTY - D) / D, g5=(PENALTY - THETA_MAX_DEG) / THETA_MAX_DEG, status='ngoai_bang', n_runs=0,
                n_false=0, n_inconclusive=0, n_track_err=0, n_run_error=0, pen_f1=1, n_pen_runs=0)


HILL_GAINS = list(dict.fromkeys(itertools.chain.from_iterable(s3.FACTORS[c] for c in s3.CONTROLLERS)))
HILL_COLS = ['controller', 'lan_thu', 'step', 'start', 'factor', 'origin', 'visited', 'feasible',
             'chosen', 'winner', 'stopped', 'n_scored', 'hill_note', 'budget_level', 'ga_seed', 'gen',
             'cand_id', *HILL_GAINS, *('x_' + n for n in HILL_GAINS), 'f1', 'f2', 'g1', 'g2', 'g3', 'g4',
             'g5', 'status', 'n_runs', 'n_false', 'n_inconclusive', 'n_track_err', 'n_run_error', 'pen_f1', 'n_pen_runs']


def score(rows, error):
    """Aggregate the objectives, constraints and run counts of one candidate (S04 v6.10 §3)."""
    rows = [(mu, v, apply_run_penalties(r)) for mu, v, r in rows]
    error = bool(error) or any(r.get('status') == 'run_error' for _, _, r in rows)
    n = len(rows)
    counts = dict(n_runs=n, n_false=sum(r['completed'] == 'false' for _, _, r in rows),
                  n_inconclusive=sum(r['completed'] == 'inconclusive' for _, _, r in rows),
                  n_track_err=sum(r['status'] == 'track_err' for _, _, r in rows),
                  n_run_error=sum(run_error_or_missing(r) for _, _, r in rows))
    # Every actual run_error has all five flags set.
    counts.update(pen_f1=int(error or any(r['pen_e_perp_max'] for _, _, r in rows)),
                  n_pen_runs=counts['n_run_error'])
    if error:
        f1 = f2 = PENALTY
        g1 = float(n)
        q = dict(e_trk_max=PENALTY, e_bao_max=PENALTY, e_theta_cmd_max_deg=PENALTY)
        status = 'run_error'
    else:
        f1 = max(float(r['e_perp_max']) for _, _, r in rows)
        if any(r['pen_tv_duty'] for _, _, r in rows):
            f2 = PENALTY
        else:
            mus = sorted({mu for mu, _, _ in rows})
            f2 = max(float(np.mean([float(r['tv_duty']) for m, _, r in rows if m == mu])) for mu in mus)
        g1 = float(sum(r['completed'] != 'true' or r['status'] == 'track_err' or r['pen_tv_duty'] for _, _, r in rows))
        q = {k: max(float(r[k]) for _, _, r in rows) for k in ('e_trk_max', 'e_bao_max', 'e_theta_cmd_max_deg')}
        status = 'ok'
    s = dict(f1=f1, f2=f2, g1=g1, g2=(f1 - D) / D, g3=(q['e_trk_max'] - D) / D, g4=(q['e_bao_max'] - D) / D,
             g5=(q['e_theta_cmd_max_deg'] - THETA_MAX_DEG) / THETA_MAX_DEG, status=status, **counts)
    bad = [k for k in ('g1', 'g2', 'g3', 'g4', 'g5') if not math.isfinite(s[k])]
    if bad:                                  # S04 v6.2 section 3: G is checked finite before the optimiser
        raise RuntimeError(f'constraint(s) {bad} not finite: {s}')
    return s


# ── one GA seed ──────────────────────────────────────────────────────────────────────

def run_seed(ev, dom, ga_seed, pop, n_gen, ref, history, hv_rows, log=print):
    """One independent NSGA-II run with the budget of this level."""
    from pymoo.algorithms.moo.nsga2 import NSGA2
    from pymoo.core.problem import Problem

    lo, hi = ga_bounds(dom)
    state = dict(gen=0)
    seen = {}

    class Gains(Problem):
        def __init__(self):
            super().__init__(n_var=len(dom), n_obj=2, n_ieq_constr=N_CONSTR, xl=lo, xu=hi)

        def _evaluate(self, X, out, *args, **kwargs):
            F, G = [], []
            state['ids'] = [(state['gen'], k) for k in range(len(X))]
            gains = [decode(dom, x) for x in X]
            if hasattr(ev, 'generation'):
                scores = ev.generation(gains, ga_seed, state['gen'], ordered)
            else:
                scores = [ev.candidate(g, ga_seed, state['gen'], k) for k, g in enumerate(gains)]
            for k, (x, g, s) in enumerate(zip(X, gains, scores, strict=True)):
                F.append([s['f1'], s['f2']])
                G.append([s[f'g{i}'] for i in range(1, N_CONSTR + 1)])
                # S4C-6: every evaluation of this vector (pymoo may evaluate a vector again)
                seen.setdefault(np.asarray(x, dtype=float).tobytes(), []).append(
                    (state['gen'], k, (float(s['f1']), float(s['f2']),
                                       *(float(s[f'g{i}']) for i in range(1, N_CONSTR + 1)))))
                history.append(dict(controller=ev.ctrl, ga_seed=ga_seed, gen=state['gen'], cand_id=k,
                                    **{d['name']: g[d['name']] for d in dom},
                                    **{f'x_{d["name"]}': float(xi) for d, xi in zip(dom, x)}, **s))
            out['F'], out['G'] = np.array(F), np.array(G)

    problem = Gains()
    alg = NSGA2(pop_size=pop)
    alg.setup(problem, termination=('n_gen', n_gen), seed=ga_seed, verbose=False)
    jobs = getattr(ev, 'jobs', 1)
    workers = s03_jobs.pool(jobs, s03_jobs.init_sim, (ev.dll,)) if jobs > 1 else nullcontext()
    with workers as ordered:
        while alg.has_next():
            infills = alg.ask()
            if infills is None or len(infills) == 0:
                break
            state['gen'] += 1
            todo = [ind for ind in infills if not (ind.evaluated and 'F' in ind.evaluated)]
            state['ids'] = []
            alg.evaluator.eval(problem, infills)
            if len(state['ids']) != len(todo):
                raise RuntimeError(f'pymoo evaluated {len(state["ids"])} of {len(todo)} new individuals')
            for ind, eid in zip(todo, state['ids']):  # S4C-6: the evaluation id rides on the Individual
                ind.set('eval_id', eid)
            alg.tell(infills=infills)
            pts = points_of(alg.pop, dom, ga_seed, seen)
            feas = [p for p in pts if p['feasible']]
            hv, n_out = hypervolume(feas, ref)
            row = dict(controller=ev.ctrl, ga_seed=ga_seed, gen=state['gen'], hv=hv, n_feasible=len(feas),
                       n_nd_feasible=len(nondominated(feas)), n_nd_on_or_beyond_ref=n_out)
            if state['gen'] == 1:   # pymoo's first completed generation is the evaluated initial population
                hv_rows.append(dict(row, gen=0))
            hv_rows.append(row)
            log(f'[{ev.ctrl} seed {ga_seed}] gen {state["gen"]}: feasible {len(feas)}/{len(pts)}, HV {hv:.6g}')
    return points_of(alg.pop, dom, ga_seed, seen), state['gen'], False


def points_of(pop, dom, ga_seed, seen):
    pts = []
    for ind in pop:
        x = np.asarray(ind.X, dtype=float)
        G = np.asarray(ind.G, dtype=float)
        fg = (float(ind.F[0]), float(ind.F[1]), *(float(x) for x in G))
        hits = seen.get(x.tobytes(), [])
        eid = ind.get('eval_id')                        # S4C-6: set on the Individual right after its evaluation
        if eid is not None:
            gen, cand = eid
            mine = [e for e in hits if tuple(e[:2]) == tuple(eid)]
            note = '' if len(hits) <= 1 else 'vector evaluated more than once; this point is its own evaluation'
            if not mine or mine[0][2] != fg:
                note = 'eval_id does not match the recorded evaluation'
        else:
            gen, cand, note = '', '', 'no eval_id on the individual'
        pts.append(dict(ga_seed=ga_seed, gen=gen, cand_id=cand, f1=fg[0], f2=fg[1],
                        **{f'g{i}': fg[1 + i] for i in range(1, len(G) + 1)},
                        feasible=bool(np.all(G <= 0)), id_note=note,
                        x=[decode(dom, x)[d['name']] for d in dom], xga=x.tolist()))
    return pts


# ── outputs ──────────────────────────────────────────────────────────────────────────

def gain_cols(dom, p):
    """Section 6: every gain as repr (17 significant digits, bit exact) and its float32 value."""
    out = {}
    for d, v in zip(dom, p['x']):
        out[d['name']] = repr(float(v))
        out[d['name'] + '_f32'] = repr(float(np.float32(v)))
    return out


def summarise(ctrl, dom, finals):
    """selected.csv rows of one controller from {ga_seed: final points} (section 5)."""
    rows, feas_sets, per = [], [], []
    for seed in sorted(finals):
        feas = [p for p in finals[seed] if p['feasible']]
        nd = nondominated(feas)
        ch = select(nd)
        base = dict(kind='per_seed', controller=ctrl, ga_seed=seed, feasible=ch is not None)
        if ch is None:
            rows.append(dict(base, note='no feasible point in the final population'))
            continue
        feas_sets += nd
        per.append(ch)
        rows.append(dict(base, gen=ch['gen'], cand_id=ch['cand_id'], f1=ch['f1'], f2=ch['f2'],
                         **edge_report(dom, ch['xga']), **gain_cols(dom, ch)))
    n_seeds, n_feas = len(finals), len(per)
    stats = {}
    if per:
        for k in ('f1', 'f2'):
            v = np.array([p[k] for p in per])
            stats[k] = dict(median=float(np.median(v)), q1=float(np.percentile(v, 25)), q3=float(np.percentile(v, 75)))
    ch = select(feas_sets)
    union_pick = {k: ch[k] for k in ('ga_seed', 'gen', 'cand_id', 'f1', 'f2', 'feasible')} if ch else None
    if n_feas * 2 < n_seeds or not per:
        rows.append(dict(kind='send_to_HIL', controller=ctrl, lan_thu=1, feasible=False,
                         note=f'stop: {n_seeds - n_feas} of {n_seeds} seeds infeasible: tell Liam (S04 5)'))
    else:
        rows.append(dict(kind='send_to_HIL', controller=ctrl, lan_thu=1, ga_seed=ch['ga_seed'], feasible=True, gen=ch['gen'],
                         cand_id=ch['cand_id'], f1=ch['f1'], f2=ch['f2'], **edge_report(dom, ch['xga']),
                         **gain_cols(dom, ch)))
    return rows, dict(n_seeds=n_seeds, n_feasible_seeds=n_feas, per_seed_selected=stats, union_pick=union_pick)


def seed_error_rates(evals, ctrl, seeds=None):
    """Section 3: per seed, first-attempt runs inconclusive, run_error or flagged / first-attempt runs.
    S04 v6.8 section 2 (CC1-3): a row with status 'ngoai_bang' (should a tool write one) is in neither the
    numerator nor the denominator. seeds = the seeds run (the locked list in a main run); a seed of that
    list with no first-attempt run (every candidate ngoai_bang, not run) is reported with n = 0 and rate
    None (JSON null), not left out (C3-10)."""
    out = {int(s): [0, 0] for s in seeds or ()}
    for r in evals:
        if r['controller'] != ctrl or int(r['attempt']) != 1 or r.get('status') == 'ngoai_bang':
            continue
        c = out.setdefault(int(r['ga_seed']), [0, 0])
        c[1] += 1
        c[0] += r['completed'] == 'inconclusive' or run_error_or_missing(r)
    return {s: dict(rate=a / n if n else None, n=n, over_10pct=n > 0 and a / n > SEED_ERR_LIMIT)
            for s, (a, n) in sorted(out.items())}


def hill_error_rate(evals, ctrl):
    """X5S-10 (S04 v6.11 3, 5b): the hill-climb runs (gen < 0, first attempt) reported apart from
    the per-level GA seed error rates; same numerator and denominator rule as seed_error_rates."""
    a = n = 0
    for r in evals:
        if r['controller'] != ctrl or int(r['gen']) >= 0 or int(r['attempt']) != 1 \
                or r.get('status') == 'ngoai_bang':
            continue
        n += 1
        a += r['completed'] == 'inconclusive' or run_error_or_missing(r)
    return dict(rate=a / n if n else None, n=n, over_10pct=n > 0 and a / n > SEED_ERR_LIMIT)


def ngoai_bang_counts(history, ctrl):
    """S04 v6.8 section 2: {ga_seed: number of candidates with status 'ngoai_bang'} of one controller, for every
    seed in history (0 when it has none)."""
    out = {}
    for h in history:
        if h['controller'] == ctrl:
            out[int(h['ga_seed'])] = out.get(int(h['ga_seed']), 0) + int(h.get('status') == 'ngoai_bang')
    return dict(sorted(out.items()))


POP_COLS = ['controller', 'budget_level', 'ga_seed', 'gen', 'cand_id', 'feasible', 'nondominated_feasible', 'nondominated_in_group',
            'f1', 'f2', 'g1', 'g2', 'g3', 'g4', 'g5', 'id_note', 'gains']


def population_rows(ctrl, finals, nd_only=False):
    """final_population.csv: every point of each seed's final population with non-dominated flags;
    nd_only: pareto.csv (S04 8, 'feasible and infeasible in separate columns'; S4C-17, S4C-R-2): the
    non-dominated points of the feasible points and, separately, of the infeasible points (column
    'feasible'). Written with POP_COLS, so an empty set still gives a file with its header."""
    rows = []
    for seed in sorted(finals):
        pts = finals[seed]
        feas = [p for p in pts if p['feasible']]
        infeas = [p for p in pts if not p['feasible']]
        nd_f = {id(p) for p in nondominated(feas)}
        nd_g = nd_f | {id(p) for p in nondominated(infeas)}
        for p in pts:
            if nd_only and id(p) not in nd_g:
                continue
            rows.append(dict(controller=ctrl, budget_level=p.get('budget_level', ''), ga_seed=seed,
                             gen=p['gen'], cand_id=p['cand_id'], feasible=p['feasible'],
                             nondominated_feasible=id(p) in nd_f, nondominated_in_group=id(p) in nd_g, f1=p['f1'],
                             f2=p['f2'], **{f'g{i}': p[f'g{i}'] for i in range(1, N_CONSTR + 1)},
                             id_note=p.get('id_note', ''),
                             gains=json.dumps([repr(float(v)) for v in p['x']])))
    return rows


def pareto_rows(ctrl, finals):
    return population_rows(ctrl, finals, nd_only=True)


def default_f2(fw, dll, ctrl, speeds, mu_mid, work):
    """f2 of the firmware default gains at the middle mu. Until S04 v6.7 this gave the HV reference; since v6.8
    the reference is (D; 800 1/s) (section 4.2) and the trial no longer calls this function (kept for the
    record)."""
    ev = Evaluator(fw, dll, ctrl, speeds, [mu_mid], work)
    s = ev.candidate(s3.defaults(fw, ctrl), 0, 0, 0)
    ok = s['status'] == 'ok' and s['n_run_error'] == 0 and math.isfinite(s['f2']) and s['f2'] > 0
    return s['f2'], s, ev.evals, ok


# ── post checks (section 6) ──────────────────────────────────────────────────────────

def gate_states(res, frames, sch):
    """{g1_state .. g5_state} of one run from the gate scorer o1_gate.gate, called as s03_doe.run_one calls it
    (U = 0 on fwsim, every condition deciding); the states count the undefined frames (S04 v6.7 9.7)."""
    v_cmd_max, wz_cmd_max = s3.cmd_max(sch)
    gt = og.gate(frames, res['completed'], v_cmd_max=v_cmd_max, wz_cmd_max=wz_cmd_max, u_t=s3.GATE_U_T,
                 decide=og.DECIDE_ALL, status=res['status'], g1_fields=oge.g1_fields_v7(res))
    return {f'{c}_state': gt[c]['state'] for c in og.CONDS}


def apply_plant_variant(p, name):
    """S04 v6.1 section 6 (RB-1): one plant variant applied to the plant parameter object, ONE
    p.update_physical(...) call so the derived matrices are recomputed. motor_K and motor_u0 are never
    changed. S01 basis: matlab/identification/s01_identify.m lines 23-24, 97 (J = K tau V / (R s),
    b = J / tau_coast), s01_derive_plant_params.py lines 13-16, 28 (Tc = (Tc/J) J; u0 = u_int - Tc R / (K V)
    so u0 does not change; Ts = K/R V (u_start - u0)), rpi5/params.py lines 94-95. Returns
    dict(changed=[sorted keys of plant_dump that differ], expected=[primary keys], derived=[changed keys in
    PLANT_DERIVED]); raises s3.S03Stop unless the changed keys are exactly the expected primary keys plus a
    subset of PLANT_DERIVED (coupled: all of {motor_R} + PLANT_COUPLED; 'R0.82_only': only motor_R;
    'Vbatt11.1': only V_batt)."""
    if name not in PLANT_VARIANTS:
        raise s3.S03Stop(f'unknown plant variant {name!r} (S04 v6.1 section 6: {PLANT_VARIANTS})')
    before = plant_dump(p)
    if name == 'R0.8_JbTcTs':
        k = 0.8
        p.update_physical(motor_R=p.motor_R * k, **{n: getattr(p, n) / k for n in PLANT_COUPLED})
    elif name == 'R1.25_JbTcTs':
        k = 1.25
        p.update_physical(motor_R=p.motor_R * k, **{n: getattr(p, n) / k for n in PLANT_COUPLED})
    elif name == 'R0.82_only':
        p.update_physical(motor_R=p.motor_R * 0.82)
    else:                                        # Vbatt11.1
        p.update_physical(V_batt=11.1)
    after = plant_dump(p)
    changed = sorted(n for n in before if before[n] != after[n])
    if name in ('R0.8_JbTcTs', 'R1.25_JbTcTs'):
        expected = ['motor_R'] + list(PLANT_COUPLED)
        ok = all(n in changed for n in expected) and set(changed) - set(expected) <= set(PLANT_DERIVED)
    elif name == 'R0.82_only':
        expected, ok = ['motor_R'], changed == ['motor_R']
    else:
        expected, ok = ['V_batt'], changed == ['V_batt']
    if not ok:
        raise s3.S03Stop(f'plant variant {name}: the changed plant parameters {changed} are not the expected '
                         f'{expected} plus a subset of PLANT_DERIVED {PLANT_DERIVED} (S04 v6.1 section 6, RB-1)')
    return dict(changed=changed, expected=expected, derived=[n for n in changed if n in PLANT_DERIVED])


def run_custom(fw, path, ctrl, g, v, mu, b0_factor=1.0, r_factor=1.0, io_delay_ms=0, plant_variant=None):
    """s03_doe.run_one with b0 (LADRC) and / or motor R scaled; io_delay_ms = pure delay on the duty in 1 ms
    steps (fwsim.simulate); plant_variant = one of PLANT_VARIANTS (apply_plant_variant, applied after
    r_factor, before the `after` dump). The row is the gate evaluator summary (o1_gate_eval.evaluate_fig8,
    evaluate_v7 unchanged inside) plus the g1_state .. g5_state of the gate scorer (gate_states, S04 v6.7
    9.7). Returns (row, log, read-back, plant before/after)."""
    sch = o1.Schedule(v)
    p = fwsim.plant_params(argparse.Namespace(ground='traction', mu=mu))
    before = plant_dump(p)
    if r_factor != 1.0:
        p.update_physical(motor_R=p.motor_R * r_factor)
    if plant_variant is not None:
        apply_plant_variant(p, plant_variant)
    after = plant_dump(p)
    kw = s3.sim_kwargs(fw, ctrl, g)
    if ctrl == 'ADRC' and b0_factor != 1.0:
        kw['adrc'] = {i: (a, b, b0 * b0_factor, lim) for i, (a, b, b0, lim) in kw['adrc'].items()}
    log = fwsim.simulate(fw, sch.setpoint, sch.Tcmd + o1.T_LATE, p, seed=s3.SEED, mode=ctrl, imu=dict(s3.IMU),
                         io_delay_ms=io_delay_ms, **kw)
    back = [fw.get_adrc(i) for i in range(3)] if ctrl == 'ADRC' else [fw.get_pid(i) for i in range(3)]
    back.append(dict(pos=fwsim.pos_meta(fw, raw=True)))  # exact float32 pos_kp, pos_ki (S4C-8); k_psi has no getter (S3C-21)
    res, _, frames = oge.evaluate_fig8(log, path, sch, lsum=p.lx + p.ly)   # evaluate_v7 unchanged inside
    res.update(gate_states(res, frames, sch))
    return res, log, back, before, after


def plant_dump(p):
    """Every attribute of the plant parameter object actually used, nested objects included
    (S04 6; S4C-8): arrays as lists, numpy scalars as Python numbers, other values as repr."""
    def conv(v):
        if isinstance(v, np.ndarray):
            return v.tolist()
        if isinstance(v, np.generic):
            return v.item()
        if v is None or isinstance(v, (bool, int, float, str)):
            return v
        if isinstance(v, dict):
            return {str(k): conv(x) for k, x in sorted(v.items(), key=lambda kv: str(kv[0]))}
        if isinstance(v, (list, tuple)):
            return [conv(x) for x in v]
        if hasattr(v, '__dict__'):
            return {k: conv(x) for k, x in sorted(vars(v).items())}
        return repr(v)
    return {k: conv(v) for k, v in sorted(vars(p).items())}


def judge(rows, key):
    """B0_SENS criterion (written before, B0_SENS/2026-11-05_run01) per (v, mu) against factor 1.0; the
    G3, G4, G5 states are read from the gate state columns (S04 v6.2 section 6, v6.7 9.7)."""
    reasons = []
    for (v, mu) in sorted({(r['v'], r['mu']) for r in rows}):
        nom = next(r for r in rows if r['v'] == v and r['mu'] == mu and r[key] == 1.0)
        for r in rows:
            if (r['v'], r['mu']) != (v, mu) or r[key] == 1.0:
                continue
            tag = f'v={v} mu={mu} {key}={r[key]}'
            if r['completed'] != nom['completed']:
                reasons.append(f'{tag}: completed {nom["completed"]} -> {r["completed"]}')
            if (r['e_perp_max'] <= D) != (nom['e_perp_max'] <= D):
                reasons.append(f'{tag}: e_perp_max <= D changes')
            if abs(r['e_perp_max'] - nom['e_perp_max']) > REL_LIMIT * nom['e_perp_max']:
                reasons.append(f'{tag}: e_perp_max {nom["e_perp_max"]:.4f} -> {r["e_perp_max"]:.4f}')
            for c in MU_RULE_GATE:               # S04 v6.2 section 6: a G3, G4 or G5 state change is 'sensitive'
                if r[f'{c}_state'] != nom[f'{c}_state']:
                    reasons.append(f'{tag}: {c.upper()} state {nom[f"{c}_state"]} -> {r[f"{c}_state"]}')
    return bool(reasons), reasons


def three_mu_findings(rows, ctrl):
    """Runs of the three-mu check not passing the gate G1-G5 (S04 v6.2 section 6; v6.7 section 9 item 7). The
    states are read from the gate's state columns g1_state .. g5_state (o1_gate.gate: undefined frames counted),
    never derived from a maximum against its threshold. A run passes only with status 'ok' (S4C-9: a track_err /
    run_error run is not a passed gate) and the five states 'dat'; a missing state is not a pass."""
    out = []
    for r in rows:
        if r['controller'] != ctrl:
            continue
        st = {c: r.get(f'{c}_state') or 'missing' for c in og.CONDS}
        if r.get('status') != 'ok' or any(s != 'dat' for s in st.values()):
            out.append(f"v={r['v']} mu={r['mu']}: status {r.get('status')}, "
                       + ', '.join(f'{c.upper()} {s}' for c, s in st.items())
                       + f", completed {r.get('completed')}, e_perp_max {r.get('e_perp_max')}, e_trk_max "
                         f"{r.get('e_trk_max')}, e_bao_max {r.get('e_bao_max')}, e_theta_cmd_max_deg "
                         f"{r.get('e_theta_cmd_max_deg')}")
    return out


def submodel_spectral_radius(ctrl, g):
    """S04 v6.8 section 6: spectral radius of the linear sub-model for the whole gain set (tools/mo_hinh_con.py:
    one translation axis without saturation and clamps; the retained states are those of ma_tran). The float,
    or None when mo_hinh_con raises ValueError (a gain set it cannot read)."""
    try:
        return mo_hinh_con.ban_kinh_pho(ctrl, g)
    except ValueError:
        return None


def pre_hil_check(ctrl, g):
    """S04 v6.8 section 6, before the selected gains go to HIL: inside the range table of the campaign binary
    (float32) and, for LADRC, inside the triangle of each axis (gain_check, i.e. tools/gain_table.py), plus the
    spectral radius of the linear sub-model (mo_hinh_con.ban_kinh_pho_va_trang_thai; report only, NOT a GA
    constraint). A failure is reported (tell Liam); the gains are never chosen again here. require_classify()
    is called OUTSIDE the try: a missing classify() is a tool error, never a table violation."""
    require_classify()                          # C3-25
    try:
        table, tri = gain_check(ctrl, g)
    except s3.S03Stop as e:
        table, tri = [str(e)], []
    try:
        m = mo_hinh_con.ban_kinh_pho_va_trang_thai(ctrl, g)
        rho, state, kept, dropped = (m[k] for k in
                                     ('ban_kinh_pho', 'trang_thai', 'bien_trang_thai', 'bien_bo'))
        model = dict(G=m['G'], tau=m['tau'], T=m['T'], b0=m['b0'], module='tools/mo_hinh_con.py',
                     sha256=s3.sha256_file(os.path.join(_TOOLS, 'mo_hinh_con.py')))
        note = ('report only, not a GA constraint: linear sub-model of one translation axis without '
                'saturation and clamps (tools/mo_hinh_con.py, Codex C3 round-1 note (a))')
    except ValueError as e:
        rho, state, kept, dropped, model = None, None, None, None, None
        note = f'not computed: {e} (tools/mo_hinh_con.py; S04 v6.8 section 6)'
    return dict(ok=not table and not tri, in_table=not table, in_triangle=(not tri) if ctrl == 'ADRC' else None,
                table_violations=table, triangle_violations=tri,
                spectral_radius=rho, spectral_radius_state=state, spectral_radius_states=kept,
                spectral_radius_dropped=dropped, spectral_radius_model=model, spectral_radius_note=note)


CHO_LIAM_NOTE = ('S04 section 6: cho_liam not empty = tell Liam before HIL (post returns 2); the selected gains are '
                 'kept, never chosen again here. It lists the pre-HIL check (range table, LADRC triangle: check '
                 'pre_hil), the spectral radius of the linear sub-model (check spectral_radius: rho >= 1, or rho '
                 'not computable although the gains are inside the table), the three-mu check (a run of the '
                 'selected gains not passing G1-G5 at a mu level, gate state columns: check three_mu), the '
                 'b0 / R sensitivity result (check b0_factor / r_factor: judge() says sensitive) and the '
                 'determinism check (check determinism, C3-46: the run-again-in-a-new-process log SHA-256 '
                 'against the GA evals.csv, key by key)')

POST_DONE = 'hoan_tat'                      # post_trang_thai of notes.json when the post checks ran to the end
POST_RUNNING = 'dang_chay'                  # while they run (a changed selected.csv keeps it, C3-8)
SHA_RE = re.compile(r'[0-9a-f]{64}')


def determinism_child(job_path):
    """Return the actual run key together with its digest from the fresh DLL process."""
    with open(job_path, 'rb') as f:
        dll, jobs = pickle.load(f)
    fw, path = fwsim.FirmwareSim(dll), o1.Path8()
    results = []
    for ctrl, g, v, mu in jobs:
        _, log = s3.safe_run(fw, path, ctrl, g, v, mu)
        results.append(dict(key=(ctrl, float(v), float(mu)),
                            digest=s3.log_digest(log) if log is not None else None))
    with open(job_path + '.out', 'wb') as f:
        pickle.dump(results, f)


def run_determinism(dll, jobs, work):
    os.makedirs(work, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=work) as tmp:
        job = os.path.join(tmp, 'job.pkl')
        with open(job, 'wb') as f:
            pickle.dump((dll, jobs), f)
        result = subprocess.run([sys.executable, os.path.abspath(__file__), '--determinism-child', job],
                                capture_output=True,              # X5S-14: bytes, decoded below
                                env={**os.environ, 'PYTHONIOENCODING': 'utf-8'})
        if result.returncode != 0:
            raise s3.S03Stop(f'child process failed ({result.returncode}): '
                             f'{s3.child_text(result.stderr)[-2000:]}')
        with open(job + '.out', 'rb') as f:
            return pickle.load(f)


def determinism_rows(ctrl, tc, jobs, res, ga_rows):
    """Compare the selected candidate's attempt-1 GA rows and child results by (controller, v, mu).
    Return one output row per job and reasons for any key, count or hash mismatch (C3-46)."""
    why, rows = [], []
    if not isinstance(res, (list, tuple)):
        why.append(f'{ctrl}: the new process returned no result list')
        res = []
    if len(res) != len(jobs):
        why.append(f'{ctrl}: the new process returned {len(res)} results for {len(jobs)} runs')
    ga = {}
    for e in ga_rows:
        try:
            ga.setdefault((e['controller'], float(e['v']), float(e['mu'])), []).append(
                (e.get('log_sha256_full') or '', e.get('log_sha256') or ''))
        except (KeyError, TypeError, ValueError):
            why.append(f'{ctrl}: a GA evals row of the selected candidate has no numeric v, mu '
                       f'({e.get("v")!r}, {e.get("mu")!r})')
    want = Counter((c, float(v), float(mu)) for c, _, v, mu in jobs)
    for c, v, mu in sorted(ga.keys() - want.keys()):
        why.append(f'{c} v={v} mu={mu}: a GA evals row of the selected candidate outside the runs of '
                   f'the evaluation (extra row)')
    child = {}
    for r in res:
        key = r.get('key') if isinstance(r, dict) else None
        if (not isinstance(key, tuple) or len(key) != 3 or not isinstance(key[0], str)
                or not all(isinstance(x, float) and math.isfinite(x) for x in key[1:])):
            why.append(f'{ctrl}: a new-process result has no valid (controller, v, mu) key ({key!r})')
            continue
        child.setdefault(key, []).append(r.get('digest'))
    for c, v, mu in sorted(child.keys() - want.keys()):
        why.append(f'{c} v={v} mu={mu}: a new-process result outside the runs of the evaluation (extra row)')
    for c, _, v, mu in jobs:
        key = (c, float(v), float(mu))
        tag, refs, digs = f'{c} v={v} mu={mu}', ga.get(key, []), child.get(key, [])
        # X5S-14: a GA row with log_sha256_full is compared on the whole log (kep included, same DLL);
        # an older row without it on the bit-exact keys, as before
        full = len(refs) == 1 and bool(refs[0][0])
        ref, got = ((refs[0][0] if full else refs[0][1]) if len(refs) == 1 else ''), ''
        if want[key] != 1:
            why.append(f'{tag}: {want[key]} jobs with the same key, exactly one needed')
        if len(refs) != 1:
            why.append(f'{tag}: {len(refs)} GA evals rows (attempt 1) of the selected candidate, exactly one needed')
        elif not SHA_RE.fullmatch(ref):
            why.append(f'{tag}: the GA log_sha256 {ref!r} is not a SHA-256')
        if not digs:
            why.append(f'{tag}: no new-process result (missing row)')
        elif len(digs) != 1:
            why.append(f'{tag}: {len(digs)} new-process results, exactly one needed')
        else:
            dig = digs[0]
            try:
                got = (digest_sha_full(dig) if full else digest_sha(dig)) if dig else ''
            except (ValueError, TypeError, AttributeError) as exc:
                why.append(f'{tag}: the new-process log digest cannot be hashed ({exc})')
            else:
                if not SHA_RE.fullmatch(got):
                    why.append(f'{tag}: the new-process run has no log SHA-256 (no digest: the run failed)')
        both = want[key] == 1 and bool(SHA_RE.fullmatch(ref) and SHA_RE.fullmatch(got))
        if both and ref != got:
            why.append(f'{tag}: the log SHA-256 differ (GA {ref[:12]}, new process {got[:12]}): not the same '
                       f'run bit for bit')
        rows.append(dict(tool_check=tc, controller=c, v=v, mu=mu, ga_log_sha256=ref,
                         new_process_log_sha256=got, equal=both and ref == got,
                         so_sanh='toan_bo_log' if full else 'khoa_bit_exact',
                         chay_moi=bool(digs)))     # X5V3-8: a new-process run was made for this key (cost)
    return rows, why


def post(a):
    out = a.out
    lock = json.load(open(os.path.join(out, 'lock.yaml'), encoding='utf-8'))
    sel_p = os.path.join(out, 'selected.csv')
    sel_raw = open(sel_p, 'rb').read()          # C3-8: hashed now and again at the end of the checks
    sel = hil_rows(csv.DictReader(io.StringIO(sel_raw.decode('utf-8'), newline='')))
    attempts = {s['controller']: int(s.get('lan_thu', 1)) for s in sel}
    if len(attempts) != len(sel):
        sys.exit('selected.csv: duplicate send_to_HIL for the latest lan_thu')
    sel_sha = hashlib.sha256(sel_raw).hexdigest()
    sel_sha_lf = hashlib.sha256(sel_raw.replace(b'\r\n', b'\n')).hexdigest()
    evals = read_csv(os.path.join(out, 'evals.csv'))
    root = os.path.join(out, 'post_checks')
    snapshot = os.path.join(root, 'lan_thu_' + '_'.join(f'{c}_{attempts[c]}' for c in sorted(attempts)))
    pc = root if all(n == 1 for n in attempts.values()) else snapshot
    if os.path.isdir(pc) and os.listdir(pc):
        sys.exit(f'{pc} already holds data')
    common = lock.get('common')
    if not common:
        sys.exit(f'{out}/lock.yaml has no common block (written by this script version): run a new folder')
    check_s03_trial(common, 'post')             # S04 v6.7 9.6 (SL4-4): before anything under sealed/
    try:
        require_classify()                    # C3-25: nothing is simulated without classify()
    except s3.S03Stop as e:
        sys.exit(str(e))
    fp = fingerprint(a.dll, common['s03_run'], unsealed=common.get('unsealed', False))
    check_fingerprint(common, fp, 'post')                                               # S4C-2
    check_s03_source(s03_text(common['s03_run'], 'meta.yaml'), fp, a.dll, common['tool_check'],
                     common.get('s03_nguon_khac', False))    # C3-45
    tc = common['tool_check']
    os.makedirs(pc, exist_ok=True)
    t0 = time.time()
    fw, path = fwsim.FirmwareSim(a.dll), o1.Path8()
    det, sens, mu3, notes, plant_full = [], [], [], {}, {}
    det_checks = []
    cho_liam = []                       # S04 section 6: what Liam must see before HIL; the selected gains are kept
    for s in sel:
        ctrl = s['controller']
        if s.get('feasible') != 'true':
            notes[ctrl] = 'no send_to_HIL gains: ' + s.get('note', '')
            continue
        L = lock['controllers'][ctrl]
        g = {n: float(s[n]) for n in s3.FACTORS[ctrl]}          # read back from the file (section 6)
        ph = notes[f'{ctrl} pre_hil'] = pre_hil_check(ctrl, g)  # S04 v6.8 section 6
        if not ph['ok']:
            cho_liam.append(dict(controller=ctrl, check='pre_hil',
                                 reasons=ph['table_violations'] + ph['triangle_violations']))
        # S04 v6.8 section 6 (report only, never a reselection): rho >= 1, or rho not computable although
        # the set is inside the table, waits for Liam
        if ph['spectral_radius_state'] == mo_hinh_con.KHONG_ON_DINH:
            cho_liam.append(dict(controller=ctrl, check='spectral_radius',
                                 reasons=[f'spectral radius {ph["spectral_radius"]!r} >= 1: the linear sub-model '
                                          f'is not stable (tools/mo_hinh_con.py; S04 v6.8 section 6)']))
        elif ph['spectral_radius'] is None and ph['in_table']:
            cho_liam.append(dict(controller=ctrl, check='spectral_radius',
                                 reasons=[f'spectral radius not computable although the gains are inside the '
                                          f'range table: {ph["spectral_radius_note"]}']))
        mus, speeds = L['eval_mu'], L['speeds']
        jobs = [(ctrl, g, v, mu) for mu in mus for v in speeds]
        launch_reasons = []
        try:
            res = run_determinism(a.dll, jobs, os.path.join(pc, '_work'))
        except Exception as exc:               # launcher diagnostics can contain raw child stderr
            launch_reasons.append(f'{ctrl}: determinism worker failed ({type(exc).__name__})')
            res = []
        key = (s['ga_seed'], s['gen'], s['cand_id'])
        # X5V2-1: a GA record reused at a later level was scored at its own level (budget_level_nguon,
        # RX5-16); an older selected.csv without that column has budget_level only
        src_level = s.get('budget_level_nguon') or s.get('budget_level', '')
        ga_rows = [e for e in evals
                   if e['controller'] == ctrl and (e['ga_seed'], e['gen'], e['cand_id']) == key
                   and e.get('budget_level', '') == src_level
                   and e['attempt'] == '1']
        rows_, why = determinism_rows(ctrl, tc, jobs, res, ga_rows)     # C3-46: key by key
        why = launch_reasons + why
        det += rows_
        all_equal = not why
        det_checks.append(all_equal)
        notes[f'{ctrl} determinism'] = dict(all_equal=all_equal, n_runs=sum(r['chay_moi'] for r in rows_),   # X5V3-8: runs made
                                            n_runs_planned=len(jobs), reasons=why)
        if why:                             # C3-46: a determinism difference waits for Liam
            cho_liam.append(dict(controller=ctrl, check='determinism', reasons=why))
        for kind, factors in (('b0_factor', B0_FACTORS if ctrl == 'ADRC' else ()), ('r_factor', R_FACTORS)):
            rows = []
            for mu in mus:
                for v in speeds:
                    for k in factors:
                        res_, _, back, before, after = run_custom(fw, path, ctrl, g, v, mu, **{kind: k})
                        plant_full.setdefault(f'{ctrl} {kind}={k!r} mu={mu!r}', dict(before=before, after=after))
                        rows.append(dict(tool_check=tc, controller=ctrl, check=kind, v=v, mu=mu, **{kind: k},
                                         completed=res_['completed'], status=res_['status'],
                                         e_perp_max=res_['e_perp_max'], tv_duty=res_['tv_duty'],
                                         e_trk_max=res_['e_trk_max'], e_bao_max=res_['e_bao_max'],
                                         e_theta_cmd_max_deg=res_['e_theta_cmd_max_deg'],
                                         **{c: res_[c] for c in GATE_STATE_COLS},
                                         read_back=json.dumps(back), plant_changed=json.dumps(
                                             {x: (before[x], after[x]) for x in before if before[x] != after[x]})))
            for r in rows:
                nom = next(x for x in rows if x['v'] == r['v'] and x['mu'] == r['mu'] and x[kind] == 1.0)
                r['tv_duty_change_pct'] = 100.0 * (r['tv_duty'] - nom['tv_duty']) / nom['tv_duty'] if nom['tv_duty'] else ''
            if rows:
                sensitive, reasons = judge(rows, kind)
                notes[f'{ctrl} {kind}'] = dict(sensitive=sensitive, reasons=reasons)
                if sensitive:                 # S04 v6.8 section 6: a sensitive factor waits for Liam
                    cho_liam.append(dict(controller=ctrl, check=kind, reasons=reasons))
                sens += rows
        if len(mus) == 1:                       # section 6: the three mu when the GA used the middle one
            levels = lock['s03_mu_levels']
            for mu in levels:
                for v in speeds:
                    row, _ = s3.safe_run(fw, path, ctrl, g, v, mu)
                    mu3.append(dict(tool_check=tc, controller=ctrl, v=v, mu=mu,
                                    **{k: row.get(k, '') for k in EVAL_COLS + GATE_STATE_COLS if k in row}))
            warn = three_mu_findings(mu3, ctrl)
            if len(set(levels)) < 3:            # S4C-10: never an empty list for a check that was not done
                notes[f'{ctrl} three_mu'] = dict(
                    done=False, note=f'not applicable: the S03 run has the mu levels {levels} only; the three-mu '
                                     'check of S04 6 was NOT done', findings=warn)
            else:
                notes[f'{ctrl} three_mu'] = dict(done=True, findings=warn,
                                                 note='findings: runs not passing the gate; empty = every run has '
                                                      'status ok and G1-G5 dat (gate state columns)')
                if warn:                        # C3-8: a run not passing G1-G5 waits for Liam
                    cho_liam.append(dict(controller=ctrl, check='three_mu', reasons=warn))
    for row in itertools.chain(det, sens, mu3, cho_liam):
        row['lan_thu'] = attempts[row['controller']]
    write_rows(os.path.join(pc, 'determinism.csv'), det)
    write_rows(os.path.join(pc, 'sensitivity.csv'), sens)
    write_rows(os.path.join(pc, 'three_mu.csv'), mu3)
    with open(os.path.join(pc, 'plant_params.json'), 'w', encoding='utf-8') as f:     # S4C-8
        json.dump(dict(note='every attribute of the plant parameters used, before and after the change '
                            '(one entry per controller, check, factor and mu; the same for every speed)',
                       lan_thu=attempts, entries=plant_full), f, indent=1, default=str)
    work = os.path.join(pc, '_work')
    if os.path.isdir(work) and not os.listdir(work):
        os.rmdir(work)
    det_all_equal = all(det_checks) if det_checks else None
    def write_notes(status):
        # C3-8: post_trang_thai is 'dang_chay' while the checks run and 'hoan_tat' only after
        # selected.csv is re-hashed unchanged (the file gain_send compares); gain_send refuses a
        # notes.json that is not 'hoan_tat'
        with tempfile.NamedTemporaryFile('w', dir=root, delete=False, encoding='utf-8') as f:
            json.dump(dict(tool_check=tc, lan_thu=attempts, post_trang_thai=status, selected_sha256=sel_sha,
                           selected_sha256_lf=sel_sha_lf,
                            determinism_all_equal=det_all_equal, notes=notes,
                           cho_liam=cho_liam, cho_liam_note=CHO_LIAM_NOTE,
                           script=s3.git_state(os.path.join(HERE, '..')), dll_sha256=s3.sha256_file(a.dll),
                           criterion='B0_SENS/2026-11-05_run01: sensitive if completed changes, e_perp_max <= D '
                                     'changes, a G3, G4 or G5 state changes (gate state columns, S04 v6.2), or '
                                     'e_perp_max changes by more than 50 % of the factor-1.0 value; tv_duty change '
                                     'reported, not a criterion (S04 6, B8b-21); rank after the change not reported',
                           r_factors=R_FACTORS, b0_factors=B0_FACTORS), f, indent=1, default=str)
        if status == POST_DONE:
            os.makedirs(snapshot, exist_ok=True)
            with open(f.name, 'rb') as src, open(os.path.join(snapshot, 'notes.json'), 'xb') as dst:
                dst.write(src.read())
        os.replace(f.name, os.path.join(root, 'notes.json'))
    write_notes(POST_RUNNING)
    # X5S-16: the lan_thu of each controller, so RSM reports lan_thu 1 apart from later attempts
    log_phase(out, dict(phase='post', lan_thu=attempts, elapsed_s=round(time.time() - t0)))
    write_root_meta(out, a.dll, lock)
    if s3.sha256_file(sel_p) != sel_sha:                    # C3-8: the file gain_send would read changed
        sys.exit(f'{sel_p} changed while the post checks ran: post_checks/notes.json stays {POST_RUNNING!r}, '
                 f'no hand-over (C3-8)')
    write_notes(POST_DONE)                                  # C3-8: the LAST write of post
    print(f'post checks -> {pc}; tool_check {tc}; determinism equal: {det_all_equal}')
    for k, v in notes.items():
        print(f'  {k}: {v}')
    if any(c['check'] == 'pre_hil' for c in cho_liam):
        print('TELL LIAM before HIL: selected gains outside the range table or the LADRC triangle (S04 v6.8 '
              'section 6); no reselection')
    if any(c['check'] == 'spectral_radius' for c in cho_liam):
        print('TELL LIAM before HIL: the spectral radius of the linear sub-model is >= 1 or not computable '
              '(tools/mo_hinh_con.py; S04 v6.8 section 6; post_checks/notes.json cho_liam); no reselection')
    if any(c['check'] == 'three_mu' for c in cho_liam):
        print('TELL LIAM before HIL: the selected gains do not pass G1-G5 at a mu level of the three-mu check '
              '(S04 section 6; post_checks/notes.json cho_liam); no reselection')
    if any(c['check'] in ('b0_factor', 'r_factor') for c in cho_liam):
        print('TELL LIAM before HIL: the b0 / R sensitivity check reports a sensitive factor '
              '(S04 v6.8 section 6; post_checks/notes.json cho_liam); no reselection')
    if any(c['check'] == 'determinism' for c in cho_liam):
        print('TELL LIAM before HIL: a run of the determinism check did not reproduce the GA log SHA-256 '
              '(C3-46; post_checks/notes.json cho_liam); no reselection')
    return 2 if cho_liam else 0


def delay_steps(measured_ms):
    """S04 v6.8 section 6 (S03 v8.6 section 8 condition 12): (io_delay_ms values, rule text) of the loop-delay
    variant, in whole 1 ms steps (fwsim.simulate takes whole steps). measured_ms None (no measured bench loop
    delay yet): 1 and 2 ms. A measured delay within DELAY_INT_TOL of a whole number of ms: that number; else both
    the rounding down and the rounding up. Not finite or negative: refused."""
    if measured_ms is None:
        return list(DELAY_DEFAULT_MS), 'no measured bench loop delay: 1 and 2 ms (S04 v6.8 section 6)'
    x = float(measured_ms)
    if not math.isfinite(x) or x < 0:
        sys.exit(f'--io-delay-ms {measured_ms!r}: a finite delay >= 0 in ms')
    n = round(x)
    if abs(x - n) <= DELAY_INT_TOL:
        return [int(n)], f'measured {x!r} ms is a whole number of 1 ms steps (within {DELAY_INT_TOL} ms): {int(n)} ms'
    return [math.floor(x), math.ceil(x)], (f'measured {x!r} ms is not a whole number of 1 ms steps: both the rounding '
                                           f'down ({math.floor(x)} ms) and up ({math.ceil(x)} ms)')


def sens_after(a):
    """S04 v6.1 / v6.8 section 6, sensitivity check after selection, REPORT ONLY (never used to change or choose
    gains): the loop-delay variant and the four plant variants of PLANT_VARIANTS (S04 v6.1 section 6, RB-1).
    The send_to_HIL gains read back from selected.csv run at the GA speeds and mu with io_delay_ms = 0 and no
    plant variant (the GA condition: one baseline run per (controller, mu, v), used for BOTH tables), the values
    of delay_steps(--io-delay-ms) and each plant variant. Reported per run: completed, e_perp_max, the G3-G5
    values and the G1-G5 states of the gate (gate state columns), tv_duty; plant.csv adds plant_changed (JSON
    list of the changed plant keys). Output only in <out>/sens_after/ (delay.csv, plant.csv, plant_params.json,
    notes.json): phases.json, meta.yaml, lock.yaml and post_checks/ are not written, so the inputs the RSM
    comparison hashes (section 12) do not change."""
    out = a.out
    lock = json.load(open(os.path.join(out, 'lock.yaml'), encoding='utf-8'))
    lan_thu = getattr(a, 'lan_thu', None)       # S04 section 6: x* is lan_thu 1; None keeps the latest send
    sel = hil_rows(read_csv(os.path.join(out, 'selected.csv')), lan_thu)
    if lan_thu is not None:
        missing = sorted(set(lock['controllers']) - {s['controller'] for s in sel})
        if missing:
            sys.exit(f'--lan-thu {lan_thu}: no send_to_HIL row with that lan_thu for {missing} in selected.csv')
    d = os.path.join(out, SENS_AFTER_DIR)
    if os.path.isdir(d) and os.listdir(d):
        sys.exit(f'{d} already holds data')
    common = lock.get('common')
    if not common:
        sys.exit(f'{out}/lock.yaml has no common block (written by this script version): run a new folder')
    check_s03_trial(common, 'sens_after')       # S04 v6.7 9.6 (SL4-4): before anything under sealed/
    try:
        require_classify()                    # C3-25: nothing is simulated without classify()
    except s3.S03Stop as e:
        sys.exit(str(e))
    fp = fingerprint(a.dll, common['s03_run'], unsealed=common.get('unsealed', False))
    check_fingerprint(common, fp, 'sens_after')
    check_s03_source(s03_text(common['s03_run'], 'meta.yaml'), fp, a.dll, common['tool_check'],
                     common.get('s03_nguon_khac', False))    # C3-45
    measured = getattr(a, 'io_delay_ms', None)
    steps, rule = delay_steps(measured)
    tc = common['tool_check']
    os.makedirs(d, exist_ok=True)
    t0 = time.time()
    fw, path = fwsim.FirmwareSim(a.dll), o1.Path8()
    rows, prows, notes, entries = [], [], {}, {}
    for s in sel:                               # RB-1: every (eval mu, variant) of EVERY controller is
        ctrl = s['controller']                  # declared valid BEFORE the first simulation of any of them
        if s.get('feasible') != 'true':
            continue
        for mu in lock['controllers'][ctrl]['eval_mu']:
            for name in PLANT_VARIANTS:
                p = fwsim.plant_params(argparse.Namespace(ground='traction', mu=mu))
                before = plant_dump(p)
                nsub0 = fwsim.traction_nsub(p)
                rep = apply_plant_variant(p, name)            # a changed-key mismatch stops (S03Stop)
                entries[f'{ctrl} {name} mu={mu!r}'] = dict(before=before, after=plant_dump(p),
                                                           slip_nsub=[nsub0, fwsim.traction_nsub(p)], **rep)
    for s in sel:
        ctrl = s['controller']
        if s.get('feasible') != 'true':
            notes[ctrl] = 'no send_to_HIL gains: ' + s.get('note', '')
            continue
        L = lock['controllers'][ctrl]
        g = {n: float(s[n]) for n in s3.FACTORS[ctrl]}          # read back from the file (section 6)
        for mu in L['eval_mu']:
            for v in L['speeds']:
                base, _, _, _, _ = run_custom(fw, path, ctrl, g, v, mu, io_delay_ms=GA_IO_DELAY_MS)
                rows.append(dict(tool_check=tc, controller=ctrl, variant='io_delay_ms',
                                 io_delay_ms=GA_IO_DELAY_MS, baseline=True, v=v, mu=mu,
                                 **{c: base[c] for c in SENS_AFTER_COLS[7:]}))
                prows.append(dict(tool_check=tc, controller=ctrl, variant='baseline', baseline=True, v=v, mu=mu,
                                  **{c: base[c] for c in PLANT_SENS_COLS[6:-1]}, plant_changed='[]'))
                for k in [x for x in steps if x != GA_IO_DELAY_MS]:
                    res, _, _, _, _ = run_custom(fw, path, ctrl, g, v, mu, io_delay_ms=k)
                    rows.append(dict(tool_check=tc, controller=ctrl, variant='io_delay_ms', io_delay_ms=k,
                                     baseline=False, v=v, mu=mu,
                                     **{c: res[c] for c in SENS_AFTER_COLS[7:]}))
                for name in PLANT_VARIANTS:
                    res, _, _, before, after = run_custom(fw, path, ctrl, g, v, mu, plant_variant=name)
                    prows.append(dict(tool_check=tc, controller=ctrl, variant=name, baseline=False, v=v, mu=mu,
                                      **{c: res[c] for c in PLANT_SENS_COLS[6:-1]},
                                      plant_changed=json.dumps(sorted(k for k in before
                                                                      if before[k] != after[k]))))
    write_rows(os.path.join(d, 'delay.csv'), rows, SENS_AFTER_COLS)
    write_rows(os.path.join(d, 'plant.csv'), prows, PLANT_SENS_COLS)
    with open(os.path.join(d, 'plant_params.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(note='every attribute of the plant parameters used, before and after the variant '
                            '(one entry per controller, variant and eval mu; the same for every speed); '
                            'slip_nsub = [before, after] of fwsim.traction_nsub',
                       definitions=PLANT_VARIANTS_DEFS, entries=entries), f, indent=1, default=str)
    with open(os.path.join(d, 'notes.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(tool_check=tc, report_only=True, variant='io_delay_ms', measured_io_delay_ms=measured,
                       lan_thu_requested=lan_thu,
                       lan_thu_used={s['controller']: int(s.get('lan_thu') or 1) for s in sel},
                       io_delay_ms_run=steps, rule=rule, baseline_io_delay_ms=GA_IO_DELAY_MS,
                       variants=['io_delay_ms'] + list(PLANT_VARIANTS), plant_variants=PLANT_VARIANTS_DEFS,
                       plant_basis=PLANT_BASIS,
                       when='after the seal is opened (S04 section 6); report only; the script cannot check '
                            'the seal',
                       notes=notes, elapsed_s=round(time.time() - t0), script=s3.git_state(os.path.join(HERE, '..')),
                       dll_sha256=s3.sha256_file(a.dll)), f, indent=1, default=str)
    print(f'sensitivity after selection (report only) -> {d}; io_delay_ms {steps} ({rule}), plant variants '
          f'{PLANT_VARIANTS}; tool_check {tc}')
    return 0


# ── main ─────────────────────────────────────────────────────────────────────────────

def stop_clamp(a, reason, elapsed_s=0, lock=None):
    """Record the clamp failure under sealed/ and close the GA phase without a selection."""
    ctrl = 'PID'  # check_attempt_clamp and the missing-channel guard both concern PID
    rel = f'sealed/{a.phase}/{ctrl}/stop.json'
    path = os.path.join(a.out, *rel.split('/'))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(dict(phase=a.phase, controller=ctrl, stop=str(reason)), f, indent=1)
    log_phase(a.out, dict(phase=a.phase, controller=ctrl, jobs=a.jobs, machine=a.machine, status='stopped',
                          elapsed_s=elapsed_s, stop_file=rel))
    if lock is not None:
        write_root_meta(a.out, a.dll, lock)
    print(f'STOP: {ctrl} clamp check failed during {a.phase}; see {rel}')
    return 2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--phase', required=True, choices=('trial', 'main', 'retry_hil', 'post', 'sens_after', 'doi_chung_s3'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--controller', choices=s3.CONTROLLERS,
                    help='controller for trial or retry_hil. Main runs the locked controllers in PID, ADRC order')
    ap.add_argument('--failed-attempt', type=int, help='retry_hil: lan_thu that failed on HIL or vehicle')
    ap.add_argument('--s03', help='S03 run folder (meta.yaml, levels.csv, sealed/levels_sangloc.csv, '
                                  'sealed/design.csv, sealed/runs.csv)')
    ap.add_argument('--s03-unsealed', action='store_true',
                    help='campaign A has ended (L56): the S03 results may be read for the mu rule')
    ap.add_argument('--s03-nguon-khac', action='store_true',
                    help='Liam 07/12: S04 is rerun on the kept S03 run although the S04 sources differ from the S03 '
                         'script commit (DLL, plant, O1, IMU still checked); the differing blobs are written to '
                         'lock.yaml / meta.yaml s03_source_diff and every later phase reads this from lock.yaml')
    ap.add_argument('--preconditions', help='JSON {condition: where checked} for the trial (S04 4.3)')
    ap.add_argument('--gate-speeds', type=float, nargs='+', default=None,
                    help='speeds still in the O1 gate (default: gate_speeds of the S03 meta.yaml)')
    ap.add_argument('--dll', default=os.path.join(HERE, 'build', 'fwsim.dll'))
    ap.add_argument('--jobs', type=int, default=s03_jobs.DEFAULT_JOBS,
                    help='worker processes for GA generations and hill neighbours (default: %(default)s)')
    ap.add_argument('--tool-check', action='store_true', help='tool test only, never main numbers')
    ap.add_argument('--t-s3-hours', type=float, help='scheduled hours for both random controls (B10)')
    ap.add_argument('--t-ga-hours', type=float, help='scheduled campaign machine hours, locked at trial')
    ap.add_argument('--pop', type=int, default=POP)
    ap.add_argument('--gen-base', type=int, default=GEN_BASE)
    ap.add_argument('--gen-max', type=int, default=GEN_MAX)
    ap.add_argument('--seeds', type=int, nargs='+', default=None, help='main phase GA seeds (default 1-5)')
    ap.add_argument('--io-delay-ms', type=float, default=None,
                    help='--phase sens_after only: measured loop delay of the HIL bench [ms] (S06); not a whole '
                         'number: both the rounding down and up are run; not given: 1 and 2 ms (S04 v6.8 section 6)')
    ap.add_argument('--lan-thu', type=int, default=None,
                    help='--phase sens_after only: run the send_to_HIL row with this lan_thu (1 = the GA solution '
                         'x* of S04 section 6); not given: the latest lan_thu of each controller (as before)')
    a = ap.parse_args()
    if a.lan_thu is not None and (a.phase != 'sens_after' or a.lan_thu < 1):
        ap.error('--lan-thu belongs to --phase sens_after and must be >= 1')
    if a.jobs < 1:
        ap.error('--jobs must be >= 1')
    if a.phase == 'retry_hil' and (not a.controller or not a.failed_attempt or a.failed_attempt < 1):
        ap.error('retry_hil requires --controller and a positive --failed-attempt')
    if a.failed_attempt is not None and a.phase != 'retry_hil':
        ap.error('--failed-attempt belongs to --phase retry_hil')
    if a.io_delay_ms is not None and a.phase != 'sens_after':
        sys.exit('--io-delay-ms only with --phase sens_after: the GA, its trial and the post checks run with '
                 f'io_delay_ms = 0, slip_omega_s = {GA_SLIP_OMEGA_S} and slip_nsub = {GA_SLIP_NSUB} '
                 '(S04 v6.14 section 6; S03 v8.12 section 8 condition 12)')
    if a.phase == 'doi_chung_s3':
        return random_control(a)
    if a.phase in ('post', 'retry_hil'):
        from panel_proto import _FileLock
        with _FileLock(os.path.join(a.out, '.hil_attempt.lock')):
            publish_pending_retry(a.out)
            return post(a) if a.phase == 'post' else retry_hil(a)
    if a.phase == 'sens_after':
        return sens_after(a)
    if not a.s03 or (a.phase == 'trial' and not a.controller):
        sys.exit('--s03 is required for trial and main, and --controller for trial')
    if not a.tool_check and (a.pop, a.gen_base, a.gen_max) != (POP, GEN_BASE, GEN_MAX):
        sys.exit(f'budget is locked by S04 4.3 (pop {POP}, {GEN_BASE} / {GEN_MAX} generations); --tool-check to change it')
    if not a.tool_check and a.seeds not in (None, list(SEEDS)):
        sys.exit('S04 4.2: GA seeds 1-5; --tool-check to change them')
    if a.seeds and len(set(a.seeds)) != len(a.seeds):                         # S4C-13
        sys.exit(f'--seeds has a repeated seed: {a.seeds}')
    if not a.tool_check and a.gate_speeds:                                     # S4C-3
        sys.exit('S04 3 / S03 8: the gate speeds are those of the S03 run; a new gate needs a new S03 run '
                 '(--gate-speeds only with --tool-check)')
    if a.gen_base > a.gen_max or a.gen_base < 1:
        sys.exit('--gen-base must be in 1 .. --gen-max')
    s03_meta = s03_text(a.s03, 'meta.yaml')                     # C3-44: the guarded reader
    if s03_meta is None:
        sys.exit(f'{a.s03}/meta.yaml missing')
    s03_trial = s03_is_trial(s03_meta, a.s03)                   # C3-44: exactly the bool
    if a.tool_check and not s03_trial:               # S04 v6.7 9.6 (SL4-4): BEFORE anything under sealed/
        sys.exit(f'--tool-check takes an S03 --trial run; {a.s03} is not one (trial: true): nothing under '
                 f'sealed/ is read for a tool check')
    s03_mu = [float(m) for m in meta_value(s03_meta, 'mu_levels')]
    if meta_value(s03_meta, 'status') != 'ran to the end':
        sys.exit(f'S03 run {a.s03} did not run to the end')
    if not a.tool_check:
        if s03_trial or len(s03_mu) != 3:
            sys.exit('S04 needs the main S03 run (three mu levels, not --trial); --tool-check for a tool test')
        if not a.s03_unsealed:
            sys.exit('L56: the mu rule reads sealed/runs.csv of S03; give --s03-unsealed only after campaign A ended')
    gate_all = [float(v) for v in meta_value(s03_meta, 'gate_speeds')]
    gate = [v for v in s3.SPEEDS if any(math.isclose(v, g) for g in (a.gate_speeds or gate_all))]
    if not gate or (a.gate_speeds and len(gate) != len(a.gate_speeds)):
        sys.exit(f'--gate-speeds must be a non-empty subset of {list(s3.SPEEDS)}')
    if any(not any(math.isclose(v, g) for g in gate_all) for v in gate):
        sys.exit(f'a gate speed is not in the S03 gate {gate_all}: the S03 levels were not set for it')
    try:
        require_classify()                    # C3-25: nothing is simulated without classify(); before read_domain,
    except s3.S03Stop as e:                   # which reads the W nodes through gain_table (S04 v6.10 2)
        sys.exit(str(e))
    mu_mid = s03_mu[len(s03_mu) // 2]
    lock_path = os.path.join(a.out, 'lock.yaml')
    controllers = [a.controller]
    if a.phase == 'main':
        if not os.path.isfile(lock_path):
            sys.exit(f'{lock_path} missing: run --phase trial first (S04 4.3)')
        with open(lock_path, encoding='utf-8') as f:
            lock = json.load(f)
        controllers = [c for c in s3.CONTROLLERS if c in lock['controllers']]
        if a.controller and a.controller not in controllers:
            sys.exit(f'{lock_path} does not lock {a.controller}: run its trial first')
        if not controllers:
            sys.exit(f'{lock_path} holds no controller trial')
    domains = {ctrl: read_domain(a.s03, ctrl) for ctrl in controllers}
    a.machine = s03_jobs.machine_info(a.jobs)
    fw = fwsim.FirmwareSim(a.dll)
    if 'PID' in controllers and not getattr(fw, 'kep_cols', 0):
        return stop_clamp(a, 'the DLL has no kep channel (fwsim_kep_cols = 0): a DLL without the clamp export '
                             'of S03 v8.6 section 11 item 6 (c) cannot run S04; rebuild it')
    if fw.build_info.get('esp32', {}).get('dirty', True):
        print('WARNING: fwsim.dll was built from a dirty firmware tree; not usable as a main result')
    import pymoo
    t0 = time.time()

    unsealed = a.s03_unsealed and not a.tool_check
    fp = fingerprint(a.dll, a.s03, unsealed=unsealed)
    check_s03_sealed(fp, a.tool_check)            # S04 v6.7 section 8
    check_s03_ket_qua(a.s03, controllers if a.tool_check else list(s3.CONTROLLERS))
    check_s03_manifest(a.s03, fp)                                                # C3-41
    src_diff = check_s03_source(s03_meta, fp, a.dll, a.tool_check, a.s03_nguon_khac)   # S4C-2: the source the S03 run used

    if a.phase == 'trial':
        ctrl = a.controller
        dom = domains[ctrl]
        tdir = os.path.join(a.out, 'trial', ctrl)
        if os.path.isdir(tdir) and os.listdir(tdir):
            sys.exit(f'{tdir} already holds data: use a new folder')
        lock = json.load(open(lock_path, encoding='utf-8')) if os.path.isfile(lock_path) else dict(controllers={})
        if ctrl in lock['controllers']:
            sys.exit(f'{lock_path} already locks {ctrl}')
        common = lock.get('common')
        if lock['controllers'] and not common:
            sys.exit(f'{lock_path} has no common block (older script version): use a new folder')
        if common:                              # S4C-1, S4C-2: one mode and one source for the whole folder
            if common['tool_check'] != a.tool_check:
                sys.exit(f'{lock_path} was started with tool_check = {common["tool_check"]}; this trial has '
                         f'{a.tool_check}: a tool check and a main run never share a folder (S4C-1)')
            check_fingerprint(common, fp, 'trial')
        else:
            common = lock['common'] = dict(tool_check=a.tool_check, s03_run=os.path.abspath(a.s03), fingerprint=fp,
                                           s03_mu_levels=s03_mu, unsealed=bool(a.s03_unsealed and not a.tool_check),
                                           s03_source_diff=src_diff, s03_nguon_khac=bool(a.s03_nguon_khac))
        pre = {}
        if not a.tool_check:
            if not a.preconditions:
                sys.exit('S04 4.3: --preconditions <json> with ' + ', '.join(PRECONDITIONS))
            pre = json.load(open(a.preconditions, encoding='utf-8'))
            miss = [k for k in PRECONDITIONS if not (isinstance(pre.get(k), str) and pre[k].strip())]   # S4C-4
            if miss:
                sys.exit(f'S04 4.3: preconditions without "where checked" (a non-empty text): {miss}')
        if a.tool_check:
            decision, report = 'mid', dict(note='tool check: mu rule not applied, the S03 run has one mu level '
                                                 'or sealed/runs.csv is not read (L56)')
        else:
            decision, report = mu_rule(a.s03, ctrl, gate, s03_mu)
        eval_mu = [mu_mid] if decision == 'mid' else list(s03_mu)
        hours = a.t_ga_hours if a.t_ga_hours is not None else common.get('T_GA')
        if hours is None or not math.isfinite(hours) or hours <= 0:
            sys.exit('B4: --t-ga-hours must give the finite positive scheduled machine hours before level 0')
        s3_hours = a.t_s3_hours if a.t_s3_hours is not None else common.get('T_S3')
        if not a.tool_check and (not math.isfinite(s3_hours or 0.) or (s3_hours or 0.) <= 0):
            sys.exit('B10: --t-s3-hours must give the scheduled hours')
        if common.setdefault('T_S3', s3_hours) != s3_hours:
            sys.exit('T_S3 differs from the shared campaign lock')
        if common.setdefault('T_GA', hours) != hours:
            sys.exit('T_GA differs from the shared campaign lock')
        os.makedirs(tdir, exist_ok=True)
        L_new = dict(tool_check=a.tool_check, domain=dom, s03_run=os.path.abspath(a.s03), speeds=gate, eval_mu=eval_mu,
                     mu_decision=decision, mu_rule_report=report, pop=a.pop, gen_rule=dict(base=a.gen_base, multiplier=2), T_GA=hours,
                     seeds=list(a.seeds or SEEDS), preconditions=pre, n_gen=a.gen_base,
                     nguon_mien='W', ly_do=gain_table.TABLE_VERSION)                # nguon_mien, ly_do (S04 v6.7 9.6)
        # S4C-12: the root meta.yaml holds the locked items and the pymoo reading before the GA runs
        write_root_meta(a.out, a.dll, dict(lock, controllers=dict(lock['controllers'], **{ctrl: L_new})),
                        running=f'trial {ctrl}', machine=a.machine)
        work = os.path.join(tdir, '_work')
        ref = (D, HV_REF_F2)                    # S04 v6.8 section 4.2: fixed reference, the default gains do not run
        ev = Evaluator(fw, a.dll, ctrl, gate, eval_mu, work, jobs=a.jobs)
        history, hv_rows = [], []
        trial_start = time.monotonic()
        try:
            final, n_gen, _ = run_seed(ev, dom, SEEDS[0], a.pop, a.gen_base, ref, history, hv_rows)
        except ClampStop as e:
            return stop_clamp(a, e, round(time.time() - t0), lock)
        trial_s = time.monotonic() - trial_start
        feasible_final = any(p['feasible'] for p in final)
        check_eval_keys(ev.evals)                                             # S4C-13
        write_rows(os.path.join(tdir, 'history.csv'), history)
        write_rows(os.path.join(tdir, 'evals.csv'), ev.evals, EVAL_COLS)
        write_rows(os.path.join(tdir, 'hv.csv'), hv_rows)
        write_rows(os.path.join(tdir, 'pareto.csv'), pareto_rows(ctrl, {SEEDS[0]: final}), POP_COLS)
        write_rows(os.path.join(tdir, 'final_population.csv'), population_rows(ctrl, {SEEDS[0]: final}), POP_COLS)
        elapsed = time.time() - t0
        L_new.update(hv_ref=list(ref), trial_elapsed_s=trial_s, trial_runs=sum(r['attempt'] == 1 for r in ev.evals),
                     trial_generations=n_gen, trial_candidates=len(history), trial_feasible_final=feasible_final, stop=None)
        lock['controllers'][ctrl] = L_new
        lock.update(s03_mu_levels=s03_mu, rule=SELECTION_RULE, pymoo=pymoo.__version__)
        with open(lock_path, 'w', encoding='utf-8') as f:
            json.dump(lock, f, indent=1, default=str)
        write_meta(os.path.join(tdir, 'meta.yaml'), a, fw, ctrl, dict(
            phase='trial', elapsed_s=round(elapsed), generations=n_gen, extended=False, locked_n_gen=a.gen_base,
            mu_decision=decision, eval_mu=eval_mu, speeds=gate, pop=a.pop, seeds_locked=L_new['seeds'],
            gen_rule=L_new['gen_rule'], hv_ref=list(ref), preconditions=pre,
            n_ngoai_bang=ngoai_bang_counts(history, ctrl).get(SEEDS[0], 0)), pymoo, eval_mu)
        log_phase(a.out, dict(phase='trial', controller=ctrl, jobs=a.jobs, machine=a.machine, elapsed_s=round(elapsed)))
        write_root_meta(a.out, a.dll, lock)
        print(f'[{ctrl}] trial: {n_gen} generations, {len(history)} candidates, feasible at the end {feasible_final}; '
              f'locked n_gen {a.gen_base}; {round(elapsed)} s -> {tdir}')
        return 0

    # main phase
    common = lock.get('common')
    if not common:
        sys.exit(f'{lock_path} has no common block (older script version): use a new folder')
    if common['tool_check'] != a.tool_check:
        sys.exit('the lock and this run differ in --tool-check')
    check_fingerprint(common, fp, 'main')
    for ctrl in controllers:
        check_main_lock(a, ctrl, lock['controllers'][ctrl], domains[ctrl], gate)
    if not a.tool_check and set(controllers) != set(s3.CONTROLLERS):
        sys.exit('B4: both controller trials are required to estimate levels 0 and 1 before the campaign')
    hours = common.get('T_GA')
    if not hours or not math.isfinite(hours) or hours <= 0 or any(
            lock['controllers'][ctrl].get('T_GA', hours) != hours for ctrl in controllers):
        sys.exit('T_GA must match the finite positive shared campaign lock')
    runs = []
    for ctrl in controllers:
        L = lock['controllers'][ctrl]
        ev = Evaluator(fw, a.dll, ctrl, L['speeds'], L['eval_mu'], os.path.join(a.out, '_work'), jobs=a.jobs)
        runs.append(ControllerBudget(ev, L, a.seeds or L['seeds']))
    # RX5-17 (S04 4.3): an interrupted main run leaves this mark; T_GA spent by it is not in
    # phases.json, so a new main run in the folder is refused (no fresh T_GA)
    mark = os.path.join(a.out, MAIN_RUNNING)
    if os.path.exists(mark):
        sys.exit(f'{mark}: a main run in {a.out} was interrupted; its T_GA is spent and not recorded: '
                 'use a new folder (S04 4.3)')
    def start_mark():                   # X5V2-7: written once the T_GA preflight accepts, right before level 0
        with open(mark, 'x', encoding='utf-8') as f:
            json.dump(dict(controllers=controllers, started=time.strftime('%Y-%m-%d %H:%M:%S')), f)
    try:
        deadline = run_budget_campaign(runs, hours, a.out, on_start=start_mark)
        results = [finish_main(a, fw, pymoo, run, deadline) for run in runs]
        os.remove(mark)
    except ClampStop as e:
        return stop_clamp(a, e, round(time.time() - t0), lock)
    except s3.S03Stop as exc:
        sys.exit(str(exc))
    write_root_meta(a.out, a.dll, lock)
    w = os.path.join(a.out, '_work')
    if os.path.isdir(w) and not os.listdir(w):
        os.rmdir(w)
    return max(results)


def check_main_lock(a, ctrl, L, dom, gate):
    if L.get('stop'):
        sys.exit(f'{ctrl}: the trial stopped ({L["stop"]})')
    if L.get('tool_check') != a.tool_check:
        sys.exit('the lock and this run differ in --tool-check')
    if not a.tool_check:                        # S4C-1: the controller's own trial had the full lock
        miss = [k for k in PRECONDITIONS if not (isinstance(L['preconditions'].get(k), str)
                                                 and L['preconditions'][k].strip())]
        if miss or (L['pop'], L['gen_rule']['base'], L['n_gen']) != (POP, GEN_BASE, GEN_BASE) \
                or L['seeds'] != list(SEEDS):
            sys.exit(f'{ctrl}: lock.yaml does not hold the S04 4.2-4.3 budget, seeds and preconditions '
                     f'(missing {miss}): not a main-run lock')
    if dom != L['domain'] or gate != L['speeds'] or os.path.abspath(a.s03) != L['s03_run'] \
            or (L.get('nguon_mien'), L.get('ly_do')) != ('W', gain_table.TABLE_VERSION):
        sys.exit('the domain, its source, gate speeds or S03 run differ from lock.yaml (S04 7: locked before '
                 'the main runs)')
    if L['hv_ref'] != [D, HV_REF_F2]:
        sys.exit(f'{ctrl}: lock.yaml must use the S04 4.2 HV reference (D, {HV_REF_F2:g})')
    if os.path.isfile(os.path.join(a.out, f'history_{ctrl}.csv')):
        sys.exit(f'{a.out} already holds the main runs of {ctrl}')


def finish_main(a, fw, pymoo, run, deadline):
    ev, L, seeds = run.ev, run.lock, run.seeds
    dom, ctrl = L['domain'], ev.ctrl
    history, hv_rows = run.history, run.hv_rows
    finals, sel, stats = run.finals, run.selections, run.stats
    start = time.monotonic()
    stats['remaining_s'] = deadline - start
    steps = []
    try:
        if sel[-1]['feasible']:
            nodes = {axis['name']: axis['nodes'] for axis in dom}
            pareto = nondominated([p for pts in finals.values() for p in pts if p['feasible']])
            ch = hill_climb(ev, dom, nodes, pareto, history, steps, stats['budget_level'], deadline)
            stats['hill_stop'] = ch.get('hill_stop', 'theo_luat')
            sel[-1].update(hill_selection(dom, ch, stats['budget_level'], 1))
            print(f'[{ctrl}] {sel[-1]["hill_note"]}')
    finally:
        write_rows(os.path.join(a.out, f'leo_doi_{ctrl}.csv'), steps, HILL_COLS)
    errs = {level['budget_level']: level['seed_error_rates'] for level in run.levels}   # X5S-10
    hill_errs = hill_error_rate(ev.evals, ctrl)
    n_ngoai = ngoai_bang_counts(history, ctrl)
    check_eval_keys(ev.evals)                                                   # S4C-13
    for name, rows, cols in ((f'history_{ctrl}.csv', history, None), (f'evals_{ctrl}.csv', ev.evals, EVAL_COLS),
                             (f'hv_{ctrl}.csv', hv_rows, None), (f'pareto_{ctrl}.csv', pareto_rows(ctrl, finals), POP_COLS),
                             (f'final_population_{ctrl}.csv', population_rows(ctrl, finals), POP_COLS),
                             (f'selected_{ctrl}.csv', sel, None)):
        write_rows(os.path.join(a.out, name), rows, cols)
    merge_controllers(a.out)
    elapsed = sum(level['elapsed_s'] for level in run.levels) + (time.monotonic() - start)
    write_meta(os.path.join(a.out, f'meta_{ctrl}.yaml'), a, fw, ctrl, dict(
        phase='main', elapsed_s=round(elapsed), seeds=seeds, n_gen=L['n_gen'], pop=L['pop'], eval_mu=L['eval_mu'],
        speeds=L['speeds'], selection=stats, seed_error_rates=errs, n_ngoai_bang_per_seed=n_ngoai,
        seeds_over_10pct=[[lv, s] for lv, rates in errs.items() for s, e in rates.items() if e['over_10pct']],
        hill_error_rate=hill_errs), pymoo, L['eval_mu'])
    log_phase(a.out, dict(phase='main', controller=ctrl, jobs=a.jobs, machine=a.machine, elapsed_s=elapsed, seeds=seeds,
                          budget_level=stats['budget_level'], hill_candidates=sum(int(r['gen']) < 0 for r in history)))
    send = sel[-1]
    print(f'[{ctrl}] main: level {stats["budget_level"]}, {stats["budget_note"]}, '
          f'{len(seeds)} seeds, {stats["n_feasible_seeds"]} feasible, {round(elapsed)} s; '
          f'send_to_HIL: {"f1 %.4f f2 %.3f" % (send["f1"], send["f2"]) if send["feasible"] else send["note"]}')
    if any(e['over_10pct'] for rates in errs.values() for e in rates.values()):
        print('NOTE: a seed of a budget level has more than 10 % inconclusive, run_error or flagged runs (S04 3)')
    if hill_errs['over_10pct']:
        print('NOTE: the hill climb has more than 10 % inconclusive, run_error or flagged runs (S04 3, 5b)')
    print(f'[{ctrl}] ngoai_bang candidates (outside the LADRC triangle, not run) per seed: {n_ngoai}')
    return 0 if send['feasible'] else 2


def hill_selection(dom, chosen, level, attempt):
    # RX5-16: budget_level is the level used; the level of a reused GA record is kept apart
    return dict(lan_thu=attempt, budget_level=level, budget_level_nguon=chosen.get('budget_level', level),
                **{k: chosen[k] for k in ('ga_seed', 'gen', 'cand_id', 'f1', 'f2')},
                hill_stop=chosen.get('hill_stop', 'theo_luat'), hill_note=chosen.get('hill_note', ''),
                **edge_report(dom, chosen['xga']), **gain_cols(dom, chosen))


def append_retry_rows(out, stage, name, rows):
    """Append to an exact copy, including the original quoting and line endings."""
    path = os.path.join(stage, name)
    shutil.copyfile(os.path.join(out, name), path)
    with open(path, 'r+', newline='', encoding='utf-8') as f:
        header = f.readline()
        cols = next(csv.reader([header]))
        f.seek(0, os.SEEK_END)
        writer = csv.DictWriter(f, fieldnames=cols, lineterminator='\r\n' if header.endswith('\r\n') else '\n')
        writer.writerows({k: s3.fmt(row.get(k, '')) for k in cols} for row in rows)


def publish_pending_retry(out):
    """Finish a staged attempt after interruption. Publish the send row last."""
    pending = os.path.join(out, '_hil_pending')
    if os.path.isdir(pending):
        for name in ('history.csv', 'evals.csv', 'leo_doi.csv', 'phases.json', 'selected.csv'):
            src = os.path.join(pending, name)
            if os.path.isfile(src):
                os.replace(src, os.path.join(out, name))
        os.rmdir(pending)


MAIN_RUNNING = '_main_dang_chay.json'            # RX5-17: present while a main run is not finished
HIL_FAILED_FILE = 'hil_lan_thu_truot.json'     # X5S-1: tools/gain_send.py FAILED_FILE refuses these attempts


def record_failed_attempt(out, ctrl, attempt):
    """X5S-1 (S04 5b): record that lan_thu `attempt` of ctrl failed on HIL or the vehicle, before the retry
    searches, so gain_send refuses it even when no new candidate is found. Written atomically, kept forever."""
    path = os.path.join(out, HIL_FAILED_FILE)
    data = {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
    data[ctrl] = sorted(set(data.get(ctrl, [])) | {int(attempt)})
    with tempfile.NamedTemporaryFile('w', dir=out, delete=False, encoding='utf-8') as f:
        json.dump(data, f, indent=1, sort_keys=True)
    os.replace(f.name, path)


def three_mu_stop(out, ctrl, attempt):
    """F-X5-3: True when the LATEST finished post record lists a three_mu item of ctrl for ctrl's lan_thu
    `attempt` (cho_liam). The latest record is the root post_checks/notes.json; X5V4-1 (Sol round 4): when the
    root says the post is still running (a post stopped after writing its finished snapshot and before
    replacing the root), the snapshot of that same post (post_checks/lan_thu_<its attempts>) is read instead.
    X5V5-1: older snapshots are never read (a later post that checked ctrl again decides). No finished
    record of that attempt: False."""
    pc = os.path.join(out, 'post_checks')

    def load(path):
        try:
            with open(path, encoding='utf-8') as f:
                d = json.load(f)
        except (OSError, ValueError):
            return None
        return d if isinstance(d, dict) else None
    notes = load(os.path.join(pc, 'notes.json'))
    if notes is not None and notes.get('post_trang_thai') != POST_DONE:
        lt = notes.get('lan_thu')
        notes = (load(os.path.join(pc, 'lan_thu_' + '_'.join(f'{c}_{lt[c]}' for c in sorted(lt)), 'notes.json'))
                 if isinstance(lt, dict) and lt else None)
    if notes is None or notes.get('post_trang_thai') != POST_DONE:
        return False
    lt = notes.get('lan_thu')                   # an older record without lan_thu is of lan_thu 1
    if (str(lt.get(ctrl)) if isinstance(lt, dict) else '1') != str(attempt):
        return False
    return any(isinstance(c, dict) and c.get('controller') == ctrl and c.get('check') == 'three_mu'
               for c in notes.get('cho_liam') or [])


def retry_hil(a):
    out, ctrl = a.out, a.controller
    selected = read_csv(os.path.join(out, 'selected.csv'))
    sends = [r for r in selected if r['controller'] == ctrl and r['kind'] == 'send_to_HIL']
    if sorted(int(r.get('lan_thu', 1)) for r in sends) != list(range(1, a.failed_attempt + 1)):
        sys.exit(f'{ctrl}: --failed-attempt must identify the latest lan_thu in selected.csv')
    if any(r['feasible'] != 'true' for r in sends):
        sys.exit(f'{ctrl}: no feasible send_to_HIL to retry')
    # X5S-1 (Sol round 2), X5V3-4: the failure is a fact of the HIL or vehicle run; it is recorded before any
    # check of this retry (S03 meta.yaml, classify, fingerprint, DLL source) can stop it, so the old post
    # record is never sent again
    # Fable F-X5-3 (S05 4.5 steps 4, 5): a candidate whose post checks list three_mu of ctrl stops B; it is
    # not a HIL or vehicle failure, so no next candidate is searched (and no failure is recorded)
    if three_mu_stop(out, ctrl, a.failed_attempt):
        sys.exit(f'{ctrl}: lan_thu {a.failed_attempt} has a three_mu item in the latest finished post record '
                 '(post_checks/notes.json, or the snapshot of a post stopped mid-way): B stops (S05 4.5 step 5), no next candidate')
    record_failed_attempt(out, ctrl, a.failed_attempt)
    with open(os.path.join(out, 'lock.yaml'), encoding='utf-8') as f:     # X5V3-4: after the record
        lock = json.load(f)
    common = lock['common']
    if getattr(a, 's03_nguon_khac', False):     # Liam 07/12 (phuong an C): kept in lock.yaml for post / sens_after
        common['s03_nguon_khac'] = True
    margin = RETRY_G5_MARGIN_DEG.get(ctrl)
    if margin is None:
        sys.exit(f'RETRY_G5_MARGIN_DEG[{ctrl!r}] is not set (Liam 07/12: margin measured from HIL B 07/12 first)')
    check_s03_trial(common, 'retry_hil')
    require_classify()
    fp = fingerprint(a.dll, common['s03_run'], unsealed=common['unsealed'])
    scripts_diff = check_fingerprint(common, fp, 'main')
    check_s03_source(s03_text(common['s03_run'], 'meta.yaml'), fp, a.dll, common['tool_check'],
                     common.get('s03_nguon_khac', False))

    L = lock['controllers'][ctrl]
    dom = L['domain']
    names = s3.FACTORS[ctrl]
    nodes = {d['name']: d['nodes'] for d in dom}
    tried = {gain_key(r[n] for n in names) for r in sends}
    visited = tried.copy()
    prior = read_csv(os.path.join(out, 'leo_doi.csv'))
    starts = []
    for r in read_csv(os.path.join(out, f'pareto_{ctrl}.csv')):
        if r['feasible'] == 'true' and feasible_margin(r, margin):
            gains = json.loads(r['gains'])
            starts.append(_hill_point(dict(r, **dict(zip(names, gains))), dom))
    for r in prior:
        if r['controller'] != ctrl:
            continue
        if r['chosen'] == 'true':
            visited.add(gain_key(json.loads(r['start'])))
        if r['feasible'] == 'true' and feasible_margin(r, margin):
            starts.append(_hill_point(r, dom))
    start = select([p for p in starts if gain_key(p['x']) not in tried])
    if start is None:
        sys.exit(f'{ctrl}: all feasible candidates (G5 margin {margin} deg) have been tried')

    history = read_csv(os.path.join(out, 'history.csv'))
    ctrl_history = [r for r in history if r['controller'] == ctrl]
    n_old = len(ctrl_history)
    phases = _completed_phases(out)
    level = next(int(p['budget_level']) for p in phases if p['phase'] == 'main' and p['controller'] == ctrl)
    remaining = common['T_GA'] * 3600 - sum(p['elapsed_s'] for p in phases if p['phase'] in ('main', 'retry_hil'))
    t0 = time.monotonic()
    ev = Evaluator(fwsim.FirmwareSim(a.dll), a.dll, ctrl, L['speeds'], L['eval_mu'],
                   os.path.join(out, '_work'), jobs=a.jobs)
    attempt = a.failed_attempt + 1
    trace = []
    try:
        ch = hill_climb(ev, dom, nodes, [start], ctrl_history, trace, level, t0 + remaining,
                        lan_thu=attempt, visited=visited, anchor=True, g5_margin=margin)
    except ClampStop as exc:
        a.machine = s03_jobs.machine_info(a.jobs)
        return stop_clamp(a, exc, time.monotonic() - t0, lock)
    row = dict(kind='send_to_HIL', controller=ctrl, feasible=True, **hill_selection(dom, ch, level, attempt))
    phases.append(dict(phase='retry_hil', controller=ctrl, lan_thu=attempt, failed_attempt=a.failed_attempt,
                       jobs=a.jobs, elapsed_s=time.monotonic() - t0, ended=time.strftime('%Y-%m-%d %H:%M:%S'),
                       g5_margin_deg=margin, hill_band='start f1 + F1_TOL', scripts_diff=scripts_diff,
                       s03_nguon_khac=bool(common.get('s03_nguon_khac'))))
    with tempfile.TemporaryDirectory(dir=out) as work:
        stage = os.path.join(work, 'attempt')
        os.mkdir(stage)
        write_rows(os.path.join(stage, 'history.csv'), history + ctrl_history[n_old:])
        append_retry_rows(out, stage, 'evals.csv', ev.evals)
        append_retry_rows(out, stage, 'leo_doi.csv', trace)
        append_retry_rows(out, stage, 'selected.csv', [row])
        with open(os.path.join(stage, 'phases.json'), 'w', encoding='utf-8') as f:
            json.dump(phases, f, indent=1)
        os.rename(stage, os.path.join(out, '_hil_pending'))
    # SOL-LE2-1: the lock (s03_nguon_khac for post / sens_after) is replaced atomically BEFORE the attempt is
    # published, so a published attempt always has the flag in the lock
    tmp = os.path.join(out, 'lock.yaml.tmp')
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(lock, f, indent=1, default=str)
    os.replace(tmp, os.path.join(out, 'lock.yaml'))
    publish_pending_retry(out)
    write_root_meta(out, a.dll, lock)
    print(f'[{ctrl}] lan_thu {attempt} (G5 margin {margin} deg, band from the start f1): {ch["hill_note"]}')
    return 0


SELECTION_RULE = ('section 5: f1* = min f1; keep f1 <= f1* + 0.01 m; min f2, then f1, then gains lexicographic, '
                  'then seed; start on the union of the feasible non-dominated sets of the feasible seeds; '
                  'send_to_HIL is the section 5b hill winner for this lan_thu')


def budget_sufficient(selections, hv_rows, G, previous):
    """S04 §4.3 conditions 1–3 on one controller's completed level."""
    chosen = selections[-1]
    seeds = selections[:-1]
    if not seeds or not all(r['feasible'] for r in seeds) or not chosen['feasible'] or not previous or not previous['feasible']:
        return False
    traces = {}
    for row in hv_rows:
        traces.setdefault(row['ga_seed'], {})[row['gen']] = row['hv']
    for r in seeds:
        trace = traces.get(r['ga_seed'], {})
        ran = max(trace, default=0)
        quarter = 3 * ran // 4
        if not 1 <= ran <= G or quarter not in trace or trace[ran] <= 0:
            return False
        last = s3.exact(trace[ran])
        if abs(last - s3.exact(trace[quarter])) > s3.exact(HV_EXT_REL) * last:
            return False
    f1 = [s3.exact(r['f1']) for r in seeds]
    tol = s3.exact(F1_TOL)
    if max(f1) - min(f1) > tol:
        return False
    delta_f2 = abs(s3.exact(previous['f2']) - s3.exact(chosen['f2']))
    return (abs(s3.exact(previous['f1']) - s3.exact(chosen['f1'])) <= tol
            and delta_f2 <= s3.exact(0.2) * s3.exact(previous['f2']))


class ControllerBudget:
    """Measurements, GA evidence and latest completed selection for one controller."""

    def __init__(self, ev, lock, seeds):
        self.ev, self.lock, self.seeds = ev, lock, seeds
        self.history, self.hv_rows, self.levels = [], [], []
        self.finals, self.selections, self.stats = {}, [], {}
        self.measured_s = lock['trial_elapsed_s']
        gates_per_candidate = len(lock['speeds']) * len(lock['eval_mu'])
        self.base_runs = lock['pop'] * lock['n_gen'] * gates_per_candidate
        self.measured_runs = lock.get('trial_runs', self.base_runs)

    def estimate(self, level):
        # When every candidate was rejected before simulation, only elapsed time
        # per scheduled evaluation is available for the projection.
        runs = self.measured_runs or self.base_runs * (1 + len(self.seeds) * (2**level - 1))
        return self.measured_s / runs * self.base_runs * len(self.seeds) * 2**level

    def run_level(self, level, estimate, deadline):
        ev, lock = self.ev, self.lock
        dom, ref = lock['domain'], tuple(lock['hv_ref'])
        pop = lock['pop'] * 2 ** ((level + 1) // 2)
        G = lock['n_gen'] * 2 ** (level // 2)
        level_start = time.monotonic()
        finals, generations, visited = {}, [], []
        first_eval = len(ev.evals)
        generations_per_seed, candidates_per_seed = {}, {}
        for seed in self.seeds:
            before = len(visited)
            finals[seed], generations_per_seed[seed], _ = run_seed(ev, dom, seed, pop, G, ref, visited, generations)
            candidates_per_seed[seed] = len(visited) - before
        evals = ev.evals[first_eval:]
        for rows in (evals, generations, visited, *finals.values()):
            for row in rows:
                row['budget_level'] = level
        self.history.extend(visited)
        self.hv_rows.extend(generations)
        selections, stats = summarise(ev.ctrl, dom, finals)
        for row in selections:
            row['budget_level'] = level
        # X5S-10 (S04 v6.11 3, 4.3): the seed error rates of this level, fixed when the level ends,
        # from the GA runs of this level only (gen >= 0)
        errs = seed_error_rates([r for r in evals if int(r['gen']) >= 0], ev.ctrl, self.seeds)
        enough = level >= 1 and budget_sufficient(selections, generations, G, self.stats.get('union_pick'))
        end = time.monotonic()
        elapsed = end - level_start
        self.measured_s += elapsed
        self.measured_runs += sum(row['attempt'] == 1 for row in evals)
        self.levels.append(dict(budget_level=level, pop=pop, generations=G,
                                nominal_candidates=pop * G * len(self.seeds), actual_candidates=len(visited),
                                generations_per_seed=generations_per_seed, candidates_per_seed=candidates_per_seed,
                                n_feasible_seeds=stats['n_feasible_seeds'], union_pick=stats['union_pick'],
                                budget_sufficient=enough, estimated_s=estimate, elapsed_s=elapsed,
                                seed_error_rates=errs,
                                seeds_over_10pct=[s for s, e in errs.items() if e['over_10pct']],
                                overrun_s=max(0., elapsed - estimate),
                                t_ga_overrun_s=max(0., end - deadline)))
        stats.update(budget_level=level, pop=pop, generations=G, budget_sufficient=enough, levels=self.levels,
                     budget_note='đủ' if enough else 'ngân sách chưa đủ theo luật')
        self.finals, self.selections, self.stats = finals, selections, stats
        return enough


def run_budget_campaign(runs, hours, out, reserve_s=0, on_start=None):
    """Run complete levels in controller order. Return the shared deadline for §5b. on_start() runs once the
    preflight accepted, before level 0 (X5V2-7: a refused preflight spends no T_GA and leaves no mark)."""
    spent_s = sum(p['elapsed_s'] for p in _completed_phases(out) if p['phase'] == 'main')
    remaining = hours * 3600 - spent_s - reserve_s
    if 3 * sum(run.estimate(0) for run in runs) > remaining:
        raise s3.S03Stop('T_GA cannot cover levels 0 and 1: report to THESIS and Liam')
    if on_start is not None:
        on_start()
    deadline = time.monotonic() + remaining
    active = list(runs)
    for level in itertools.count():
        estimates = [run.estimate(level) for run in active]
        total = sum(estimates)
        if level >= 2 and total > deadline - time.monotonic():
            for run in active:
                run.stats['next_level_estimated_s'] = total
            break
        continuing = []
        for run, estimate in zip(active, estimates):
            if not run.run_level(level, estimate, deadline):
                continuing.append(run)
        if not continuing:
            break
        active = continuing
    return deadline


def budget_levels(ev, dom, lock, seeds, ref, history, hv_rows, out, reserve_s=0):
    """Single-controller entry point sharing the campaign level and admission rules."""
    inputs = dict(lock, domain=dom, hv_ref=ref)
    # Candidate-only evaluators have one timing unit per candidate.
    inputs.setdefault('speeds', getattr(ev, 'speeds', (None,)))
    inputs.setdefault('eval_mu', getattr(ev, 'mus', (None,)))
    run = ControllerBudget(ev, inputs, seeds)
    run.history, run.hv_rows = history, hv_rows
    deadline = run_budget_campaign([run], lock['T_GA'], out, reserve_s)
    run.stats['remaining_s'] = deadline - time.monotonic()
    return run.finals, run.selections, run.stats


def control_size(remaining_s, seconds_per_set):
    """B8. The estimates and the time left use the same units."""
    if not math.isfinite(seconds_per_set) or seconds_per_set <= 0:
        raise ValueError('S3 needs a positive measured estimate per gain set')
    return 10000 if 10000 * seconds_per_set <= remaining_s else 3000


def replay_hill(nodes, pareto, selected, hill=None):
    """§13 item 1: P from pareto.csv, the section 5 rule, then the lan_thu 1 steps of leo_doi.csv replayed
    on their recorded results; the result must be the lan_thu 1 send_to_HIL row (float32), else S03Stop.
    Returns (x*, the feasible hill nodes of lan_thu 1 in file order). hill None: no trace given (unit
    use, x* = the section 5 pick); a trace given (the rows of leo_doi.csv) must hold the lan_thu 1 steps
    (X5S-15)."""
    winner = select(list(pareto))
    if winner is None:
        raise s3.S03Stop('S3 needs a feasible GA winner')
    names = list(nodes)
    visited = {gain_key(winner['x'])}
    hill_points = []
    first_hill = (r for r in (hill or ()) if int(r.get('lan_thu', 1)) == 1)
    steps = [(step, list(records)) for step, records in itertools.groupby(first_hill, lambda r: int(r['step']))]
    # X5S-15 (S04 v6.11 13.1, 5b): the trace must hold every step from 1, a declared stop on the last
    # step only, and on each step the scored prefix of the W-node neighbours of the incumbent, in order
    if hill is not None and not steps:
        raise s3.S03Stop('hill replay: leo_doi.csv has no lan_thu 1 step')
    if [step for step, _ in steps] != list(range(1, len(steps) + 1)):
        raise s3.S03Stop('hill replay: the lan_thu 1 steps are not 1, 2, ... in order')
    for i, (step, records) in enumerate(steps):
        last = i == len(steps) - 1
        if any(gain_key(json.loads(r['start'])) != gain_key(winner['x']) for r in records):
            raise s3.S03Stop('hill replay: inconsistent incumbent')
        neighbors = list(hill_neighbors(names, nodes, winner['x']))
        stops = {r.get('stopped') or '' for r in records}
        counts = {str(r.get('n_scored')) for r in records}
        if len(stops) != 1 or len(counts) != 1:
            raise s3.S03Stop(f'hill replay: step {step} has mixed stopped / n_scored fields')
        stopped, n_scored = stops.pop(), int(counts.pop())
        if (stopped != '') != last or stopped not in ('', 'theo_luat', 'T_GA'):
            raise s3.S03Stop(f'hill replay: step {step} stop {stopped!r} (a stop is declared on the last '
                             'step only: theo_luat or T_GA)')
        scored = [r for r in records if r.get('factor')]
        if len(scored) != n_scored or n_scored > len(neighbors) or (not scored and len(records) != 1):
            raise s3.S03Stop(f'hill replay: step {step} records {len(scored)} neighbours, n_scored {n_scored}')
        # X5V2-6: a step with neighbours holds only the prefix rows (as hill_climb writes them); a step with
        # no neighbour holds one placeholder row, not feasible and not chosen
        if scored and len(records) != len(scored):
            raise s3.S03Stop(f'hill replay: step {step} has rows outside the scored neighbour prefix')
        if not scored and (records[0]['feasible'] in (True, 'true') or records[0]['chosen'] in (True, 'true')):
            raise s3.S03Stop(f'hill replay: step {step} placeholder row is feasible or chosen')
        if stopped != 'T_GA' and n_scored != len(neighbors):
            raise s3.S03Stop(f'hill replay: step {step} scored {n_scored} of {len(neighbors)} neighbours '
                             'without a T_GA stop')
        for r, (factor, x) in zip(scored, neighbors):
            if r['factor'] != factor or gain_key(float(r[n]) for n in names) != gain_key(x):
                raise s3.S03Stop(f'hill replay: step {step} is not the neighbour prefix of the incumbent')
        options = [winner]
        for r in records:
            if r['feasible'] not in (True, 'true'):
                continue
            x = [float(r[n]) for n in nodes]
            point = dict(x=x, ga_seed=int(r['ga_seed']), f1=float(r['f1']), f2=float(r['f2']), nguon='leo_doi')
            hill_points.append(point)
            if gain_key(x) not in visited:
                options.append(point)
        next_point = select(options, incumbent=winner)
        chosen = [r for r in records if r['chosen'] in (True, 'true')]
        if ([list(next_point['x'])] if next_point is not winner else []) != [[float(r[n]) for n in nodes] for r in chosen]:
            raise s3.S03Stop('hill replay: wrong chosen neighbour')
        if stopped == '' and next_point is winner or stopped == 'theo_luat' and next_point is not winner:
            raise s3.S03Stop(f'hill replay: step {step} stop {stopped!r} does not match its move')
        winner = next_point
        visited.add(gain_key(winner['x']))
    if gain_key(winner['x']) != gain_key(selected):
        raise s3.S03Stop('hill replay differs from selected.csv')
    return winner, hill_points


def union_select(pareto, new_points, x_star, ga_keys=None):
    """§13 item 6 (a), (c): the section 5 rule on P plus the new points, after dropping every new point with
    the seven float32 values of a point of P and keeping the first of the new points that coincide; ties
    broken on the float32 vector. Reports whether the chosen set is a point of P or a new point, whether it
    differs from x*, and for a new point whether the GA evaluated the same seven float32 values
    (history.csv): 'GA bo sot' only for a new point the GA never evaluated (SL1-4)."""
    front = [dict(p, nguon=p.get('nguon', 'P')) for p in pareto]
    pareto_keys = {gain_key(p['x']) for p in front}
    seen = set(pareto_keys)
    n_dropped = 0
    for p in new_points:
        key = gain_key(p['x'])
        if key in seen:
            n_dropped += 1
            continue
        seen.add(key)
        front.append(p)
    chosen = select(front, f32=True)
    if chosen is None:
        return dict(chosen=None, n_points=len(front), n_dropped_duplicates=n_dropped)
    key = gain_key(chosen['x'])
    new = key not in pareto_keys
    out = dict(chosen={k: chosen[k] for k in ('x', 'f1', 'f2', 'ga_seed')}, nguon=chosen.get('nguon', 'P'),
               diem_moi=new, khac_x_star=key != gain_key(x_star['x']), n_points=len(front),
               n_dropped_duplicates=n_dropped)
    if new and ga_keys is not None:
        out['ga_da_danh_gia'] = key in ga_keys
        out['ga_bo_sot'] = key not in ga_keys
    return out


def control_comparison(ev, nodes, U, pareto, selected, hill=None, *, replayed=None, ga_keys=None,
                       s1_threshold=None, screening=None):
    """§13: score each S3 row with the shared scoring path and compare it with x* (the lan_thu 1 send row).
    replayed: (x*, hill nodes) from replay_hill when the caller already replayed every controller (item 1).
    ga_keys: float32 vectors the GA evaluated (history.csv, gen >= 0), item 6. s1_threshold: dict(f1_min, tau)
    of the locked mode from khoa_S1.json, or None (item 6 b). screening: the feasible S1, S2, S2b sets of the
    locked mode inside [L, H] (item 6 c, [DE XUAT]), or None."""
    import s03_sangloc as sl
    winner, hill_points = replayed if replayed is not None else replay_hill(nodes, pareto, selected, hill)
    seed = 1 + max([p['ga_seed'] for p in list(pareto) + hill_points] + [winner['ga_seed']])
    bounds = sl.w_box(nodes)
    rows, s3_points = [], []
    x_key = gain_key(winner['x'])
    for j, u in enumerate(U, 1):
        g = sl.gains_of_row(ev.ctrl, u, nodes)
        s3.check_candidate(ev.ctrl, g, bounds)
        score_ = ev.candidate(g, seed, 0, j)
        # item 3: a run_error or a run with a penalty flag (both counted in n_run_error) is not classifiable;
        # an LADRC set outside the triangle (ngoai_bang, no run) is classifiable and infeasible.
        valid = score_['n_run_error'] == 0
        feasible = valid and all(score_[f'g{k}'] <= 0 for k in range(1, N_CONSTR + 1))
        event = False
        if feasible:
            z = dict(x=list(g.values()), ga_seed=seed, f1=score_['f1'], f2=score_['f2'], nguon='S3', row=j)
            if gain_key(z['x']) != x_key:      # item 4: x* first on ties at every step, float32 vector
                event = select([winner, z], incumbent=winner) is z
            s3_points.append(z)
        rows.append(dict(row=j, **g, **score_, classifiable=valid, feasible=feasible, event=event))
    n3 = sum(r['classifiable'] for r in rows)
    k3 = sum(r['event'] for r in rows)
    upper = -math.expm1(math.log(.05) / n3) if n3 and not k3 else None
    if not n3:
        statement = 'n3 = 0: không có phát biểu'
    elif k3:
        statement = f'k3 = {k3} trên n3 = {n3}: có bộ gain làm đổi nghiệm; không tính cận'
    else:
        statement = (f'n3 = {n3}, k3 = 0: với độ tin 95 %, xác suất để một bộ gain rút đều theo log trên hộp W '
                     f'(và phân loại được) làm đổi nghiệm được chọn nhỏ hơn {upper:.6g}')
    a_union = union_select(pareto, hill_points + s3_points, winner, ga_keys)
    report = dict(n=len(rows), n3=n3, k3=k3, n_unclassified=len(rows) - n3,
                  n_outside_triangle=sum(r['status'] == 'ngoai_bang' for r in rows),
                  n_feasible=sum(r['feasible'] for r in rows), upper95=upper, statement=statement,
                  events=[{k: r[k] for k in ('row', *nodes, 'f1', 'f2')} for r in rows if r['event']],
                  x_star=dict(x=winner['x'], f1=winner['f1'], f2=winner['f2']),
                  union_selected=a_union['chosen'], union_6a=a_union,
                  khoa_dong_mau=dict(ga_seed=seed, gen=0, cand_id='row of points_<controller>.csv (column row of evals_s3.csv)'))
    if s1_threshold is not None:                 # item 6 (b)
        f1_p = min(p['f1'] for p in pareto)
        report['s1_6b'] = dict(f1_min_S1=s1_threshold['f1_min'], tau=s1_threshold['tau'], f1_min_P=f1_p,
                               f1_min_P_minus_S1=f1_p - s1_threshold['f1_min'],
                               x_star_in_C=bool(winner['f1'] <= s1_threshold['f1_min'] + F1_TOL))
    else:
        report['s1_6b'] = None
    if screening is not None:                    # item 6 (c), [DE XUAT]: a direct comparison, no bound
        report['sangloc_6c'] = dict(union_select(pareto, [dict(p, ga_seed=seed) for p in screening], winner, ga_keys),
                                    de_xuat=True, n_screening_feasible_in_LH=len(screening))
    else:
        report['sangloc_6c'] = None
    return rows, report


def control_mode(L):
    """The locked mu mode of a controller in S03 screening terms (S03 §3.1b item 5): 'giua' when the mu rule
    kept the middle mu, else 'ba_mu'."""
    return 'giua' if L.get('mu_decision', 'mid' if len(L.get('eval_mu') or ()) == 1 else 'all') == 'mid' else 'ba_mu'


def control_inputs(out, s03_dir, ctrl, L, nodes, hashes):
    """§13 item 6 inputs of one controller: the float32 vectors the GA evaluated (history_<ctrl>.csv, gen >= 0),
    the locked-mode threshold of khoa_S1.json (6 b) and the feasible S1, S2, S2b sets of the locked mode
    inside [L, H] (6 c). A missing file gives None for its item. Every file read is hashed into hashes."""
    import s03_sangloc as sl
    names = list(nodes)
    ga_keys = None
    path = os.path.join(out, f'history_{ctrl}.csv')
    if os.path.isfile(path):
        hashes[f'history_{ctrl}.csv'] = s3.sha256_file(path)
        ga_keys = {gain_key(float(r[n]) for n in names) for r in read_csv(path) if int(r['gen']) >= 0}
    mode = control_mode(L)
    s1_threshold = None
    raw = s03_read(s03_dir, 'sealed/sangloc/khoa_S1.json')
    if raw is not None:
        hashes['s03:sealed/sangloc/khoa_S1.json'] = hashlib.sha256(raw).hexdigest()
        thr = (json.loads(raw.decode('utf-8')).get(ctrl) or {}).get('nguong', {}).get(mode)
        if thr is not None:
            s1_threshold = dict(f1_min=float(thr['f1_min']), tau=float(thr['tau']))
    screening = None
    # X5S-12 (S04 v6.11 13.6 c): the DOE/RSM box [L, H] of the locked sealed/levels_sangloc.csv, not W;
    # W (nodes) stays the box of the S3 sample and of the replay
    raw_lv = s03_read(s03_dir, 'sealed/levels_sangloc.csv')
    if raw_lv is not None:
        hashes['s03:sealed/levels_sangloc.csv'] = hashlib.sha256(raw_lv).hexdigest()
    box = {r['factor']: (_level(r, 'L', ctrl, r['factor']), _level(r, 'H', ctrl, r['factor']))
           for r in _domain_rows(s03_dir, ctrl)}
    for sample in SCREEN_SETS:
        rel_p, rel_s = f'sealed/sangloc/points_{sample}.csv', f'sealed/sangloc/score_{sample}.csv'
        raw_p, raw_s = s03_read(s03_dir, rel_p), s03_read(s03_dir, rel_s)
        if raw_p is None or raw_s is None:
            continue
        hashes['s03:' + rel_p] = hashlib.sha256(raw_p).hexdigest()
        hashes['s03:' + rel_s] = hashlib.sha256(raw_s).hexdigest()
        points = {r['row']: r for r in csv.DictReader(io.StringIO(raw_p.decode('utf-8'), newline=''))
                  if r['controller'] == ctrl}
        screening = screening or []
        for r in csv.DictReader(io.StringIO(raw_s.decode('utf-8'), newline='')):
            if r['controller'] != ctrl or r['che_do'] != mode or r['kha_thi'] != 'true':
                continue
            pt = points[r['row']]
            g = {name: float(pt[f'x{k + 1}']) for k, name in enumerate(s3.FACTORS[ctrl])}
            if not sl.in_box(g, box):
                continue
            screening.append(dict(x=[g[name] for name in names], f1=float(r['f1']), f2=float(r['f2']),
                                  nguon=f'{sample}:{r["row"]}'))
    return dict(ga_keys=ga_keys, s1_threshold=s1_threshold, screening=screening)


def selected_matches_post(raw, post_info):
    """X5S-13 (S04 v6.11 7, 13.1): the same two-form check as tools/gain_send: both hashes of the post
    checks must be SHA-256 strings and the selected.csv bytes must match the raw hash or, with CRLF
    normalised to LF, the LF hash (a checkout with other line endings passes; a missing hash refuses)."""
    want, want_lf = post_info.get('selected_sha256'), post_info.get('selected_sha256_lf')
    if raw is None or not all(isinstance(h, str) and re.fullmatch('[0-9a-f]{64}', h) for h in (want, want_lf)):
        return False
    return (hashlib.sha256(raw).hexdigest() == want
            or hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest() == want_lf)


def first_post_matches(out, raw, ctrl, latest):
    """X5V2-5 (S04 v6.11 13.1): §13 replays the lan_thu 1 solution of ctrl, so a finished post record of
    ctrl's lan_thu 1 must match these selected.csv bytes, or the part of them up to a line end (retry_hil
    only appends rows, append_retry_rows). Records: the latest post_checks/notes.json and the snapshots
    post_checks/lan_thu_*/notes.json; a record without lan_thu is of lan_thu 1 (older post)."""
    records = [latest]
    root = os.path.join(out, 'post_checks')
    for d in sorted(os.listdir(root)):
        p = os.path.join(root, d, 'notes.json')
        if not d.startswith('lan_thu_') or not os.path.isfile(p):
            continue
        try:
            with open(p, encoding='utf-8') as f:
                records.append(json.load(f))
        except (OSError, ValueError):
            continue
    ends = [i + 1 for i, b in enumerate(raw) if b == 0x0a] + ([len(raw)] if not raw.endswith(b'\n') else [])

    def first_only(part):
        # X5V3-5: the part the record signs holds exactly one feasible send row of ctrl, and it is lan_thu 1
        try:
            rows = list(csv.DictReader(io.StringIO(part.decode('utf-8'))))
        except (UnicodeDecodeError, csv.Error):
            return False
        sends = [r for r in rows if r.get('kind') == 'send_to_HIL' and r.get('controller') == ctrl]
        return (len(sends) == 1 and sends[0].get('feasible') == 'true'
                and str(sends[0].get('lan_thu') or '1') == '1')
    for rec in records:
        if not isinstance(rec, dict) or rec.get('post_trang_thai') != POST_DONE:
            continue
        lt = rec.get('lan_thu')            # X5V3-5: a record with a lan_thu map names ctrl's attempt 1 explicitly
        if lt is not None and (not isinstance(lt, dict) or str(lt.get(ctrl)) != '1'):
            continue
        if any(selected_matches_post(raw[:e], rec) and first_only(raw[:e]) for e in ends):
            return True
    return False


def random_control(a):
    """S04 §13, after committed GA selection and post checks, before RSM."""
    import s03_sangloc as sl
    root = os.path.join(a.out, 'doi_chung_s3')
    if os.path.exists(root) or os.path.exists(os.path.join(a.out, 'rsm')):
        sys.exit('§13: S3 already exists or RSM has started')
    with open(os.path.join(a.out, 'lock.yaml'), encoding='utf-8') as f:
        lock = json.load(f)
    common = lock['common']
    check_s03_trial(common, 'S3')
    with open(os.path.join(a.out, 'post_checks', 'notes.json'), encoding='utf-8') as f:
        post_info = json.load(f)
    if post_info.get('post_trang_thai') != POST_DONE:
        sys.exit('§13: post checks incomplete')
    fp = fingerprint(a.dll, common['s03_run'], unsealed=common['unsealed'])
    check_fingerprint(common, fp, 'main')
    ref = subprocess.check_output(['git', '-C', a.out, 'rev-parse', 'HEAD'], text=True).strip()
    hashes, inputs, raws = {}, {}, {}
    for name in ('pareto.csv', 'selected.csv', 'leo_doi.csv'):
        raw = s03_read(a.out, name)
        blob = subprocess.check_output(['git', '-C', a.out, 'show', f'{ref}:./{name}'])
        if raw is None or raw.replace(b'\r\n', b'\n') != blob.replace(b'\r\n', b'\n'):
            sys.exit(f'§13: {name} differs from commit {ref}')
        raws[name] = raw
        hashes[name] = hashlib.sha256(raw).hexdigest()
        inputs[name] = list(csv.DictReader(io.StringIO(raw.decode('utf-8'))))
    # X5S-13, X5V2-5: the post hashes are compared on the very bytes compared with the commit and parsed
    if not selected_matches_post(raws['selected.csv'], post_info):
        sys.exit('§13: selected.csv differs from post checks')
    record = fp['so_goc']
    path = os.path.abspath(os.path.join(HERE, '..', record['file']))
    raw = s03_read(*os.path.split(path), closed_dirs=('sealed_test',))
    if hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest() != record['sha256_lf']:
        sys.exit('§13: changed root number file')
    U = sl.parse_screen_u(raw.decode('utf-8'))['S3']
    fw = fwsim.FirmwareSim(a.dll)
    seconds_per_pair = sum(L['trial_elapsed_s'] / (L['pop'] * L['n_gen']) for L in lock['controllers'].values())
    n = control_size(common['T_S3'] * 3600, seconds_per_pair)
    report = dict(n=n, T_S3_h=common['T_S3'], seconds_per_row_est=seconds_per_pair)
    # Item 1: every controller is replayed before the first gain set of S3 runs.
    plans = {}
    for ctrl, L in lock['controllers'].items():
        sel = [r for r in hil_rows(inputs['selected.csv'], 1) if r['controller'] == ctrl]
        if len(sel) > 1:
            sys.exit(f'§13: duplicate send_to_HIL for {ctrl} lan_thu 1')
        if not sel or sel[0]['feasible'] != 'true':
            report[ctrl] = dict(note='không có x_GA')
            continue
        if not first_post_matches(a.out, raws['selected.csv'], ctrl, post_info):     # X5V2-5
            sys.exit(f'§13 {ctrl}: no finished post checks of lan_thu 1 match selected.csv')
        pareto = [dict(x=list(map(float, json.loads(r['gains']))), ga_seed=int(r['ga_seed']),
                       f1=float(r['f1']), f2=float(r['f2'])) for r in inputs['pareto.csv']
                  if r['controller'] == ctrl and r['feasible'] == 'true']
        nodes = {axis['name']: axis['nodes'] for axis in read_domain(common['s03_run'], ctrl)}
        x_send = [float(sel[0][name]) for name in nodes]
        hill = [r for r in inputs['leo_doi.csv'] if r['controller'] == ctrl]
        try:
            replayed = replay_hill(nodes, pareto, x_send, hill)
        except s3.S03Stop as exc:
            sys.exit(f'§13 {ctrl}: {exc}')
        plans[ctrl] = (L, nodes, pareto, x_send, replayed)
    extra = {}
    for ctrl, (L, nodes, pareto, x_send, replayed) in plans.items():
        extra[ctrl] = control_inputs(a.out, common['s03_run'], ctrl, L, nodes, hashes)
    start = time.monotonic()
    wall_start = time.time()           # KS-14 (S05 3.2 B-chung, Liam 30/11 at CODE): wall-clock ends of S3
    with tempfile.TemporaryDirectory(dir=a.out) as work:
        output = os.path.join(work, 'result')
        os.mkdir(output)
        s3_evals = []
        for ctrl, (L, nodes, pareto, x_send, replayed) in plans.items():
            ev = Evaluator(fw, a.dll, ctrl, L['speeds'], L['eval_mu'], work)
            t_ctrl, w_ctrl = time.monotonic(), time.time()
            rows, report[ctrl] = control_comparison(ev, nodes, U[:n], pareto, x_send, replayed=replayed,
                                                    **extra[ctrl])
            # X5S-15 (S04 v6.11 8, 13.8): first-attempt runs, diagnosis reruns and machine seconds per controller
            report[ctrl]['n_runs_actual'] = sum(int(e['attempt']) == 1 for e in ev.evals)
            report[ctrl]['n_chay_lai_chan_doan'] = sum(int(e['attempt']) != 1 for e in ev.evals)
            report[ctrl]['giay_may'] = time.monotonic() - t_ctrl
            report[ctrl]['moc_bat_dau'], report[ctrl]['moc_ket_thuc'] = sl._stamp(w_ctrl), sl._stamp()
            report[ctrl]['che_do_mu'] = control_mode(L)
            write_rows(os.path.join(output, f'points_{ctrl}.csv'), rows)
            # X5S-15 (Sol round 2, S04 v6.11 8): every S3 run in one evals_s3.csv, the columns of evals.csv
            # and 'row' (the row of points_<controller>.csv = cand_id): key (controller, row, v, mu, attempt)
            s3_evals += [dict(row=e['cand_id'], **e) for e in ev.evals]
        write_rows(os.path.join(output, 'evals_s3.csv'), s3_evals, ['row'] + EVAL_COLS)
        if len(plans) == 2 and all(report[c]['upper95'] is not None for c in plans):
            report['both'] = 'phát biểu cho cả hai controller cùng lúc: độ tin ít nhất 90 %'
        report['elapsed_s'] = time.monotonic() - start
        report['moc_bat_dau'], report['moc_ket_thuc'] = sl._stamp(wall_start), sl._stamp()
        report['machine_hours'] = report['elapsed_s'] / 3600
        with open(os.path.join(output, 'notes.json'), 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2, ensure_ascii=False)
        manifest = dict(commit=ref, inputs=hashes, source=record, files={
            n: s3.sha256_file(os.path.join(output, n)) for n in os.listdir(output)})
        with open(os.path.join(output, 'manifest.json'), 'w', encoding='utf-8') as f:
            json.dump(manifest, f, indent=2)
        os.rename(output, root)
    return 0


def _completed_phases(out):
    path = os.path.join(out, 'phases.json')
    if not os.path.isfile(path):
        return []
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def hill_neighbors(names, nodes, x):
    """Visit the closest distinct firmware node on either side, in S03 factor order."""
    for i, name in enumerate(names):
        ns = nodes[name]
        value = gain_table._f32(x[i])
        lower = bisect.bisect_left(ns, value, key=gain_table._f32) - 1
        upper = bisect.bisect_right(ns, value, key=gain_table._f32)
        for j in (lower, upper):
            if 0 <= j < len(ns):
                yield name, [*x[:i], ns[j], *x[i + 1:]]


def _init_hill_worker(dll, ctrl, speeds, mus, work):
    global _hill_ev
    _hill_ev = Evaluator(fwsim.FirmwareSim(dll), dll, ctrl, speeds, mus, work)


def _timed_candidate(ev, task):
    gains, seed, gen, cand, deadline = task
    if time.monotonic() >= deadline:
        return None, None, []
    first = len(ev.evals)
    score_ = ev.candidate(gains, seed, gen, cand)
    return time.monotonic(), score_, ev.evals[first:]


def _hill_worker(task):
    _hill_ev.evals.clear()
    return _timed_candidate(_hill_ev, task)


def _hill_point(rec, dom):
    x = [float(rec[d['name']]) for d in dom]
    xga = [math.log(v) if d['scale'] == 'log' else v for d, v in zip(dom, x)]
    return dict(x=x, xga=xga, f1=float(rec['f1']), f2=float(rec['f2']),
                ga_seed=int(rec['ga_seed']), gen=int(rec['gen']), cand_id=int(rec['cand_id']),
                budget_level=int(rec['budget_level']),
                **{f'g{k}': float(rec[f'g{k}']) for k in range(1, N_CONSTR + 1)})


def _score_hill_neighbors(ev, dom, neighbors, cache, seed, gen, level, deadline, ordered, history):
    names = s3.FACTORS[ev.ctrl]
    tasks = [(dict(zip(names, x)), seed, gen, i, deadline) for i, (_, x) in enumerate(neighbors)
             if gain_key(x) not in cache]
    finished = {}
    if not tasks or time.monotonic() >= deadline:
        return finished
    results = (ordered(_hill_worker, tasks) if ordered else (_timed_candidate(ev, task) for task in tasks))
    for (g, _, _, i, _), (end, score_, evals) in zip(tasks, results, strict=True):
        if end is None:
            continue
        for row in evals:
            row['budget_level'] = level
        if ordered:
            ev.evals.extend(evals)
        coded = {'x_' + n: math.log(g[n]) if d['scale'] == 'log' else g[n] for n, d in zip(names, dom)}
        rec = dict(controller=ev.ctrl, budget_level=level, ga_seed=seed, gen=gen, cand_id=i,
                   **g, **coded, **score_, hill_accepted=False)
        # Keep the cost and evaluation ID of speculative work, even beyond the accepted prefix.
        history.append(rec)
        finished[i] = end, rec
    return finished


def in_hill_band(f1, anchor_f1):
    """Liam 07/12 (HIL B 07/12, run06 leo_doi.csv: the band taken from the point standing at each step let
    f1 drift 1.68 -> 3.52 cm and G5 6.65 -> 7.11 in 12 steps): a hill neighbour is an option only when its f1
    is within F1_TOL of the f1 of the point the climb STARTED from (binary64, no epsilon, as select())."""
    return float(f1) <= float(anchor_f1) + F1_TOL


def feasible_margin(rec, g5_margin=0.0):
    """g1..g4 <= 0 and G5 <= THETA_MAX_DEG - g5_margin (g5 = (G5 - THETA_MAX_DEG) / THETA_MAX_DEG as scored);
    g5_margin 0 is the GA feasibility (all g <= 0)."""
    return (all(float(rec[f'g{k}']) <= 0 for k in range(1, N_CONSTR))
            and float(rec['g5']) <= -float(g5_margin) / THETA_MAX_DEG)


def hill_climb(ev, dom, nodes, pareto, history, log_rows, level, deadline=math.inf, *, lan_thu=1, visited=(),
               anchor=False, g5_margin=0.0):
    """Apply §5b to the ordered prefix scored by the shared deadline. anchor False, g5_margin 0: the rule of
    lan_thu 1 (band from the current options, GA feasibility). retry_hil (Liam 07/12) passes anchor True: a
    neighbour is an option only within F1_TOL of the f1 of the hill START and the pick keeps that fixed band
    (select band_max), and g5_margin: feasible only when G5 <= THETA_MAX_DEG - g5_margin."""
    names = s3.FACTORS[ev.ctrl]
    current = select(pareto)
    anchor_f1 = float(current['f1'])
    band_max = anchor_f1 + F1_TOL if anchor else None
    seen = set(visited)
    cache = {}
    for r in history:
        if r.get('hill_accepted') not in (False, 'false'):
            cache[gain_key(r[n] for n in names)] = r
    for p in pareto:
        key = gain_key(p['x'])
        if key not in cache:
            cache[key] = dict(zip(names, p['x']), budget_level=p.get('budget_level', level),
                              **{k: p[k] for k in ('ga_seed', 'gen', 'cand_id', 'f1', 'f2',
                                                   'g1', 'g2', 'g3', 'g4', 'g5')})
    # Negative generations identify new hill evaluations across steps and HIL attempts.
    last_gen = min(0, min((int(r['gen']) for r in history), default=0))
    jobs = getattr(ev, 'jobs', 1)
    workers = (s03_jobs.pool(jobs, _init_hill_worker, (ev.dll, ev.ctrl, ev.speeds, ev.mus, ev.work))
               if jobs > 1 else nullcontext())
    with workers as ordered:
        for step in itertools.count(1):
            # X5S-11 (S04 v6.11 5b): the deadline is checked before a step is opened; a step opened
            # after T_GA takes no neighbour, even one already in the cache
            open_ok = time.monotonic() < deadline
            neighbors = list(hill_neighbors(names, nodes, current['x']))
            finished = _score_hill_neighbors(ev, dom, neighbors, cache, current['ga_seed'], last_gen - step,
                                             level, deadline, ordered, history)
            rows, options = [], [current]
            for cand, (factor, x) in enumerate(neighbors):
                if not open_ok:
                    break
                key = gain_key(x)
                rec = cache.get(key)
                if rec is None:
                    end, rec = finished.get(cand, (math.inf, None))
                    if rec is None or end > deadline:
                        break
                    rec['hill_accepted'] = True
                    cache[key] = rec
                    origin = 'chay_moi'
                else:
                    origin = 'GA' if int(rec['gen']) >= 0 else 'leo_doi'
                feasible = feasible_margin(rec, g5_margin)
                rows.append(dict(rec, factor=factor, origin=origin, feasible=feasible, visited=key in seen,
                                 chosen=False))
                if feasible and key not in seen and (not anchor or in_hill_band(rec['f1'], anchor_f1)):
                    options.append(dict(_hill_point(rec, dom), row=len(rows) - 1))
            chosen = select(options, incumbent=current, band_max=band_max)
            count = len(rows)
            if chosen is not current:
                rows[chosen['row']]['chosen'] = True
                seen.add(gain_key(current['x']))
            stopped = ''
            note = ''
            if count < len(neighbors) or not open_ok:
                stopped = 'T_GA'
                note = (f'leo đồi dừng vì T_GA ({count}/{len(neighbors)} lân cận đã chấm); '
                        'x* được luật §5 chọn trên điểm đang đứng và các lân cận đã chấm của bước cuối; '
                        'chưa chấm đủ lân cận')
            elif chosen is current:
                stopped = 'theo_luat'
                note = 'không lân cận nào chưa thăm được luật §5 chọn hơn x*'
            for row in rows or [dict(feasible=False, chosen=False, origin='', factor='')]:
                log_rows.append(dict(row, controller=ev.ctrl, step=step, lan_thu=lan_thu,
                                     start=json.dumps(current['x']), winner=json.dumps(chosen['x']),
                                     stopped=stopped, n_scored=count, hill_note=note))
            if stopped:
                return dict(chosen, hill_stop=stopped, hill_note=note)
            current = chosen


SOURCES = ('fwsim/s04_ga.py', 'fwsim/s03_doe.py', 'fwsim/o1_feasibility.py', 'fwsim/fwsim.py', 'fwsim/tune_ga.py',
           'rpi5/trajectory_pub.py', 'rpi5/imu_model.py', 'rpi5/plant_blob.py', 'tools/run_validity.py',
           'rpi5/data/imu_noise_replay_20hz.csv', 'rpi5/data/imu_noise_replay_100hz.csv',   # IMN-7: replay data
           'fwsim/o1_gate_eval.py', 'fwsim/o1_gate.py', 'tools/o1_lanes.py', 'rpi5/o1_tasks.py',   # g3-g5 (S04 v6.2)
           'tools/gain_table.py', 'fwsim/s03_v88.py', 'fwsim/s03_jobs.py', 'fwsim/s03_w.py')            # S04 v6.8 section 2: the candidate check
PYMOO_FILES = ('core/individual.py', 'core/survival.py', 'algorithms/moo/nsga2.py')     # PYMOO_CV refers to these


def pymoo_file_hashes():
    """S4C-18: SHA-256 of the installed pymoo files that PYMOO_CV cites, so the file:line can be re-checked."""
    import pymoo
    root = os.path.dirname(pymoo.__file__)
    return {n: s3.sha256_file(os.path.join(root, n)) for n in PYMOO_FILES}


def s03_lock_names(unsealed=False):
    """The S03 run files the fingerprint locks (the keys of fp['s03_files']): the public S03_PUBLIC_LOCK,
    the sealed S03_SEALED_LOCK, sealed/runs.csv only when unsealed (L56), and the out-of-range check
    file KIEM_FILE (S84-2: read_domain reads it)."""
    return S03_PUBLIC_LOCK + S03_SEALED_LOCK + (MU_FILES if unsealed else ()) + (KIEM_FILE,)


def fingerprint(dll, s03_dir, unsealed=False):
    """S4C-2: what must not change between the trial, the main runs and the post checks of one folder
    (S04 7): the DLL, the S03 files the domain and the mu rule come from (v6.6: kiem_ngoai_mien.csv too;
    v6.7 9.6: the four sealed files of S03_SEALED_LOCK and the root number file so_goc; sealed/runs.csv
    only with --s03-unsealed, L56; the root design.csv is not hashed, the sealed one is; C3-44: every S03
    file read through s03_read), the plant source blobs (L34), the Python sources the simulation, the
    scoring and the pre-HIL check import (C3-45: LOCKED_SOURCES, one list over every phase, so
    tools/mo_hinh_con.py and fwsim/s03_sangloc.py are locked at the first trial), D, the library
    versions and the pymoo files of PYMOO_CV."""
    s03_files = {}
    for n in s03_lock_names(unsealed):
        raw = s03_read(s03_dir, n)              # C3-44: guarded read; the sha256 is of THESE bytes
        s03_files[n] = None if raw is None else hashlib.sha256(raw).hexdigest()
    root = os.path.join(HERE, '..')
    scripts = {n: s3.sha256_file(os.path.join(root, n)) for n in LOCKED_SOURCES}
    return dict(dll_sha256=s3.sha256_file(dll), s03_files=s03_files, plant_src=fwsim.PLANT_SRC, scripts=scripts, D=D,
                libraries=fwsim.lib_versions(), pymoo_files=pymoo_file_hashes(), so_goc=so_goc(s03_dir, unsealed=unsealed))


def check_s03_ket_qua(s03_dir, ctrls):
    """C3-41 (S03 v8.6 3.1b item 11): sealed/sangloc/ket_qua.json of the S03 run, before anything is
    locked: the file must exist (a run without it was not screened by v8.5+), be a JSON object and hold
    trang_thai 'hoan_tat' for every controller asked (a main run asks for both, a tool-check for its
    own). sys.exit else; the guarded reader refuses link/hard-link aliases first."""
    raw = s03_read(s03_dir, S03_KET_QUA)
    where = f'{s03_dir}/{S03_KET_QUA}'
    if raw is None:
        sys.exit(f'{where} missing: S04 takes an S03 run only with this file (S03 v8.6 3.1b item 11; C3-41)')
    try:
        doc = json.loads(raw.decode('utf-8'))
    except ValueError as e:
        sys.exit(f'{where}: not JSON ({e}) (C3-41)')
    if not isinstance(doc, dict):
        sys.exit(f'{where}: not a JSON object (C3-41)')
    for c in ctrls:
        ent = doc.get(c)
        st = ent.get('trang_thai') if isinstance(ent, dict) else None
        if st != S03_DONE:
            sys.exit(f"{where}: trang_thai of {c} is {st!r}, not '{S03_DONE}': the screening step of the S03 "
                     f'run did not end for {c} (S03 v8.6 3.1b item 11; C3-41)')


def check_s03_manifest(s03_dir, fp):
    """C3-41: every sealed S03 file the fingerprint hashed is compared with the raw-byte sha256 that
    S03 itself sealed in sealed/manifest.json (a file absent in both passes: None == None). The manifest
    is not itself locked: it is written by S03 next to the files. sys.exit on a missing or malformed
    manifest or on any difference."""
    where = f'{s03_dir}/{S03_MANIFEST}'
    raw = s03_read(s03_dir, S03_MANIFEST)
    if raw is None:
        sys.exit(f'{where} missing: the sealed S03 files cannot be checked against what S03 sealed (C3-41)')
    try:
        files = json.loads(raw.decode('utf-8')).get('files')
    except (ValueError, AttributeError) as e:
        sys.exit(f'{where}: not a JSON object ({e}) (C3-41)')
    if not isinstance(files, dict):
        sys.exit(f"{where}: no 'files' object (C3-41)")
    bad = []
    for n, got in fp['s03_files'].items():
        if not n.startswith('sealed/'):
            continue
        want = files.get(n[len('sealed/'):])
        if got != want:                          # None == None: absent in the run and in the manifest
            bad.append(f'{n} (file {str(got)[:12]}, manifest {str(want)[:12]})')
    if bad:
        sys.exit(f'{where}: the sealed S03 files differ from the manifest of the S03 run: {"; ".join(bad)} (C3-41)')


def so_goc(s03_dir, *, unsealed=False):
    """S03 v8.5 section 8 condition 9: the root number file the S03 screening recorded in its public
    meta.yaml: field SO_GOC_FIELD of the SO_GOC_META_KEY line, as fwsim/s03_doe.py writes it
    ('sang_loc: {..., "file_so": {"file": "<path>", "sha256": "<hex>", "sha256_lf": ...}}'; CODE 23/11,
    gop thu dot 2: the reader follows the writer). No such line or no such field -> None; a record
    that is not a dict with str 'file' and 'sha256' -> sys.exit. A relative file is relative to the repo
    root. Missing files, aliases and targets in a closed phase stop the read. The bytes and their
    CRLF->LF form are both hashed: accepted when
    rec['sha256'] equals either, or rec.get('sha256_lf') equals the LF hash; else sys.exit ("not the
    number file the S03 run recorded"). Returns dict(file=..., s03_sha256=..., sha256_lf=<LF hash>)."""
    meta = s03_text(s03_dir, 'meta.yaml')                       # C3-44: the guarded reader
    if meta is None:
        sys.exit(f'{s03_dir}/meta.yaml missing')
    try:
        plan = meta_value(meta, SO_GOC_META_KEY)
    except KeyError:
        return None
    rec = plan.get(SO_GOC_FIELD) if isinstance(plan, dict) else None
    if rec is None:
        return None
    if not isinstance(rec, dict) or not isinstance(rec.get('file'), str) \
            or not isinstance(rec.get('sha256'), str):
        sys.exit(f'{s03_dir}/meta.yaml: {SO_GOC_META_KEY} is {rec!r}, not a dict with str "file" and '
                 f'"sha256" (S03 v8.5 section 8 condition 9)')
    p = rec['file'] if os.path.isabs(rec['file']) else os.path.join(HERE, '..', rec['file'])
    closed = ('sealed_test',) if unsealed else ('sealed', 'sealed_test')
    raw = s03_read(*os.path.split(p), closed_dirs=closed)
    if raw is None:
        sys.exit(f'{SO_GOC_META_KEY} file {p} (meta.yaml of {s03_dir}) does not exist: not the number file '
                 f'the S03 run recorded (S03 v8.5 section 8 condition 9)')
    h = hashlib.sha256(raw).hexdigest()
    h_lf = hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest()
    if rec['sha256'] not in (h, h_lf) and rec.get('sha256_lf') != h_lf:
        sys.exit(f'{p}: not the number file the S03 run recorded (meta.yaml {SO_GOC_META_KEY} sha256 '
                 f'{rec["sha256"][:12]}…, file {h[:12]}…; S03 v8.5 section 8 condition 9)')
    return dict(file=rec['file'], s03_sha256=rec['sha256'], sha256_lf=h_lf)


def check_s03_sealed(fp, tool_check):
    """S04 v6.7 section 8: the S03 files the sealed lock needs. tool_check: only sealed/levels_sangloc.csv
    and sealed/design.csv (the domain and the design are read in every mode). Else: every entry of
    S03_SEALED_LOCK and the root number file so_goc. When unsealed, also require sealed/runs.csv.
    sys.exit on a missing input (fingerprint holds None)."""
    need = ('sealed/levels_sangloc.csv', 'sealed/design.csv') if tool_check else S03_SEALED_LOCK
    miss = [n for n in need if fp['s03_files'].get(n) is None]
    if not tool_check and fp.get('so_goc') is None:
        miss.append(f'so_goc (meta.yaml {SO_GOC_META_KEY})')
    if miss:
        sys.exit(f'missing S03 sealed inputs {miss}: the S03 v8.5 screening files are needed '
                 f'(S04 v6.7 section 8)')


def check_s03_trial(common, phase):
    """S04 v6.7 section 9 item 6 (SL4-4): post() and sens_after() check the S03 run of the lock before
    fingerprint() opens anything under sealed/. Reads the PUBLIC <common.s03_run>/meta.yaml only. A tool_check
    lock: the S03 run must be --trial (trial: true; a missing trial line counts as not trial). A main lock:
    the S03 run must not be trial and common.unsealed must be true. sys.exit else."""
    meta = s03_text(common['s03_run'], 'meta.yaml')             # C3-44: the guarded reader
    if meta is None:
        sys.exit(f'{common["s03_run"]}/meta.yaml missing')
    trial = s03_is_trial(meta, common['s03_run'])               # C3-44: exactly the bool
    if common['tool_check']:
        if not trial:
            sys.exit(f'{phase}: the lock is a --tool-check run but {common["s03_run"]} is not an S03 --trial '
                     f'run (trial: true): nothing under sealed/ may be read for a tool check '
                     f'(S04 v6.7 section 9 item 6)')
    elif trial or not common.get('unsealed'):
        sys.exit(f'{phase}: the lock is a main run; it needs the main S03 run (not --trial) unsealed by '
                 f'--s03-unsealed (L56; S04 v6.7 section 9 item 6)')


def s03_dll_sha(s03_meta):
    """dll_sha256 of the S03 meta.yaml (indented under firmware:), or None."""
    for line in s03_meta.splitlines():
        if line.strip().startswith('dll_sha256:'):
            return line.split(':', 1)[1].split('#')[0].strip().strip('"')
    return None


def o1_constants():
    """The O1 constants as s03_doe.py writes them into the S03 meta.yaml 'o1' line."""
    return dict(A=o1.A, a_r=o1.A_R, D=o1.D, D_d=o1.D, t_d=o1.T_D, t_late=o1.T_LATE, delta=o1.DELTA, v_d=o1.V_D,
                c_cens=o1.C_CENS)


O1_FILE = 'fwsim/o1_feasibility.py'


def blob_at(commit, path):
    """`git rev-parse <commit>:<path>` in this repository, or None when git cannot read it."""
    import subprocess
    try:
        r = subprocess.run(['git', '-C', HERE, 'rev-parse', '--verify', '--quiet', f'{commit}:{path}'],
                           capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return None
    out = r.stdout.strip()
    return out if r.returncode == 0 and len(out) == 40 else None


SIM_SOURCES = SOURCES + (S03_SCREEN_SCRIPT,)   # S4C-2 round 4 + S04 v6.7 9.6: this script and the screening
                                               # script are compared too; SOURCES itself stays unchanged
POST_SOURCES = ('tools/mo_hinh_con.py',)   # C3-45: the linear sub-model of the pre-HIL check (post phase)
# C3-45: one source list per phase; the fingerprint locks the union (a difference shows at the first
# trial, not after the GA) and source_diff compares the same union against the S03 script commit
PHASE_SOURCES = dict(trial=SIM_SOURCES, main=SIM_SOURCES, post=SIM_SOURCES + POST_SOURCES,
                     sens_after=SIM_SOURCES)
LOCKED_SOURCES = tuple(dict.fromkeys(n for ph in ('trial', 'main', 'post', 'sens_after')
                                     for n in PHASE_SOURCES[ph]))


def work_blob(rel):
    """git_blob of the WORKING-TREE file <rel> (repo-root relative), None when the file does not exist
    (fwsim/s03_sangloc.py is written in parallel)."""
    p = os.path.join(HERE, '..', rel)
    return git_blob(p) if os.path.isfile(p) else None


def source_diff(commit):
    """The LOCKED_SOURCES (C3-45: the union over every phase, so a difference of the pre-HIL sub-model
    tools/mo_hinh_con.py shows at the first trial, not after the GA) whose working-tree blob is not the
    blob at <commit>: [(path, now, then)]; a path is reported when then is None or now != then (a script
    missing at the S03 commit is reported)."""
    out = []
    for n in LOCKED_SOURCES:
        now, then = work_blob(n), blob_at(commit, n)
        if then is None or now != then:
            out.append((n, now, then))
    return out


def check_s03_source(s03_meta, fp, dll, tool_check=False, nguon_khac=False):
    """S4C-2 (Codex rounds 3, 4): S04 runs on the source the S03 run recorded, checked against the
    S03 meta.yaml at every trial and main start, so the first trial cannot lock a source S03 did not
    use (later phases compare with lock.yaml). By class, not file by file: the DLL
    (firmware.dll_sha256), the plant blobs (plant.src, L34), the run configuration S03 wrote (o1, imu)
    and every module S04 imports for the simulation, the scoring and the pre-HIL check, this script,
    the screening script fwsim/s03_sangloc.py and tools/mo_hinh_con.py included (S04 v6.7 section 9
    item 6; C3-45: LOCKED_SOURCES — the union over every phase — the blob in this checkout against the
    blob at the S03 script commit, which must be clean). A main run stops on any difference, so the
    S03 main run is run from the commit S04 runs on (L34: one merged commit). --tool-check stops on the
    DLL, plant, configuration and commit, and only warns about LOCKED_SOURCES; the differences are
    returned and written to lock.yaml and meta.yaml (s03_source_diff). Not compared: the Python and
    library versions (S03 does not write them; S04 fixes them for its own folder in the fingerprint)."""
    if s03_dll_sha(s03_meta) != fp['dll_sha256']:
        sys.exit(f'{dll} (sha256 {fp["dll_sha256"][:12]}…) is not the DLL of the S03 run '
                 f'({str(s03_dll_sha(s03_meta))[:12]}…): S04 runs on the S03 firmware (S04 7)')
    try:
        plant, o1m, imu, script = (meta_value(s03_meta, k) for k in ('plant', 'o1', 'imu', 'script'))
    except KeyError as e:
        sys.exit(f'the S03 meta.yaml has no {e} line: cannot check that S04 runs on the S03 source (S4C-2)')
    src = plant.get('src') if isinstance(plant, dict) else None
    if not isinstance(src, dict) or not same_plant(src, fp['plant_src']):
        sys.exit(f'plant source {fp["plant_src"]} is not the S03 plant.src {src} (L34; S04 7; S4C-2)')
    if o1m != o1_constants():
        sys.exit(f'O1 constants {o1_constants()} are not the S03 o1 {o1m} (S04 7; S4C-2)')
    if imu != s3.IMU:
        sys.exit(f'IMU configuration {s3.IMU} is not the S03 imu {imu} (S04 7; S4C-2)')
    if not isinstance(script, dict) or script.get('dirty', True) or not script.get('commit'):
        sys.exit(f'the S03 run has no clean script commit ({script}): its sources cannot be checked (S4C-2)')
    if blob_at(script['commit'], O1_FILE) is None:
        sys.exit(f'the S03 script commit {script["commit"]} cannot be read in this repository (no '
                 f'{O1_FILE} there): its sources cannot be checked (S4C-2)')
    diff = source_diff(script['commit'])
    if diff:
        txt = '; '.join(f'{n} (blob {now}, at {script["commit"]}: {then})' for n, now, then in diff)
        if not tool_check and not nguon_khac:
            sys.exit(f'not the sources of the S03 script commit: {txt}. Run S03 from the commit S04 runs on '
                     f'(S04 7; L34; S4C-2), or --s03-nguon-khac (Liam 07/12: S04 rerun on the kept S03 run)')
        flag = '--tool-check' if tool_check else '--s03-nguon-khac'
        print(f'WARNING ({flag}): not the sources of the S03 script commit: {txt}; written to '
              f'lock.yaml / meta.yaml s03_source_diff')
    return [dict(path=n, blob=now, s03_blob=then) for n, now, then in diff]


def check_fingerprint(common, fp, phase):
    """sys.exit on a fingerprint difference; with s03_nguon_khac in the lock (Liam 07/12, phuong an C) a
    difference only in the script hashes is allowed: returned [(path, locked, now)] and printed."""
    old = common['fingerprint']
    diff = sorted(k for k in set(old) | set(fp) if json.dumps(old.get(k), sort_keys=True, default=str)
                  != json.dumps(fp.get(k), sort_keys=True, default=str))
    if diff == ['scripts'] and common.get('s03_nguon_khac'):
        o, n = old.get('scripts') or {}, fp.get('scripts') or {}
        changed = [(k, o.get(k), n.get(k)) for k in sorted(set(o) | set(n)) if o.get(k) != n.get(k)]
        data = [c[0] for c in changed if not c[0].endswith('.py')]
        if data:                               # SOL-LE2-2: data files (IMU noise replay CSVs) never
            sys.exit(f'{phase}: data files {data} differ from lock.yaml (S04 7; s03_nguon_khac allows code only)')
        print(f'WARNING ({phase}, s03_nguon_khac): scripts differ from lock.yaml: {[c[0] for c in changed]}')
        return changed
    if diff:
        sys.exit(f'{phase}: {diff} differ from lock.yaml (S04 7: a change of DLL, S03, plant, O1 or scripts needs '
                 f'a new S04 folder; S4C-2)')
    # S04 v6.10 §3 (B3): the mu rule reads the screening files (MU_FILES, locked above when unsealed), not
    # sealed/runs.csv; mu_rule refuses a set with feasible rows whose score or evaluation file is missing.


def check_eval_keys(evals):
    keys = [(e['controller'], e.get('budget_level'), e['ga_seed'], e['gen'], e['cand_id'], e['v'], e['mu'], e['attempt']) for e in evals]
    if len(keys) != len(set(keys)):
        sys.exit('evals: the key (controller, ga_seed, gen, cand_id, v, mu, attempt) is not unique (S04 8; S4C-13)')


def log_phase(out, entry):
    p = os.path.join(out, 'phases.json')
    log = json.load(open(p, encoding='utf-8')) if os.path.isfile(p) else []
    log.append(dict(entry, ended=time.strftime('%Y-%m-%d %H:%M:%S')))
    with open(p, 'w', encoding='utf-8') as f:
        json.dump(log, f, indent=1)


def write_root_meta(out, dll, lock, running=None, machine=None):
    """S4C-12: <out>/meta.yaml of S04 8, rewritten at the start of a trial (before any GA run) and after
    every phase. Only JSON values (valid YAML). Do not edit meta.yaml by hand: notes of CODE (for
    example the cause found for a seed error rate over 10 %, S04 3) go to <out>/code_notes.json,
    which is copied verbatim into meta.yaml (code_notes) every time it is written (S4C-R-1)."""
    p = os.path.join(out, 'phases.json')
    phases = json.load(open(p, encoding='utf-8')) if os.path.isfile(p) else []
    if machine is None:
        machine = next((phase['machine'] for phase in reversed(phases) if 'machine' in phase), None)
    pn = os.path.join(out, 'code_notes.json')
    code_notes = json.load(open(pn, encoding='utf-8')) if os.path.isfile(pn) else None
    pp = os.path.join(out, 'post_checks', 'notes.json')
    pre_hil = ({k: v for k, v in (json.load(open(pp, encoding='utf-8')).get('notes') or {}).items()
                if k.endswith(' pre_hil')} if os.path.isfile(pp) else None)
    fw_info = json.load(open(os.path.join(os.path.dirname(dll), 'fwsim_build.json'), encoding='utf-8')) \
        if os.path.isfile(os.path.join(os.path.dirname(dll), 'fwsim_build.json')) else None
    import pymoo
    common = lock.get('common', {})
    ctrls = {}
    for c, L in lock.get('controllers', {}).items():
        ctrls[c] = {k: L.get(k) for k in ('tool_check', 'domain', 'nguon_mien', 'ly_do', 'speeds', 'eval_mu',
                                          'mu_decision', 'mu_rule_report', 'T_GA', 'pop', 'n_gen', 'gen_rule', 'seeds',
                                          'hv_ref', 'preconditions', 'stop')}
        ctrls[c]['plant_by_mu'] = {repr(m): json.loads(fwsim.plant_meta(fwsim.plant_params(
            argparse.Namespace(ground='traction', mu=m)))) for m in (L.get('eval_mu') or [])}
    lines = dict(spec=SPEC, date=time.strftime('%Y-%m-%d'),
                 setup='sim: fwsim, ESP32 firmware C code (DLL) + rpi5/plant_step.py, NOT hardware',
                 operator='Claude (phiên CODE)', tool_check=common.get('tool_check'),
                 not_main_numbers=bool(common.get('tool_check')), running=running, machine=machine,
                 script=s3.git_state(os.path.join(HERE, '..')), fwsim_build=fw_info,
                 s03_run=common.get('s03_run'), s03_mu_levels=common.get('s03_mu_levels'),
                 fingerprint=common.get('fingerprint'), s03_source_diff=common.get('s03_source_diff'),
                 s03_nguon_khac=common.get('s03_nguon_khac', False),
                 pymoo=dict(version=pymoo.__version__, checked_version=PYMOO_CHECKED, constraint_handling=PYMOO_CV,
                            recheck=pymoo.__version__ != PYMOO_CHECKED),
                 selection_rule=SELECTION_RULE, D=D, imu=s3.IMU, plant_seed=s3.SEED, controllers=ctrls,
                 retry_g5=dict(gate_deg=THETA_MAX_DEG, margin_deg=RETRY_G5_MARGIN_DEG,
                               rule='retry_hil (lan_thu >= 2): G5 <= gate - margin; hill band from the start f1 (Liam 07/12)'),
                 phases=phases, elapsed_s=sum(int(x.get('elapsed_s', 0)) for x in phases),
                 code_notes=code_notes, pre_hil=pre_hil, pymoo_files=pymoo_file_hashes(),
                 files=('lock.yaml, phases.json, code_notes.json (CODE notes, optional), trial/<controller>/, '
                        'history/evals/hv/pareto/final_population/selected[_<controller>].csv, meta_<controller>.yaml, '
                        'post_checks/'))
    with open(os.path.join(out, 'meta.yaml'), 'w', encoding='utf-8') as f:
        f.write('# S04 run folder (written by fwsim/s04_ga.py; every value is JSON, so the file is valid YAML)\n')
        for k, v in lines.items():
            f.write(f'{k}: {json.dumps(v, ensure_ascii=False, default=str)}\n')


def merge_controllers(out):
    """history.csv, evals.csv, hv.csv, pareto.csv, final_population.csv, selected.csv over the controllers run so far."""
    for name in ('history', 'evals', 'hv', 'pareto', 'final_population', 'selected', 'leo_doi'):
        rows, found = [], False
        for ctrl in s3.CONTROLLERS:
            p = os.path.join(out, f'{name}_{ctrl}.csv')
            if os.path.isfile(p):
                found = True
                rows += read_csv(p)
        if found:                               # S4C-R-2: a per-controller file with a header only is kept
            fixed = {'evals': EVAL_COLS, 'pareto': POP_COLS, 'final_population': POP_COLS, 'leo_doi': HILL_COLS}
            cols = fixed.get(name) or list(dict.fromkeys(k for r in rows for k in r))
            with open(os.path.join(out, name + '.csv'), 'w', newline='', encoding='utf-8') as f:
                w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
                w.writeheader()
                w.writerows(rows)


def write_meta(path, a, fw, ctrl, extra, pymoo, eval_mu):
    """Per-controller meta (trial/<ctrl>/meta.yaml, meta_<ctrl>.yaml). S4C-11: every string written with
    json.dumps (a Windows path in a YAML double-quoted scalar is not valid YAML); S4C-12: the plant of
    every mu of the evaluation, not a fixed mu."""
    b = fw.build_info
    plant = {repr(m): json.loads(fwsim.plant_meta(fwsim.plant_params(argparse.Namespace(ground='traction', mu=m))))
             for m in eval_mu}
    with open(path, 'w', encoding='utf-8') as f:
        f.write(f"""spec: {SPEC}
date: {time.strftime('%Y-%m-%d')}
setup: sim                     # fwsim: ESP32 firmware C code (DLL) + rpi5/plant_step.py, NOT hardware
operator: Claude (phiên CODE)
tool_check: {str(a.tool_check).lower()}     # true: tool test, never main numbers
controller: {ctrl}
jobs: {a.jobs}
machine: {json.dumps(a.machine)}
run: {json.dumps(extra, default=str)}
script: {json.dumps(s3.git_state(os.path.join(HERE, '..')))}
firmware:
  esp32: {json.dumps(b.get('esp32'))}
  hil_framework_at_build: {json.dumps(b.get('hil_framework'))}
  compiler: {json.dumps(b.get('compiler'))}
  dll_sha256: {s3.sha256_file(a.dll)}
s03_run: {json.dumps(os.path.abspath(a.s03))}
plant_by_mu: {json.dumps(plant)}
imu: {json.dumps(s3.IMU)}
plant_seed: {s3.SEED}
objectives: "f1 = max e_perp_max over the evaluation runs (m); f2 = max over mu of the mean over the gate speeds of tv_duty (1/s) or {PENALTY:g} when any tv_duty is penalised; minimised"
constraints: "g1 = runs not completed, inconclusive or with a track error or penalised tv_duty (all runs when a run_error); g2 = (f1 - D) / D, D = {D} m; g3 = (max e_trk_max - D) / D; g4 = (max e_bao_max - D) / D; g5 = (max e_theta_cmd_max_deg - {THETA_MAX_DEG}) / {THETA_MAX_DEG} (S04 v6.2; retry_hil after a HIL failure: g5 <= -margin / {THETA_MAX_DEG}, margin {RETRY_G5_MARGIN_DEG} deg, Liam 07/12); a run_error run, or a quantity missing or not finite, takes {PENALTY:g} with pen_<quantity> = 1 in evals.csv (S04 v6.3 RS2-8); a candidate outside the LADRC triangle (tools/gain_table.py) is not run: the same penalty as a run_error candidate, status ngoai_bang (S04 v6.8 section 2); pymoo G <= 0"
pymoo: {json.dumps(dict(version=pymoo.__version__, checked_version=PYMOO_CHECKED, constraint_handling=PYMOO_CV,
                       recheck=pymoo.__version__ != PYMOO_CHECKED))}
libraries: {json.dumps(fwsim.lib_versions())}
interpretations:   # of this script, not written in S04 v5; Liam or THESIS correct if wrong
  - "a new script fwsim/s04_ga.py (S04 9.1 names tune_ga.py): tune_ga.py keeps its velocity objective for the old runs, unchanged"
  - "S04 v6.4 (C14-2; Liam 15/11 CODE_FEAS 'Code ngay + Codex'): selected.csv keeps edge (the 5 % flag, formula unchanged) and adds edge_side (factor:L or :H), edge_src (factor:side:source of that bound from the S03 levels.csv L_nguon / H_nguon, ? when the S03 run has none) and edge_limit (the flagged factors whose bound is a grid end, 'het luoi noi' or 'het luoi duoi': the limit 'vung ngoai bien chua khao sat'); no flag, no limit; RSM candidates (section 12) are not in this script yet"
  - "S04 v6.6 (Liam 17/11 THESIS_SLIDE; script: Liam 17/11 CODE_FEAS 'Code + Codex 2 vong'): the GA domain is [L, H] of the original S03 grid (S03 v8.4: the extension only for the out-of-range check); levels of S03 v8.3 (H_nguon 'het luoi noi' or H above b) are refused; edge_limit names the grid ends 'het luoi', 'het luoi duoi' (limit 'vung ngoai bien chua khao sat bang GA') with the S03 kiem_ngoai_mien.csv result on that side (? without the file)"
  - "S04 v6.8 section 2 (C3-7): a flagged bound whose source is 'tran bang chan' (H = T, the range-table ceiling) adds to edge_limit the limit 'vung ngoai bang chan khong thuoc thi nghiem (DUT tu choi gain do)' with factor:side (written with its accents in the file); the two kinds of limit are joined by ' | '; no flag, no limit"
  - "mu rule (S04 v6.10 section 3): first attempts at every gate speed of middle-feasible sets in S1, S2 and S2b. A missing run, a non-ok status, a penalty flag or inconclusive Y1 fails the rule. Compare Y1 and the recorded g3_state, g4_state, g5_state at the three mu. Low and high mu must each be within 0.01 m of middle mu for Y2 and 0.4 1/s for Y3, using the inclusive S03 decimal comparison. An empty set of middle-feasible gains selects all three mu."
  - "HV uses the feasible non-dominated population after survival and the fixed reference (D, 800 1/s). n_nd_on_or_beyond_ref counts excluded boundary and outside points. Main compares the last completed generation with floor(3/4 of its number) for each seed. Generation 0 records the initial population evaluated in pymoo generation 1."
  - "pareto.csv: per seed's final population, the non-dominated points among the feasible points and, separately, among the infeasible points (column feasible; nondominated_feasible true only for the first group, nondominated_in_group true for both); always written with its header, also when empty; final_population.csv: every point of it with both flags (S04 8)"
  - "S04 v6.8 4.2: the HV reference no longer comes from the default gains; the trial does not run them (no evals.csv row with ga_seed 0, no default_f2 in lock.yaml)"
  - "per seed set (section 5): the feasible non-dominated points of the final population (pymoo algorithm.pop after the last generation)"
  - "run_error: attempt 2 in a new process is recorded with 'cause' empty; the candidate is scored as the first attempt (S04 3); CODE fills 'cause' when it finds a tool error"
  - "R sensitivity: motor_R of the four wheels x 0.8, 0.9, 1.0, 1.1, 1.2 (S04 6 says +-20 %), every other plant parameter as params.py (J, b not rescaled)"
  - "gains stored as Python repr (17 significant digits) and as the float32 value the firmware receives (fwsim set_pid / set_adrc take c_float)"
  - "g3-g5 (S04 v6.2, R134 package): e_bao_max of o1_gate_eval.evaluate_fig8 (evaluate_v7 unchanged inside); the diagnosis attempt 2 of a run_error runs s03_doe's evaluator in a new process (diagnosis only; pen_e_bao_max = 1 when that s03_doe writes no e_bao_max); a candidate with a run_error takes 1e6 for every quantity as for f1"
  - "S04 v6.7 9.7: the post checks read G1-G5 from the gate state columns (o1_gate.gate called as s03_doe.run_one calls it: U = 0, every condition deciding): run_custom scores with o1_gate_eval.evaluate_fig8 and the gate; sensitive when a G3, G4 or G5 state changes; three_mu.csv and sensitivity.csv carry g1_state .. g5_state; a three-mu run passes only with status ok and the five states dat"
  - "S04 v6.8 2: every candidate is checked by tools/gain_table.py (gain_check) before it runs (float32 values): a gain outside the range table stops the run (tool error); an ADRC candidate outside the triangle is not run: penalty of a run_error candidate, status ngoai_bang in history.csv, no evals.csv row (so in neither part of the seed error rate), n_runs 0, pen_f1 1; the number per seed is n_ngoai_bang_per_seed of meta_<controller>.yaml; what counts as a table or a triangle violation is decided by tools/gain_table.py alone: its classify() Verdict (C3-11; C3-25: required, the check() text fallback is removed - a module without callable classify() is a tool error and nothing is simulated); C3-10: a seed whose candidates were all ngoai_bang has no evals.csv row and is reported in seed_error_rates with n 0 and rate null"
  - "S04 v6.10 section 3 / S03 v8.8 section 3.1a: a missing or non-finite scored quantity takes 1e6 with its pen_<quantity> flag; penalised tv_duty sets f2 to 1e6 and that run violates g1. The recorded status is preserved. n_run_error counts first attempts with status run_error or any penalty flag, once per run. Only status run_error triggers a diagnosis rerun."
  - "S04 v6.8 6: before HIL (post) the selected gains are checked against the range table and the triangle (post_checks/notes.json '<controller> pre_hil', copied to meta.yaml pre_hil; a failure is reported with exit code 2, no reselection); the same entry holds the spectral radius of the linear sub-model of one translation axis (tools/mo_hinh_con.ban_kinh_pho_va_trang_thai, with the kept and dropped states and the model parameters and file hash): report only, NOT a GA constraint, but rho >= 1 (or not computable although the set is inside the table) is a cho_liam item 'spectral_radius'; C3-8: a run of the three-mu check that does not pass G1-G5 (three mu levels, check done) is a cho_liam item 'three_mu'; a sensitive b0_factor / r_factor result of judge() is a cho_liam item under its own check name; cho_liam not empty -> post returns 2 (no reselection)"
  - "S04 v6.8 6 / v6.1 6 (RB-1): --phase sens_after (sensitivity check after selection, report only) runs the loop-delay variant (io_delay_ms; --io-delay-ms is the measured bench delay: not whole -> rounding down and up, within 1e-9 ms of a whole number -> that number; not given -> 1 and 2 ms) and the four plant variants of PLANT_VARIANTS (apply_plant_variant, ONE update_physical call per variant, the changed keys checked against the declared ones); one baseline run (io_delay_ms 0, no variant) per (controller, mu, v) serves both delay.csv and plant.csv; plant_params.json holds the before/after dumps and slip_nsub; output in sens_after/ only (phases.json, meta.yaml, post_checks/ not written); the GA, the trial and the post checks run with io_delay_ms = 0, slip_omega_s = 0.33 and slip_nsub = 7 (S04 v6.14; v6.8: 0.1; run_gate stops on another slip_omega_s or slip_nsub)"
  - "S04 v6.7 9.6: the GA domain and the S03 design come from the SEALED files of the S03 v8.5 screening (sealed/levels_sangloc.csv with nguon_mien, ly_do; sealed/design.csv), never the public levels.csv / design.csv; the v6.6 original-grid refusal applies only to nguon_mien 'du_phong' ('sang_loc' may reach b_n); inside it, the C3-7 / C3-26 exception accepts H = T = b_n when the sweep.csv rows at H are all tran 'true' (S03 v8.6 3.1 rule (2)); lock.yaml holds nguon_mien / ly_do and the main phase stops when they differ; --tool-check still takes an S03 --trial run but now reads the two sealed files it needs (checked before anything under sealed/ is opened)"
  - "S04 v6.7 8 / S03 v8.5 8 (9): the fingerprint locks meta.yaml, levels.csv, sweep.csv, the four files of S03_SEALED_LOCK, sealed/runs.csv when unsealed, kiem_ngoai_mien.csv and the root number file (sang_loc.file_so in the S03 meta.yaml). The number file's bytes or their CRLF->LF form must hash to the recorded sha256. A main run requires the four sealed files, the number file and sealed/runs.csv. A tool check requires the sealed levels and design. check_s03_source also compares the blobs of this script and fwsim/s03_sangloc.py"
  - "C3-41 (S03 v8.6 3.1b item 11): before anything is locked, sealed/sangloc/ket_qua.json must exist, be a JSON object and hold trang_thai 'hoan_tat' for the controller (a main run for both), and every sealed S03 file the fingerprint hashed must equal the raw-byte sha256 the S03 run itself sealed in sealed/manifest.json (a file absent in both passes); the manifest itself is not locked"
  - "C3-42: the domain checks of read_domain: exactly one sealed levels row per gain of the controller (a factor twice or a factor that is not a gain refuses); L, H and, for nguon_mien sang_loc, a and b_n finite; scale the scale of S03 3.1 for [L, H]; sang_loc [L, H] inside the reference box W = [a, b_n] with a > 0 (exact binary64, bounds inclusive, no tolerance) and omega_o H <= 48; the out-of-range check result of a sang_loc side is attached only when the sealed bound equals the public levels.csv sweep level of that side (the only use of the public file)"
  - "C3-44: every file of the S03 run (public and sealed) is opened through s03_read: the directory entry is refused before opening when it is a link, a junction, resolves elsewhere, is not a regular file or has more than one name, and the opened target is re-checked by fstat (same identity, one name); meta.yaml trial must be exactly the JSON bool true or false (any other value stops)"
  - "C3-45: one source list per phase (PHASE_SOURCES); the fingerprint locks LOCKED_SOURCES, the union over trial / main / post / sens_after — tools/mo_hinh_con.py (the pre-HIL sub-model) and fwsim/s03_sangloc.py locked and compared at the first trial already; post and sens_after run check_s03_source again like the starts"
  - "C3-46: the post determinism check compares the GA evals.csv log_sha256 of the selected candidate with the log SHA-256 of the same runs again in a new process, key by key (controller, v, mu): a missing, extra, duplicated or malformed entry on either side, a hash that is not 64 hex digits (a missing digest included) or two valid hashes that differ is a cho_liam item 'determinism'"
  - "C3-8: post reads selected.csv once as bytes at the start, writes post_checks/notes.json with post_trang_thai 'dang_chay', the completion state, and selected_sha256 (+ selected_sha256_lf, the CRLF->LF form) of those bytes, re-hashes selected.csv at the end (a change stops, notes.json stays 'dang_chay') and only then writes 'hoan_tat' as the last write; tools/gain_send.py refuses a notes.json that is not 'hoan_tat' or whose selected_sha256 does not match the file it would send"
  - "S03 v8.6 11.6: evals.csv reports the PID integral clamp fractions (ADRC rows have empty clamp columns). A missing PID clamp channel or a failed indicator check stops the GA, with the reason in sealed/<phase>/<controller>/stop.json (C3-48). log_sha still hashes fwsim.BIT_EXACT_KEYS for the separate DLL pair comparison"
""")


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--determinism-child':
        determinism_child(sys.argv[2])
        sys.exit(0)
    sys.exit(main())
