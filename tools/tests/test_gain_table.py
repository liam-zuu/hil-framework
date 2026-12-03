"""Tests of tools/gain_table.py. Run: python -m pytest tools/tests/test_gain_table.py -q

The cross-repository tests read the campaign AGV binary's gain_set.c as the git blob of commit
AGV_CAMPAIGN in the AGV repository (X5S-17), not a worktree file.
"""
import os
import re
import struct
import subprocess
from pathlib import Path
import json
import hashlib
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import gain_send as gs  # noqa: E402
import gain_table as gt  # noqa: E402

AGV_REPO = os.environ.get('AGV_REPO', 'D:/CLAUDE_THESIS/03_CODE/AGV_FIRMWARE')
# CODE 03/12 (L187, L194): the AGV commit with the range table of the merged plant with floor load (bang_san);
# before dc993cf8e313 (bang_v6, never flashed), 58b08be22e7c (CODE 29/11: the campaign AGV binary, X5S-17, RX5-10)
AGV_CAMPAIGN = 'f8bd5383a55b'
_BLOB = None


def _campaign_blob():
    global _BLOB
    if _BLOB is None:
        _BLOB = subprocess.run(['git', '-C', AGV_REPO, 'show', f'{AGV_CAMPAIGN}:src/controller/gain_set.c'],
                               capture_output=True, check=True).stdout
    return _BLOB
SOURCE = Path(os.environ.get('S03_SOURCE_DIR',
                             'D:/CLAUDE_THESIS/03_CODE/docs/_source/2026-12-03_bang_chan_plant_moi/san_a630252')) / 'bang_san.json'


@pytest.fixture
def fw(tmp_path):
    p = tmp_path / f'gain_set_{AGV_CAMPAIGN}.c'
    p.write_bytes(_campaign_blob())
    return str(p)


PID = dict(kp_xy=1.2, ki_xy=0.4, kp_wz=1.0, ki_wz=0.05, pos_kp=6, pos_ki=3, k_psi=1)
ADRC = dict(omega_c_xy=8, omega_o_xy=30, omega_c_wz=8, omega_o_wz=30, pos_kp=6, pos_ki=3, k_psi=1)

EXPECT_LO = {'PID': (0.001, 0.0, 0.001, 0.0, 0.000332, 0.0, 0.00566),
             'ADRC': (0.00586, 0.00147, 0.0103, 0.00258, 0.000491, 0.0, 0.00275)}
EXPECT_HI = {'PID': (36.29, 1332.0, 6.65, 178.6, 196.1, 5324.0, 43.75),
             'ADRC': (199.9, 99.77, 199.9, 95.82, 8663.0, 81570.0, 4096.0)}
PC_FW = '''
static const float LO_PID[GAIN_N]  = { 0.001f, 0.0f, 0.001f, 0.0f, 0.0004f, 0.0f, 0.0027f };
static const float HI_PID[GAIN_N]  = { 41.0f, 1500.0f, 4.6f, 230.0f, 200.0f, 5500.0f, 50.0f };
static const float LO_ADRC[GAIN_N] = { 0.00585f, 0.03f, 0.0103f, 0.03f, 0.0004f, 0.0f, 0.0027f };
static const float HI_ADRC[GAIN_N] = { 200.0f, 100.0f, 200.0f, 100.0f, 200.0f, 40000.0f, 50.0f };
'''

GOOD_FW = '''
static const float LO_PID[GAIN_N]  = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
static const float HI_PID[GAIN_N]  = { 20.0f, 50.0f, 20.0f, 50.0f, 30.0f, 30.0f, 10.0f };
static const float LO_ADRC[GAIN_N] = { 0.5f, 1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.0f };
static const float HI_ADRC[GAIN_N] = { 50.0f, 49.0f, 50.0f, 49.0f, 30.0f, 30.0f, 10.0f };
'''


def ulp_up(x):
    """Next float32 above x (x positive), via the bits."""
    return struct.unpack('<f', struct.pack('<I', struct.unpack('<I', struct.pack('<f', x))[0] + 1))[0]


def f32_bits(x):
    return struct.unpack('<I', struct.pack('<f', x))[0]


def test_names_aliases_version():
    assert gt.NAMES == gs.NAMES and gt.ALIASES == gs.ALIASES
    assert 'v8.8' in gt.TABLE_VERSION and gt.SOURCE_SHA256 in gt.TABLE_VERSION


def test_table_values_and_float32_bits():
    assert gt.LO == EXPECT_LO and gt.HI == EXPECT_HI
    pc = gt.pc_arrays()
    for arr in gt.FW_ARRAYS:
        ctrl = 'PID' if arr.endswith('PID') else 'ADRC'
        exp = EXPECT_LO[ctrl] if arr.startswith('LO') else EXPECT_HI[ctrl]
        assert pc[arr] == [gt._f32(x) for x in exp]
    assert f32_bits(pc['HI_PID'][2]) == 0x40d4cccd        # kp_wz = f32(6.65)


def test_base_sets_are_clean():
    assert gt.check('PID', dict(PID)) == ([], [])
    assert gt.check('ADRC', dict(ADRC)) == ([], [])


@pytest.mark.parametrize('ctrl,base', [('PID', PID), ('ADRC', ADRC)])
def test_bounds_themselves_are_allowed(ctrl, base):
    for i, name in enumerate(gt.NAMES[ctrl]):
        for bound in (EXPECT_LO[ctrl][i], EXPECT_HI[ctrl][i]):
            gains = dict(zip(gt.NAMES[ctrl], EXPECT_LO[ctrl]))
            gains[name] = bound
            assert gt.check(ctrl, gains)[0] == []



def test_pid_kp_wz_bound_is_the_f32():
    assert gt.check('PID', dict(PID, kp_wz=gt._f32(6.65))) == ([], [])


@pytest.mark.parametrize('ctrl,base', [('PID', PID), ('ADRC', ADRC)])
def test_one_ulp_above_upper_is_a_violation(ctrl, base):
    # S03 v8.6 2.1: all four ADRC omega gains trip their axis triangle, not just the xy pair
    omegas = ('omega_c_xy', 'omega_o_xy', 'omega_c_wz', 'omega_o_wz')
    for i, n in enumerate(gt.NAMES[ctrl]):
        v, w = gt.check(ctrl, dict(base, **{n: ulp_up(EXPECT_HI[ctrl][i])}))
        assert any(n in x and 'upper bound' in x for x in v), (ctrl, n, v)
        if not (ctrl == 'ADRC' and n in omegas):
            assert len(v) == 1, (ctrl, n, v)     # the ADRC omega gains also trip the triangle


def test_below_lower_is_a_violation():
    v, w = gt.check('ADRC', dict(ADRC, omega_c_xy=0.0058))
    assert any('omega_c_xy' in x and 'lower bound' in x for x in v)
    v, w = gt.check('PID', dict(PID, kp_xy=-1e-6))
    assert any('kp_xy' in x and 'lower bound' in x for x in v)
    v, w = gt.check('PID', dict(PID, kp_xy=0))
    assert any('kp_xy' in x and 'lower bound' in x for x in v)


def ulp_down(x):
    """Next float32 below x (x positive), via the bits."""
    return struct.unpack('<f', struct.pack('<I', struct.unpack('<I', struct.pack('<f', x))[0] - 1))[0]


@pytest.mark.parametrize('ctrl', ['PID', 'ADRC'])
def test_zero_only_for_integral_gains(ctrl):
    # firmware 1882010: 0 is accepted only for ki_xy, ki_wz, pos_ki; one float32 ulp below every
    # nonzero LO is a violation, the float32 of LO itself is not
    base = PID if ctrl == 'PID' else dict(ADRC, omega_o_xy=1, omega_o_wz=1)
    for i, n in enumerate(gt.NAMES[ctrl]):
        zero_ok = n in ('ki_xy', 'ki_wz', 'pos_ki')
        assert (EXPECT_LO[ctrl][i] == 0.0) is zero_ok, (ctrl, n)
        assert gt.classify(ctrl, dict(base, **{n: 0})).trong_bang is zero_ok, (ctrl, n)
        if not zero_ok:
            lo32 = gt._f32(EXPECT_LO[ctrl][i])
            assert gt.classify(ctrl, dict(base, **{n: lo32})).trong_bang is True, (ctrl, n)
            assert gt.classify(ctrl, dict(base, **{n: ulp_down(lo32)})).trong_bang is False, (ctrl, n)


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf'), 1e100])
def test_not_finite_is_a_violation(bad):
    v, w = gt.check('PID', dict(PID, kp_xy=bad))
    assert v and all('not finite' in x for x in v) and any('kp_xy' in x for x in v)


def test_xy_triangle():
    assert gt.check('ADRC', dict(ADRC, omega_c_xy=99.9, omega_o_xy=50)) == ([], [])
    v, w = gt.check('ADRC', dict(ADRC, omega_c_xy=100, omega_o_xy=50))
    assert len(v) == 1 and v[0].startswith('omega_c_xy + 2*omega_o_xy')


def test_xy_sum_is_binary64_on_float32_values():
    # S03 v8.6 2.1: the sum is binary64 on the float32 values; float32 addition of
    # 0x42c7ffff + 2*50 would round to exactly 200.0 (tie to even), binary64 gives
    # 199.99999237060547 < 200, so the set passes
    assert f32_bits(99.99999237060547) == 0x42c7ffff
    assert gt.check('ADRC', dict(ADRC, omega_c_xy=99.99999237060547, omega_o_xy=50)) == ([], [])


def test_wz_sum_is_binary64_on_float32_values():
    # S03 v8.6 2.1: same binary64 sum on the wz axis
    assert f32_bits(99.99999237060547) == 0x42c7ffff
    assert gt.check('ADRC', dict(ADRC, omega_c_wz=99.99999237060547, omega_o_wz=50)) == ([], [])


@pytest.mark.parametrize('ax', ['xy', 'wz'])
def test_triangle_float32_rounding_crosses_the_threshold(ax):
    def chk(c, o):
        gains = dict(ADRC)
        gains[f'omega_c_{ax}'], gains[f'omega_o_{ax}'] = c, o
        return gt.check('ADRC', gains)

    prefix = f'omega_c_{ax} + 2*omega_o_{ax}'
    v, w = chk(99.999999, 50)                # float32 of 99.999999 is 100.0: sum exactly 200
    assert len(v) == 1 and v[0].startswith(prefix)
    v, w = chk(100, 49.9999999)              # float32 of 49.9999999 is 50.0: sum exactly 200
    assert len(v) == 1 and v[0].startswith(prefix)
    assert chk(103.99999, 48) == ([], [])    # float32 is 103.99999237060547: sum 199.99999... < 200
    v, w = chk(104, 48)                      # the binary64 sum is exactly 200
    assert len(v) == 1 and v[0].startswith(prefix)


def test_wedge_quotient_is_float32():
    # f32(1/5.5) is 0x3e3a2e8c; a pos_kp equal to that float32 still warns (kp <= q)
    assert f32_bits(0.1818181872367859) == 0x3e3a2e8c
    v, w = gt.check('ADRC', dict(ADRC, pos_ki=1, pos_kp=0.1818181872367859))
    assert v == [] and any('pos_kp' in x for x in w)


def test_wz_sum_is_hard():
    # S03 v8.6 2.1: the wz triangle violates, it does not warn
    v, w = gt.check('ADRC', dict(ADRC, omega_c_wz=100, omega_o_wz=50))
    assert len(v) == 1 and v[0].startswith('omega_c_wz + 2*omega_o_wz') and w == []
    assert gt.check('ADRC', dict(ADRC, omega_c_wz=99.9, omega_o_wz=50)) == ([], [])


def test_wedge_warns_only():
    v, w = gt.check('PID', dict(PID, pos_ki=160, pos_kp=10))
    assert v == [] and any('pos_kp' in x for x in w)
    assert gt.check('PID', dict(PID, pos_ki=160, pos_kp=10.5)) == ([], [])
    v, w = gt.check('PID', dict(PID, pos_ki=0, pos_kp=0))
    assert len(v) == 1 and v[0].startswith('pos_kp=0 < lower bound') and w == []
    v, w = gt.check('ADRC', dict(ADRC, pos_ki=55, pos_kp=10))
    assert v == [] and any('pos_kp' in x for x in w)
    assert gt.check('ADRC', dict(ADRC, pos_ki=55, pos_kp=10.5)) == ([], [])


def test_aliases():
    aliased = dict(ADRC)
    for a, n in gt.ALIASES.items():
        aliased[a] = aliased.pop(n)
    assert gt.check('ADRC', aliased) == gt.check('ADRC', dict(ADRC))
    with pytest.raises(ValueError, match='twice'):
        gt.check('ADRC', dict(ADRC, wc_xy=9))


@pytest.mark.parametrize('ctrl', ['pid', 'LADRC', None])
def test_bad_ctrl(ctrl):
    with pytest.raises(ValueError, match='PID or ADRC'):
        gt.check(ctrl, dict(PID))


def test_missing_and_extra_gains():
    with pytest.raises(ValueError, match='missing k_psi'):
        gt.check('PID', {k: v for k, v in PID.items() if k != 'k_psi'})
    with pytest.raises(ValueError, match='not for PID'):
        gt.check('PID', dict(PID, omega_c_xy=3))
    with pytest.raises(ValueError, match='object'):
        gt.check('PID', [])
    with pytest.raises(ValueError, match='not a string'):
        gt.check('PID', {**PID, 1: 0})


def test_upper_lower_by_name():
    for c in gt.NAMES:
        for i, n in enumerate(gt.NAMES[c]):
            assert gt.upper(c, n) == EXPECT_HI[c][i]
            assert gt.lower(c, n) == EXPECT_LO[c][i]
            assert gt._f32(gt.upper(c, n)) == gt.pc_arrays()['HI_' + c][i]
    assert gt.upper('PID', 'kp_wz') == 6.65          # the table number as written, binary64
    assert gt.upper('ADRC', 'wc_xy') == 199.9       # aliases accepted
    assert gt.lower('ADRC', 'wo_wz') == 0.00258
    with pytest.raises(ValueError, match='PID or ADRC'):
        gt.upper('pid', 'kp_xy')
    with pytest.raises(ValueError):
        gt.upper('PID', 'omega_c_xy')


def test_classify_parts():
    assert gt.classify('PID', dict(PID)) == gt.Verdict(True, True, (), ())
    assert gt.classify('ADRC', dict(ADRC)) == gt.Verdict(True, True, (), ())
    v = gt.classify('PID', dict(PID, kp_xy=ulp_up(36.29)))
    assert v.trong_bang is False and v.trong_tam_giac is True and v.vi_pham_tam_giac == ()
    assert len(v.vi_pham_bang) == 1 and 'kp_xy' in v.vi_pham_bang[0] and 'upper bound' in v.vi_pham_bang[0]
    assert gt.classify('PID', dict(PID, kp_xy=36.2900001)).trong_bang is True
    assert gt.classify('PID', dict(PID, kp_wz=6.65000001)).trong_bang is True     # rounds to the ceiling
    assert gt.classify('PID', dict(PID, kp_wz=ulp_up(6.65))).trong_bang is False
    # 0 is in the table exactly where LO is 0 (the integral gains)
    assert gt.classify('PID', dict(PID, ki_xy=0, ki_wz=0, pos_ki=0)).trong_bang is True
    assert gt.classify('ADRC', dict(ADRC, pos_ki=0)).trong_bang is True
    assert gt.classify('ADRC', dict(ADRC, pos_kp=0)).trong_bang is False
    assert gt.classify('ADRC', dict(ADRC, k_psi=0)).trong_bang is False
    assert gt.classify('ADRC', dict(ADRC, omega_c_xy=0)).trong_bang is False
    assert gt.classify('ADRC', dict(ADRC, omega_o_wz=0.00258)).trong_bang is True
    assert gt.classify('ADRC', dict(ADRC, omega_o_wz=ulp_down(0.00258))).trong_bang is False
    v = gt.classify('ADRC', dict(ADRC, omega_c_wz=150, omega_o_wz=48))
    assert (v.trong_bang, v.trong_tam_giac) == (True, False) and v.vi_pham_bang == ()
    assert len(v.vi_pham_tam_giac) == 1 and v.vi_pham_tam_giac[0].startswith('omega_c_wz + 2*omega_o_wz')
    v = gt.classify('ADRC', dict(ADRC, omega_c_xy=ulp_up(200.0)))
    assert (v.trong_bang, v.trong_tam_giac) == (False, False)
    v = gt.classify('PID', dict(PID, kp_xy=float('nan')))
    assert (v.trong_bang, v.trong_tam_giac) == (False, True)
    v = gt.classify('ADRC', dict(ADRC, omega_c_xy=float('nan')))
    assert (v.trong_bang, v.trong_tam_giac) == (False, False) and v.vi_pham_tam_giac == ()
    with pytest.raises(ValueError):
        gt.classify('PID', {k: x for k, x in PID.items() if k != 'k_psi'})


def test_check_is_classify_plus_wedge():
    sets = [('PID', dict(PID)),
            ('ADRC', dict(ADRC)),
            ('PID', dict(PID, kp_xy=41.01)),
            ('ADRC', dict(ADRC, omega_c_xy=100, omega_o_xy=50)),
            ('ADRC', dict(ADRC, omega_c_wz=100, omega_o_wz=50)),
            ('ADRC', dict(ADRC, omega_c_xy=100, omega_o_xy=50, omega_c_wz=100, omega_o_wz=50)),
            ('ADRC', dict(ADRC, pos_ki=55, pos_kp=10))]
    for c, g in sets:
        v = gt.classify(c, g)
        assert gt.check(c, g)[0] == list(v.vi_pham_bang) + list(v.vi_pham_tam_giac)
    wedge = sets[-1]
    assert gt.check(*wedge)[1] != []                       # the wedge warning
    assert gt.classify(*wedge) == gt.Verdict(True, True, (), ())


def test_read_firmware_table(fw):
    f32 = gt._f32
    for ctrl in gt.NAMES:
        fw_table = gt.read_firmware_table(fw)
        assert fw_table['LO_' + ctrl] == list(map(f32, EXPECT_LO[ctrl]))
        assert fw_table['HI_' + ctrl] == list(map(f32, EXPECT_HI[ctrl]))


def test_read_firmware_table_bad(tmp_path):
    f = tmp_path / 'gain_set.c'
    f.write_text(GOOD_FW.replace('HI_ADRC', 'HI_ADRC2'))                    # one array missing
    with pytest.raises(ValueError, match='HI_ADRC'):
        gt.read_firmware_table(str(f))
    f.write_text(GOOD_FW.replace('30.0f, 30.0f, 10.0f };\nstatic const float LO_ADRC',
                                 '30.0f, 10.0f };\nstatic const float LO_ADRC'))   # HI_PID has 6 items
    with pytest.raises(ValueError, match='7'):
        gt.read_firmware_table(str(f))
    f.write_text('// static const float HI_PID[7] = { 9,9,9,9,9,9,9 };\n'
                 '/* static const float LO_PID[7] = { 8,8,8,8,8,8,8 }; */\n' + GOOD_FW)
    t = gt.read_firmware_table(str(f))                                      # fake arrays in comments ignored
    assert t['HI_PID'] == [20.0, 50.0, 20.0, 50.0, 30.0, 30.0, 10.0] and t['LO_PID'] == [0.0] * 7


def test_read_firmware_table_static_and_commas(tmp_path):
    f = tmp_path / 'gain_set.c'
    f.write_text(PC_FW.replace('static const float HI_PID', 'static/**/const float HI_PID'))
    assert gt.read_firmware_table(str(f))['HI_PID'] == [gt._f32(x) for x in (41, 1500, 4.6, 230, 200, 5500, 50)]
    f.write_text(PC_FW.replace('50.0f };', '50.0f, };'))          # one trailing comma is fine
    t = gt.read_firmware_table(str(f))
    assert t['HI_PID'] == [gt._f32(x) for x in (41, 1500, 4.6, 230, 200, 5500, 50)]
    for bad in ('{ 41.0f,, 1500.0f', '{ , 41.0f'):               # empty item not at the end
        f.write_text(PC_FW.replace('{ 41.0f', bad, 1))
        with pytest.raises(ValueError):
            gt.read_firmware_table(str(f))
    f.write_text(PC_FW.replace('50.0f };', '50.0f,, };'))        # two trailing commas
    with pytest.raises(ValueError):
        gt.read_firmware_table(str(f))


LITERAL_OK = [('41.000001907348633f', 41.000003814697266, 0x42240001),   # rounds past the double
              ('41.000001907348633', 41.0, 0x42240000),                  # no f = double constant
              ('2E+1F', 20.0, 0x41a00000),
              ('.5f', 0.5, 0x3f000000),
              ('5.f', 5.0, 0x40a00000),
              ('041.0f', 41.0, 0x42240000),                              # leading zero, still decimal
              ('41', 41.0, 0x42240000),
              ('0', 0.0, 0x00000000),
              ('-41.0f', -41.0, 0xc2240000)]
LITERAL_BAD = ['041', '00', '0x29', '0x1p5f', '41.0L', '41.0l', '41u', '41U', '41f', 'x', '1..0f']


@pytest.mark.parametrize('lit,val,bits', LITERAL_OK)
def test_firmware_literal_accepted(tmp_path, lit, val, bits):
    f = tmp_path / 'gain_set.c'
    f.write_text(PC_FW.replace('41.0f', lit, 1))
    got = gt.read_firmware_table(str(f))['HI_PID'][0]
    assert got == val and f32_bits(got) == bits


@pytest.mark.parametrize('lit', LITERAL_BAD)
def test_firmware_literal_rejected(tmp_path, lit):
    # e.g. 041 in place of HI_PID[0] must raise (binary 33), not be read as 41 and report equal
    f = tmp_path / 'gain_set.c'
    f.write_text(PC_FW.replace('41.0f', lit, 1))
    with pytest.raises(ValueError):
        gt.read_firmware_table(str(f))


def test_diff_with_firmware(fw):
    assert gt.diff_with_firmware(fw) == []


def _oracle_diff(text):
    """X5S-17: the expected cell list of diff_with_firmware, from an independent parse of the four
    arrays and float32 bit comparison with the PC table."""
    out = []
    for kind, ctrl in (('LO', 'PID'), ('HI', 'PID'), ('LO', 'ADRC'), ('HI', 'ADRC')):
        body = re.search(rf'{kind}_{ctrl}\[GAIN_N\]\s*=\s*\{{([^}}]*)\}}', text).group(1)
        values = [float(v.strip().rstrip('f')) for v in body.split(',')]
        for i, (name, v) in enumerate(zip(gt.NAMES[ctrl], values)):
            pc = (gt.lower if kind == 'LO' else gt.upper)(ctrl, name)
            if f32_bits(pc) != f32_bits(v):
                out.append((f'{kind}_{ctrl}', i, name))
    return out


def test_diff_empty_when_equal(tmp_path):
    f = tmp_path / 'gain_set.c'
    campaign = _campaign_blob().decode('utf-8')
    f.write_text(campaign, encoding='utf-8')
    assert gt.diff_with_firmware(str(f)) == [] and _oracle_diff(campaign) == []
    f.write_text(campaign.replace('36.29f', '38.0f', 1), encoding='utf-8')
    assert gt.diff_with_firmware(str(f)) == [f'HI_PID[0] kp_xy: PC {gt._f32(36.29):.9g}, firmware 38']
    f.write_text(GOOD_FW)
    got = gt.diff_with_firmware(str(f))
    want = _oracle_diff(GOOD_FW)
    assert len(want) == 24 and len(got) == len(want)
    for line, (arr, i, name) in zip(got, want):              # X5S-17: every cell named and in order
        assert line.startswith(f'{arr}[{i}] {name}: PC ')


def test_v88_source_cells_and_defaults(fw):
    raw = SOURCE.read_bytes()
    assert hashlib.sha256(raw.replace(b'\r\n', b'\n')).hexdigest() == gt.SOURCE_SHA256
    cells = json.loads(raw)
    firmware = gt.read_firmware_table(fw)
    for key, cell in cells.items():
        ctrl, alias = key.split()
        ctrl = 'ADRC' if ctrl == 'LADRC' else ctrl
        name = gt.ALIASES.get(alias, alias)
        i = gt.NAMES[ctrl].index(name)
        floor, ceiling = cell['day']['printed'], cell['tran']['printed']
        lo = 0 if name in ('ki_xy', 'ki_wz', 'pos_ki') else floor
        assert f32_bits(gt.positive_lower(ctrl, name)) == f32_bits(floor)
        assert f32_bits(firmware['LO_' + ctrl][i]) == f32_bits(gt.lower(ctrl, name)) == f32_bits(lo)
        assert f32_bits(firmware['HI_' + ctrl][i]) == f32_bits(gt.upper(ctrl, name)) == f32_bits(ceiling)
        assert gt._f32(floor) <= gt._f32(cell['mac_dinh']) <= gt._f32(ceiling)
    assert len(cells) == 14
