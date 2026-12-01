"""Exercise the firmware drawing code on the host RGB565 display. Needs gcc/g++ on PATH."""
from collections import Counter
import math
from dataclasses import replace
import pathlib
import subprocess
import sys

import pytest
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'rpi5'))
import panel_proto as pp

SID, RUN = 0x1234, 3  # render_main.cpp base()


@pytest.fixture(scope='module')
def rendered(tmp_path_factory):
    out = tmp_path_factory.mktemp('screens')
    r = subprocess.run([sys.executable, str(HERE / 'ui_render' / 'render_screens.py'), str(out)],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return out, r.stdout


def test_all_screens_render_without_missing_glyphs(rendered):
    out, log = rendered
    assert 'missing_glyphs 0' in log
    # bench 05/11: fillScreen on the sprite cleared only x < 320, old pixels stayed on the right
    assert 'stale_pixels 0' in log
    pngs = sorted(p.name for p in out.glob('*.png') if p.name != 'sheet.png')
    assert len(pngs) == 30 and (out / 'sheet.png').exists()
    assert pngs[12:] == ['13_home_sha_ok.png', '14_home_sha_wrong_cursor_reset.png',
                         '15_run_fault_banner.png', '15w_run_web.png', '16_nolink_proto_mismatch.png',
                         '17_result_track_clean.png', '17w_result_web.png', '18_result_track_bad.png',
                         '19_result_track_partial.png', '20_result_other_run_track.png',
                         '21_home_update_panel.png', '22_ota_waiting.png', '23_ota_receiving.png',
                         '24_home_pin_map.png', '25_pinmap_overview.png', '26_pinmap_pair1.png',
                         '27_pinmap_pair2.png', '28_pinmap_pair3.png']


@pytest.fixture
def probe(rendered, tmp_path):
    out, _ = rendered

    def draw(*frames):
        wire = tmp_path / 'frames.bin'
        wire.write_bytes(b''.join(frames))
        log = subprocess.check_output([out / 'build/render.exe', tmp_path, wire], text=True).splitlines()
        words = Counter(line[5:] for line in log if line.startswith('text '))
        signature = next(line for line in log if line.startswith('signature '))
        with Image.open(tmp_path / 'probe.ppm') as img:
            return words, img.copy(), signature

    return draw


# Layout 1 (Liam 01/12): verdict on the first line, reason on the second; a panel run that passed
# every rule it can check is CLEAN (green) with "SPIfix n/a" in small grey, not a yellow label.
@pytest.mark.parametrize(('code', 'label'), [
    (pp.CHK_CLEAN_NO_SPIFIX, ('CLEAN', 'SPIfix n/a')), (pp.CHK_CLEAN, ('CLEAN',)),
    (pp.CHK_BAD, ('BAD', 'pos_reset +1')), (pp.CHK_INCONCLUSIVE, ('INCONCLUSIVE', 'pos_reset +1')),
    (pp.CHK_RUNNING, ('checking...',)), (pp.CHK_NONE, None), (255, None),
])
def test_result_check_text_requires_valid_extra_for_displayed_run(probe, code, label):
    check = pp.Extra(sid=SID, flags=pp.X_CHECK_VALID, check_run=RUN, check_code=code,
                     check_text='pos_reset +1')
    blank, _, _ = probe()
    assert blank['no check'] == 1
    assert not any(s.startswith(('CLEAN', 'BAD', 'INCONCLUSIVE', 'checking...', 'SPIfix')) for s in blank)
    want = blank - Counter(['no check']) + Counter(label) if label else blank
    assert probe(pp.encode_extra(check))[0] == want
    assert probe(pp.encode_extra(replace(check, check_run=RUN - 1)))[0] == blank
    assert probe(pp.encode_extra(replace(check, flags=0)))[0] == blank


def test_plot_uses_one_scale_and_lifts_pen_at_missing_chunk(probe):
    # Three sides of a 100 mm square, displaced far from the origin.
    left = pp.Track(SID, RUN, pp.TR_REF, 0, 3, ((32000, -32500), (32000, -32400)))
    right = replace(left, chunk=2, points=((32100, -32400), (32100, -32500)))
    empty = [pp.encode_track(pp.Track(SID, RUN, k, 0, 1)) for k in (pp.TR_PLANT, pp.TR_DUT)]
    frames = [pp.encode_track(t) for t in (right, left)] + empty
    words, img, _ = probe(*frames)
    assert all(words[s] == 1 for s in ('ref', 'plant', 'DUT', 'partial', 'Waiting for result...'))

    def ref_pixels(img):
        ref = img.getpixel((22, 98))  # legend swatch
        return {(x, y) for x in range(12, 292) for y in range(112, 270) if img.getpixel((x, y)) == ref}

    pixels = ref_pixels(img)
    xs, ys = {x for x, y in pixels}, {y for x, y in pixels}
    # no bridge: two columns, never more than one pixel of each in a row (the start ring covers
    # the bottom of the left column)
    assert len(xs) == 2 and max(Counter(y for _, y in pixels).values()) <= 2
    assert max(xs) - min(xs) == max(ys) - min(ys) > 50
    assert 12 < min(xs) < max(xs) < 291 and 116 <= min(ys) < max(ys) <= 262

    # Adjacent received chunks join. The third point now runs across the top.
    middle = replace(left, chunk=1, points=((32050, -32400),))
    words, img, _ = probe(*frames, pp.encode_track(middle))
    assert not words['partial']
    ref = img.getpixel((22, 98))
    top_row = next(y for y in range(112, 270) if any(img.getpixel((x, y)) == ref for x in range(12, 292)))
    assert sum(img.getpixel((x, top_row)) == ref for x in range(12, 292)) > 50

    # Stale INFO matches the stale TRACK, but neither belongs to the displayed run.
    info = pp.Info(sid=SID, flags=pp.I_RESULT_VALID, result_run=RUN - 1, result=('old', '', ''))
    stale_info = pp.encode_info(info)
    no_track = probe(stale_info)
    stale = probe(stale_info, pp.encode_track(replace(left, run_no=RUN - 1)))
    # the narrow column of layout 1 breaks the message at a space
    assert stale[0]['no trajectory'] and stale[0]['Result of another run'] and stale[0]['(see PC)']
    assert not stale[0]['old'] and not stale[0]['ref']
    assert stale[1].tobytes() == no_track[1].tobytes()


def test_result_signature_tracks_chunk_replacements_and_check_updates(probe):
    t = pp.Track(SID, RUN, pp.TR_DUT, 0, 2, ((7, -3),))
    variants = [t, replace(t, run_no=RUN + 1), replace(t, chunk=1), replace(t, count=3),
                replace(t, points=()), replace(t, points=((-1, 2),))]
    assert len({probe(pp.encode_track(v))[2] for v in variants}) == len(variants)
    e = pp.Extra(sid=SID, flags=pp.X_CHECK_VALID, check_run=RUN, check_code=pp.CHK_BAD)
    checks = [e, replace(e, flags=0), replace(e, check_run=RUN - 1),
              replace(e, check_code=pp.CHK_RUNNING), replace(e, check_text='CRC')]
    assert len({probe(pp.encode_extra(v))[2] for v in checks}) == len(checks)


@pytest.mark.parametrize('reverse', [False, True])
def test_plot_turns_the_long_axis_level(probe, reverse):
    # Liam 01/12: the figure 8 lies on the 45 deg diagonal in the world frame; the panel draws the
    # long axis of the reference level. A straight diagonal ref must come out as one level row.
    pts = tuple((i * 100, i * 100) for i in range(11))
    ref = pp.Track(SID, RUN, pp.TR_REF, 0, 1, pts[::-1] if reverse else pts)
    empty = [pp.encode_track(pp.Track(SID, RUN, k, 0, 1)) for k in (pp.TR_PLANT, pp.TR_DUT)]
    _, img, _ = probe(pp.encode_track(ref), *empty)
    colour = img.getpixel((22, 98))  # legend swatch
    pixels = {(x, y) for x in range(12, 292) for y in range(112, 270) if img.getpixel((x, y)) == colour}
    rows = Counter(y for _, y in pixels)
    line = max(rows, key=rows.get)
    # one level row; the end dot (radius 2) adds a few pixels within 3 rows of it
    assert rows[line] > 200 and all(abs(y - line) <= 3 for y in rows)


def test_plot_keeps_a_round_path_unturned(probe):
    # A 600 x 400 mm rectangle ring sampled every 100 mm, turned 30 deg: its long axis is at 30 deg
    # but the axis ratio (variance ratio 1.84) is below 1.5^2, so it is drawn as sent and no side
    # comes out level (without the guard the long sides would be level rows).
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    side = ([(x, 0) for x in range(0, 600, 100)] + [(600, y) for y in range(0, 400, 100)]
            + [(x, 400) for x in range(600, 0, -100)] + [(0, y) for y in range(400, 0, -100)])
    ring = tuple((round(x * c - y * s), round(x * s + y * c)) for x, y in side)
    ref = pp.Track(SID, RUN, pp.TR_REF, 0, 1, ring)
    empty = [pp.encode_track(pp.Track(SID, RUN, k, 0, 1)) for k in (pp.TR_PLANT, pp.TR_DUT)]
    _, img, _ = probe(pp.encode_track(ref), *empty)
    colour = img.getpixel((22, 98))
    pixels = {(x, y) for x in range(12, 292) for y in range(112, 270) if img.getpixel((x, y)) == colour}
    rows = Counter(y for _, y in pixels)
    assert len(pixels) > 200 and max(rows.values()) < 20


def test_web_chip_only_for_a_web_run(probe):
    # Liam 01/12: a run started from the web shows a "WEB" chip (EXTRA bit 2); other bits keep it off
    base = pp.Extra(sid=SID, flags=pp.X_CHECK_VALID, check_run=RUN, check_code=pp.CHK_CLEAN)
    words, _, sig = probe(pp.encode_extra(base))
    web_words, _, web_sig = probe(pp.encode_extra(replace(base, flags=base.flags | pp.X_WEB_RUN)))
    assert not words['WEB'] and web_words['WEB'] == 1 and web_sig != sig
    assert web_words - Counter(['WEB']) == words


def test_plot_marks_the_start_and_the_end_of_each_complete_series(probe):
    # Liam 01/12: "đầu chung + cuối mỗi đường": a white ring where the ref starts, a dot in the
    # series colour where a complete series ends; a partial series gets no end dot.
    ref = pp.Track(SID, RUN, pp.TR_REF, 0, 1, tuple((i * 100, 0) for i in range(11)))
    plant0 = pp.Track(SID, RUN, pp.TR_PLANT, 0, 2, tuple((i * 100, 300) for i in range(11)))
    plant1 = replace(plant0, chunk=1, points=())
    dut = pp.encode_track(pp.Track(SID, RUN, pp.TR_DUT, 0, 1))
    _, partial, _ = probe(pp.encode_track(ref), pp.encode_track(plant0), dut)
    _, done, _ = probe(pp.encode_track(ref), pp.encode_track(plant0), pp.encode_track(plant1), dut)
    region = [(x, y) for x in range(12, 292) for y in range(112, 270)]
    white = [p for p in region if done.getpixel(p) == (255, 255, 255)]
    assert white and max(x for x, _ in white) < 60          # ring at the left end, where the ref starts
    card = done.getpixel((15, 140))
    swatches = []                                            # legend swatches: ref, plant, DUT
    for x in range(14, 290):
        c = done.getpixel((x, 98))
        if c != card and c != done.getpixel((x - 1, 98)) and c == done.getpixel((x + 8, 98)):
            swatches.append(c)
    plant = swatches[1]
    def ends(img, colour):                                   # coloured pixels off the line row, right end
        rows = Counter(y for x, y in region if img.getpixel((x, y)) == colour)
        line = max(rows, key=rows.get)
        return sum(n for y, n in rows.items() if y != line)
    assert ends(partial, plant) == 0 and ends(done, plant) > 0
    assert ends(done, swatches[0]) > 0                        # the ref ends too


def test_controller_name_in_capitals_whatever_the_rpi5_sends(probe):
    # Liam 01/12 at CODE_BAN: "LADRC và PID viết in hoa full"; older daemons send the env "ladrc"
    info = pp.Info(sid=SID, flags=pp.I_RESULT_VALID, result_run=RUN, ctrl='ladrc', ctrl_src=pp.CTRL_SRC_FW,
                   result=('completed #3', '', ''))
    words, _, _ = probe(pp.encode_info(info))
    assert any(w.startswith('LADRC') for w in words) and not any('ladrc' in w for w in words)
