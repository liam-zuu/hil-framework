"""panel_app.c (buttons -> commands, screen choice, result keyed on the run number) on the PC, driven over a
raw byte wire: Pi side = rpi5/panel_link.py PanelLink with the FAKE run, panel side = C parser
-> C client -> C app. One scenario per fix of Codex round 1 (Liam approved 04/11): P1 STOP,
P2 drawn screen / cursor, P3 cursor and incomplete list, P7 result lines, P8 closed RESULT.
The 2-task timing of the firmware (P5) is not modelled here: it can only be checked on a board."""
import ctypes as ct

import pytest

from test_panel_c import FRAME_FN, CPanelClient, lib    # noqa: F401  (also puts rpi5/ on sys.path)
import panel_proto as pp                                # noqa: E402
from panel_link import FakeRun, PanelLink              # noqa: E402
from test_panel_proto_v7 import seal                   # noqa: E402

lib.app_host_new.restype, lib.app_host_new.argtypes = ct.c_void_p, [ct.c_void_p]
lib.app_host_free.argtypes = [ct.c_void_p]
lib.app_host_cursor.restype, lib.app_host_cursor.argtypes = ct.c_int, [ct.c_void_p]
lib.app_host_msg.restype, lib.app_host_msg.argtypes = ct.c_char_p, [ct.c_void_p]
lib.app_host_parser_stats.restype, lib.app_host_parser_stats.argtypes = None, [ct.c_void_p, ct.c_void_p]
lib.app_start_allowed.restype, lib.app_start_allowed.argtypes = ct.c_bool, [ct.c_void_p, ct.c_int, ct.c_uint32]
lib.app_start_profile.restype, lib.app_start_profile.argtypes = ct.c_int, [ct.c_void_p, ct.c_uint32]
lib.app_proto_mismatch.restype, lib.app_proto_mismatch.argtypes = ct.c_bool, [ct.c_void_p, ct.c_uint32]
lib.app_run.restype, lib.app_run.argtypes = ct.c_uint16, [ct.c_void_p]
lib.app_host_ota_request.restype, lib.app_host_ota_request.argtypes = ct.c_bool, [ct.c_void_p]
lib.app_home_n.restype, lib.app_home_n.argtypes = ct.c_int, [ct.c_void_p]
lib.app_is_update.restype, lib.app_is_update.argtypes = ct.c_bool, [ct.c_void_p, ct.c_int]
lib.app_is_pinmap.restype, lib.app_is_pinmap.argtypes = ct.c_bool, [ct.c_void_p, ct.c_int]
lib.app_update.restype, lib.app_update.argtypes = None, [ct.c_void_p, ct.c_uint32]
lib.app_screen.restype, lib.app_screen.argtypes = ct.c_int, [ct.c_void_p, ct.c_uint32]
lib.app_buttons.restype, lib.app_buttons.argtypes = None, [ct.c_void_p, ct.c_uint8, ct.c_uint32]
lib.app_result_fresh.restype, lib.app_result_fresh.argtypes = ct.c_bool, [ct.c_void_p]
lib.app_result.restype, lib.app_result.argtypes = ct.c_int, [ct.c_void_p]


class AppView(ct.Structure):
    _fields_ = [('screen', ct.c_int), ('cursor', ct.c_uint8), ('sid', ct.c_uint32),
                ('profiles_gen', ct.c_uint32), ('result_profile', ct.c_uint8), ('result_run', ct.c_uint16),
                ('start_reset', ct.c_bool), ('start_ok', ct.c_bool), ('pin_page', ct.c_uint8), ('pin_sel', ct.c_uint8)]


lib.app_view.restype, lib.app_view.argtypes = AppView, [ct.c_void_p, ct.c_uint32]
lib.app_drawn.restype, lib.app_drawn.argtypes = None, [ct.c_void_p, ct.POINTER(AppView)]
lib.app_drawing.restype, lib.app_drawing.argtypes = None, [ct.c_void_p]
NOT_VERIFIED, WAITING, FRESH = range(3)

NAV, NAV_BACK, SELECT, START, STOP = 1, 2, 4, 8, 16
NOLINK, HOME, RUN, RESULT, FAULT, PINMAP = range(6)


class AppBench:
    def __init__(self, names=('T0', 'T1', 'T2'), run_s=1.0, epoch=4):
        self.t = 0
        self.clock = lambda: self.t / 1000
        self.wire = bytearray()
        self.run = FakeRun(names, run_s=run_s, clock=self.clock)
        self.link = PanelLink(epoch, self.run, self._w, clock=self.clock)
        self.panel = CPanelClient(iter(range(0x700, 0x800)).__next__)
        self.app = lib.app_host_new(self.panel._c)
        self.parser = lib.pp_host_parser_new(0b111110, 50)
        self.drop = lambda f: False
        self._cb = FRAME_FN(self._frame)

    def _w(self, data):
        self.wire += data
        return len(data)

    def _frame(self, _ctx, data, n):
        f = bytes(data[:n])
        if not self.drop(f):
            lib.pp_client_on_frame(self.panel._c, f, n, self.t)

    def _send_up(self):
        for f in self.panel._out:
            self.link.feed(f)
        self.panel._out = []

    def step(self, n=1, draw=True):
        for _ in range(n):
            self.t += 10
            self.panel._out = []
            data, self.wire = bytes(self.wire), bytearray()
            lib.pp_parser_feed(self.parser, data, len(data), self.t, self._cb, None)
            lib.pp_client_tick(self.panel._c, self.t)
            lib.app_host_parser_stats(self.app, self.parser)
            lib.app_update(self.app, self.t)
            if draw:
                self.draw()
            self._send_up()
            self.link.poll()

    def view(self):
        return lib.app_view(self.app, self.t)               # what a drawing started now shows

    def draw(self, view=None):
        v = self.view() if view is None else view
        lib.app_drawn(self.app, ct.byref(v))

    def press(self, ev):
        """returns the frames the press made, then sends them up"""
        self.panel._out = []
        lib.app_buttons(self.app, ev, self.t)
        lib.app_update(self.app, self.t)
        out = list(self.panel._out)
        self._send_up()
        return out

    def inject(self, frame):
        lib.pp_client_on_frame(self.panel._c, frame, len(frame), self.t)

    @property
    def result(self):
        return lib.app_result(self.app)

    @property
    def screen(self):
        return lib.app_screen(self.app, self.t)

    @property
    def run_no(self):
        return lib.app_run(self.app)                    # run of the END shown; 0 = not known

    @property
    def cursor(self):
        return lib.app_host_cursor(self.app)

    @property
    def msg(self):
        return lib.app_host_msg(self.app).decode()

    def cmds(self, cmd):
        return [e for e in self.link.log if e[1] == cmd]


def ready():
    b = AppBench()
    b.step(150)
    assert b.screen == HOME and b.panel.profile_count == 3
    return b


@pytest.fixture
def reset_bench():
    b = AppBench(names=('T0', 'RESET DUT'))
    b.run.h7 = False
    b.drop = lambda f: f[0] == pp.START_EXTRA
    b.step(150)
    b.press(NAV)
    b.draw()
    assert b.screen == HOME and b.cursor == 1 and b.panel.extra is None
    return b


def test_reset_start_uses_the_advertised_index_without_h7(reset_bench):
    b = reset_bench
    b.inject(pp.encode_extra(pp.Extra(sid=b.panel.sid, reset_index=1)))
    assert not lib.app_ready(b.app, b.t)
    assert lib.app_start_allowed(b.app, 1, b.t)
    assert b.press(START) == [] and b.msg == 'Screen changing: press again'   # Sol PDS-7: not drawn yet
    b.draw()
    assert lib.app_start_profile(b.app, b.t) == 1
    cmd, = map(pp.decode, b.press(START))
    assert (cmd.cmd, cmd.arg) == (pp.CMD_START, 1)


def test_reset_start_requires_a_live_link(reset_bench):
    b = reset_bench
    b.inject(pp.encode_extra(pp.Extra(sid=b.panel.sid, reset_index=1)))
    b.t += pp.NO_LINK_MS
    b.draw()
    assert b.panel.sid and b.screen == NOLINK
    assert not lib.app_start_allowed(b.app, 1, b.t) and b.press(START) == []


@pytest.mark.parametrize(('index', 'foreign'), [(None, False), (pp.PROFILE_NONE, False),
                                                (0, False), (1, True)])
def test_start_without_h7_requires_current_extra_naming_this_entry(reset_bench, index, foreign):
    b = reset_bench
    if index is not None:
        b.inject(pp.encode_extra(pp.Extra(sid=b.panel.sid + foreign, reset_index=index)))
    assert not lib.app_start_allowed(b.app, 1, b.t)
    assert b.press(START) == [] and 'NOT READY' in b.msg


def test_reset_start_requires_the_profile_name(reset_bench):
    b = reset_bench
    b.inject(pp.encode_profile(b.panel.sid, 0, 3, 'T0'))  # changed list, only name 0 received
    b.inject(pp.encode_extra(pp.Extra(sid=b.panel.sid, reset_index=1)))
    b.draw()
    assert not lib.app_start_allowed(b.app, 1, b.t)
    assert b.press(START) == [] and 'not complete' in b.msg


@pytest.mark.parametrize('note_before_ack', [False, True])
def test_reset_answer_uses_extra_note_even_if_cursor_moved(reset_bench, note_before_ack):
    b = reset_bench
    extra = pp.Extra(sid=b.panel.sid, reset_index=1)
    b.inject(pp.encode_extra(extra))
    b.draw()
    b.run.start = lambda index: pp.RES_FAILED
    b.press(START)
    extra.check_text = 'DUT reset: no wire'
    if note_before_ack:
        b.press(NAV)
        b.inject(pp.encode_extra(extra))
        assert b.msg != extra.check_text
    b.step(10)
    if not note_before_ack:
        assert b.msg == 'START: FAILED (effect unknown)'
        b.press(NAV)
        _feed(b, pp.encode_extra(extra))
    assert b.msg == extra.check_text


def test_run_check_is_not_a_reset_note(reset_bench):
    b = reset_bench
    b.inject(pp.encode_extra(pp.Extra(sid=b.panel.sid, reset_index=1, flags=pp.X_CHECK_VALID,
                                      check_run=1, check_code=pp.CHK_RUNNING, check_text='checking')))
    b.draw()
    b.run.start = lambda index: pp.RES_BUSY
    b.press(START)
    b.step(10)
    assert b.msg == 'START: BUSY'


def test_an_earlier_reset_note_never_relabels_a_new_answer_pds8(reset_bench):
    # Sol PDS-8: reset 1 done, reset 2 fails before its own EXTRA arrives: the old note stays out
    b = reset_bench
    extra = pp.Extra(sid=b.panel.sid, reset_index=1, check_text='DUT reset done')
    b.inject(pp.encode_extra(extra))
    b.draw()
    b.run.start = lambda index: pp.RES_FAILED
    b.press(START)
    b.step(10)
    assert b.msg == 'START: FAILED (effect unknown)'
    extra.check_text = 'DUT reset: no wire'
    _feed(b, pp.encode_extra(extra))
    assert b.msg == 'DUT reset: no wire'


def test_extra_naming_the_cursor_entry_changes_the_view_pds7(reset_bench):
    # Sol PDS-7: the START rule of the entry under the cursor is part of what was drawn
    b = reset_bench
    before = b.view()
    assert not before.start_reset and not before.start_ok
    b.inject(pp.encode_extra(pp.Extra(sid=b.panel.sid, reset_index=1)))
    after = b.view()
    assert after.start_reset and after.start_ok
    assert not lib.app_view_same(ct.byref(before), ct.byref(after))
    assert b.press(START) == [] and b.msg == 'Screen changing: press again'


def test_refused_reset_press_does_not_relabel_a_normal_start_answer():
    b = ready()
    b.inject(pp.encode_extra(pp.Extra(sid=b.panel.sid, reset_index=1, check_text='DUT reset done')))
    b.press(START)
    b.press(NAV)
    b.draw()
    assert b.press(START) == []
    b.step(10)
    assert b.msg == 'START: OK'


def test_proto_mismatch_only_on_no_link_within_window_from_last_growth():
    b = AppBench()
    b.drop = lambda f: True
    status = bytearray(pp.encode_status(pp.Status())[:-2])
    status[1] = 6
    foreign = seal(status)
    assert not lib.app_proto_mismatch(b.app, b.t)
    b.wire += foreign
    b.step()
    assert b.screen == NOLINK and lib.app_proto_mismatch(b.app, b.t)
    b.step(40)
    b.wire += foreign
    b.step()
    last = b.t
    b.step(49)
    assert lib.app_proto_mismatch(b.app, last + pp.NO_LINK_MS - 1)
    assert not lib.app_proto_mismatch(b.app, last + pp.NO_LINK_MS)
    b.step()
    assert not lib.app_proto_mismatch(b.app, b.t)
    b.drop = lambda f: False
    b.step(100)
    b.wire += foreign
    b.step()
    assert b.screen == HOME and not lib.app_proto_mismatch(b.app, b.t)


def test_stop_right_after_start_before_any_status_reaches_the_run_codex_p1():
    b = ready()
    b.press(START)
    b.press(STOP)                                       # still HOME: no STATUS since START
    b.step(300)
    assert b.cmds(pp.CMD_STOP) and b.run.outcome == pp.OUT_USER_STOP


def test_stop_wins_over_start_in_the_same_read_codex_p1():
    b = ready()
    b.press(START | STOP)
    b.step(100)
    assert b.cmds(pp.CMD_STOP) and not b.cmds(pp.CMD_START) and b.run.state == pp.ST_IDLE


def test_stop_on_result_is_sent_and_closes_the_screen_codex_p1():
    b = ready()
    b.press(START)
    b.step(250)
    assert b.screen == RESULT
    b.press(STOP)
    b.step(30)
    assert b.screen == HOME and b.cmds(pp.CMD_STOP)[-1][3] in ('ran', 'repeated')


def test_start_after_nav_not_yet_drawn_is_not_used_codex_p2():
    b = ready()
    b.press(NAV)                                        # cursor 1, glass still shows 0
    b.press(START)
    assert not b.cmds(pp.CMD_START) and 'press again' in b.msg
    b.step(1)                                           # drawn
    b.press(START)
    b.step(30)
    assert [e[1] for e in b.cmds(pp.CMD_START)] == [pp.CMD_START] and b.run.profile == 1


def test_nav_and_start_in_one_read_does_not_start_codex_p2():
    b = ready()
    b.press(NAV | START)
    b.step(30)
    assert not b.cmds(pp.CMD_START)


def test_start_against_a_screen_not_drawn_yet_is_ignored_codex_p2():
    b = ready()
    b.press(START)
    b.step(30)
    assert b.screen == RUN
    b.step(220, draw=False)                             # run ended: model RESULT, glass RUN
    assert b.screen == RESULT
    b.press(START)
    b.step(5, draw=False)
    assert len(b.cmds(pp.CMD_START)) == 1 and 'Screen changing' in b.msg


def test_cursor_follows_a_shorter_list_codex_p3():
    b = ready()
    for _ in range(2):
        b.press(NAV)
        b.step(1)
    assert b.cursor == 2
    b.run = FakeRun(['X'], run_s=1.0, clock=b.clock)
    b.link = PanelLink(9, b.run, b._w, clock=b.clock)   # daemon restart with one test
    b.step(200)
    assert b.panel.profile_count == 1 and b.cursor == 0
    b.press(START)
    b.step(30)
    assert b.run.profile == 0


def test_no_start_for_a_test_whose_name_has_not_arrived_codex_p3():
    b = AppBench()
    b.drop = lambda f: f[0] == pp.START_PROFILE and f[6] == 1     # name of test 1 never arrives
    b.step(150)
    b.press(NAV)
    b.step(1)
    b.press(START)
    b.step(30)
    assert not b.cmds(pp.CMD_START) and 'not complete' in b.msg
    b.press(SELECT)
    assert not b.cmds(pp.CMD_SELECT)


def test_result_lines_of_the_previous_run_are_not_shown_codex_p7():
    b = ready()
    b.press(START)
    b.step(250)
    assert b.screen == RESULT and lib.app_result_fresh(b.app)
    b.press(NAV)                                        # close RESULT A
    b.step(1)
    b.drop = lambda f: f[0] == pp.START_INFO            # every INFO of run B lost
    b.press(START)
    b.step(250)
    assert b.screen == RESULT and b.result == NOT_VERIFIED and b.run_no == 2   # A's lines held, not shown
    b.drop = lambda f: False
    b.step(120)                                         # INFO of B: its lines (R1-R5, S1-S6)
    assert b.result == FRESH and b.run_no == 2 == b.panel.info.result_run


def test_closed_result_does_not_hide_the_next_one_codex_p8():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)
    b.step(1)
    assert b.screen == HOME
    b.drop = lambda f: f[0] == pp.START_STATUS and b.run.state in pp.ST_ACTIVE   # B never seen active
    b.press(START)
    b.step(300)
    b.drop = lambda f: False
    b.step(50)
    assert b.run.state == pp.ST_END and b.screen == RESULT


@pytest.mark.parametrize('ev', [NAV, NAV_BACK, SELECT, START])
def test_buttons_do_nothing_on_run_and_no_link_except_stop(ev):
    b = AppBench()
    b.step(1)
    assert b.screen == NOLINK and b.press(ev) == []         # frames of the press itself (Q7)
    if ev == NAV:                                       # NAV on NO LINK opens the PIN MAP (Liam 30/11)
        assert b.screen == PINMAP
        b.press(STOP)
        assert b.screen == NOLINK
    b.step(150)
    b.press(START)
    b.step(30)
    assert b.screen == RUN
    n = len(b.link.log)
    assert b.press(ev) == []
    b.step(5)
    assert not [e for e in b.link.log[n:] if e[1] in (pp.CMD_START, pp.CMD_SELECT, pp.CMD_STOP)]


def test_cursor_clamped_when_the_list_shrinks_inside_a_session_codex_p3():
    b = ready()
    for _ in range(2):
        b.press(NAV)
        b.step(1)
    assert b.cursor == 2
    f = pp.encode_profile(b.panel.sid, 0, 1, 'X')       # same session, list of one
    lib.pp_client_on_frame(b.panel._c, f, len(f), b.t)
    lib.app_update(b.app, b.t)
    assert b.panel.profile_count == 1 and b.cursor == 0


def test_run_started_elsewhere_shows_its_result_after_a_closed_one_codex_p8():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # close RESULT A
    b.step(1)
    b.run.start(2)                                      # run B started from the PC, not the panel
    b.step(250)
    assert b.run.state == pp.ST_END and b.screen == RESULT


def test_run_started_elsewhere_and_never_seen_active_still_shows_result_codex_p8():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)
    b.step(1)
    b.drop = lambda f: f[0] == pp.START_STATUS and b.run.state in pp.ST_ACTIVE
    b.run.start(2)                                      # from the PC; every active STATUS lost
    b.step(250)
    b.drop = lambda f: False
    b.step(30)
    assert b.run.state == pp.ST_END and b.screen == RESULT


def test_a_normal_run_shows_its_result_codex_q1():
    b = ready()
    b.press(START)
    b.step(250)
    assert b.screen == RESULT and b.result == FRESH


def test_result_of_the_run_before_is_not_shown_under_the_new_end_codex_q1_r1():
    """An INFO with A's lines that arrives after the START of B is never shown under END B:
    STATUS names run 2, the lines belong to run 1."""
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)
    b.step(1)
    b.drop = lambda f: f[0] == pp.START_INFO            # the link's own INFO of run B lost
    old = pp.Info(sid=b.panel.sid, flags=pp.I_RESULT_VALID, result=('OLD A', '', ''), result_run=1)
    b.press(START)
    b.inject(pp.encode_info(old))                       # before any STATUS of B
    b.step(250)
    assert b.run.state == pp.ST_END and b.screen == RESULT and b.result == NOT_VERIFIED and b.run_no == 2


def test_start_replaced_by_stop_and_a_short_run_still_shows_result_codex_q2():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # close RESULT A
    b.step(1)
    b.drop = lambda f: f[0] == pp.START_STATUS and b.run.state in pp.ST_ACTIVE
    b.press(START)
    b.press(STOP)                                       # STOP before the START ACK
    b.step(40)                                          # run B: PREPARE -> STOPPING -> END in 0.3 s
    b.drop = lambda f: False
    b.step(20)
    assert b.run.state == pp.ST_END and b.screen == RESULT


def test_link_gap_does_not_reopen_a_closed_result_codex_q2():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)
    b.step(1)
    assert b.screen == HOME
    b.drop = lambda f: f[0] == pp.START_STATUS          # 0.8 s without STATUS: NO LINK
    b.step(80)
    assert b.screen == NOLINK
    b.drop = lambda f: False
    b.step(20)
    assert b.screen == HOME


def test_start_answered_busy_gives_the_closed_state_back_codex_q2():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)
    b.step(1)
    b.run.start = lambda i: pp.RES_BUSY
    b.press(START)
    b.step(30)
    assert b.screen == HOME and 'BUSY' in b.msg


def test_view_drawn_before_a_list_change_does_not_start_the_new_test_codex_q3():
    b = ready()
    old = b.view()                                      # snapshot taken for a drawing
    b.inject(pp.encode_profile(b.panel.sid, 0, 3, 'RENAMED'))
    lib.app_update(b.app, b.t)
    b.draw(old)                                         # the drawing finishes with the old list
    assert b.press(START) == [] and 'press again' in b.msg
    b.draw()
    assert [f[8] for f in b.press(START)] == [pp.CMD_START]


def test_only_stop_during_a_redraw_that_changes_the_view_codex_q3():
    b = ready()
    lib.app_drawing(b.app)
    assert b.press(START) == [] and b.press(SELECT) == []
    assert [f[8] for f in b.press(STOP)] == [pp.CMD_STOP]


def test_run_again_uses_the_test_shown_codex_q3():
    b = ready()
    b.press(NAV)
    b.step(1)
    b.press(START)                                      # test 1
    b.step(250)
    assert b.screen == RESULT
    out = b.press(START)
    assert [(f[8], pp.decode(f).arg) for f in out] == [(pp.CMD_START, 1)]


def test_list_shrinks_then_grows_old_names_not_reused_codex_q4():
    b = ready()
    sid = b.panel.sid
    b.inject(pp.encode_profile(sid, 0, 1, 'X'))
    b.inject(pp.encode_profile(sid, 0, 3, 'Y'))         # new list of 3, names 1 and 2 not here yet
    lib.app_update(b.app, b.t)
    b.draw()
    for _ in range(2):
        b.press(NAV)
        b.draw()
    assert b.cursor == 2 and b.press(START) == [] and 'not complete' in b.msg


def test_rejection_message_not_overwritten_by_an_ack_in_the_same_pass_codex_q8():
    b = ready()
    b.press(SELECT)                                     # SELECT in flight, reaches the link
    b.t += 10
    b.link.poll()                                       # the ACK (STATUS) is on the wire
    b.panel._out = []
    data, b.wire = bytes(b.wire), bytearray()
    lib.pp_parser_feed(b.parser, data, len(data), b.t, b._cb, None)
    lib.pp_client_tick(b.panel._c, b.t)
    lib.app_update(b.app, b.t)                          # firmware order: update, buttons, update
    lib.app_buttons(b.app, NAV | START, b.t)
    lib.app_update(b.app, b.t)
    assert 'Cursor moved' in b.msg


def test_two_runs_in_a_row_both_show_their_result():
    b = ready()
    for k in (0, 1):
        b.press(START)
        b.step(250)
        assert b.screen == RESULT and b.result == FRESH, k
        b.press(NAV)
        b.step(1)


def test_run_started_elsewhere_and_seen_active_shows_a_verified_result():
    b = ready()
    b.run.start(2)                                      # from the PC
    b.step(250)
    assert b.screen == RESULT and b.result == FRESH


def test_start_on_a_result_not_drawn_yet_is_not_used_codex_q3():
    b = ready()
    b.press(START)                                      # test 0
    b.step(250)
    assert b.screen == RESULT                           # glass: RESULT of test 0
    b.run.start(2)                                      # PC runs test 2; panel does not redraw
    b.step(250, draw=False)
    assert b.press(START) == [] and 'press again' in b.msg


# ── Codex rounds 3-4 R1-R5, S1-S6 (Liam 04/11, PANEL session: "(a) Sửa gốc + R3", then
#    "A: run_no vào STATUS"): every STATUS names its run, INFO names the run of its lines ──

def _status(b, state, run_no, **kw):
    return pp.encode_status(b.link.sess.fill(pp.Status(run_state=state, run_no=run_no,
                                                       links=pp.L_RPI | pp.L_H7, **kw)))


def _feed(b, *frames):
    """frames in one RX pass, in this order, then app_update (firmware order)"""
    for f in frames:
        lib.pp_client_on_frame(b.panel._c, f, len(f), b.t)
    lib.app_update(b.app, b.t)


def test_short_run_from_the_pc_with_its_active_status_lost_does_not_show_the_old_lines_r1():
    b = ready()
    b.press(START)
    b.step(250)
    assert b.screen == RESULT and b.result == FRESH and b.run_no == 1     # RESULT A open
    b.drop = lambda f: f[0] == pp.START_STATUS and b.run.state in pp.ST_ACTIVE
    b.run.start(2)                                      # B from the PC, stopped at once
    b.run.stop()
    while b.run.state != pp.ST_END:
        b.step(1)
    b.drop = lambda f: False
    b.step(12)                                          # END B on the panel
    assert not (b.result == FRESH and b.run_no == 1)    # never A's lines under END B
    b.step(150)
    assert b.screen == RESULT and b.run_no == 2 and b.result == WAITING   # B: user stop, no lines


def test_start_then_stop_right_after_end_a_with_status_lost_r1():
    b = ready()
    b.press(START)
    b.step(250)
    b.drop = lambda f: f[0] == pp.START_STATUS and b.run.state in pp.ST_ACTIVE
    b.press(START)
    b.step(3)
    b.press(STOP)
    while b.run.state != pp.ST_END:
        b.step(1)
    b.drop = lambda f: False
    b.step(12)
    assert not (b.result == FRESH and b.run_no == 1)
    b.step(150)
    assert b.screen == RESULT and b.run_no == 2


def test_end_a_never_seen_and_every_info_of_b_lost_does_not_show_a_under_end_b_s1():
    """Codex round 4 S1: INFO with A's lines goes out before the STATUS END of A, the PC starts
    B before that STATUS is due, so the panel never sees END A; every INFO of B is lost."""
    b = ready()
    b.press(START)
    b.drop = lambda f: f[0] == pp.START_STATUS and pp.decode(f).run_state == pp.ST_END
    while b.run.state != pp.ST_END:
        b.step(1)
    for _ in range(40):                                 # A's INFO arrives, END A never
        if b.panel.info is not None and b.panel.info.result_run == 1:
            break
        b.step(1)
    assert b.panel.info.result_run == 1 and b.screen == RUN
    b.run.start(0)                                      # B from the PC, before STATUS END A
    b.drop = lambda f: f[0] == pp.START_INFO            # every INFO of B lost
    seen = []
    for _ in range(250):
        b.step(1)
        seen.append((b.screen, b.result, b.run_no))
    assert b.run.state == pp.ST_END and b.screen == RESULT and b.run_no == 2
    assert not [x for x in seen if x[0] == RESULT and x[1] == FRESH]      # A's lines never shown


def test_growing_status_delay_does_not_reopen_a_closed_result_r2():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # close RESULT A
    b.step(1)
    held = []
    t0 = b.t

    def hold(f):                                        # STATUS of the same END A delayed 600 ms
        if f[0] == pp.START_STATUS and b.t < t0 + 600:
            held.append(f)
            return True
        return False
    b.drop = hold
    seen = set()
    for _ in range(60):
        b.step(1)
        seen.add(b.screen)
    for f in held:
        b.inject(f)                                     # the delayed copies arrive late, in order
    lib.app_update(b.app, b.t)
    b.drop = lambda f: False
    for _ in range(150):
        b.step(1)
        seen.add(b.screen)
    assert seen <= {HOME, NOLINK} and b.screen == HOME


def test_short_status_gap_inside_a_closed_end_does_not_reopen_it_s3():
    b = ready()
    b.drop = lambda f: f[0] == pp.START_INFO            # the panel never gets A's INFO
    b.press(START)
    b.step(250)
    assert b.screen == RESULT and b.result == WAITING
    b.press(NAV)                                        # close RESULT A without its lines
    b.step(1)
    t0 = b.t
    b.drop = lambda f: f[0] == pp.START_INFO or (f[0] == pp.START_STATUS and b.t < t0 + 300)
    seen = set()
    for _ in range(80):
        b.step(1)
        seen.add(b.screen)
    b.drop = lambda f: False
    for _ in range(150):
        b.step(1)
        seen.add(b.screen)
    assert seen == {HOME}


def test_start_pressed_twice_keeps_the_closed_state_r3():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # close RESULT A
    b.step(1)
    b.run.start = lambda i: pp.RES_BUSY                 # START answered: nothing started
    n0 = len(b.cmds(pp.CMD_START))
    first = b.press(START)
    second = b.press(START)                             # refused by the client: nothing sent
    assert [f[8] for f in first] == [pp.CMD_START] and second == []
    b.step(30)
    assert b.screen == HOME and len(b.cmds(pp.CMD_START)) == n0 + 1 and 'BUSY' in b.msg


def test_active_status_then_info_in_one_read_counts_the_info_r4():
    b = ready()
    b.press(START)
    b.step(250)
    assert b.result == FRESH and b.run_no == 1
    sid = b.panel.sid
    _feed(b, _status(b, pp.ST_RUN, 2), pp.encode_info(pp.Info(sid=sid)))    # B running, no lines
    assert b.screen == RUN and b.run_no == 2
    b.t += 10
    res = pp.Info(sid=sid, flags=pp.I_RESULT_VALID, result=('B lines', '', ''), result_run=2)
    _feed(b, _status(b, pp.ST_END, 2, outcome=pp.OUT_COMPLETED), pp.encode_info(res))
    assert b.screen == RESULT and b.result == FRESH and b.run_no == 2


def test_info_of_b_before_its_first_status_does_not_move_a_closed_a_to_b_s2():
    b = ready()
    b.drop = lambda f: f[0] == pp.START_INFO            # A's INFO lost
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # close END A
    b.step(1)
    assert b.screen == HOME
    _feed(b, pp.encode_info(pp.Info(sid=b.panel.sid)))  # INFO of B (no lines) before B's STATUS
    assert b.screen == HOME
    b.drop = lambda f: False
    b.run.start(1)                                      # B from the PC
    b.step(250)
    assert b.run.state == pp.ST_END and b.screen == RESULT and b.run_no == 2


@pytest.mark.parametrize('lose_info', [False, True])
def test_nav_on_result_a_glass_while_b_ended_with_the_same_test_does_not_close_b_r5_s5(lose_info):
    b = ready()
    if lose_info:
        b.drop = lambda f: f[0] == pp.START_INFO        # S5: neither run has its lines
    b.press(START)                                      # test 0, run 1
    b.step(250)
    assert b.screen == RESULT and b.run_no == 1         # glass: RESULT run 1
    b.run.start(0)                                      # PC: test 0 again, run 2
    b.step(250, draw=False)                             # the panel does not redraw
    assert b.screen == RESULT and b.run_no == 2
    assert b.press(NAV) == [] and 'Screen changing' in b.msg
    assert b.screen == RESULT                           # B not closed
    b.draw()
    b.press(NAV)
    assert b.screen == HOME


def test_closed_run_number_used_again_is_not_hidden_s4():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # run 1 closed
    b.step(1)
    sid = b.panel.sid
    b.t += 10
    _feed(b, _status(b, pp.ST_RUN, 2))                  # another run seen
    b.t += 10
    res = pp.Info(sid=sid, flags=pp.I_RESULT_VALID, result=('again', '', ''), result_run=1)
    _feed(b, _status(b, pp.ST_END, 1, outcome=pp.OUT_COMPLETED), pp.encode_info(res))  # number 1 again
    assert b.screen == RESULT and b.result == FRESH and b.run_no == 1


def test_close_while_info_is_lost_stays_closed_when_it_arrives():
    b = ready()
    b.press(START)
    b.step(250)
    b.drop = lambda f: f[0] == pp.START_INFO            # INFO of B lost for now
    b.press(START)
    b.step(250)
    assert b.screen == RESULT and b.run_no == 2 and b.result == NOT_VERIFIED   # A's lines held
    b.press(NAV)                                        # close END B
    assert b.screen == HOME
    b.drop = lambda f: False
    b.step(150)                                         # INFO of B arrives
    assert b.run_no == 2 and b.screen == HOME


def test_closed_end_does_not_hide_a_later_run():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # END A closed
    b.step(1)
    b.run.start(1)                                      # B from the PC
    b.step(250)
    assert b.run_no == 2 and b.screen == RESULT and b.result == FRESH


def test_run_number_follows_the_run_manager():
    b = ready()
    for k in (1, 2, 3):
        b.press(START)
        b.step(250)
        assert b.screen == RESULT and b.run_no == k == b.run.run_no and b.result == FRESH
        b.press(NAV)
        b.step(1)


def test_new_daemon_forgets_the_closed_run():
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # run 1 closed
    b.step(1)
    b.run = FakeRun(('T0', 'T1', 'T2'), run_s=1.0, clock=b.clock)
    b.link = PanelLink(9, b.run, b._w, clock=b.clock)   # daemon restart: runs count from 1 again
    b.step(200)
    b.press(START)
    b.step(250)
    assert b.run_no == 1 and b.screen == RESULT and b.result == FRESH


def test_lines_of_another_run_are_never_shown_as_this_runs_result():
    b = ready()
    b.press(START)
    b.step(250)
    sid = b.panel.sid
    b.t += 10
    other = pp.Info(sid=sid, flags=pp.I_RESULT_VALID, result=('run 1 lines', '', ''), result_run=1)
    _feed(b, _status(b, pp.ST_END, 2, outcome=pp.OUT_COMPLETED), pp.encode_info(other))
    assert b.run_no == 2 and b.result == NOT_VERIFIED


def test_new_daemon_whose_first_status_already_ends_run_1_shows_it():
    """Closed run 1 of the old daemon; the new daemon runs its own run 1 before the panel's
    first STATUS of the new session gets through: same number, another daemon."""
    b = ready()
    b.press(START)
    b.step(250)
    b.press(NAV)                                        # run 1 of daemon 4 closed
    b.step(1)
    b.run = FakeRun(('T0', 'T1', 'T2'), run_s=1.0, clock=b.clock)
    b.link = PanelLink(9, b.run, b._w, clock=b.clock)
    b.run.start(0)                                      # run 1 of daemon 9, from the PC
    b.drop = lambda f: f[0] == pp.START_STATUS and b.run.state != pp.ST_END
    b.step(300)
    b.drop = lambda f: False
    b.step(100)
    assert b.run_no == 1 and b.screen == RESULT and b.result == FRESH


lib.app_view_same.restype, lib.app_view_same.argtypes = ct.c_bool, [ct.POINTER(AppView), ct.POINTER(AppView)]


def test_views_of_two_runs_are_not_the_same_r5():
    x = AppView(RESULT, 0, 1, 2, 0, 1)
    y = AppView(RESULT, 0, 1, 2, 0, 2)
    assert lib.app_view_same(ct.byref(x), ct.byref(x)) and not lib.app_view_same(ct.byref(x), ct.byref(y))


# ---- LINK LED (Liam 05/11: "thêm đèn link đi, nếu không dùng thì thôi") ----

lib.app_link_led.restype, lib.app_link_led.argtypes = ct.c_bool, [ct.c_void_p, ct.c_uint32]
lib.app_ready.restype, lib.app_ready.argtypes = ct.c_bool, [ct.c_void_p, ct.c_uint32]


def _led_over(b, ms):
    """LED state at every 10 ms step for ms milliseconds, with the bench running"""
    out = []
    for _ in range(ms // 10):
        b.step(1)
        out.append((b.t, lib.app_link_led(b.app, b.t)))
    return out


def test_link_led_blinks_before_the_link_is_up():
    b = AppBench()
    b.step(1)
    assert b.screen == NOLINK
    t0 = 1000
    got = [lib.app_link_led(b.app, t0 + k) for k in (0, 499, 500, 999, 1000)]
    assert got == [True, True, False, False, True]                      # 500 ms on, 500 ms off


def test_link_led_steady_while_the_link_is_up():
    # Liam 29/11: "cho nó sáng đều khi có link, còn nó chớp khi mất link"
    b = ready()
    samples = _led_over(b, 2000)
    assert b.screen != NOLINK
    assert all(on for _, on in samples)


def test_link_led_blinks_when_the_link_is_lost_and_steady_when_back():
    b = ready()
    b.drop = lambda f: True                                             # the Pi goes silent
    for _ in range(300):
        b.step(1)
        if b.screen == NOLINK:
            break
    assert b.screen == NOLINK
    samples = _led_over(b, 1200)
    assert b.screen == NOLINK
    assert all(on == ((t // 500) % 2 == 0) for t, on in samples)
    assert any(on for _, on in samples) and not all(on for _, on in samples)
    b.drop = lambda f: False
    for _ in range(300):
        b.step(1)
        if b.screen != NOLINK:
            break
    assert b.screen != NOLINK
    assert all(on for _, on in _led_over(b, 1000))


def test_link_led_is_about_the_rpi5_not_the_h7():
    b = AppBench()
    b.run.h7 = False                                                    # Pi answers, H7 does not
    b.step(150)
    assert b.screen == HOME and not lib.app_ready(b.app, b.t)
    samples = _led_over(b, 1000)
    assert all(on for _, on in samples)                                 # still steady: H7 not counted



# ---- UPDATE PANEL (Liam 29/11, design 7) -------------------------------------------------

def _to_update(b):
    for _ in range(3):
        b.press(NAV)
        b.draw()
    assert b.cursor == 3 and lib.app_is_update(b.app, 3) and lib.app_home_n(b.app) == 5


def test_update_panel_then_pin_map_end_the_home_list_and_nav_wraps_through_them():
    b = ready()
    _to_update(b)
    b.press(NAV)
    assert b.cursor == 4 and lib.app_is_pinmap(b.app, 4)
    b.press(NAV)
    assert b.cursor == 0
    b.press(NAV_BACK)
    assert b.cursor == 4


def test_start_on_update_panel_asks_for_ota_and_sends_nothing_to_the_pi():
    b = ready()
    b.run.h7 = False                            # local: needs neither the H7 nor a test list entry
    b.step(10)
    _to_update(b)
    assert lib.app_start_allowed(b.app, 3, b.t) and not lib.app_ready(b.app, b.t)
    assert b.press(SELECT) == [] and b.msg == 'UPDATE PANEL: press START'
    assert not lib.app_host_ota_request(b.app)
    assert b.press(START) == [] and b.msg == 'Panel update: starting WiFi'
    assert lib.app_host_ota_request(b.app)


SELECT_HOLD = 32   # APP_EV_SELECT_HOLD (Liam 29/11: "Mở từ NO LINK")


def test_select_hold_on_no_link_asks_for_ota_without_the_pi():
    b = AppBench()
    b.drop = lambda f: True                     # no RPi5 at all
    b.step(10)
    assert b.screen == NOLINK
    assert b.press(SELECT) == [] and not lib.app_host_ota_request(b.app)    # the press alone: nothing
    assert b.press(SELECT_HOLD) == [] and lib.app_host_ota_request(b.app)
    assert b.msg == 'Panel update: starting WiFi'


def test_select_hold_does_nothing_outside_no_link():
    b = ready()
    assert b.screen == HOME
    assert b.press(SELECT_HOLD) == [] and not lib.app_host_ota_request(b.app)


def test_stop_wins_over_select_hold_on_no_link():
    b = AppBench()
    b.drop = lambda f: True
    b.step(10)
    b.press(STOP | SELECT_HOLD)
    assert not lib.app_host_ota_request(b.app)


def test_update_panel_press_waits_for_the_drawn_cursor():
    b = ready()
    for _ in range(3):
        b.press(NAV)
    assert b.cursor == 3
    assert b.press(START) == [] and not lib.app_host_ota_request(b.app)
    assert b.msg in ('Cursor moved: press again', 'Screen changing: press again')


# ---- PIN MAP (Liam 30/11 at CODE_HOPHIL and CODE_PANEL) ---------------------------------

def _drawn_press(b, ev):
    out = b.press(ev)
    b.draw()
    return out


def test_pin_map_is_the_last_home_entry_and_opens_locally():
    b = ready()
    b.run.h7 = False                                     # local: needs neither the H7 nor a test
    b.step(10)
    for _ in range(4):
        _drawn_press(b, NAV)
    assert b.cursor == 4 and lib.app_is_pinmap(b.app, 4) and lib.app_start_allowed(b.app, 4, b.t)
    assert _drawn_press(b, SELECT) == [] and b.screen == PINMAP     # nothing sent to the Pi
    v = b.view()
    assert (v.screen, v.pin_page, v.pin_sel) == (PINMAP, 0, 0)
    out = b.press(STOP)                                  # P1: STOP still goes to the Pi, and closes
    assert [f[8] for f in out] == [pp.CMD_STOP] and b.screen == HOME


def test_start_on_pin_map_entry_opens_it_too():
    b = ready()
    for _ in range(4):
        _drawn_press(b, NAV)
    assert _drawn_press(b, START) == [] and b.screen == PINMAP and not lib.app_host_ota_request(b.app)


def test_nav_on_no_link_opens_pin_map_without_the_pi():
    b = AppBench()
    b.drop = lambda f: True                              # no RPi5 at all
    b.step(10)
    assert b.screen == NOLINK
    _drawn_press(b, NAV)
    assert b.screen == PINMAP
    assert _drawn_press(b, SELECT_HOLD) == [] and not lib.app_host_ota_request(b.app)   # no OTA from the map
    b.press(STOP)
    assert b.screen == NOLINK


def test_link_led_still_blinks_under_pin_map_on_no_link():
    b = AppBench()
    b.drop = lambda f: True
    b.step(10)
    _drawn_press(b, NAV)
    assert b.screen == PINMAP
    states = {lib.app_link_led(b.app, t) for t in range(b.t, b.t + 1000, 100)}
    assert states == {True, False}


def test_overview_pair_choice_waits_for_the_drawn_cursor_then_pages_wrap():
    b = ready()
    for _ in range(4):
        _drawn_press(b, NAV)
    _drawn_press(b, SELECT)
    b.press(NAV)                                         # pair 1, not drawn yet
    b.press(SELECT)
    assert b.view().pin_page == 0 and b.msg == 'Cursor moved: press again'
    b.draw()
    _drawn_press(b, SELECT)
    assert b.view().pin_page == 2                        # bars 2 + 4
    _drawn_press(b, NAV)
    assert b.view().pin_page == 3                        # bars 3 + 6
    _drawn_press(b, NAV)
    assert b.view().pin_page == 1                        # wraps to bars 1 + 5
    _drawn_press(b, NAV_BACK)
    assert b.view().pin_page == 3
    _drawn_press(b, SELECT)                              # back to the overview, on that pair
    v = b.view()
    assert (v.pin_page, v.pin_sel) == (0, 2)
    _drawn_press(b, NAV_BACK)
    assert b.view().pin_sel == 1


def test_page_change_not_drawn_takes_no_other_button():
    b = ready()
    for _ in range(4):
        _drawn_press(b, NAV)
    _drawn_press(b, SELECT)
    _drawn_press(b, SELECT)                              # open pair 0 (drawn)
    b.press(NAV)                                         # page 2, not drawn
    b.press(NAV)
    assert b.view().pin_page == 2 and b.msg == 'Screen changing: press again'


def test_a_run_of_the_pi_closes_the_pin_map():
    b = ready()
    for _ in range(4):
        _drawn_press(b, NAV)
    _drawn_press(b, SELECT)
    assert b.screen == PINMAP
    assert b.run.start(0) == pp.RES_OK                   # e.g. START from the web page
    b.step(80)
    assert b.screen in (RUN, RESULT) and not b.view().pin_page
    b.step(300)
    assert b.screen == RESULT
    _drawn_press(b, NAV)                                 # close the RESULT
    b.step(2)
    assert b.screen == HOME                              # the map stays closed after the run


def test_cursor_on_a_local_entry_stays_on_it_when_the_list_changes():
    b = ready()
    for _ in range(4):
        _drawn_press(b, NAV)
    assert lib.app_is_pinmap(b.app, b.cursor)
    f = pp.encode_profile(b.panel.sid, 0, 1, 'X')       # same session, list of one
    lib.pp_client_on_frame(b.panel._c, f, len(f), b.t)
    lib.app_update(b.app, b.t)
    assert b.panel.profile_count == 1 and b.cursor == 2 and lib.app_is_pinmap(b.app, 2)
