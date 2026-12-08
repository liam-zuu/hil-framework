/*
 * panel_app.h — what the panel does with buttons and what screen it shows, as plain C (no
 * Arduino), so it runs in the firmware and in the PC tests (panel/test_host).
 *
 * Codex round 1 (Liam approved 04/11: "duyệt sửa cả 16") and round 2 (Liam 04/11: "sửa xong
 * mở vòng 3"):
 *  P1      STOP always goes to the protocol client, on every screen, before anything else in
 *          the same button read; on RESULT it also closes the screen.
 *  P2, Q3  every other button is read against what the glass SHOWS (app_drawn: screen,
 *          cursor, session, list version, test of the RESULT shown); while a redraw that
 *          changes any of these is going on (app_drawing), only STOP is taken.
 *  P3, Q4  the cursor is kept inside the current list; SELECT/START/run-again only for a test
 *          whose name has arrived in the current list.
 *
 * Codex rounds 3-4 (R1-R5, S1-S6; Liam 04/11, PANEL session: "(a) Sửa gốc + R3", then "A:
 * run_no vào STATUS"): the result generation rules of P7/P8/Q1/Q2 (START, active run, END
 * phase start from phase_ds, cleared INFO) are gone, and nothing is inferred. Every STATUS
 * names its run (st.run_no), INFO names the run its result lines belong to (result_run):
 *  - the run of the END shown is st.run_no of the newest STATUS;
 *  - result lines are shown only when INFO result_run == st.run_no (APP_RES_FRESH); no lines
 *    of this run yet: "waiting"; lines of another run held: "not verified" (never drawn);
 *  - "RESULT closed" belongs to one run number; it is forgotten as soon as a STATUS of another
 *    run arrives (so a run number used again after 65535 runs is never hidden) and when the
 *    daemon changes (daemon_boot: run numbers start again). A link gap inside the same END
 *    does not reopen it;
 *  - the view holds the run of the RESULT shown (R5).
 * Assumption kept from the protocol (panel_proto.py, B25): frames arrive in order, no old
 * copy of a STATUS arrives late.
 */
#ifndef PANEL_APP_H
#define PANEL_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "panel_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    APP_EV_NAV      = 1 << 0,   /* NAV short press: next test */
    APP_EV_NAV_BACK = 1 << 1,   /* NAV held: previous test (repeats) */
    APP_EV_SELECT   = 1 << 2,
    APP_EV_START    = 1 << 3,
    APP_EV_STOP     = 1 << 4,
    /* SELECT held >= SELECT_HOLD_MS (buttons.h), once per press. Only the NO LINK screen uses it:
     * UPDATE PANEL without the RPi5 (Liam 29/11 at CODE_PANEL: "Mở từ NO LINK"; design 7). */
    APP_EV_SELECT_HOLD = 1 << 5,
};

/* APP_SCR_PINMAP: the HIL box pin map, local, needs no RPi5 (Liam 30/11 at CODE_HOPHIL: "để tôi có thể
 * nhìn ảnh phân bố chân này trên màn hình Panel luôn"; at CODE_PANEL: overview first, then three pages
 * of two bars each, 1 + 5, 2 + 4, 3 + 6, drawn turned as the box is seen from the panel). Opened by
 * PIN MAP on HOME (after UPDATE PANEL) or NAV on NO LINK; shown only over HOME or NO LINK: a run, a
 * RESULT or a FAULT of the RPi5 closes it. Overview: NAV / NAV held moves the pair, SELECT or START
 * opens it; a pair page: NAV next pair, NAV held previous, SELECT back to the overview; STOP closes. */
typedef enum { APP_SCR_NOLINK, APP_SCR_HOME, APP_SCR_RUN, APP_SCR_RESULT, APP_SCR_FAULT,
               APP_SCR_PINMAP } app_screen_t;
#define APP_PIN_PAIRS 3   /* pages after the overview: bars 1 + 5, 2 + 4, 3 + 6 */
typedef enum { APP_RES_NOT_VERIFIED, APP_RES_WAITING, APP_RES_FRESH } app_result_t;

/* what the glass shows: the inputs a button is read against */
typedef struct {
    app_screen_t screen;
    uint8_t  cursor;
    uint32_t sid;
    uint32_t profiles_gen;
    uint8_t  result_profile;     /* test of the RESULT shown (PP_PROFILE_NONE elsewhere) */
    uint16_t result_run;         /* run (st.run_no) of the RESULT shown; 0 elsewhere (R5) */
    bool     start_reset;        /* START here is RESET DUT (EXTRA reset_index; Sol PDS-7) */
    bool     start_ok;           /* START here would be sent (app_start_allowed) */
    uint8_t  pin_page;           /* PIN MAP: 0 overview, 1..APP_PIN_PAIRS a pair (0 elsewhere) */
    uint8_t  pin_sel;            /* PIN MAP overview: pair under the cursor, 0..APP_PIN_PAIRS-1 */
} app_view_t;

typedef struct {
    pp_client_t *c;
    uint8_t  cursor;                 /* test index under the cursor (HOME) */
    bool     drawn_valid;            /* false before the first drawing and during app_drawing */
    app_view_t drawn;
    bool     has_daemon_boot;  uint16_t daemon_boot;   /* run numbers belong to this daemon */
    bool     closed_valid;  uint16_t closed_run;       /* RESULT of this run closed by the user */
    uint32_t start_sid;              /* session and profile of the last START sent */
    uint8_t  start_profile;
    bool     start_feedback;         /* its answer is displayed and EXTRA may still add a reset note */
    char     start_note0[sizeof(((pp_extra_t *)0)->check_text)];   /* EXTRA note when it was sent (PDS-8) */
    uint32_t proto_foreign_n;
    uint8_t  proto_foreign_ver;
    uint32_t proto_foreign_seen, proto_foreign_ms;
    bool     proto_foreign_recent;
    bool     ota_request;            /* START on UPDATE PANEL: main.cpp enters the OTA mode (design 7) */
    bool     pinmap;                 /* PIN MAP open (shown only over HOME or NO LINK) */
    bool     has_list_n;  uint8_t list_n;   /* number of RPi5 tests at the last app_update (cursor rule) */
    uint8_t  pin_page, pin_sel;      /* as app_view_t */
    char     msg[56];                /* feedback line */
} app_t;

void app_init(app_t *a, pp_client_t *c);
/* after the UART bytes and pp_client_tick of this pass, with the same now */
void app_update(app_t *a, uint32_t now);
app_screen_t app_screen(const app_t *a, uint32_t now);
bool app_ready(const app_t *a, uint32_t now);       /* link + H7 answering */
bool app_start_allowed(const app_t *a, int profile, uint32_t now);
/* UPDATE PANEL (Liam 29/11, design 7): a local entry after the RPi5's tests on HOME; START on it
 * asks main.cpp for the OTA mode, nothing is sent to the RPi5 */
int app_home_n(const app_t *a);               /* HOME entries: the RPi5's tests + UPDATE PANEL + PIN MAP */
bool app_is_update(const app_t *a, int i);
bool app_is_pinmap(const app_t *a, int i);    /* the PIN MAP entry (last on HOME) */
/* the test START would act on: cursor on HOME, the test shown on RESULT; -1 elsewhere */
int app_start_profile(const app_t *a, uint32_t now);
bool app_proto_mismatch(const app_t *a, uint32_t now);

/* LINK LED (separate LED, Liam 05/11: "thêm đèn link đi, nếu không dùng thì thôi"): steady on
 * while the link to the RPi5 is up (the screen is not NO LINK), blink APP_LED_BLINK_MS on,
 * APP_LED_BLINK_MS off while it is down or not up yet; off when the firmware does not run.
 * Returns the LED state to drive now (brightness: src/main.cpp LINK_DUTY). Liam 29/11 at
 * CODE_PANEL: "cho nó sáng đều khi có link, còn nó chớp khi mất link" (was: slow blink when up,
 * 100 ms fast blink when down). */
#define APP_LED_BLINK_MS 500u
bool app_link_led(const app_t *a, uint32_t now);
bool app_profile_ok(const app_t *a, int i);         /* test i is in the list and its name arrived */
app_result_t app_result(const app_t *a);
uint16_t app_run(const app_t *a);                   /* st.run_no of the newest STATUS; 0 = none */
bool app_result_fresh(const app_t *a);              /* app_result() == APP_RES_FRESH */
void app_buttons(app_t *a, uint8_t ev, uint32_t now);
/* the view a drawing would put on the glass, from the (copied) state */
app_view_t app_view(const app_t *a, uint32_t now);
bool app_view_same(const app_view_t *x, const app_view_t *y);
/* drawing side: app_drawing() before a redraw that changes the view, app_drawn() after it */
void app_drawing(app_t *a);
void app_drawn(app_t *a, const app_view_t *v);

#ifdef __cplusplus
}
#endif
#endif
