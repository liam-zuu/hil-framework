/* panel_app.c — see panel_app.h. */
#include "panel_app.h"

#include <stdio.h>
#include <string.h>

static int profile_n(const app_t *a)
{
    return a->c->has_profile_count ? a->c->profile_count : 0;
}

int app_home_n(const app_t *a)
{
    return profile_n(a) + 2;
}

bool app_is_update(const app_t *a, int i)
{
    return i == profile_n(a);
}

bool app_is_pinmap(const app_t *a, int i)
{
    return i == profile_n(a) + 1;
}

static bool local_entry(const app_t *a, int i)
{
    return app_is_update(a, i) || app_is_pinmap(a, i);
}

bool app_profile_ok(const app_t *a, int i)
{
    return i >= 0 && i < profile_n(a) && i < PP_PROFILES_STORED && a->c->profile_ok[i];
}

bool app_ready(const app_t *a, uint32_t now)
{
    const pp_client_t *c = a->c;
    return c->sid && pp_client_link(c, now) && c->has_st && (c->st.links & PP_L_H7);
}

static bool reset_profile(const pp_client_t *c, int profile)
{
    return c->has_extra && c->extra.reset_index != PP_PROFILE_NONE && profile == c->extra.reset_index;
}

static const char *start_problem(const app_t *a, int profile, uint32_t now)
{
    const pp_client_t *c = a->c;
    if (local_entry(a, profile))
        return NULL;                            /* local: needs no RPi5, no H7 */
    bool ready = reset_profile(c, profile) ? c->sid && pp_client_link(c, now) : app_ready(a, now);
    if (!ready)
        return "NOT READY: START not sent";
    if (!app_profile_ok(a, profile))
        return "Test list not complete: START not sent";
    return NULL;
}

bool app_start_allowed(const app_t *a, int profile, uint32_t now)
{
    return start_problem(a, profile, now) == NULL;
}

static app_screen_t base_screen(const app_t *a, uint32_t now);

bool app_proto_mismatch(const app_t *a, uint32_t now)
{
    return a->proto_foreign_recent && now - a->proto_foreign_ms < PP_NO_LINK_MS &&
           base_screen(a, now) == APP_SCR_NOLINK;
}

bool app_link_led(const app_t *a, uint32_t now)
{
    if (base_screen(a, now) != APP_SCR_NOLINK)  /* the link, also under the PIN MAP */
        return true;
    return (now / APP_LED_BLINK_MS) % 2u == 0u;
}

uint16_t app_run(const app_t *a)
{
    return a->c->has_st ? a->c->st.run_no : 0;
}

/* the RESULT of the END now is closed by the user */
static bool closed(const app_t *a)
{
    return a->c->has_st && a->closed_valid && a->closed_run == a->c->st.run_no;
}

/* the screen of the RPi5's state, the PIN MAP left out */
static app_screen_t base_screen(const app_t *a, uint32_t now)
{
    const pp_client_t *c = a->c;
    if (!c->sid || !c->has_st || !pp_client_link(c, now))
        return APP_SCR_NOLINK;
    if (c->st.run_state == PP_ST_ERROR)
        return APP_SCR_FAULT;
    if (PP_ST_IS_ACTIVE(c->st.run_state))
        return APP_SCR_RUN;
    if (c->st.run_state == PP_ST_END && !closed(a))
        return APP_SCR_RESULT;
    return APP_SCR_HOME;
}

static bool pinmap_over(app_screen_t s)
{
    return s == APP_SCR_HOME || s == APP_SCR_NOLINK;
}

app_screen_t app_screen(const app_t *a, uint32_t now)
{
    app_screen_t s = base_screen(a, now);
    return a->pinmap && pinmap_over(s) ? APP_SCR_PINMAP : s;
}

static void pinmap_open(app_t *a)
{
    a->pinmap = true;
    a->pin_page = 0;
    a->pin_sel = 0;
    snprintf(a->msg, sizeof a->msg, "PIN MAP: STOP = exit");
}

app_result_t app_result(const app_t *a)
{
    const pp_client_t *c = a->c;
    if (!c->has_st || !c->has_info || !(c->info.flags & PP_I_RESULT_VALID) || !c->info.result_run)
        return APP_RES_WAITING;                 /* no lines of any run */
    if (c->info.result_run == c->st.run_no)
        return APP_RES_FRESH;                   /* the lines of this run */
    return APP_RES_NOT_VERIFIED;                /* lines of another run: never shown here */
}

bool app_result_fresh(const app_t *a)
{
    return app_result(a) == APP_RES_FRESH;
}

static void close_result(app_t *a)
{
    if (!a->c->has_st)
        return;
    a->closed_run = a->c->st.run_no;
    a->closed_valid = true;
}

void app_init(app_t *a, pp_client_t *c)
{
    memset(a, 0, sizeof *a);
    a->c = c;
    a->drawn.result_profile = PP_PROFILE_NONE;
}

static const char *cmd_name(uint8_t cmd)
{
    switch (cmd) {
    case PP_CMD_SELECT: return "SELECT";
    case PP_CMD_START:  return "START";
    case PP_CMD_STOP:   return "STOP";
    default:            return "CMD";
    }
}

static const char *res_name(uint8_t r)
{
    switch (r) {
    case PP_RES_OK:          return "OK";
    case PP_RES_BUSY:        return "BUSY";
    case PP_RES_BAD_PROFILE: return "BAD TEST";
    case PP_RES_NOT_IDLE:    return "nothing to stop";
    case PP_RES_UNKNOWN:     return "UNKNOWN";
    case PP_RES_FAILED:      return "FAILED (effect unknown)";
    default:                 return "?";
    }
}

void app_update(app_t *a, uint32_t now)
{
    if (a->proto_foreign_n != a->proto_foreign_seen) {
        a->proto_foreign_seen = a->proto_foreign_n;
        a->proto_foreign_ms = now;
        a->proto_foreign_recent = true;
    } else if (now - a->proto_foreign_ms >= PP_NO_LINK_MS) {
        a->proto_foreign_recent = false;
    }
    pp_client_t *c = a->c;
    if (a->start_sid != c->sid) {
        a->start_sid = 0;
        a->start_feedback = false;
    }
    pp_event_t ev;
    while (pp_client_pop_event(c, &ev)) {
        a->start_feedback = ev.what == PP_EV_DONE && ev.cmd == PP_CMD_START && a->start_sid;
        if (ev.what == PP_EV_DONE)
            snprintf(a->msg, sizeof a->msg, "%s: %s", cmd_name(ev.cmd), res_name(ev.result));
        else if (ev.what == PP_EV_UNVERIFIED)
            snprintf(a->msg, sizeof a->msg, "%s: not verified (may or may not have run)", cmd_name(ev.cmd));
        else
            snprintf(a->msg, sizeof a->msg, "%s refused: busy or no link, press again", cmd_name(ev.cmd));
    }
    /* The STATUS answer and its EXTRA note can arrive in separate UART reads. A note already
     * there when START was sent belongs to an earlier reset (Sol PDS-8): only a new one counts. */
    if (a->start_feedback && reset_profile(c, a->start_profile) && !(c->extra.flags & PP_X_CHECK_VALID) &&
        c->extra.check_text[0] && strcmp(c->extra.check_text, a->start_note0) != 0 &&
        strcmp(a->msg, c->extra.check_text) != 0)
        snprintf(a->msg, sizeof a->msg, "%s", c->extra.check_text);
    if (c->has_daemon_boot && (!a->has_daemon_boot || c->daemon_boot != a->daemon_boot)) {
        a->has_daemon_boot = true;              /* another daemon: its runs count from 1 again */
        a->daemon_boot = c->daemon_boot;
        a->closed_valid = false;
    }
    if (c->has_st && a->closed_valid && c->st.run_no != a->closed_run)
        a->closed_valid = false;                /* another run seen: the closed one is over (S4) */
    /* P3: keep the cursor in the list. When the number of tests changes, a cursor on a test that
     * is gone goes to the last test (not onto a local entry), a cursor on a local entry (UPDATE
     * PANEL, PIN MAP) stays on the same entry. */
    int n = profile_n(a);
    if (a->has_list_n && a->list_n != n) {
        int old = a->list_n;
        if (old == 0)
            a->cursor = 0;                      /* a list arrives: start on its first test */
        else if (a->cursor >= old)
            a->cursor = (uint8_t)(n + (a->cursor - old));
        else if (a->cursor >= n)
            a->cursor = (uint8_t)(n > 0 ? n - 1 : 0);
    }
    a->has_list_n = true;
    a->list_n = (uint8_t)n;
    if (a->cursor > n + 1)
        a->cursor = (uint8_t)(n > 0 ? n - 1 : 0);
    if (a->pinmap && !pinmap_over(base_screen(a, now)))
        a->pinmap = false;                      /* a run, RESULT or FAULT of the RPi5 takes the glass */
}

app_view_t app_view(const app_t *a, uint32_t now)
{
    app_view_t v;
    memset(&v, 0, sizeof v);
    v.screen = app_screen(a, now);
    v.cursor = a->cursor;
    v.sid = a->c->sid;
    v.profiles_gen = a->c->profiles_gen;
    bool result = v.screen == APP_SCR_RESULT;
    v.result_profile = (result && a->c->has_st) ? a->c->st.profile : PP_PROFILE_NONE;
    v.result_run = result ? app_run(a) : 0;
    int p = v.screen == APP_SCR_HOME ? v.cursor : result ? v.result_profile : -1;
    if (p >= 0 && p != PP_PROFILE_NONE) {           /* Sol PDS-7: what START does is part of the view */
        v.start_reset = reset_profile(a->c, p);
        v.start_ok = app_start_allowed(a, p, now);
    }
    if (v.screen == APP_SCR_PINMAP) {
        v.pin_page = a->pin_page;
        v.pin_sel = a->pin_sel;
    }
    return v;
}

int app_start_profile(const app_t *a, uint32_t now)
{
    app_view_t v = app_view(a, now);
    int p = v.screen == APP_SCR_HOME ? v.cursor : v.screen == APP_SCR_RESULT ? v.result_profile : -1;
    return p == PP_PROFILE_NONE ? -1 : p;
}

bool app_view_same(const app_view_t *x, const app_view_t *y)
{
    return x->screen == y->screen && x->cursor == y->cursor && x->sid == y->sid &&
           x->profiles_gen == y->profiles_gen && x->result_profile == y->result_profile &&
           x->result_run == y->result_run && x->start_reset == y->start_reset && x->start_ok == y->start_ok &&
           x->pin_page == y->pin_page && x->pin_sel == y->pin_sel;
}

void app_drawing(app_t *a)
{
    a->drawn_valid = false;
}

void app_drawn(app_t *a, const app_view_t *v)
{
    a->drawn = *v;
    a->drawn_valid = true;
}

static void start(app_t *a, int profile, uint32_t now)
{
    const char *problem = start_problem(a, profile, now);
    if (problem) {
        snprintf(a->msg, sizeof a->msg, "%s", problem);
        return;
    }
    pp_client_t *c = a->c;
    bool already_pending = c->pending.active;
    pp_client_press(c, PP_CMD_START, (uint16_t)profile, now);
    if (!already_pending && c->pending.active) {
        a->start_sid = c->sid;
        a->start_profile = (uint8_t)profile;
        snprintf(a->start_note0, sizeof a->start_note0, "%s", c->has_extra ? c->extra.check_text : "");
    }
}

void app_buttons(app_t *a, uint8_t ev, uint32_t now)
{
    if (!ev)
        return;
    if (ev & (APP_EV_STOP | APP_EV_START | APP_EV_SELECT))
        a->start_feedback = false;
    app_screen_t s = app_screen(a, now);
    if (ev & APP_EV_STOP) {                     /* P1: always, first, nothing else this read */
        pp_client_press(a->c, PP_CMD_STOP, 0, now);
        if (s == APP_SCR_RESULT || (a->drawn_valid && a->drawn.screen == APP_SCR_RESULT))
            close_result(a);
        a->pinmap = false;                      /* also closes the PIN MAP */
        return;
    }
    app_view_t v = app_view(a, now);
    if (!a->drawn_valid || a->drawn.screen != v.screen || a->drawn.sid != v.sid ||
        a->drawn.profiles_gen != v.profiles_gen || a->drawn.result_profile != v.result_profile ||
        a->drawn.result_run != v.result_run || a->drawn.start_reset != v.start_reset ||
        a->drawn.start_ok != v.start_ok || a->drawn.pin_page != v.pin_page) {
        a->start_feedback = false;
        snprintf(a->msg, sizeof a->msg, "Screen changing: press again");   /* P2, Q3, R5 */
        return;
    }
    int n = app_home_n(a);
    switch (s) {
    case APP_SCR_HOME:
        if (ev & APP_EV_NAV)
            a->cursor = (uint8_t)((a->cursor + 1) % n);
        if (ev & APP_EV_NAV_BACK)
            a->cursor = (uint8_t)((a->cursor + n - 1) % n);
        if (ev & (APP_EV_SELECT | APP_EV_START)) {
            if (a->cursor != a->drawn.cursor) {         /* P2: the cursor moved, not drawn yet */
                snprintf(a->msg, sizeof a->msg, "Cursor moved: press again");
            } else if (app_is_pinmap(a, a->cursor)) {   /* local, nothing to the RPi5 */
                pinmap_open(a);
            } else if (app_is_update(a, a->cursor)) {   /* design 7: local, nothing to the RPi5 */
                if (ev & APP_EV_START) {
                    a->ota_request = true;
                    snprintf(a->msg, sizeof a->msg, "Panel update: starting WiFi");
                } else {
                    snprintf(a->msg, sizeof a->msg, "UPDATE PANEL: press START");
                }
            } else if (ev & APP_EV_SELECT) {
                if (app_profile_ok(a, a->cursor))
                    pp_client_press(a->c, PP_CMD_SELECT, a->cursor, now);
                else
                    snprintf(a->msg, sizeof a->msg, "Test list not complete: SELECT not sent");
            } else {
                start(a, a->cursor, now);
            }
        }
        break;
    case APP_SCR_RESULT:
        if (ev & (APP_EV_NAV | APP_EV_NAV_BACK | APP_EV_SELECT))
            close_result(a);                    /* back to HOME, nothing sent */
        else if (ev & APP_EV_START)
            start(a, a->drawn.result_profile, now);     /* the test shown, again (Q3) */
        break;
    case APP_SCR_NOLINK:                        /* design 7: UPDATE PANEL without the RPi5 */
        if (ev & APP_EV_SELECT_HOLD) {
            a->ota_request = true;
            snprintf(a->msg, sizeof a->msg, "Panel update: starting WiFi");
        } else if (ev & APP_EV_NAV) {
            pinmap_open(a);                     /* PIN MAP without the RPi5 */
        }
        break;
    case APP_SCR_PINMAP:
        if (a->pin_page == 0) {                 /* overview */
            if (ev & APP_EV_NAV)
                a->pin_sel = (uint8_t)((a->pin_sel + 1) % APP_PIN_PAIRS);
            if (ev & APP_EV_NAV_BACK)
                a->pin_sel = (uint8_t)((a->pin_sel + APP_PIN_PAIRS - 1) % APP_PIN_PAIRS);
            if (ev & (APP_EV_SELECT | APP_EV_START)) {
                if (a->pin_sel != a->drawn.pin_sel)     /* P2: open the pair the glass shows */
                    snprintf(a->msg, sizeof a->msg, "Cursor moved: press again");
                else
                    a->pin_page = (uint8_t)(a->pin_sel + 1);
            }
        } else {                                /* a pair page */
            if (ev & APP_EV_NAV)
                a->pin_page = (uint8_t)(a->pin_page % APP_PIN_PAIRS + 1);
            else if (ev & APP_EV_NAV_BACK)
                a->pin_page = (uint8_t)((a->pin_page + APP_PIN_PAIRS - 2) % APP_PIN_PAIRS + 1);
            else if (ev & APP_EV_SELECT) {
                a->pin_sel = (uint8_t)(a->pin_page - 1);
                a->pin_page = 0;
            }
        }
        break;
    default:                                    /* RUN, FAULT: only STOP does something */
        break;
    }
}
