/* ui.cpp - screens of panel M2, new look (Liam 05/11, PANEL session: "khá đẹp rồi đấy, làm
 * theo bản mới đi"; mock-up 03_CODE/docs/panel/2026-11-05_Mockup_Panel_M2_giao_dien_moi_v1.html
 * in the thesis repo): dark background, rounded cards and chips, smooth (anti-aliased) fonts.
 * Screen selection and START eligibility come from lib/panel_app.
 *
 * Fonts: src/fonts/ (one header per font), made by tools/make_vlw_font.py (DejaVu Sans). One smooth font is
 * loaded at a time (TFT_eSPI keeps a single gFont), so text() switches only when it changes.
 * Only the characters of make_vlw_font.py may be drawn (ASCII, µ, ·; ui_font_big: digits . - ? E s):
 * a missing one shows as an empty box.
 * Every smooth shape and every text gets the colour it is drawn on (bg), so nothing is read
 * back from the sprite.
 */
#include "ui.h"

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <cfloat>
#include <cmath>

#include "fonts/ui_font_big.h"
#include "fonts/ui_font_body.h"
#include "fonts/ui_font_bold.h"
#include "fonts/ui_font_head.h"
#include "fonts/ui_font_small.h"
#include "pin_map_data.h"
#include "pins.h"

namespace {

TFT_eSPI     g_tft;
TFT_eSprite  g_spr(&g_tft);
TFT_eSPI    *g = &g_tft;      /* draw target: the full-screen sprite in PSRAM when it exists */
bool         g_spr_ok = false;

const int W = 480, H = 320, FOOT = 290;

constexpr uint16_t rgb(uint32_t c)
{
    return (uint16_t)(((c >> 8) & 0xF800) | ((c >> 5) & 0x07E0) | ((c >> 3) & 0x001F));
}

/* palette (mock-up v1) */
const uint16_t BG = rgb(0x0E1116), CHIP = rgb(0x1A1F27), CARD = rgb(0x151A21), LINE = rgb(0x1F2530),
               RING = rgb(0x2A313C), DIV = rgb(0x232A35), TXT = rgb(0xE6E9EE), MUTED = rgb(0x8B95A5),
               DIM = rgb(0x5B6474), ROWTXT = rgb(0xAEB6C2), WHITE = rgb(0xFFFFFF),
               GREEN = rgb(0x22C55E), GREEN_T = rgb(0x86EFAC), GREEN_BG = rgb(0x14532D),
               GREEN_DEEP = rgb(0x052E16), GREEN_H = rgb(0x4ADE80), GREEN_PALE = rgb(0xBBF7D0),
               AMBER = rgb(0xF59E0B), AMBER_T = rgb(0xFCD34D), AMBER_BG = rgb(0x451A03),
               AMBER_DEEP = rgb(0x2B1403),
               RED = rgb(0xEF4444), RED_T = rgb(0xFCA5A5), RED_BG = rgb(0x450A0A), RED_DEEP = rgb(0x2A0A0A),
               RED_CHIP = rgb(0x7F1D1D), RED_PALE = rgb(0xFECACA), RED_TXT = rgb(0xFEE2E2),
               BLUE = rgb(0x3B82F6), BLUE_T = rgb(0x93C5FD), BLUE_BG = rgb(0x1E293B),
               ROW_SEL = rgb(0x172554), BLUE_CHIP = rgb(0x1E3A8A), BLUE_PALE = rgb(0xBFDBFE);

#define DOT "\xC2\xB7"        /* · */
#define MICRO "\xC2\xB5"      /* µ */

const uint8_t *g_font = nullptr;

/* ascent of a VLW array: 5th big-endian int32 of the header (make_vlw_font.py) */
int ascent_of(const uint8_t *f)
{
    return (f[16] << 24) | (f[17] << 16) | (f[18] << 8) | f[19];
}

void use_font(const uint8_t *f)
{
    if (f != g_font) {
        g->loadFont(f);
        g_font = f;
    }
}

int width_of(const char *s, const uint8_t *f)
{
    use_font(f);
    return g->textWidth(s);
}

/* text with its BASELINE at y (as in the mock-up); returns the x after it */
int text(int x, int y, const char *s, const uint8_t *f, uint16_t fg, uint16_t bg)
{
    use_font(f);
    g->setTextColor(fg, bg);
    g->setTextDatum(TL_DATUM);
    g->drawString(s, x, y - ascent_of(f));
    return x + g->textWidth(s);
}

int text_c(int cx, int y, const char *s, const uint8_t *f, uint16_t fg, uint16_t bg)
{
    return text(cx - width_of(s, f) / 2, y, s, f, fg, bg);
}

int text_r(int rx, int y, const char *s, const uint8_t *f, uint16_t fg, uint16_t bg)
{
    return text(rx - width_of(s, f), y, s, f, fg, bg);
}

void card(int x, int y, int w, int h, int r, uint16_t fill, uint16_t bg)
{
    g->fillSmoothRoundRect(x, y, w, h, r, fill, bg);
}

/* card with a 1 px border */
void card_line(int x, int y, int w, int h, int r, uint16_t fill, uint16_t line, uint16_t bg)
{
    g->fillSmoothRoundRect(x, y, w, h, r, line, bg);
    g->fillSmoothRoundRect(x + 1, y + 1, w - 2, h - 2, r - 1, fill, line);
}

/* pill with centred text; returns its width */
int pill(int x, int y, int h, const char *s, const uint8_t *f, uint16_t fill, uint16_t fg, uint16_t bg, int pad)
{
    int w = width_of(s, f) + 2 * pad;
    card(x, y, w, h, h / 2, fill, bg);
    text(x + pad, y + h / 2 + ascent_of(f) / 2, s, f, fg, fill);
    return w;
}

const char *phase_name(uint8_t st)
{
    switch (st) {
    case PP_ST_IDLE:     return "IDLE";
    case PP_ST_PREPARE:  return "PREPARE";
    case PP_ST_ARM:      return "ARM";
    case PP_ST_RUN:      return "RUN";
    case PP_ST_STOPPING: return "STOPPING";
    case PP_ST_END:      return "END";
    case PP_ST_ERROR:    return "ERROR";
    default:             return "?";
    }
}

void quality_text(uint8_t q, char *out, size_t n)
{
    if (!q) {
        snprintf(out, n, "OK");
        return;
    }
    snprintf(out, n, "%s%s%s%s%s", (q & PP_Q_LOST) ? "LOST " : "", (q & PP_Q_SP_STALE) ? "SP-OLD " : "",
             (q & PP_Q_SPI_STALE) ? "SPI-OLD " : "", (q & PP_Q_DUT_UNCONF) ? "DUT? " : "",
             (q & PP_Q_DATA_INVALID) ? "INVALID" : "");
    size_t k = strlen(out);
    if (k && out[k - 1] == ' ')
        out[k - 1] = 0;
}

/* controller name and where it comes from (INFO ctrl_src) */
struct Ctrl {
    const char *name;           /* "-" when unknown */
    const char *state;          /* "Not verified" / "From #FW" / "Unknown" */
    uint16_t    state_col;
};

/* controller and env names in capitals on the glass whatever the RPi5 sends (Liam 01/12 at
 * CODE_BAN: "chỗ LADRC và PID viết in hoa full hết lên chứ"; older daemons sent "ladrc") */
const char *upper(const char *s, char *buf, size_t n)
{
    size_t i = 0;
    for (; s[i] && i + 1 < n; i++)
        buf[i] = (s[i] >= 'a' && s[i] <= 'z') ? (char)(s[i] - 'a' + 'A') : s[i];
    buf[i] = 0;
    return buf;
}

Ctrl ctrl_of(const pp_client_t *c)
{
    static char name[PP_CTRL_LEN + 1];
    if (!c->has_info || c->info.ctrl_src == PP_CTRL_SRC_NONE || !c->info.ctrl[0])
        return {"-", "Unknown", MUTED};
    upper(c->info.ctrl, name, sizeof name);
    if (c->info.ctrl_src == PP_CTRL_SRC_FW)
        return {name, "From #FW", GREEN_T};
    return {name, "Not verified", AMBER};    /* from the load profile */
}

/* "name · ctrl · state" on one line, small font */
void run_line(int x, int y, const pp_client_t *c, bool with_name, uint16_t name_col, uint16_t muted, uint16_t bg)
{
    Ctrl k = ctrl_of(c);
    char s[48];
    if (with_name) {
        const char *p = c->st.profile == PP_PROFILE_NONE ? "-" : ui_profile_name(c, c->st.profile);
        snprintf(s, sizeof s, "%s " DOT " ", p);
        x = text(x, y, s, ui_font_small, name_col, bg);
    }
    snprintf(s, sizeof s, "%s " DOT " ", k.name);
    x = text(x, y, s, ui_font_small, muted, bg);
    text(x, y, k.state, ui_font_small, k.state_col, bg);
}

/* ---- health bar -------------------------------------------------------------------- */

enum Lamp { LAMP_OK, LAMP_BAD, LAMP_UNKNOWN };

int chip(int x, const char *label, Lamp l)
{
    int w = 24 + width_of(label, ui_font_small) + 10;
    card(x, 7, w, 24, 12, CHIP, BG);
    if (l == LAMP_UNKNOWN) {
        g->fillSmoothCircle(x + 14, 19, 5, DIM, CHIP);
        g->fillSmoothCircle(x + 14, 19, 3, CHIP, DIM);
    } else {
        g->fillSmoothCircle(x + 14, 19, 5, l == LAMP_OK ? GREEN : RED, CHIP);
    }
    text(x + 24, 24, label, ui_font_small, l == LAMP_UNKNOWN ? MUTED : TXT, CHIP);
    return w;
}

void health_bar(const PanelView &v)
{
    const pp_client_t *c = v.a->c;
    bool link = c->sid && pp_client_link(c, v.now);
    int x = 8;
    x += chip(x, "RPi5", link ? LAMP_OK : LAMP_BAD) + 6;
    x += chip(x, "H7", (link && c->has_st && (c->st.links & PP_L_H7)) ? LAMP_OK : LAMP_BAD) + 6;
    Lamp esp = LAMP_UNKNOWN;                    /* not known yet (no H7 status bit) */
    if (link && c->has_st && (c->st.links & PP_L_ESP32_KNOWN))
        esp = (c->st.links & PP_L_ESP32) ? LAMP_OK : LAMP_BAD;
    chip(x, "ESP32", esp);

    char a[24], b[24];
    if (link && c->has_info && (c->info.flags & PP_I_LOOP_VALID)) {
        snprintf(a, sizeof a, "%u " MICRO "s", c->info.loop_us);
        snprintf(b, sizeof b, " " DOT " Ovr %u", c->info.overruns);
        int xr = 472 - width_of(b, ui_font_small);
        int xa = xr - width_of(a, ui_font_small);
        text_r(xa - 6, 24, "Loop", ui_font_small, MUTED, BG);
        text(xa, 24, a, ui_font_small, TXT, BG);
        text(xr, 24, b, ui_font_small, MUTED, BG);
    } else {
        text_r(472, 24, "Loop  -", ui_font_small, DIM, BG);
    }
}

void footer(const PanelView &v)
{
    g->drawFastHLine(0, FOOT, W, LINE);
    text(12, FOOT + 20, v.a->msg, ui_font_small, MUTED, BG);
}

/* ---- screens ----------------------------------------------------------------------- */

void scr_nolink(const PanelView &v)
{
    g->drawSmoothArc(240, 132, 37, 31, 0, 360, RING, BG, false);
    g->drawSmoothArc(240, 132, 37, 31, 180, 270, AMBER, BG, true);   /* 0 = 6 o'clock, clockwise */
    text_c(240, 208, "NO LINK", ui_font_head, AMBER, BG);
    if (app_proto_mismatch(v.a, v.now)) {
        char s[48];
        snprintf(s, sizeof s, "Protocol v%u, panel v%u: reflash", v.a->proto_foreign_ver, PP_VERSION);
        text_c(240, 236, s, ui_font_body, AMBER_T, BG);
    } else {
        text_c(240, 236, v.a->c->sid ? "No STATUS from the RPi5" : "Waiting for the RPi5 daemon",
               ui_font_body, MUTED, BG);
    }
    if (v.a->c->stop.active)
        text_c(240, 266, "STOP pending (resending)", ui_font_bold, RED_T, BG);
    else
        text_c(240, 270, "Hold SELECT 3 s: update panel (WiFi)", ui_font_small, MUTED, BG);
}

void firmware_line(const pp_client_t *c)
{
    const pp_extra_t &e = c->extra;
    bool has_sha = c->has_extra && e.dut_sha[0];
    char dut[16];
    snprintf(dut, sizeof dut, "DUT %.8s", has_sha ? e.dut_sha : "-");
    int x = text(12, 111, dut, ui_font_small, TXT, BG);
    if (has_sha) {
        const char *state = "";
        uint16_t col = MUTED;
        switch (e.sha_state) {
        case PP_SHA_OK:       state = "OK";    col = GREEN_T; break;
        case PP_SHA_MISMATCH: state = "WRONG"; col = AMBER;   break;
        case PP_SHA_DIRTY:    state = "DIRTY"; col = AMBER;   break;
        case PP_SHA_NONE:     break;
        default:              state = "?";     break;
        }
        if (state[0])
            x = text(x + 4, 111, state, ui_font_small, col, BG);
    }
    int h7_x = 468 - width_of("H7 -", ui_font_small);
    char env[sizeof e.dut_env];
    upper(e.dut_env, env, sizeof env);
    if (c->has_extra && env[0] && x + 12 + width_of(env, ui_font_small) + 12 <= h7_x)
        text(x + 12, 111, env, ui_font_small, MUTED, BG);
    text(h7_x, 111, "H7 -", ui_font_small, MUTED, BG);
}

/* HOME row name: the RPi5's test, or the local UPDATE PANEL entry after them (design 7). Only
 * here: elsewhere a profile index is always one of the RPi5's tests. */
const char *home_name(const app_t *a, int i)
{
    return app_is_update(a, i) ? "UPDATE PANEL" : app_is_pinmap(a, i) ? "PIN MAP" : ui_profile_name(a->c, i);
}

void scr_home(const PanelView &v)
{
    const pp_client_t *c = v.a->c;
    Ctrl k = ctrl_of(c);
    text(12, 62, "CONTROLLER", ui_font_small, MUTED, BG);
    int w = width_of(k.name, ui_font_bold) + 20;
    card(12, 68, w, 24, 6, BLUE_BG, BG);
    text(22, 86, k.name, ui_font_bold, BLUE_T, BLUE_BG);
    text(12 + w + 8, 85, k.state, ui_font_small, k.state_col, BG);

    int n_pi = c->has_profile_count ? c->profile_count : 0;
    int n = app_home_n(v.a);                    /* + UPDATE PANEL (design 7) */
    if (app_is_update(v.a, v.a->cursor))
        text_r(468, 56, "START = update panel", ui_font_small, BLUE_T, BG);
    else if (app_is_pinmap(v.a, v.a->cursor))
        text_r(468, 56, "SELECT = open pin map", ui_font_small, BLUE_T, BG);
    else if (v.a->cursor < n_pi && c->has_extra && v.a->cursor == c->extra.reset_index)
        text_r(468, 56, "START = reset DUT", ui_font_small, BLUE_T, BG);
    bool ready = app_start_allowed(v.a, v.a->cursor, v.now);
    const char *rs = ready ? "READY" : "NOT READY";
    uint16_t fill = ready ? GREEN_BG : AMBER_BG, dot = ready ? GREEN : AMBER, fg = ready ? GREEN_T : AMBER_T;
    int rw = 30 + width_of(rs, ui_font_bold) + 14;
    card(470 - rw, 62, rw, 30, 15, fill, BG);
    g->fillSmoothCircle(470 - rw + 18, 77, 5, dot, fill);
    text(470 - rw + 30, 83, rs, ui_font_bold, fg, fill);

    firmware_line(c);
    int y0 = 121;
    if (!n_pi) {                                /* UPDATE PANEL stays reachable, and visible */
        text(12, 140, c->has_profile_count ? "No tests on the RPi5" : "Loading test list...", ui_font_body,
             MUTED, BG);
        y0 = 163;
    }
    const int rows = 4, row_h = 36, stride = 42;
    int first = v.a->cursor - rows / 2;
    if (first > n - rows) first = n - rows;
    if (first < 0) first = 0;
    for (int r = 0; r < rows && first + r < n; r++) {
        int i = first + r;
        int y = y0 + r * stride;
        bool cur = i == v.a->cursor;
        bool sel = c->has_st && c->st.profile == i;
        uint16_t rowbg = cur ? ROW_SEL : CARD;
        if (cur) {
            card_line(12, y, 456, row_h, 8, ROW_SEL, BLUE, BG);
            card(12, y + 6, 4, 24, 2, BLUE, ROW_SEL);
            text(28, y + 24, home_name(v.a, i), ui_font_bold, WHITE, rowbg);
        } else {
            card(12, y, 456, row_h, 8, CARD, BG);
            text(28, y + 24, home_name(v.a, i), ui_font_body, ROWTXT, rowbg);
        }
        if (sel) {
            int bw = width_of("Selected", ui_font_small) + 24;
            card(458 - bw, y + 7, bw, 22, 11, BLUE_CHIP, rowbg);
            text(458 - bw + 12, y + 22, "Selected", ui_font_small, BLUE_PALE, BLUE_CHIP);
        }
    }
}

/* run started from the web (EXTRA bit, Liam 01/12 at CODE_PANEL: "Thêm dấu WEB (Recommended)",
 * render 03_CODE/docs/panel/2026-12-01_Render_dau_luot_web_v1.png in the thesis repo) */
bool web_run(const pp_client_t *c)
{
    return c->has_extra && (c->extra.flags & PP_X_WEB_RUN);
}

int web_chip(int rx, int y, uint16_t bg)   /* "WEB" chip ending at rx; returns its left x */
{
    int w = width_of("WEB", ui_font_small) + 20;
    card(rx - w, y, w, 24, 12, BLUE_CHIP, bg);
    text(rx - w + 10, y + 17, "WEB", ui_font_small, BLUE_PALE, BLUE_CHIP);
    return rx - w;
}

void title_line(const PanelView &v)
{
    const pp_client_t *c = v.a->c;
    const char *p = c->st.profile == PP_PROFILE_NONE ? "-" : ui_profile_name(c, c->st.profile);
    int x = text(12, 64, p, ui_font_bold, TXT, BG);
    run_line(x + 12, 64, c, false, TXT, MUTED, BG);
    if (web_run(c)) web_chip(468, 46, BG);
}

void stepper(uint8_t st)
{
    static const char *name[3] = {"PREPARE", "ARM", "RUN"};
    static const int x[3] = {12, 164, 316}, w[3] = {140, 140, 152};
    int cur = st == PP_ST_PREPARE ? 0 : st == PP_ST_ARM ? 1 : st == PP_ST_RUN ? 2 : -1;
    for (int k = 0; k < 3; k++) {
        card(x[k], 78, w[k], 8, 4, (cur >= 0 && k <= cur) ? GREEN : RING, BG);
        if (k == cur)
            text(x[k], 104, name[k], ui_font_bold, GREEN_T, BG);
        else
            text(x[k], 104, name[k], ui_font_small, MUTED, BG);
    }
}

void stat_card(int x, int w, const char *label, const char *value, uint16_t col)
{
    card(x, 200, w, 56, 8, CARD, BG);
    text(x + 12, 221, label, ui_font_small, MUTED, CARD);
    const uint8_t *f = width_of(value, ui_font_body) <= w - 24 ? ui_font_body : ui_font_small;
    text(x + 12, 245, value, f, col, CARD);
}

bool fault_active(const pp_client_t *c)
{
    return c->has_extra && (c->extra.flags & PP_X_FAULT_ACTIVE);
}

void scr_run(const PanelView &v)
{
    const pp_client_t *c = v.a->c;
    char s[48], q[48];
    title_line(v);
    if (c->st.run_state == PP_ST_STOPPING) {
        card(12, 78, 160, 34, 17, AMBER_BG, BG);
        g->fillSmoothCircle(32, 95, 6, AMBER, AMBER_BG);
        text(46, 101, "STOPPING", ui_font_bold, AMBER_T, AMBER_BG);
    } else {
        stepper(c->st.run_state);
    }
    snprintf(s, sizeof s, "%u.%u", c->st.phase_ds / 10, c->st.phase_ds % 10);
    int x = text(12, 176, s, ui_font_big, WHITE, BG);
    x = text(x + 6, 176, "s", ui_font_head, MUTED, BG);
    snprintf(s, sizeof s, "In %s", phase_name(c->st.run_state));
    text(x + 14, 174, s, ui_font_small, MUTED, BG);

    if (fault_active(c)) {
        card_line(12, 262, 456, 24, 6, AMBER_BG, AMBER, BG);
        text_c(240, 280, c->extra.fault_text, ui_font_bold, AMBER_T, AMBER_BG);
    }

    const char *stop = c->stop_state == PP_STOP_REQUESTED ? "STOP requested" :
                       c->stop_state == PP_STOP_ACKED ? "STOP acknowledged, stopping" : nullptr;
    if (stop) {
        card_line(12, 200, 456, 56, 8, RED_BG, RED, BG);
        text(28, 234, stop, ui_font_bold, RED_T, RED_BG);
        return;
    }
    if (c->st.data_age_ms == 0xFFFF) {          /* unknown or saturated on the RPi5 */
        snprintf(s, sizeof s, "-");
    } else {
        uint32_t age = c->st.data_age_ms + (uint32_t)(v.now - c->last_status_ms);
        snprintf(s, sizeof s, "%lu ms", (unsigned long)age);
    }
    /* the quality card is the widest: all five flags must fit in the small font (PC render) */
    stat_card(12, 104, "Data age", s, TXT);
    snprintf(s, sizeof s, "%u", c->st.lost);
    stat_card(124, 72, "Lost", s, c->st.lost ? AMBER_T : TXT);
    quality_text(c->st.quality, q, sizeof q);
    stat_card(204, 264, "Quality", q, c->st.quality ? AMBER_T : GREEN_T);
}

constexpr int PLOT_POINTS = 200;

/* pp_track_point() flattens received chunks. Keep the gaps for the pen-up moves. */
template<class Visit>
void visit_track(const pp_track_series_t &s, Visit visit)
{
    bool first = true;
    int seen = 0;
    for (int chunk = 0; chunk < s.count; chunk++) {
        if (!(s.received & (1u << chunk))) {
            first = true;
            continue;
        }
        for (int i = 0; i < s.n[chunk]; i++) {
            visit(s.points[chunk][i], first);
            first = false;
            if (++seen == PLOT_POINTS) return;
        }
    }
}

/* RESULT screen, layout 1 (Liam 01/12 at CODE_PANEL, from the PC render
 * 03_CODE/docs/panel/2026-12-01_Render_RESULT_hai_bo_cuc_v1.png: "Bố cục 1 (Recommended)"; asked
 * for: "số 8 bị lệch 45 độ, tôi muốn nó xoay ngang, X hướng sang phải, Y hướng lên trên", a larger
 * plot, and no yellow "CLEAN (SPIfix not checked)"): compact outcome card, large plot on the
 * left, narrow column on the right with the result lines and the run check. */

/* Plot rotation: the long axis of the reference path is drawn horizontal and the path starts
 * towards the right. The O1 figure 8 is x = A sin t, y = A/2 sin 2t in its own frame, but the
 * vehicle starts with heading 0 on its 45 deg tangent, so in the world frame it lies on the
 * diagonal; the rotation brings it back to the O1 frame (x right, y up). Paths whose axis ratio
 * is below 1.5 (circle) and paths already within 3 deg of level are not rotated. The reference
 * decides; without a complete reference the plant does. */
constexpr double PLOT_PI = 3.14159265358979323846;

struct PlotRot {
    float c = 1.f, s = 0.f;
};

PlotRot plot_rotation(const pp_client_t *c)
{
    PlotRot r;
    const pp_track_series_t &t = c->tracks[pp_track_complete(&c->tracks[PP_TR_REF]) ? PP_TR_REF : PP_TR_PLANT];
    double n = 0, mx = 0, my = 0;
    visit_track(t, [&](const pp_point_t &p, bool) { n++; mx += p.x_mm; my += p.y_mm; });
    if (n < 3) return r;
    mx /= n;
    my /= n;
    double sxx = 0, syy = 0, sxy = 0, x0 = 0, y0 = 0, dx = 0, dy = 0;
    bool have0 = false;
    visit_track(t, [&](const pp_point_t &p, bool) {
        double ax = p.x_mm - mx, ay = p.y_mm - my;
        sxx += ax * ax;
        syy += ay * ay;
        sxy += ax * ay;
        if (!have0) {
            have0 = true;
            x0 = p.x_mm;
            y0 = p.y_mm;
        } else if (dx == 0 && dy == 0 && std::hypot(p.x_mm - x0, p.y_mm - y0) > 50) {
            dx = p.x_mm - x0;     /* first move of more than 50 mm: the start direction */
            dy = p.y_mm - y0;
        }
    });
    double tr = sxx + syy, det = sxx * syy - sxy * sxy;
    double disc = std::sqrt(std::max(0.0, tr * tr / 4 - det));
    double l1 = tr / 2 + disc, l2 = tr / 2 - disc;
    if (l1 <= 0 || l1 < 2.25 * std::max(l2, 0.0)) return r;          /* axis ratio < 1.5 */
    double th = 0.5 * std::atan2(2 * sxy, sxx - syy);
    if (dx * std::cos(th) + dy * std::sin(th) < 0) th += PLOT_PI;     /* start towards the right */
    if (std::fabs(std::remainder(th, 2 * PLOT_PI)) < 3 * PLOT_PI / 180) return r;
    r.c = (float)std::cos(th);
    r.s = (float)std::sin(th);
    return r;
}

void axis_glyph(int x, int y)   /* x to the right, y up; (x, y) is the corner */
{
    g->drawFastHLine(x, y, 16, MUTED);
    g->drawLine(x + 16, y, x + 12, y - 3, MUTED);
    g->drawLine(x + 16, y, x + 12, y + 3, MUTED);
    g->drawLine(x, y - 16, x, y, MUTED);
    g->drawLine(x, y - 16, x - 3, y - 12, MUTED);
    g->drawLine(x, y - 16, x + 3, y - 12, MUTED);
    text(x + 19, y + 4, "x", ui_font_small, MUTED, CARD);
    text(x - 3, y - 20, "y", ui_font_small, MUTED, CARD);
}

void result_plot(const pp_client_t *c, uint16_t run, int x, int y, int w, int h)
{
    const int pad = 10;
    const int cx = x + w / 2;
    card(x, y, w, h, 10, CARD, BG);
    if (!run || c->track_run_no != run) {
        text_c(cx, y + h / 2 + 5, "no trajectory", ui_font_small, MUTED, CARD);
        return;
    }

    const char *const labels[] = {"ref", "plant", "DUT"};
    const uint16_t colors[] = {BLUE_T, AMBER, GREEN_H};
    const PlotRot rot = plot_rotation(c);
    auto rx = [&](const pp_point_t &p) { return p.x_mm * rot.c + p.y_mm * rot.s; };
    auto ry = [&](const pp_point_t &p) { return -p.x_mm * rot.s + p.y_mm * rot.c; };
    float xmin = FLT_MAX, xmax = -FLT_MAX, ymin = FLT_MAX, ymax = -FLT_MAX;
    const int top = y + 30, bottom = y + h - 22;     /* legend above, scale bar below */
    int lx = x + pad;
    for (int k = 0; k < PP_TRACK_SERIES; k++) {
        const pp_track_series_t &s = c->tracks[k];
        g->fillRect(lx, y + 12, 9, 2, colors[k]);
        lx = text(lx + 13, y + 18, labels[k], ui_font_small, TXT, CARD);
        if (!pp_track_complete(&s) || s.point_count > PLOT_POINTS)
            lx = text(lx + 5, y + 18, "partial", ui_font_small, MUTED, CARD);
        lx += 14;
        visit_track(s, [&](const pp_point_t &p, bool) {
            xmin = std::min(xmin, rx(p));
            xmax = std::max(xmax, rx(p));
            ymin = std::min(ymin, ry(p));
            ymax = std::max(ymax, ry(p));
        });
    }
    axis_glyph(x + w - 34, y + 26);
    const float cy = (top + bottom) * 0.5f;
    if (xmin > xmax) {
        text_c(cx, (int)cy + 5, "no trajectory", ui_font_small, MUTED, CARD);
        return;
    }
    const float sx = xmax > xmin ? (float)(w - 2 * pad) / (xmax - xmin) : FLT_MAX;
    const float sy = ymax > ymin ? (float)(bottom - top) / (ymax - ymin) : FLT_MAX;
    const float scale = std::min(sx, sy);
    const float mid_x = (xmin + xmax) * 0.5f, mid_y = (ymin + ymax) * 0.5f;
    /* Start and end marks (Liam 01/12 at CODE_PANEL: "Tôi đồng ý đầu chung + cuối mỗi đường"):
     * one white ring at the start of the ref (else the plant), the series share it; a filled dot
     * in the series colour where each complete series ends (the O1 figure 8 ends on its start,
     * the gap between the plant and ref end dots is e_end). A partial or cut series has no end. */
    int start_x = 0, start_y = 0, start_k = -1;
    int end_x[PP_TRACK_SERIES], end_y[PP_TRACK_SERIES];
    bool has_end[PP_TRACK_SERIES] = {};
    for (int k = 0; k < PP_TRACK_SERIES; k++) {
        const pp_track_series_t &s = c->tracks[k];
        int last_x = 0, last_y = 0, n = 0;
        visit_track(s, [&](const pp_point_t &p, bool first) {
            int px = (int)(cx + (rx(p) - mid_x) * scale + 0.5f);
            int py = (int)(cy - (ry(p) - mid_y) * scale + 0.5f);
            if (first) g->drawPixel(px, py, colors[k]);
            else g->drawLine(last_x, last_y, px, py, colors[k]);
            if (n++ == 0 && (start_k < 0 || (k == PP_TR_REF && start_k != PP_TR_REF)) &&
                (k == PP_TR_REF || k == PP_TR_PLANT)) {
                start_x = px;
                start_y = py;
                start_k = k;
            }
            last_x = px;
            last_y = py;
        });
        if (n && pp_track_complete(&s) && s.point_count <= PLOT_POINTS) {
            has_end[k] = true;
            end_x[k] = last_x;
            end_y[k] = last_y;
        }
    }
    if (start_k >= 0) {                       /* ring first: an end on the start shows inside it */
        g->fillSmoothCircle(start_x, start_y, 5, WHITE, CARD);
        g->fillSmoothCircle(start_x, start_y, 3, CARD, WHITE);
    }
    for (int k = 0; k < PP_TRACK_SERIES; k++)
        if (has_end[k]) g->fillSmoothCircle(end_x[k], end_y[k], 2, colors[k], CARD);
    int bar = scale < FLT_MAX ? (int)(500 * scale + 0.5f) : 0;     /* 0.5 m scale bar */
    if (bar >= 12 && bar <= w / 3) {
        int by = y + h - 10;
        g->drawFastHLine(x + pad, by, bar, MUTED);
        g->drawLine(x + pad, by - 3, x + pad, by + 1, MUTED);
        g->drawLine(x + pad + bar, by - 3, x + pad + bar, by + 1, MUTED);
        text(x + pad + bar + 5, by + 4, "0.5 m", ui_font_small, MUTED, CARD);
    }
}

/* s cut to max_w pixels in font f, ".." marks a cut */
const char *fit(const char *s, const uint8_t *f, int max_w, char *buf, size_t n)
{
    if (width_of(s, f) <= max_w) return s;
    size_t k = std::min(strlen(s), n - 3);
    for (; k > 0; k--) {
        memcpy(buf, s, k);
        memcpy(buf + k, "..", 3);
        if (width_of(buf, f) <= max_w) return buf;
    }
    return "..";
}

/* s in font f, broken at spaces into lines of max_w pixels, step px apart; the last of max_lines
 * lines is cut by fit(). Returns the number of lines drawn. */
int wrap(int x, int y, const char *s, const uint8_t *f, int max_w, int step, int max_lines, uint16_t fg,
         uint16_t bg)
{
    char line[64], cut[64];
    int n = 0;
    while (*s && n < max_lines) {
        size_t len = strlen(s), take = len;
        if (len >= sizeof line || width_of(s, f) > max_w) {
            take = 0;                                   /* longest prefix ending before a space */
            for (size_t k = 1; k < len && k < sizeof line; k++) {
                if (s[k] != ' ') continue;
                memcpy(line, s, k);
                line[k] = 0;
                if (width_of(line, f) > max_w) break;
                take = k;
            }
            if (!take || n + 1 == max_lines) take = std::min(len, sizeof line - 1);
        }
        memcpy(line, s, take);
        line[take] = 0;
        text(x, y + n * step, fit(line, f, max_w, cut, sizeof cut), f, fg, bg);
        n++;
        s += take;
        while (*s == ' ') s++;
    }
    return n;
}

/* Run check of the daemon (EXTRA), first line the verdict, second line the reason.
 * CLEAN_NO_SPIFIX passed every rule a panel run can check (the SPIfix counter of the H7 is read
 * only on PC runs): green like CLEAN, the note in small grey. */
void result_check(const pp_client_t *c, uint16_t run, int x, int y, int w, int h)
{
    const pp_extra_t &e = c->extra;
    const char *label = nullptr, *note = nullptr;
    uint16_t col = MUTED, fill = CARD;
    if (run && c->has_extra && (e.flags & PP_X_CHECK_VALID) && e.check_run == run) {
        switch (e.check_code) {
        case PP_CHK_CLEAN_NO_SPIFIX: label = "CLEAN"; col = GREEN_H; fill = GREEN_BG; note = "SPIfix n/a"; break;
        case PP_CHK_CLEAN:           label = "CLEAN"; col = GREEN_H; fill = GREEN_BG; break;
        case PP_CHK_RUNNING:         label = "checking..."; break;
        case PP_CHK_BAD:             label = "BAD"; col = RED_T; fill = RED_BG; note = e.check_text; break;
        case PP_CHK_INCONCLUSIVE:    label = "INCONCLUSIVE"; col = AMBER_T; fill = AMBER_BG; note = e.check_text; break;
        default: break;
        }
    }
    card(x, y, w, h, 10, fill, BG);
    char buf[sizeof e.check_text + 3];
    if (label) {
        const uint8_t *f = width_of(label, ui_font_bold) <= w - 16 ? ui_font_bold : ui_font_small;
        text(x + 8, y + 22, label, f, col, fill);
        if (note && note[0])
            text(x + 8, y + 40, fit(note, ui_font_small, w - 16, buf, sizeof buf), ui_font_small,
                 fill == GREEN_BG ? DIM : col, fill);
    } else {
        text(x + 8, y + 22, "no check", ui_font_small, DIM, fill);
    }
    char s[64], q[48];
    quality_text(c->st.quality, q, sizeof q);
    snprintf(s, sizeof s, "Lost %u " DOT " Quality %s", c->st.lost, q);
    wrap(x + 8, y + 60, s, ui_font_small, w - 16, 16, 2, c->st.quality || c->st.lost ? AMBER_T : ROWTXT, fill);
}

void scr_result(const PanelView &v)
{
    const pp_client_t *c = v.a->c;
    char s[24];
    const char *out = c->st.outcome == PP_OUT_COMPLETED ? "COMPLETED" :
                      c->st.outcome == PP_OUT_USER_STOP ? "USER STOP" :
                      c->st.outcome == PP_OUT_ERROR ? "ERROR" : "END";
    uint16_t fill, line, word, soft, chipf, chipt;
    if (c->st.outcome == PP_OUT_COMPLETED) {
        fill = GREEN_DEEP; line = GREEN; word = GREEN_H; soft = GREEN_T; chipf = GREEN_BG; chipt = GREEN_PALE;
    } else if (c->st.outcome == PP_OUT_USER_STOP) {
        fill = AMBER_DEEP; line = AMBER; word = AMBER; soft = AMBER_T; chipf = AMBER_BG; chipt = AMBER_T;
    } else {
        fill = RED_DEEP; line = RED; word = RED_T; soft = RED_T; chipf = RED_CHIP; chipt = RED_PALE;
    }
    /* compact outcome card */
    card_line(12, 42, 456, 38, 10, fill, line, BG);
    int x = text(24, 68, out, ui_font_bold, word, fill);
    run_line(x + 12, 67, c, true, soft, soft, fill);
    uint16_t run = app_view(v.a, v.now).result_run;
    if (run)
        snprintf(s, sizeof s, "Run #%u", run);
    else
        snprintf(s, sizeof s, "Run #?");
    int cw = width_of(s, ui_font_small) + 20;
    card(460 - cw, 49, cw, 24, 12, chipf, fill);
    text(460 - cw + 10, 66, s, ui_font_small, chipt, chipf);
    if (web_run(c)) web_chip(460 - cw - 6, 49, fill);

    /* the column fits the longest result line (20 characters, about 152 px in ui_font_small) */
    const int py = 86, ph = 198, iw = 168, pw = 468 - 12 - 8 - iw;   /* the footer line is at FOOT = 290 */
    result_plot(c, run, 12, py, pw, ph);
    const int ix = 12 + pw + 8;

    app_result_t r = app_result(v.a);
    const char *message = c->st.outcome != PP_OUT_COMPLETED ? "No result lines" :
                          r == APP_RES_WAITING ? "Waiting for result..." : "Result of another run (see PC)";
    card(ix, py, iw, 110, 10, CARD, BG);
    if (r != APP_RES_FRESH) {
        wrap(ix + 8, py + 30, message, ui_font_small, iw - 16, 18, 3, MUTED, CARD);
    } else {
        char buf[sizeof c->info.result[0] + 3];
        const uint8_t *f = ui_font_body;           /* one size for the three lines */
        for (int k = 0; k < PP_RESULT_LINES; k++)
            if (width_of(c->info.result[k], ui_font_body) > iw - 16) f = ui_font_small;
        for (int k = 0; k < PP_RESULT_LINES; k++) {
            const char *row = c->info.result[k];
            int yy = py + 26 + 34 * k;
            text(ix + 8, yy, fit(row, f, iw - 16, buf, sizeof buf), f, TXT, CARD);
            if (k + 1 < PP_RESULT_LINES) g->drawFastHLine(ix + 8, yy + 11, iw - 16, DIV);
        }
    }
    result_check(c, run, ix, py + 116, iw, ph - 116);

    /* button hints on the right of the footer line (footer() writes the message on the left) */
    int w1 = width_of("START Again", ui_font_small) + 20;
    int w2 = width_of("STOP Back", ui_font_small) + 20;
    int x2 = 468 - w1 - 6 - w2;
    card(x2, FOOT + 6, w2, 22, 11, CHIP, BG);
    text(x2 + 10, FOOT + 22, "STOP Back", ui_font_small, ROWTXT, CHIP);
    card(468 - w1, FOOT + 6, w1, 22, 11, CHIP, BG);
    text(468 - w1 + 10, FOOT + 22, "START Again", ui_font_small, ROWTXT, CHIP);
}

void scr_fault(const PanelView &v)
{
    const pp_client_t *c = v.a->c;
    char s[16];
    /* everything centred on the screen (Liam 05/11: "cái FAULT cho nó ra giữa màn cho đẹp nhé") */
    card_line(12, 44, 456, 236, 12, RED_DEEP, RED, BG);
    int pw = width_of("FAULT", ui_font_bold) + 32;
    pill(240 - pw / 2, 60, 28, "FAULT", ui_font_bold, RED_CHIP, RED_PALE, RED_DEEP, 16);
    snprintf(s, sizeof s, "E%02u", c->st.error_code);
    text_c(240, 156, s, ui_font_big, RED_T, RED_DEEP);
    text_c(240, 198, (c->has_info && c->info.error_text[0]) ? c->info.error_text : "(No text from the RPi5)",
           ui_font_body, RED_TXT, RED_DEEP);
    int w = width_of("STOP  Acknowledge", ui_font_small) + 32;
    card_line(240 - w / 2, 230, w, 30, 15, RED_BG, RED_CHIP, RED_DEEP);
    text_c(240, 250, "STOP  Acknowledge", ui_font_small, RED_PALE, RED_BG);
}

/* ---- PIN MAP (Liam 30/11) ------------------------------------------------------------
 * The six 2 x 14 bars of the HIL box (data: pin_map_data.h, generated from the assembly record).
 * Drawn turned as seen from the panel: the panel sits left of bars 1, 2, 3 with the top of the
 * screen facing them (Liam 30/11 at CODE_PANEL). On the box a bar runs top -> bottom with hole 1
 * at the top, odd holes on its left: turned, a bar runs left -> right, hole 1 at the left, odd
 * holes on the lower line, even holes on the upper line; the near column (1, 2, 3) is the lower
 * row, the far column (5, 4, 6) the upper row. Liam 30/11 after the PC renders: signal pins one
 * grey, power in colour ("cho xám hết, nguồn 3.3V, 5V và GND giữ màu"), a 4-colour legend, the pin
 * name only ("bỏ luôn cái 12.57 xám xám đi"), about 90 % of the first size; then square holes,
 * a softer modern palette ("vẫn là đỏ mà đỏ khác"), the bar number in a square frame, no page
 * title, both bars centred, GND named like the others, "Next / Back / Exit" capitalised. */

const uint16_t PM_SIG_COL = rgb(0x94A3B8), PM_3V3_COL = rgb(0xE5484D), PM_5V_COL = rgb(0xF5A524),
               PM_GND_COL = rgb(0x18181B), PM_GND_EDGE = rgb(0x71717A), PM_FREE_COL = rgb(0x334155),
               PM_BODY = rgb(0x1E293B), PM_BODY_EDGE = rgb(0x334155), PM_INK = rgb(0x0F172A),
               PM_BADGE_EDGE = rgb(0x64748B);
const int PM_NEAR[APP_PIN_PAIRS] = {1, 2, 3}, PM_FAR[APP_PIN_PAIRS] = {5, 4, 6};
const char *const PM_BAR_NAME[6] = {"Bar 1", "Bar 2", "Bar 3", "Bar 4", "Bar 5", "Power Bar"};   /* Liam 30/11 */

uint16_t pm_fill(const PmHole &h)
{
    switch (h.kind) {
    case PM_3V3: return PM_3V3_COL;
    case PM_5V:  return PM_5V_COL;
    case PM_GND: return PM_GND_COL;
    case PM_FREE: return PM_FREE_COL;
    default:     return PM_SIG_COL;                /* H7 and RPi5 pins alike */
    }
}

/* the hole number on its square: dark on the light fills, light on the dark ones */
uint16_t pm_ink(const PmHole &h)
{
    switch (h.kind) {
    case PM_5V:  return PM_INK;
    case PM_3V3: return WHITE;
    case PM_GND: return TXT;
    case PM_FREE: return MUTED;
    default:     return PM_INK;
    }
}

/* a square hole; GND gets a grey edge so black shows on the dark bar */
void pm_square(int x, int y, int s, int r, const PmHole &h, uint16_t bg)
{
    if (h.kind == PM_GND)
        card_line(x - s / 2, y - s / 2, s, s, r, PM_GND_COL, PM_GND_EDGE, bg);
    else
        card(x - s / 2, y - s / 2, s, s, r, pm_fill(h), bg);
}

uint16_t pm_name_col(const PmHole &h)
{
    switch (h.kind) {
    case PM_3V3: return rgb(0xFDA4AF);
    case PM_5V:  return rgb(0xFCD34D);
    case PM_FREE: return DIM;
    default:     return TXT;                       /* GND too (Liam: "cứ ghi màu như các chữ khác") */
    }
}

/* small bar of the overview: 14 columns x 2 lines of squares, hole 1 at the left */
void pm_mini_bar(int bar, int x0, int yc, uint16_t bg)
{
    card_line(x0, yc - 13, 133, 26, 6, PM_BODY, PM_BODY_EDGE, bg);
    for (int hole = 1; hole <= 28; hole++) {
        int x = x0 + 8 + ((hole - 1) / 2) * 9, y = hole % 2 ? yc + 5 : yc - 5;
        pm_square(x, y, 7, 1, PM_BARS[bar - 1][hole - 1], PM_BODY);
    }
}

void pm_legend(int x, int y, const PmHole &h, const char *s)
{
    pm_square(x + 7, y - 5, 14, 3, h, BG);
    text(x + 20, y, s, ui_font_body, TXT, BG);
}

void scr_pinmap_overview(const PanelView &v)
{
    text_c(240, 20, "NAV Pair  " DOT "  SELECT Open  " DOT "  STOP Exit", ui_font_small, MUTED, BG);
    for (int p = 0; p < APP_PIN_PAIRS; p++) {
        int cx = 80 + p * 160, x0 = cx - 66;
        bool sel = p == v.a->pin_sel;
        if (sel)
            card_line(cx - 71, 46, 142, 184, 10, ROW_SEL, BLUE, BG);
        uint16_t bg = sel ? ROW_SEL : BG;
        int far = PM_FAR[p], near = PM_NEAR[p];
        text_c(cx, 70, PM_BAR_NAME[far - 1], ui_font_bold, TXT, bg);
        pm_mini_bar(far, x0, 96, bg);
        text_c(cx, 154, PM_BAR_NAME[near - 1], ui_font_bold, TXT, bg);
        pm_mini_bar(near, x0, 180, bg);
        if (sel)
            text_c(cx, 218, "SELECT = Open", ui_font_small, BLUE_T, bg);
    }
    /* legend (Liam 30/11: "để 4 ô màu, mỗi ô ghi ví dụ 5V, GND, 3.3V, GPIO") */
    static const PmHole L5 = {PM_5V, "", ""}, LG = {PM_GND, "", ""}, L3 = {PM_3V3, "", ""}, LS = {PM_H7, "", ""};
    pm_legend(60, 280, L5, "5V");
    pm_legend(160, 280, LG, "GND");
    pm_legend(268, 280, L3, "3.3V");
    pm_legend(376, 280, LS, "GPIO");
}

/* label of one hole: the pin name only, centred on x, kept inside the glass */
void pm_label(int x, int base, const PmHole &h)
{
    int w = width_of(h.name, ui_font_small);
    int cx = std::min(std::max(x, w / 2 + 2), W - 2 - w / 2);
    text_c(cx, base, h.name, ui_font_small, pm_name_col(h), BG);
}

/* one bar across the glass: band from y0, about 104 px high (two label levels above, the bar,
 * two below). Columns 29 px apart; a name is up to ~45 px wide, so neighbouring columns put
 * theirs on two levels (zigzag). The bar number sits in a square frame at the left. */
/* a power-only bar (the Power Bar): one square bracket over each run of columns of the same supply,
 * one name each (Liam 30/11: "làm dạng ngoặc vuông ghi 1 chữ label thôi, ghi chít chít vậy nhìn kì") */
bool pm_power_only(int bar)
{
    for (int i = 0; i < 28; i++) {
        const PmHole &h = PM_BARS[bar - 1][i];
        if (h.kind != PM_3V3 && h.kind != PM_5V && h.kind != PM_GND)
            return false;
        if (i % 2 && h.kind != PM_BARS[bar - 1][i - 1].kind)
            return false;                           /* both holes of a column the same supply */
    }
    return true;
}

void pm_brackets(int bar, int y0)
{
    int j = 0;
    while (j < 14) {
        int k = j;
        while (k + 1 < 14 && PM_BARS[bar - 1][2 * (k + 1)].kind == PM_BARS[bar - 1][2 * j].kind)
            k++;
        const PmHole &h = PM_BARS[bar - 1][2 * j];
        int x1 = 62 + 29 * j - 10, x2 = 62 + 29 * k + 10, y = y0 + 20;
        uint16_t col = pm_name_col(h);
        g->drawFastHLine(x1, y, x2 - x1 + 1, col);
        g->fillRect(x1, y, 1, 6, col);
        g->fillRect(x2, y, 1, 6, col);
        int w = width_of(h.name, ui_font_body) + 12;
        g->fillRect((x1 + x2) / 2 - w / 2, y - 1, w, 3, BG);   /* a gap in the line for the name */
        text_c((x1 + x2) / 2, y + 5, h.name, ui_font_body, col, BG);
        j = k + 1;
    }
}

void pm_bar(int bar, int y0)
{
    const int lab_h = 15, body_top = y0 + 30, row_top = y0 + 41, row_bot = y0 + 60;
    const bool power = pm_power_only(bar);
    card_line(8, y0 + 37, 28, 28, 6, PM_INK, PM_BADGE_EDGE, BG);
    char num[2] = {(char)('0' + bar), 0};
    text_c(22, y0 + 57, num, ui_font_bold, TXT, PM_INK);
    card_line(46, body_top, 409, 41, 8, PM_BODY, PM_BODY_EDGE, BG);
    if (power)
        pm_brackets(bar, y0);
    for (int j = 0; j < 14; j++) {
        int x = 62 + 29 * j;
        int lv = j % 2;
        const PmHole &even = PM_BARS[bar - 1][2 * j + 1], &odd = PM_BARS[bar - 1][2 * j];
        if (!power) {
            pm_label(x, y0 + 10 + (1 - lv) * lab_h, even);       /* upper line: labels above */
            pm_label(x, y0 + 85 + lv * lab_h, odd);              /* lower line: labels below */
        }
        for (int k = 0; k < 2; k++) {
            int hole = 2 * j + 2 - k, y = k ? row_bot : row_top;
            const PmHole &h = PM_BARS[bar - 1][hole - 1];
            pm_square(x, y, 18, 4, h, PM_BODY);
            char s[4];
            snprintf(s, sizeof s, "%d", hole);
            text_c(x, y + 5, s, ui_font_small, pm_ink(h), pm_fill(h));
        }
    }
}

void scr_pinmap_pair(const PanelView &v)
{
    int p = v.a->pin_page - 1;
    text_c(240, 18, "NAV Next  " DOT "  SELECT Back  " DOT "  STOP Exit", ui_font_small, MUTED, BG);
    pm_bar(PM_FAR[p], 54 + (pm_power_only(PM_FAR[p]) ? 19 : 0));   /* no labels below: centre it */
    g->drawFastHLine(46, 169, 409, DIV);        /* which labels belong to which bar */
    pm_bar(PM_NEAR[p], 182);
}

void scr_pinmap(const PanelView &v)
{
    if (v.a->pin_page == 0)
        scr_pinmap_overview(v);
    else
        scr_pinmap_pair(v);
}

}  // namespace

const char *ui_profile_name(const pp_client_t *c, int i)
{
    if (i >= 0 && i < PP_PROFILES_STORED && c->profile_ok[i])
        return c->profile_name[i];
    return "?";
}

const char *ui_begin(void)
{
    pinMode(PIN_GPIO7_UNUSED, OUTPUT);         /* not wired; held LOW (pins.h) */
    digitalWrite(PIN_GPIO7_UNUSED, LOW);
    g_tft.init();
    g_tft.setRotation(3);                       /* landscape 480x320, turned 180 deg (Liam 29/11: screen upside down as mounted) */
    g_tft.fillScreen(BG);
    g_spr.setColorDepth(16);
    size_t ps_before = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    g_spr_ok = g_spr.createSprite(W, H) != nullptr;   /* ~300 KB: meant for PSRAM */
    size_t ps_after = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    g = g_spr_ok ? (TFT_eSPI *)&g_spr : &g_tft;
    g_font = nullptr;
    if (!g_spr_ok)
        return "no sprite: direct drawing (flicker)";
    return ps_before - ps_after >= (size_t)W * H * 2 ? "sprite in PSRAM" : "sprite in internal RAM";
}

uint32_t ui_signature(const PanelView &v)
{
    const pp_client_t *c = v.a->c;
    uint32_t h = 2166136261u;
    auto fnv = [&h](const void *p, size_t n) {
        const uint8_t *b = (const uint8_t *)p;
        for (size_t i = 0; i < n; i++)
            h = (h ^ b[i]) * 16777619u;
    };
    app_screen_t s = app_screen(v.a, v.now);
    fnv(&s, sizeof s);
    fnv(&v.a->cursor, sizeof v.a->cursor);
    fnv(v.a->msg, strlen(v.a->msg));
    app_result_t r = app_result(v.a);
    fnv(&r, sizeof r);
    uint16_t run = app_run(v.a);
    fnv(&run, sizeof run);
    fnv(&c->sid, sizeof c->sid);
    fnv(&c->profiles_gen, sizeof c->profiles_gen);
    fnv(&c->stop_state, sizeof c->stop_state);
    fnv(&c->profiles_have, sizeof c->profiles_have);
    bool link = c->sid && pp_client_link(c, v.now);
    fnv(&link, sizeof link);
    bool web = web_run(c);
    fnv(&web, sizeof web);
    if (s == APP_SCR_HOME) {
        bool ready = app_start_allowed(v.a, v.a->cursor, v.now);
        fnv(&ready, sizeof ready);
        if (c->has_extra) {
            const pp_extra_t &e = c->extra;
            fnv(&e.reset_index, sizeof e.reset_index);
            fnv(&e.sha_state, sizeof e.sha_state);
            fnv(e.dut_sha, strlen(e.dut_sha) + 1);
            fnv(e.dut_env, strlen(e.dut_env) + 1);
        }
    } else if (s == APP_SCR_RUN && fault_active(c)) {
        fnv(c->extra.fault_text, strlen(c->extra.fault_text) + 1);
    } else if (s == APP_SCR_RESULT) {
        fnv(&c->track_run_no, sizeof c->track_run_no);
        for (const pp_track_series_t &series : c->tracks) {
            fnv(&series.count, sizeof series.count);
            fnv(&series.received, sizeof series.received);
            fnv(&series.point_count, sizeof series.point_count);
            if (run && run == c->track_run_no) {
                /* A repeated chunk can replace its coordinates at the same point count. */
                fnv(series.n, series.count);
                for (int i = 0; i < series.count; i++)
                    fnv(series.points[i], series.n[i] * sizeof(pp_point_t));
            }
        }
        fnv(&c->has_extra, sizeof c->has_extra);
        if (c->has_extra) {
            const pp_extra_t &e = c->extra;
            uint8_t valid = e.flags & PP_X_CHECK_VALID;
            fnv(&valid, sizeof valid);
            fnv(&e.check_run, sizeof e.check_run);
            fnv(&e.check_code, sizeof e.check_code);
            fnv(e.check_text, strlen(e.check_text) + 1);
        }
    } else if (s == APP_SCR_NOLINK && app_proto_mismatch(v.a, v.now)) {
        fnv(&v.a->proto_foreign_ver, sizeof v.a->proto_foreign_ver);
    } else if (s == APP_SCR_PINMAP) {
        fnv(&v.a->pin_page, sizeof v.a->pin_page);
        fnv(&v.a->pin_sel, sizeof v.a->pin_sel);
    }
    /* field by field: struct padding is not hashed (data age alone is not worth a redraw) */
    if (c->has_st) {
        const pp_status_t &st = c->st;
        uint16_t f[9] = {st.run_state, st.phase_ds, st.profile, st.outcome, st.quality, st.lost,
                         st.links, st.error_code, st.run_no};
        fnv(f, sizeof f);
    }
    if (c->has_info) {
        const pp_info_t &in = c->info;
        uint16_t f[5] = {in.loop_us, in.overruns, in.flags, in.ctrl_src, in.result_run};
        fnv(f, sizeof f);
        fnv(in.ctrl, strlen(in.ctrl));
        for (int k = 0; k < PP_RESULT_LINES; k++)
            fnv(in.result[k], strlen(in.result[k]) + 1);
        fnv(in.error_text, strlen(in.error_text));
    }
    return h;
}

void ui_ota(const char *state, const char *detail, int pct)
{
    if (g_spr_ok)
        g_spr.fillSprite(BG);
    else
        g->fillScreen(BG);
    text_c(240, 70, "UPDATE PANEL", ui_font_head, BLUE_T, BG);
    text_c(240, 130, state, ui_font_bold, WHITE, BG);
    text_c(240, 170, detail, ui_font_body, TXT, BG);
    if (pct >= 0) {
        int w = pct > 100 ? 400 : pct * 4;
        card(40, 200, 400, 24, 12, CARD, BG);
        if (w > 0)
            card(40, 200, w < 24 ? 24 : w, 24, 12, BLUE, CARD);
        char s[8];
        snprintf(s, sizeof s, "%d%%", pct);
        text_c(240, 256, s, ui_font_body, TXT, BG);
    } else {
        text_c(240, 256, "STOP = cancel", ui_font_small, MUTED, BG);
    }
    text_c(240, 300, "Do not flash during a measured run (shared WiFi)", ui_font_small, MUTED, BG);
    if (g_spr_ok)
        g_spr.pushSprite(0, 0);
}

void ui_draw(const PanelView &v)
{
    /* fillSprite, not fillScreen: a TFT_eSprite keeps the TFT's rotation-0 _width/_height
     * (320 x 480; Sprite.cpp never sets them), so fillScreen on the 480 x 320 sprite cleared
     * only x < 320 and the right third kept old pixels (bench 05/11: black right part, an old
     * "loop" over "ovr"). */
    if (g_spr_ok)
        g_spr.fillSprite(BG);
    else
        g->fillScreen(BG);
    app_screen_t s = app_screen(v.a, v.now);
    if (s == APP_SCR_PINMAP) {
        scr_pinmap(v);                          /* the whole glass: no health bar, no footer */
    } else {
        health_bar(v);
        switch (s) {
        case APP_SCR_NOLINK: scr_nolink(v); break;
        case APP_SCR_HOME:   scr_home(v); break;
        case APP_SCR_RUN:    scr_run(v); break;
        case APP_SCR_RESULT: scr_result(v); break;
        case APP_SCR_FAULT:  scr_fault(v); break;
        case APP_SCR_PINMAP: break;
        }
        footer(v);
    }
    if (g_spr_ok)
        g_spr.pushSprite(0, 0);
}
