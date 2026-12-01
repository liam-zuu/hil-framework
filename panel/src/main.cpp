/*
 * Panel M2 of the HIL box (QĐ 17, QĐ 22): ESP32-S3 + ST7796 + 4 buttons.
 * The panel only draws and forwards buttons; the RPi5 daemon owns the run state.
 * Protocol v7 (lib/panel_proto, mirror of rpi5/panel_proto.py); buttons -> commands and the
 * screen choice in lib/panel_app (plain C, tested on the PC). Controller choice is way (c):
 * the panel only shows the controller running (INFO); it is changed by flashing an env.
 *
 * Two tasks (Codex round 1 P5, Liam approved 04/11):
 *  - link task, every LINK_PERIOD_MS: UART bytes -> parser -> client, client tick, buttons,
 *    app, LEDs. One now per pass (P4). It never draws, so a ~60 ms sprite push cannot cut a
 *    frame (parser silence timeout) or swallow a short press.
 *  - Arduino loop (drawing): copies client + app under the mutex, draws from the copy, then
 *    reports what is on the glass (app_drawn, P2).
 * Plus the buzzer task (decision 21, Liam 05/11), created first: plays the start-up tune at
 * once, then what pb_watch in the link task starts; g_buzz has its own mutex g_bmx (the link
 * task takes g_mx then g_bmx, the buzzer task only g_bmx).
 *
 * Link: env panel_s3 -> UART1 to the RPi5 (pins.h); env panel_s3_bench -> UART0, the "UART"
 * USB-C port of the WeAct board (CH343P), used for flashing too (bench, panel/tools/fake_pi.py
 * on the PC). Nothing else is written to the link port; the ROM boot text on UART0 is dropped
 * by the fake Pi's frame parser.
 */
#include <Arduino.h>
#include <stdarg.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "buttons.h"
#include "buzzer.h"
#include "panel_app.h"
#include "panel_buzz.h"
#include "panel_proto.h"
#include "pins.h"
#include "ui.h"

/* UPDATE PANEL (Liam 29/11, design 7): OTA over WiFi only after START on that HOME entry;
 * WiFi stays off otherwise. Secrets in wifi_secrets.h (not in git; wifi_secrets.example.h). */
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#define PANEL_HAS_WIFI 1
#include <ArduinoOTA.h>
#include <WiFi.h>
#else
#define PANEL_HAS_WIFI 0
#endif
#define OTA_WAIT_MS       (5u * 60u * 1000u)   /* no firmware within 5 min: back to normal */
#define OTA_CONNECT_MS    20000u
static volatile bool g_ota = false;             /* link task: buttons only cancel, nothing to the app */
static volatile bool g_ota_stop = false;
static volatile int  g_ota_pct = -1;            /* -1 = waiting, 0-100 = receiving */
static volatile int  g_ota_err = -1;

#ifndef PANEL_LINK_BENCH
#define PANEL_LINK_BENCH 0
#endif

#if PANEL_LINK_BENCH
#define LINK Serial0         /* UART0 = GPIO43/44 = CH343P = "UART" port */
#else
#define LINK Serial1
#endif

#define LINK_PERIOD_MS     2u     /* link task pass */
#define LINK_RX_BUFFER  2048      /* both envs (P6) */
#define REDRAW_MIN_MS    200u     /* at most 5 full redraws per second (push ~60 ms at 40 MHz) */
#define REDRAW_MAX_MS   1000u

static pp_client_t       g_c;
static pp_parser_t       g_parser;
static app_t             g_app;
static pb_t              g_buzz;      /* buzzer (M3 part one, Liam 05/11: "Làm còi trước") */
static SemaphoreHandle_t g_mx;
static SemaphoreHandle_t g_bmx;       /* g_buzz: link task (pb_watch) and buzzer task (pb_tone) */

#define BUZZ_PERIOD_MS     2u     /* buzzer task pass */

/* Buzzer task (decision 21, Liam 05/11): created first in setup(), so the start-up tune
 * plays while the screen starts; the only writer of the buzzer pin. */
static void buzz_task(void *)
{
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        xSemaphoreTake(g_bmx, portMAX_DELAY);
        uint16_t hz = pb_tone(&g_buzz, millis());
        xSemaphoreGive(g_bmx);
        buzzer_out(hz);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(BUZZ_PERIOD_MS));
    }
}

static uint16_t nonce_cb(void *)
{
    return (uint16_t)esp_random();
}

static void send_cb(void *, const uint8_t *frame, size_t len)
{
    LINK.write(frame, len);
}

static void frame_cb(void *ctx, const uint8_t *frame, size_t len)
{
    pp_client_on_frame(&g_c, frame, len, *(const uint32_t *)ctx);     /* the pass's now (P4) */
}

/* LINK LED dimmed by PWM (Liam 29/11 at CODE_PANEL: "độ sáng giảm còn 60% hiện tại đi", then
 * "cho đèn link tối miếng nữa đi, bằng 50% hiện tại xem sao"; 01/12: "đèn vẫn Link vẫn hơi sáng
 * một chút, chắc là giảm một nữa xem sao", then after the 15 % build: "tối nữa xem sao, 1 nửa thôi"):
 * then "đèn link khá oke rồi, nhưng chắc 5% duty oke nhất"): duty 5 % of the full-on level it had
 * (digitalWrite HIGH). LEDC channel 0 = timer 0; the buzzer
 * has channel 6 (timer 3). 5 kHz: no visible flicker. */
#define LINK_CH      0
#define LINK_BITS    8
#define LINK_DUTY  ((5u * ((1u << LINK_BITS) - 1u) + 50u) / 100u)    /* 13 of 255 */

/* START (green) and STOP (red) LEDs dimmed by PWM (Liam 29/11 at CODE_PANEL: "đèn xanh và đỏ,
 * giảm độ sáng còn 80% hiện tại"): duty 80 % of the full-on level they had (digitalWrite HIGH).
 * LEDC channels 2 and 3 = timer 1 (core 2.0.17: timer = (ch / 2) % 4), same 5 kHz, 8 bits. */
#define START_CH     2
#define STOP_CH      3
#define SS_DUTY    ((80u * ((1u << LINK_BITS) - 1u) + 50u) / 100u)   /* 204 of 255 */

static void leds(uint32_t now)
{
    app_screen_t s = app_screen(&g_app, now);
    int p = app_start_profile(&g_app, now);    /* Sol PDS-14: the same rule as the START button */
    bool start_on = (s == APP_SCR_HOME || s == APP_SCR_RESULT) && p >= 0 && app_start_allowed(&g_app, p, now);
    bool stop_on = s == APP_SCR_RUN || s == APP_SCR_FAULT || g_c.stop.active;
    static int start_last = -1, stop_last = -1; /* write LEDC only on a change */
    if ((int)start_on != start_last) {
        ledcWrite(START_CH, start_on ? SS_DUTY : 0);
        start_last = start_on;
    }
    if ((int)stop_on != stop_last) {
        ledcWrite(STOP_CH, stop_on ? SS_DUTY : 0);
        stop_last = stop_on;
    }
    static int link_last = -1;                 /* write LEDC only on a change */
    int link_on = app_link_led(&g_app, now) ? 1 : 0;
    if (link_on != link_last) {
        ledcWrite(LINK_CH, link_on ? LINK_DUTY : 0);
        link_last = link_on;
    }
}

/* "Alive" rainbow on the on-board WS2812 (pins.h PIN_LED_RGB, Liam 29/11). Driven from the link
 * task, so the colours stop moving if that task stops. neopixelWrite (core 2.0.17,
 * esp32-hal-rgb-led.c) sends 24 bits over RMT and blocks ~30 us; once per RGB_STEP_MS. */
#define RGB_STEP_MS      20u
#define RGB_CYCLE_MS   6000u      /* one full turn of the colour wheel */
#define RGB_MAX          24u      /* ~10 % of 255: visible, not dazzling */

static void rgb_alive(uint32_t now)
{
    static uint32_t t_last = 0;
    static bool first = true;
    if (!first && now - t_last < RGB_STEP_MS)
        return;
    first = false;
    t_last = now;
    uint32_t h = (now % RGB_CYCLE_MS) * 1536u / RGB_CYCLE_MS;     /* 6 sectors x 256 */
    uint32_t f = h & 0xFFu;
    uint32_t r, g, b;
    switch (h >> 8) {
    case 0:  r = 255;     g = f;       b = 0;       break;
    case 1:  r = 255 - f; g = 255;     b = 0;       break;
    case 2:  r = 0;       g = 255;     b = f;       break;
    case 3:  r = 0;       g = 255 - f; b = 255;     break;
    case 4:  r = f;       g = 0;       b = 255;     break;
    default: r = 255;     g = 0;       b = 255 - f; break;
    }
    neopixelWrite(PIN_LED_RGB, (uint8_t)(r * RGB_MAX / 255u), (uint8_t)(g * RGB_MAX / 255u),
                  (uint8_t)(b * RGB_MAX / 255u));
}

static void link_task(void *)
{
    uint8_t buf[256];
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        uint32_t now = millis();
        xSemaphoreTake(g_mx, portMAX_DELAY);
        int n;
        while ((n = LINK.available()) > 0) {
            size_t k = LINK.read(buf, n > (int)sizeof buf ? sizeof buf : (size_t)n);
            pp_parser_feed(&g_parser, buf, k, now, frame_cb, &now);
        }
        pp_client_tick(&g_c, now);
        g_app.proto_foreign_n = g_parser.version_mismatch;
        g_app.proto_foreign_ver = g_parser.last_foreign_version;
        app_update(&g_app, now);                /* events of the frames first (Q8) */
        uint8_t ev = buttons_poll(now);
        if (g_ota) {                            /* OTA mode: STOP cancels, no press reaches the app */
            if (ev & APP_EV_STOP)
                g_ota_stop = true;
            ev = 0;
        }
        if (ev) {
            app_buttons(&g_app, ev, now);
            app_update(&g_app, now);            /* only what this press caused */
        }
        leds(now);
        bool lk = g_c.sid && g_c.has_st && pp_client_link(&g_c, now);
        xSemaphoreTake(g_bmx, portMAX_DELAY);
        pb_watch(&g_buzz, g_c.sid, lk, g_c.st.run_state, g_c.st.run_no, g_c.st.outcome, now);
        xSemaphoreGive(g_bmx);
        xSemaphoreGive(g_mx);
        rgb_alive(now);                         /* outside g_mx: the RMT send blocks ~30 us */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(LINK_PERIOD_MS));     /* FreeRTOS tick 1 kHz */
    }
}

void setup()
{
    buzzer_begin();                             /* first: pin HIGH = low-trigger buzzer off */
    pb_init(&g_buzz);
    pb_play(&g_buzz, PB_BOOT, millis());        /* start-up tune right away (decision 21) */
    g_bmx = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(buzz_task, "panel_buzz", 2048, nullptr, 2, nullptr, 0);
    Serial.begin(115200);                       /* USB-CDC, CL-5 timing lines only (diag_line) */
    LINK.setRxBufferSize(LINK_RX_BUFFER);       /* before begin (P6) */
#if PANEL_LINK_BENCH
    LINK.begin(PI_BAUD);
#else
    LINK.begin(PI_BAUD, SERIAL_8N1, PIN_PI_RX, PIN_PI_TX);
#endif
    ledcSetup(START_CH, 5000, LINK_BITS);
    ledcWrite(START_CH, 0);
    ledcAttachPin(PIN_LED_START, START_CH);
    ledcSetup(STOP_CH, 5000, LINK_BITS);
    ledcWrite(STOP_CH, 0);
    ledcAttachPin(PIN_LED_STOP, STOP_CH);
    ledcSetup(LINK_CH, 5000, LINK_BITS);
    ledcWrite(LINK_CH, 0);
    ledcAttachPin(PIN_LED_LINK, LINK_CH);
    buttons_begin();
    const char *spr = ui_begin();
    pp_parser_init(&g_parser, PP_ACCEPT_PANEL, PP_PARSER_STALE_MS);
    pp_client_init(&g_c, nonce_cb, nullptr, send_cb, nullptr);
    app_init(&g_app, &g_c);
    snprintf(g_app.msg, sizeof g_app.msg, "v%d%s, %s", PP_VERSION, PANEL_LINK_BENCH ? " bench" : "", spr);
    g_mx = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(link_task, "panel_link", 6144, nullptr, 3, nullptr, 0);
}

static void ota_restart(const char *state)
{
    ui_ota(state, "Restarting", -1);
    delay(1500);
    ESP.restart();                              /* WiFi is off again after the boot */
}

/* never returns: the panel restarts after the update, a cancel, a timeout or an error */
static void ota_mode()
{
#if !PANEL_HAS_WIFI
    ota_restart("No WiFi config in this build");
#else
    ui_ota("Connecting WiFi...", PANEL_WIFI_SSID, -1);
    WiFi.mode(WIFI_STA);
    WiFi.begin(PANEL_WIFI_SSID, PANEL_WIFI_PASS);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if (g_ota_stop)
            ota_restart("Cancelled");
        if (millis() - t0 > OTA_CONNECT_MS)
            ota_restart("WiFi failed");
        delay(100);
    }
    ArduinoOTA.setHostname("hil-panel");
    ArduinoOTA.setPassword(PANEL_OTA_PASS);
    ArduinoOTA.onStart([]() { g_ota_pct = 0; });
    ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
        g_ota_pct = total ? (int)(100ull * done / total) : 0;
    });
    ArduinoOTA.onError([](ota_error_t e) { g_ota_err = (int)e; });
    ArduinoOTA.begin();                         /* reboots by itself after a good update */
    char ip[32];
    snprintf(ip, sizeof ip, "IP %s", WiFi.localIP().toString().c_str());
    uint32_t t_wait = millis(), t_draw = 0;
    int shown = -2;
    for (;;) {
        ArduinoOTA.handle();
        int pct = g_ota_pct;
        if (g_ota_err >= 0)
            ota_restart("Update failed");
        if (pct < 0 && g_ota_stop)              /* once receiving, STOP waits for the end */
            ota_restart("Cancelled");
        if (pct < 0 && millis() - t_wait > OTA_WAIT_MS)
            ota_restart("No firmware in 5 min");
        if (pct != shown && millis() - t_draw >= 250) {
            ui_ota(pct < 0 ? "Waiting for firmware" : "Receiving firmware", ip, pct);
            shown = pct;
            t_draw = millis();
        }
        delay(2);
    }
#endif
}

/* CL-5 timing lines (Liam 29/11 at CODE_PANEL: "Thêm dòng in, cắm USB"): printed on the native
 * USB-CDC port (Serial = HWCDC, the board's "USB" USB-C, COM12 on the PC), never on the Pi link.
 * Never blocks: a line is dropped when the CDC buffer has no room (no host reading = no lines).
 *   #draw t_ms=<millis> scr=<screen> us=<ui_draw incl. sprite push> run=<track run> pts=ref/plant/dut
 *   #track first|done run=<n> t_ms=<millis> [ms=<first chunk seen -> all 3 series complete>]
 * TRACK times are seen by the drawing loop, so they are late by up to one loop pass (~5 ms + one
 * draw, ~60 ms). */
static void diag_line(const char *fmt, ...)
{
    char line[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    if (n <= 0)
        return;
    size_t len = (size_t)n < sizeof line ? (size_t)n : sizeof line - 1;
    if (Serial.availableForWrite() >= (int)len)
        Serial.write((const uint8_t *)line, len);
}

static const char *scr_name(app_screen_t s)
{
    switch (s) {
    case APP_SCR_NOLINK: return "NOLINK";
    case APP_SCR_HOME:   return "HOME";
    case APP_SCR_RUN:    return "RUN";
    case APP_SCR_RESULT: return "RESULT";
    case APP_SCR_FAULT:  return "FAULT";
    case APP_SCR_PINMAP: return "PINMAP";
    }
    return "?";
}

static void diag_track(const pp_client_t &c, uint32_t now)
{
    static uint16_t run = 0;
    static uint32_t t_first = 0;
    static bool done = false;
    if (c.track_run_no != run) {
        run = c.track_run_no;
        t_first = 0;
        done = false;
    }
    if (!run)
        return;
    bool any = false, all = true;
    for (const pp_track_series_t &s : c.tracks) {
        any = any || s.received;
        all = all && pp_track_complete(&s);
    }
    if (any && !t_first) {
        t_first = now ? now : 1;
        diag_line("#track first run=%u t_ms=%lu\n", (unsigned)run, (unsigned long)now);
    }
    if (all && t_first && !done) {
        done = true;
        diag_line("#track done run=%u t_ms=%lu ms=%lu pts=%u/%u/%u\n", (unsigned)run, (unsigned long)now,
                  (unsigned long)(now - t_first), (unsigned)c.tracks[PP_TR_REF].point_count,
                  (unsigned)c.tracks[PP_TR_PLANT].point_count, (unsigned)c.tracks[PP_TR_DUT].point_count);
    }
}

void loop()
{
    static uint32_t t_draw = 0, sig_drawn = 0;
    static pp_client_t cs;                      /* copies drawn from (static: ~6 KB) */
    static app_t as;

    xSemaphoreTake(g_mx, portMAX_DELAY);
    if (g_app.ota_request) {                    /* START on UPDATE PANEL (design 7) */
        g_app.ota_request = false;
        g_ota = true;
        xSemaphoreGive(g_mx);
        ota_mode();
    }
    memcpy(&cs, &g_c, sizeof cs);
    as = g_app;
    uint32_t now = millis();                    /* after the copy: never older than it (Q5) */
    as.c = &cs;
    app_view_t view = app_view(&as, now);
    bool changes_view = !as.drawn_valid || !app_view_same(&view, &as.drawn);
    PanelView v{&as, now};
    uint32_t sig = ui_signature(v);
    uint32_t since = now - t_draw;
    bool draw = (sig != sig_drawn && (since >= REDRAW_MIN_MS || changes_view)) || since >= REDRAW_MAX_MS;
    if (draw && changes_view)
        app_drawing(&g_app);                    /* buttons other than STOP wait (Q3) */
    xSemaphoreGive(g_mx);
    diag_track(cs, now);
    if (draw) {
        uint32_t t0 = micros();
        ui_draw(v);
        uint32_t us = micros() - t0;
        diag_line("#draw t_ms=%lu scr=%s us=%lu run=%u pts=%u/%u/%u\n", (unsigned long)now,
                  scr_name(app_screen(&as, now)), (unsigned long)us, (unsigned)cs.track_run_no,
                  (unsigned)cs.tracks[PP_TR_REF].point_count, (unsigned)cs.tracks[PP_TR_PLANT].point_count,
                  (unsigned)cs.tracks[PP_TR_DUT].point_count);
        sig_drawn = sig;
        t_draw = millis();
        xSemaphoreTake(g_mx, portMAX_DELAY);
        app_drawn(&g_app, &view);               /* what the glass shows now (P2, Q3) */
        xSemaphoreGive(g_mx);
    }
    delay(5);
}
