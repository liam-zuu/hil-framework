/* Host check of AGV src/ultrasonic/ultrasonic.c (CODE_US edge capture, fixes of Codex round 1: US-1, US-5,
 * US-7, US-8, US-9 window, US-16 decision time) against the stubs in tools/tests/us_shim/. The test drives
 * the clock, the ECHO levels and therefore the GPIO ISR. Prints PASS/FAIL; test_us_capture.py runs it.
 * What it cannot show: real ISR latency, preemption between instructions, ESP-IDF behaviour. */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "us_shim.h"
#include "ultrasonic.h"
#include "us_guard.h"

/* ── stubs ─────────────────────────────────────────────────────────── */
static int64_t    s_now;
static int        s_level[64];
static int        s_intr[64];
static gpio_isr_t s_h[64];
static void      *s_arg[64];
static int        s_crit;
static int        s_trig_pulses, s_trig_in_crit = 1;

const char *esp_err_to_name(esp_err_t e) { (void)e; return "err"; }
esp_err_t gpio_config(const gpio_config_t *c) { (void)c; return ESP_OK; }
esp_err_t gpio_set_level(int pin, uint32_t level) {
    if (pin == ULTRASONIC_TRIG && level) { s_trig_pulses++; if (s_crit == 0) s_trig_in_crit = 0; }
    s_level[pin] = (int)level;
    return ESP_OK;
}
int gpio_get_level(int pin) { return s_level[pin]; }
esp_err_t gpio_install_isr_service(int flags) { (void)flags; return ESP_ERR_INVALID_STATE; }
esp_err_t gpio_isr_handler_add(int pin, gpio_isr_t h, void *arg) { s_h[pin] = h; s_arg[pin] = arg; return ESP_OK; }
esp_err_t gpio_intr_enable(int pin) { s_intr[pin] = 1; return ESP_OK; }
esp_err_t gpio_intr_disable(int pin) { s_intr[pin] = 0; return ESP_OK; }
int64_t esp_timer_get_time(void) { return s_now; }
void esp_rom_delay_us(uint32_t us) { s_now += us; }
void shim_enter_critical(portMUX_TYPE *m) { (void)m; s_crit++; }
void shim_exit_critical(portMUX_TYPE *m) { (void)m; s_crit--; }
/* Scheduled ECHO edges for code that waits inside ultrasonic.c (read_all): applied, at their own time,
 * when the clock passes them during vTaskDelay. */
typedef struct { int64_t t; int pin, level, done; } shim_ev_t;
static shim_ev_t s_ev[8];
static int       s_n_ev;
static void shim_apply_events(void) {
    int64_t now = s_now;
    for (;;) {                                   /* earliest pending event first (US3-6, Codex round 3) */
        int k = -1;
        for (int n = 0; n < s_n_ev; n++)
            if (!s_ev[n].done && s_ev[n].t <= now && (k < 0 || s_ev[n].t < s_ev[k].t)) k = n;
        if (k < 0) break;
        s_now = s_ev[k].t;
        s_level[s_ev[k].pin] = s_ev[k].level;
        if (s_intr[s_ev[k].pin] && s_h[s_ev[k].pin]) s_h[s_ev[k].pin](s_arg[s_ev[k].pin]);
        s_ev[k].done = 1;
    }
    s_now = now;
}
/* Tick 100 Hz; like FreeRTOS the first tick of a delay is partial: vTaskDelay(n) wakes at the n-th tick
 * boundary, i.e. between (n - 1) and n ticks later (US2-9, Codex round 2). */
void vTaskDelay(TickType_t t) {
    if (t == 0) return;
    s_now = (s_now / 10000 + 1) * 10000 + (int64_t)(t - 1) * 10000;
    shim_apply_events();
}
void shim_set_time(int64_t t) { s_now = t; }
void shim_set_level(int pin, int level) {
    s_level[pin] = level;
    if (s_intr[pin] && s_h[pin]) s_h[pin](s_arg[pin]);
}
int shim_intr_enabled(int pin) { return s_intr[pin]; }
int shim_trig_pulses(void) { return s_trig_pulses; }
int shim_max_critical_depth_trig(void) { return s_trig_in_crit; }

/* ── helpers ───────────────────────────────────────────────────────── */
static int n_fail = 0, n_pass = 0;
#define CHECK(cond, name) do { if (cond) { n_pass++; printf("PASS %s\n", name); } \
                               else { n_fail++; printf("FAIL %s (line %d)\n", name, __LINE__); } } while (0)

#define F ULTRASONIC_ECHO_2   /* front, us_id 0 */
#define B ULTRASONIC_ECHO_0   /* back,  us_id 1 */
#define L ULTRASONIC_ECHO_1   /* left,  us_id 2 */
#define R ULTRASONIC_ECHO_3   /* right, us_id 3 */

static int64_t T;   /* time of the current ping */
static us_meas_t M[ULTRASONIC_COUNT];

/* US3-6 (Codex round 3): every time the test sets must not go back; counted and checked at the end */
static int64_t s_t_last;
static int     s_t_back;
static void set_t(int64_t t) { if (t < s_t_last) s_t_back++; s_t_last = t; shim_set_time(t); }
static void ping_at(int64_t t) { set_t(t); T = ultrasonic_ping(); memset(M, 0, sizeof(M)); }
static void edge(int pin, int64_t dt, int level) { set_t(T + dt); shim_set_level(pin, level); }
static void pulse(int pin, int64_t up, int64_t down) { edge(pin, up, 1); edge(pin, down, 0); }
static uint8_t col(int64_t dt, bool final) { set_t(T + dt); return ultrasonic_collect(M, final); }
static bool near_cm(float a, float b) { return fabsf(a - b) < 0.05f; }

int main(void) {
    ultrasonic_init();
    CHECK(!shim_intr_enabled(F), "intr_off_after_init");

    /* 1. clean 20 cm echo on front: DIST at the 10 ms collect, others decided only at the final one */
    ping_at(1000000);
    CHECK(shim_intr_enabled(F) && shim_intr_enabled(R), "intr_on_after_ping");
    CHECK(shim_max_critical_depth_trig() == 1, "us7_trig_inside_critical");
    pulse(F, 450, 450 + 1166);
    uint8_t m1 = col(US_COLLECT1_US, false);
    CHECK(m1 == 0x1 && M[US_FRONT].kind == US_K_DIST && near_cm(M[US_FRONT].cm, 20.0f), "dist_20cm_stage1");
    CHECK(M[US_FRONT].stage == 1 && M[US_FRONT].dec_us == US_COLLECT1_US && M[US_FRONT].rise_us == 450,
          "us16_dec_time_and_rise");
    uint8_t m2 = col(US_COLLECT2_US, true);
    CHECK(m2 == 0xE, "others_decided_at_final_once");
    CHECK(M[US_BACK].kind == US_K_UNKNOWN && M[US_BACK].why == US_WHY_NORISE, "no_rise_unknown_n");
    CHECK(!shim_intr_enabled(F), "us8_intr_off_after_final");

    /* 2. US-1: FAR (still high at final), then busy at the next ping: FAR reused once, then UNKNOWN 'b' */
    ping_at(2000000);
    edge(F, 450, 1);
    col(US_COLLECT1_US, false);
    col(US_COLLECT2_US, true);
    CHECK(M[US_FRONT].kind == US_K_FAR && M[US_FRONT].why == US_WHY_NONE, "far_high_at_final");
    ping_at(2050000);                                   /* ECHO still high */
    col(US_COLLECT1_US, false);
    CHECK(M[US_FRONT].pre == 1 && M[US_FRONT].kind == US_K_FAR && M[US_FRONT].why == US_WHY_REUSED &&
          M[US_FRONT].stage == 0, "us1_far_reused_once");
    col(US_COLLECT2_US, true);
    ping_at(2100000);                                   /* still high */
    col(US_COLLECT1_US, false);
    CHECK(M[US_FRONT].kind == US_K_UNKNOWN && M[US_FRONT].why == US_WHY_BUSY, "us1_second_busy_unknown");
    col(US_COLLECT2_US, true);
    ping_at(2150000);                                   /* still high: stays unknown (no new fresh FAR) */
    col(US_COLLECT1_US, false);
    CHECK(M[US_FRONT].kind == US_K_UNKNOWN, "us1_busy_keeps_unknown");
    col(US_COLLECT2_US, true);
    set_t(2190000); shim_set_level(F, 0);                /* finally falls (intr off: ignored) */
    ping_at(2200000);
    pulse(F, 450, 450 + 2915);                          /* fresh 50 cm */
    col(US_COLLECT1_US, false);
    CHECK(M[US_FRONT].kind == US_K_DIST && near_cm(M[US_FRONT].cm, 50.0f), "fresh_dist_after_busy");
    col(US_COLLECT2_US, true);

    /* 3. US-5: 40 us glitch first, then the real 20 cm echo: DIST 20 cm, glitch counted */
    ping_at(3000000);
    pulse(L, 100, 140);
    pulse(L, 500, 500 + 1166);
    col(US_COLLECT1_US, false);
    CHECK(M[US_LEFT].kind == US_K_DIST && near_cm(M[US_LEFT].cm, 20.0f) && M[US_LEFT].glitch == 1,
          "us5_short_glitch_skipped");
    col(US_COLLECT2_US, true);

    /* 4. US-5: 200 us noise pulse (3.4 cm) then the real echo: UNKNOWN 'x', never a 3.4 cm DIST */
    ping_at(4000000);
    pulse(L, 100, 300);
    pulse(L, 500, 500 + 1166);
    col(US_COLLECT1_US, false);
    CHECK(M[US_LEFT].kind == US_K_UNKNOWN && M[US_LEFT].why == US_WHY_EXTRA, "us5_extra_edges_unknown");
    col(US_COLLECT2_US, true);

    /* 5. US-8: 20 toggles on the right ECHO: OVER -> intr off, UNKNOWN 'e'; next ping re-enables */
    ping_at(5000000);
    for (int k = 0; k < 10; k++) pulse(R, 200 + k * 300, 200 + k * 300 + 150);
    CHECK(!shim_intr_enabled(R), "us8_edge_budget_disables_pin");
    col(US_COLLECT1_US, false);
    CHECK(M[US_RIGHT].kind == US_K_UNKNOWN && M[US_RIGHT].why == US_WHY_EDGES, "us8_over_unknown_e");
    col(US_COLLECT2_US, true);
    ping_at(5050000);
    CHECK(shim_intr_enabled(R), "us8_reenabled_next_ping");
    col(US_COLLECT1_US, false); col(US_COLLECT2_US, true);

    /* 6. late rise (> 5 ms after TRIG): UNKNOWN 't' */
    ping_at(6000000);
    pulse(B, 6000, 6000 + 1166);
    col(US_COLLECT1_US, false);
    CHECK(M[US_BACK].kind == US_K_UNKNOWN && M[US_BACK].why == US_WHY_LATE, "late_rise_unknown_t");
    col(US_COLLECT2_US, true);

    /* 7. pulse longer than 400 cm that falls before the final collect: FAR; 399 cm still DIST. Codex round 2:
     *    the clock only moves forward (rise, 10 ms collect while still high, fall, final collect). */
    ping_at(7000000);
    edge(F, 450, 1);
    edge(B, 450, 1);
    uint8_t m7 = col(US_COLLECT1_US, false);
    CHECK(!(m7 & 0x3), "long_pulses_undecided_at_stage1");
    edge(B, 450 + 23260, 0);                             /* 23 710 us, then the front at 23 784 us */
    edge(F, 450 + US_W_MAX_US + 10, 0);
    col(US_COLLECT2_US, true);
    CHECK(M[US_FRONT].kind == US_K_FAR && M[US_FRONT].stage == 2, "beyond_400cm_far");
    CHECK(M[US_BACK].kind == US_K_DIST && M[US_BACK].cm > 398.0f && M[US_BACK].stage == 2, "just_below_400cm_dist");

    /* 8. still high at the 10 ms collect but below 400 cm so far: not decided yet; decided at final */
    ping_at(8000000);
    edge(F, 450, 1);
    uint8_t mk = col(US_COLLECT1_US, false);
    CHECK(!(mk & 0x1), "high_not_decided_before_final");
    edge(F, 450 + 17000, 0);                             /* 291 cm echo */
    col(US_COLLECT2_US, true);
    CHECK(M[US_FRONT].kind == US_K_DIST && M[US_FRONT].stage == 2 && M[US_FRONT].cm > 290.0f, "long_echo_dist_final");

    /* 9. edges after the final collect are ignored (intr off) and do not leak into the next ping */
    edge(L, 40000, 1); edge(L, 40100, 0);
    ping_at(9000000);
    pulse(L, 450, 450 + 1166);
    col(US_COLLECT1_US, false);
    CHECK(M[US_LEFT].kind == US_K_DIST && M[US_LEFT].edges == 2, "no_leak_between_pings");
    col(US_COLLECT2_US, true);

    /* 10. busy after a DIST (not FAR): UNKNOWN 'b' straight away */
    ping_at(10000000);
    pulse(R, 450, 450 + 1166);
    col(US_COLLECT1_US, false); col(US_COLLECT2_US, true);
    shim_set_level(R, 1);                                /* stuck high from now (intr off) */
    ping_at(10050000);
    col(US_COLLECT1_US, false);
    CHECK(M[US_RIGHT].kind == US_K_UNKNOWN && M[US_RIGHT].why == US_WHY_BUSY, "busy_after_dist_unknown");
    col(US_COLLECT2_US, true);

    /* 11. US2-9 (Codex round 2): ultrasonic_read_all waits by esp_timer, not by a tick count. The call starts
     *     9 ms into a tick; a 394 cm echo on the back falls 23.45 ms after the ping. vTaskDelay(3) of the old
     *     code woke 21 ms after the ping and took the back sensor for FAR (no distance). */
    set_t(11009000);
    {
        const int64_t t0 = 11009000;
        shim_ev_t ev[] = { { t0 + 450, F, 1, 0 }, { t0 + 450 + 1166, F, 0, 0 },
                           { t0 + 450, B, 1, 0 }, { t0 + 450 + 23000, B, 0, 0 } };
        memcpy(s_ev, ev, sizeof(ev));
        s_n_ev = 4;
    }
    us_data_t rd;
    ultrasonic_read_all(&rd);
    CHECK(rd.valid[US_FRONT] && near_cm(rd.distance_cm[US_FRONT], 20.0f), "us29_read_all_front_20cm");
    CHECK(rd.valid[US_BACK] && rd.distance_cm[US_BACK] > 390.0f, "us29_read_all_waits_full_window");
    CHECK(esp_timer_get_time() >= 11009000 + US_COLLECT2_US && !rd.valid[US_LEFT], "us29_read_all_after_29ms");
    CHECK(!shim_intr_enabled(B), "us29_read_all_intr_off");
    s_n_ev = 0;

    CHECK(s_t_back == 0, "us36_test_clock_never_goes_back");
    printf("SUMMARY pass=%d fail=%d trig=%d\n", n_pass, n_fail, shim_trig_pulses());
    return n_fail ? 1 : 0;
}
