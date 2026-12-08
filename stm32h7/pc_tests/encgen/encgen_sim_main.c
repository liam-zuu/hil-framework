/*
 * encgen_sim_main.c: runs the H7 encoder_gen.c unchanged on the PC against four
 * fake 16-bit timers (stm32h7xx_hal.h here), one tick = 1 timer count (1 us).
 *
 * Per tick: each running timer counts; a compare match in toggle mode flips the
 * pin and sets CCxIF; the "ISR" runs a random 0..LAT_MAX ticks later unless
 * interrupts are off (as HAL_TIM_IRQHandler: clear the flag, set Channel, call
 * EncoderGen_OC_Callback). Once per 1 ms frame, at a random phase, the "main
 * loop" calls EncoderGen_SetOmega for every wheel. A start (stopped -> running
 * or a direction change) forces both pins low, as _force_low_then_toggle does.
 *
 * The pins are decoded x4 like the ESP32 PCNT, with the per-wheel phase sign of
 * encoder_gen.c, so a positive count means the wheel turns the way omega says.
 * Output, one line per wheel:
 *   W <i> <count> <ideal> <reverse_steps> <max_wait_excess> <irq_sections>
 *   ideal: integral of omega * 4 * PPR / (2 pi) while |omega| > 0.3 rad/s (H7 stops below)
 *   reverse_steps: decoded steps against the sign of the commanded omega
 *   max_wait_excess: after a speed-up, (first edge - SetOmega time) - new half period [ticks]
 *
 *   encgen_sim <scenario> <seed>
 *
 * Profile mode (RS-4 oracle, L98, 13/11/2026): `encgen_sim profile <seed> < file` reads
 *   <n>
 *   <tick> <omega0> <omega1> <omega2> <omega3>     (n lines, ticks increasing)
 * and calls EncoderGen_SetOmega for every wheel at each given tick (the time the H7 main
 * loop applies a frame), omega as given (no scenario sign). Runs to the last tick + 50 ms
 * and prints every decoded count change: E <wheel> <tick> <count>, then the W lines.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "encoder_gen.h"

int  fake_irq_disabled = 0;
long fake_irq_sections = 0;

/* S06 T3 (i) PF3 pin model (PF3-1, Codex 15/11, 16/11; Liam 'Sua ca 4 + vong 2', 'Sua ca 4 +
 * vong 3'): encoder_gen.c runs its own init sequence and toggle logic (mask, BSRR half); only the
 * HAL GPIO calls and the raw GPIOF ODR read / BSRR write land here (stm32h7xx_hal.h), on a model
 * of the two registers: BSRR low half sets, high half resets (RM0433: a bit in both halves, set
 * wins); the other pins of GPIOF hold a pattern a PF3 write must keep. An edge = a write that
 * changes ODR bit 3; a write that leaves it unchanged is a lost mark; a write with any bit but
 * PF3's, both halves or none is a wrong write. Init must enable the clock, drive PF3 low, then set
 * it up as a push-pull output without pull, low speed. */
long fake_op_seq, fake_primask_set_at;      /* PF3-2 round 2: order of BSRR writes / PRIMASK restores */
static long     mark_n[4];                  /* PF3 edges while wheel w was being set */
static uint32_t mark_ccr[4][2];
static long     mark_at;                    /* fake_op_seq of the last PF3 edge */
static int      mark_cur = -1, mark_bad_irq, mark_bad_wheel, mark_bad_bits, mark_flat, pin_init_n, pin_init_bad;
static int      pf3_driven;                 /* HAL_GPIO_WritePin has driven PF3 */
#define ODR_OTHERS 0x0000A5F4u              /* the other GPIOF outputs (bit 3 clear); bit 2 set */
static uint32_t gpiof_odr = ODR_OTHERS;
#define PF3_LEVEL() ((int)((gpiof_odr >> 3) & 1u))
static TIM_TypeDef T[4];
#ifdef ENCGEN_SIM_MARKS
static int      pin_clk;
GPIO_TypeDef fake_gpiof = { 6 };
void fake_rcc_gpiof_enable(void) { pin_clk = 1; }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (port != GPIOF || pin != GPIO_PIN_3 || !pin_clk) pin_init_bad = 1;
    gpiof_odr = state == GPIO_PIN_SET ? (gpiof_odr | pin) : (gpiof_odr & ~(uint32_t)pin);
    pf3_driven = 1;
}
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *g)
{
    pin_init_n++;
    if (port != GPIOF || !pin_clk || g->Pin != GPIO_PIN_3 || g->Mode != GPIO_MODE_OUTPUT_PP
        || g->Pull != GPIO_NOPULL || g->Speed != GPIO_SPEED_FREQ_LOW || !pf3_driven || PF3_LEVEL() != 0)
        pin_init_bad = 1;
}
uint32_t fake_gpiof_odr_load(void) { return gpiof_odr; }
void fake_gpiof_bsrr_store(uint32_t wd)
{
    int w = mark_cur;
    uint32_t set = wd & 0xFFFFu, rst = wd >> 16, old = gpiof_odr;
    if (w < 0 || w > 3 || pin_init_n == 0) { mark_bad_wheel = 1; return; }
    if (!fake_irq_disabled) mark_bad_irq = 1;
    if (((set | rst) & ~(uint32_t)GPIO_PIN_3) || (set & rst) || !(set | rst)) mark_bad_bits = 1;
    gpiof_odr = (gpiof_odr | set) & ~(rst & ~set);
    if (gpiof_odr == old) { mark_flat++; return; }
    mark_n[w]++;
    mark_at = ++fake_op_seq;
    mark_ccr[w][0] = T[w].CCR1;
    mark_ccr[w][1] = T[w].CCR2;
}
#endif

#define LAT_MAX 6
/* T[4] (the fake timers) is defined above, next to the PF3 mark hooks that read it */
static TIM_HandleTypeDef H[4];
static const int SIGN[4] = { +1, -1, +1, -1 };       /* encoder_gen.c ENC_DIR_SIGN */
static const int WSIGN[4] = { +1, -1, +1, -1 };      /* wheel command sign in the scenarios */

static uint32_t flags[4];
static long     pend_at[4][2];
static int      pin[4][2];
static int      prev_state[4];
static long     count[4], rev[4];
static double   ideal[4];
static long     wait_from[4];
static uint32_t wait_hp[4];
static long     wait_excess_max[4];

/* profile mode */
static int      prof_mode;
static long     prof_n, prof_i;
static long    *prof_t;
static double (*prof_w)[4];

static double scenario(const char *s, double t)
{
    if (!strcmp(s, "step_up"))      return t < 0.1 ? 2.0 : 39.2;
    if (!strcmp(s, "ratio2_5"))     return t < 0.1 ? 5.0 : 12.5;
    if (!strcmp(s, "startup_slow")) return 10.0 * (1.0 - exp(-t / 0.4));
    if (!strcmp(s, "startup_fast")) return 30.0 * (1.0 - exp(-t / 0.05));
    if (!strcmp(s, "ramp_down"))    return 39.2 - 37.2 * fmin(1.0, fmax(0.0, (t - 0.1) / 0.3));
    if (!strcmp(s, "sine"))         return 10.0 + 8.0 * sin(2.0 * M_PI * t);
    if (!strcmp(s, "reverse"))      return t < 0.3 ? 10.0 : -10.0;
    if (!strcmp(s, "stop_start"))   return (t >= 0.2 && t < 0.3) ? 0.0 : 10.0;
    fprintf(stderr, "unknown scenario %s\n", s);
    exit(2);
}

static double duration(const char *s)
{
    if (!strcmp(s, "sine")) return 3.0;
    if (!strncmp(s, "startup", 7)) return 1.5;
    return 0.6;
}

#ifndef ENCGEN_NO_HOOK      /* the pre-29/10 encoder_gen.c (old builds of the tests) has no hook */
/* "events" scenario: what the EncoderGen event hook saw */
static int      ev_n[4][2];
static int      ev_bad;
static uint16_t ev_cnt_before[4];

static void ev_hook(uint8_t wheel, uint8_t ev, uint16_t cnt, uint32_t n)
{
    int k = (ev == ENC_EV_START) ? 0 : 1;
    ev_n[wheel][k]++;
    /* the fake timer does not run inside SetOmega, so CNT at the call = CNT set before it */
    if (cnt != ev_cnt_before[wheel] || n != (uint32_t)ev_n[wheel][k]) ev_bad++;
    printf("EV %u %c %u %lu\n", wheel, k ? 'P' : 'S', cnt, (unsigned long)n);
}
#endif

/* x4 quadrature: Gray order 00 -> 10 -> 11 -> 01 is A leading B */
static int quad_index(int a, int b) { return a ? (b ? 2 : 1) : (b ? 3 : 0); }

static void edge(int w, long tick, double omega)
{
    int s = quad_index(pin[w][0], pin[w][1]);
    int d = (s - prev_state[w] + 4) % 4;
    prev_state[w] = s;
    int step = (d == 1) ? 1 : (d == 3) ? -1 : 0;   /* d == 2: lost step, counted as 0 */
    step *= SIGN[w];
    count[w] += step;
    if (prof_mode && step != 0) printf("E %d %ld %ld\n", w, tick, count[w]);
    if (step != 0 && fabs(omega) > 0.3 && (step > 0) != (omega > 0)) rev[w]++;
    if (wait_from[w] >= 0) {
        long ex = (tick - wait_from[w]) - (long)wait_hp[w];
        if (ex > wait_excess_max[w]) wait_excess_max[w] = ex;
        wait_from[w] = -1;
    }
}

static void run_isr(int w)
{
    T[w].SR = flags[w];
    uint32_t act = flags[w] & T[w].DIER;
    if (act & TIM_SR_CC1IF) {
        flags[w] &= ~TIM_SR_CC1IF; T[w].SR = flags[w];
        H[w].Channel = HAL_TIM_ACTIVE_CHANNEL_1;
        EncoderGen_OC_Callback(&H[w]);
        flags[w] &= T[w].SR;
    }
    if (act & TIM_SR_CC2IF) {
        flags[w] &= ~TIM_SR_CC2IF; T[w].SR = flags[w];
        H[w].Channel = HAL_TIM_ACTIVE_CHANNEL_2;
        EncoderGen_OC_Callback(&H[w]);
        flags[w] &= T[w].SR;
    }
}

int main(int argc, char **argv)
{
    if (argc != 3) { fprintf(stderr, "usage: encgen_sim <scenario> <seed>\n"); return 2; }
    const char *sc = argv[1];
    srand((unsigned)atoi(argv[2]));
    if (!strcmp(sc, "profile")) {
        prof_mode = 1;
        if (scanf("%ld", &prof_n) != 1 || prof_n < 1) { fprintf(stderr, "profile: bad n\n"); return 2; }
        prof_t = malloc(sizeof(long) * (size_t)prof_n);
        prof_w = malloc(sizeof(double[4]) * (size_t)prof_n);
        if (!prof_t || !prof_w) return 2;
        for (long i = 0; i < prof_n; i++) {
            if (scanf("%ld %lf %lf %lf %lf", &prof_t[i], &prof_w[i][0], &prof_w[i][1], &prof_w[i][2],
                      &prof_w[i][3]) != 5 || (i > 0 && prof_t[i] <= prof_t[i - 1]) || prof_t[i] < 0) {
                fprintf(stderr, "profile: bad line %ld\n", i + 1);
                return 2;
            }
        }
    }
    for (int w = 0; w < 4; w++) {
        H[w].Instance = &T[w];
        T[w].CNT = (uint32_t)(rand() & 0xFFFF);
        wait_from[w] = -1;
        pend_at[w][0] = pend_at[w][1] = -1;
    }
    EncoderGen_Init(&H[0], &H[1], &H[2], &H[3]);

    /* 29/10 (fix/encgen-stop-hold): outputs driven from boot and held at their
     * level after a stop (frozen mode, output still enabled) */
    if (!strcmp(sc, "regs")) {
        const uint32_t en = TIM_CCER_CC1E | TIM_CCER_CC2E, oc = TIM_CCMR1_OC1M | TIM_CCMR1_OC2M;
        const uint32_t ie = TIM_DIER_CC1IE | TIM_DIER_CC2IE;
        int ok = 1;
        for (int w = 0; w < 4; w++) {
            if ((T[w].CCER & en) != en) { printf("REGS FAIL init: wheel %d output not enabled\n", w); ok = 0; }
            if ((T[w].CCMR1 & oc) != (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC2M_2)) { printf("REGS FAIL init: wheel %d not forced low\n", w); ok = 0; }
            EncoderGen_SetOmega((uint8_t)w, 10.0f);
            EncoderGen_SetOmega((uint8_t)w, 0.0f);
            if ((T[w].CCER & en) != en) { printf("REGS FAIL stop: wheel %d output disabled (pin floats)\n", w); ok = 0; }
            if ((T[w].CCMR1 & oc) != 0u) { printf("REGS FAIL stop: wheel %d not frozen\n", w); ok = 0; }
            if (T[w].DIER & ie) { printf("REGS FAIL stop: wheel %d compare interrupts still on\n", w); ok = 0; }
        }
        if (ok) printf("REGS ok\n");
        return ok ? 0 : 1;
    }

#ifndef ENCGEN_NO_HOOK
    /* 29/10 (S06 T3b Y5, V2-6): _start_wheel/_stop calls reach the event hook
     * with the timer CNT of the call and a per-wheel running count */
    if (!strcmp(sc, "events")) {
        /* starts: 10, flip to -10, 5, -3; stops: flip, -> 0, -> 0; 10.5 and 6 re-time, 0.1 stays stopped */
        static const float seqw[] = { 10.0f, 10.5f, -10.0f, 0.0f, 0.1f, 5.0f, 6.0f, 0.0f, -3.0f };
        const int want_start = 4, want_stop = 3;
        int ok = 1;
        EncoderGen_SetEventHook(ev_hook);
        for (int w = 0; w < 4; w++) {
            for (unsigned k = 0; k < sizeof seqw / sizeof seqw[0]; k++) {
                T[w].CNT = (uint32_t)(rand() & 0xFFFF);
                ev_cnt_before[w] = (uint16_t)T[w].CNT;
                EncoderGen_SetOmega((uint8_t)w, seqw[k]);
            }
        }
        EncoderGenDebug_t d[4];
        EncoderGen_GetDebug(d);
        for (int w = 0; w < 4; w++) {
            if (ev_n[w][0] != want_start || ev_n[w][1] != want_stop) {
                printf("EVENTS FAIL wheel %d: hook starts %d stops %d\n", w, ev_n[w][0], ev_n[w][1]); ok = 0;
            }
            if (d[w].n_start != (uint32_t)want_start || d[w].n_stop != (uint32_t)want_stop) {
                printf("EVENTS FAIL wheel %d: debug starts %lu stops %lu\n", w,
                       (unsigned long)d[w].n_start, (unsigned long)d[w].n_stop); ok = 0;
            }
        }
        if (ev_bad) { printf("EVENTS FAIL %d hook calls with a wrong CNT or count\n", ev_bad); ok = 0; }
        EncoderGen_SetEventHook(NULL);                 /* no hook: still counted, nothing called */
        EncoderGen_SetOmega(0, 7.0f);
        EncoderGen_GetDebug(d);
        if (ev_n[0][0] != want_start || d[0].n_start != (uint32_t)want_start + 1u) {
            printf("EVENTS FAIL hook removed: hook %d, debug %lu\n", ev_n[0][0], (unsigned long)d[0].n_start); ok = 0;
        }
        if (ok) printf("EVENTS ok\n");
        return ok ? 0 : 1;
    }
#endif

    /* 15/11 (S06 T3 (i), CODE_S06): PF3 toggles exactly once per same-direction speed change
     * (_retime), never on a start, stop, reverse or an unchanged omega; inside the interrupts-off
     * section; after the last CCR write (the CCR values at the mark are the ones SetOmega leaves). */
    if (!strcmp(sc, "marks")) {
        /* per wheel: start 20 (no mark), 39.2 / 2 / 39.2 / 10 (4 marks), 10 again (none),
         * -10 reverse (none), -2 (1 mark), 0 stop (none), 0.1 stays stopped (none), 5 start (none) */
        static const float seqm[] = { 20.0f, 39.2f, 2.0f, 39.2f, 10.0f, 10.0f, -10.0f, -2.0f, 0.0f, 0.1f, 5.0f };
        static const int   wantm[] = { 0,     1,     1,    1,     1,     0,     0,      1,     0,    0,    0 };
        int ok = 1;
        /* PF3-2 (round 2, Codex 16/11; Liam 'Sua ca 4 + vong 3'): at a mark, a CCR equal to its final value
         * and unlike its value before the call proves that write came before the toggle. MD counts marks
         * where at least one CCR changed, MD1 / MD2 marks where CCR1 / CCR2 changed; the test wants MD at
         * every mark and MD1, MD2 at many. A CCR written back with its own value (the leading channel keeps
         * its edge, _retime step 2) cannot show its order, on the pin either. */
        long md = 0, md1 = 0, md2 = 0;
        if (pin_init_n != 1 || pin_init_bad || !pf3_driven || PF3_LEVEL() != 0
            || (gpiof_odr & ~(uint32_t)GPIO_PIN_3) != ODR_OTHERS) {
            printf("MARKS FAIL PF3 init: %d calls, bad %d, ODR 0x%04x (want 1 call, clock on, low, output PP, "
                   "other pins kept)\n", pin_init_n, pin_init_bad, (unsigned)gpiof_odr);
            ok = 0;
        }
        for (int w = 0; w < 4; w++) {
            for (unsigned k = 0; k < sizeof seqm / sizeof seqm[0]; k++) {
                int pm = (int)(k & 1u);         /* PF3-2 round 2: every other call enters with interrupts off */
                T[w].CNT = (uint32_t)(rand() & 0xFFFF);
                long m0 = mark_n[w], seq0 = fake_op_seq;
                uint32_t c0 = T[w].CCR1, c1 = T[w].CCR2;
                mark_bad_irq = mark_bad_wheel = mark_bad_bits = mark_flat = 0;
                fake_primask_set_at = 0;
                fake_irq_disabled = pm;
                mark_cur = w;
                EncoderGen_SetOmega((uint8_t)w, seqm[k]);
                long got = mark_n[w] - m0;
                if (got != wantm[k]) {
                    printf("MARKS FAIL wheel %d step %u (%.1f): %ld edges, want %d\n", w, k, seqm[k], got, wantm[k]);
                    ok = 0;
                }
                if (mark_bad_irq) { printf("MARKS FAIL wheel %d step %u: toggle with interrupts on\n", w, k); ok = 0; }
                if (mark_bad_wheel) { printf("MARKS FAIL wheel %d step %u: PF3 written outside SetOmega\n", w, k); ok = 0; }
                if (mark_bad_bits) { printf("MARKS FAIL wheel %d step %u: BSRR word not PF3 set or reset only\n", w, k); ok = 0; }
                if (mark_flat) { printf("MARKS FAIL wheel %d step %u: PF3 written without an edge\n", w, k); ok = 0; }
                if ((gpiof_odr & ~(uint32_t)GPIO_PIN_3) != ODR_OTHERS) {
                    printf("MARKS FAIL wheel %d step %u: another GPIOF pin changed\n", w, k); ok = 0;
                }
                if (fake_irq_disabled != pm) {
                    printf("MARKS FAIL wheel %d step %u: PRIMASK %d after the call, %d before\n", w, k, fake_irq_disabled, pm);
                    ok = 0;
                }
                fake_irq_disabled = 0;
                if (got == 1 && !(mark_at > seq0 && fake_primask_set_at > mark_at)) {
                    printf("MARKS FAIL wheel %d step %u: PRIMASK not restored after the toggle\n", w, k); ok = 0;
                }
                if (got == 1 && (mark_ccr[w][0] != T[w].CCR1 || mark_ccr[w][1] != T[w].CCR2)) {
                    printf("MARKS FAIL wheel %d step %u: a CCR written after the toggle\n", w, k); ok = 0;
                }
                if (got == 1) {
                    md  += mark_ccr[w][0] != c0 || mark_ccr[w][1] != c1;
                    md1 += mark_ccr[w][0] != c0;
                    md2 += mark_ccr[w][1] != c1;
                }
            }
        }
        long total = mark_n[0] + mark_n[1] + mark_n[2] + mark_n[3];
        printf("M %ld\n", total);
        printf("MD %ld\nMD1 %ld\nMD2 %ld\n", md, md1, md2);
        if (ok) printf("MARKS ok\n");
        return ok ? 0 : 1;
    }

    long n = prof_mode ? prof_t[prof_n - 1] + 50000 : (long)(duration(sc) * 1e6);
    long next_frame = prof_mode ? prof_t[0] : rand() % 300;
    double omega[4] = { 0 };
    EncoderGenDebug_t dbg[4];
    for (long tick = 0; tick < n; tick++) {
        /* main loop: one frame per ms */
        if (tick == next_frame) {
            EncoderGen_GetDebug(dbg);
            for (int w = 0; w < 4; w++) {
                int8_t dir0 = dbg[w].dir;
                uint32_t hp0 = dbg[w].half_period;
                omega[w] = prof_mode ? prof_w[prof_i][w] : WSIGN[w] * scenario(sc, tick * 1e-6);
                T[w].SR = flags[w];
                EncoderGen_SetOmega((uint8_t)w, (float)omega[w]);
                flags[w] &= T[w].SR;
                EncoderGenDebug_t d1[4];
                EncoderGen_GetDebug(d1);
                if (d1[w].dir != 0 && d1[w].dir != dir0) {     /* start: pins forced low */
                    for (int c = 0; c < 2; c++) {
                        if (pin[w][c]) { pin[w][c] = 0; edge(w, tick, omega[w]); }
                    }
                }
                if (d1[w].dir != 0 && d1[w].dir == dir0 && d1[w].half_period < hp0) {
                    wait_from[w] = tick;
                    wait_hp[w] = d1[w].half_period;
                }
            }
            if (prof_mode) next_frame = (++prof_i < prof_n) ? prof_t[prof_i] : -1;
            else           next_frame = (tick / 1000 + 1) * 1000 + rand() % 300;
        }
        /* timers */
        for (int w = 0; w < 4; w++) {
            if (fabs(omega[w]) > 0.3)
                ideal[w] += fabs(omega[w]) * 4.0 * ENC_PPR / (2.0 * M_PI) / ENC_TICKS_PER_S
                            * (omega[w] > 0 ? 1 : -1);
            if (!(T[w].CR1 & TIM_CR1_CEN)) continue;
            T[w].CNT = (T[w].CNT + 1) & 0xFFFFu;
            uint32_t ccr[2] = { T[w].CCR1, T[w].CCR2 };
            uint32_t en[2]  = { TIM_CCER_CC1E, TIM_CCER_CC2E };
            uint32_t tog[2] = { TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0, TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_0 };
            uint32_t msk[2] = { TIM_CCMR1_OC1M, TIM_CCMR1_OC2M };
            uint32_t fl[2]  = { TIM_SR_CC1IF, TIM_SR_CC2IF };
            for (int c = 0; c < 2; c++) {
                if (T[w].CNT == ccr[c] && (T[w].CCER & en[c]) && (T[w].CCMR1 & msk[c]) == tog[c]) {
                    pin[w][c] ^= 1;
                    edge(w, tick, omega[w]);
                    flags[w] |= fl[c];
                    if (pend_at[w][c] < 0) pend_at[w][c] = tick + rand() % (LAT_MAX + 1);
                }
            }
            /* ISR when due and interrupts on */
            int due = 0;
            for (int c = 0; c < 2; c++)
                if (pend_at[w][c] >= 0 && tick >= pend_at[w][c]) due = 1;
            if (due && !fake_irq_disabled) {
                run_isr(w);
                for (int c = 0; c < 2; c++)
                    if (!(flags[w] & fl[c])) pend_at[w][c] = -1;
            }
            for (int c = 0; c < 2; c++)          /* flag dropped by SetOmega (retime) */
                if (!(flags[w] & fl[c])) pend_at[w][c] = -1;
        }
    }
    for (int w = 0; w < 4; w++)
        printf("W %d %ld %.1f %ld %ld %ld\n", w, count[w], ideal[w], rev[w], wait_excess_max[w], fake_irq_sections);
    return 0;
}
