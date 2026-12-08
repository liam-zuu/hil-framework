/* s06_load.c — S06 T10 H7 load: exclusive time per IRQ handler, idle passes
 * of the main loop (see s06_load.h). Printed every 10 s from the main loop. */
#include "s06_load.h"
#include <stdio.h>
#include <string.h>

typedef struct {
    uint64_t sum;          /* exclusive cycles in the window */
    uint32_t n;            /* calls                          */
    uint32_t max;          /* largest exclusive time, cycles */
} _irq_stat_t;

volatile uint32_t s06_nest_cyc;
static _irq_stat_t      _st[S06_IRQ_N];
static volatile uint32_t _idle;
static uint32_t _win_ms0, _win_idle0;
static uint32_t _ovh_cyc;                   /* one ENTER/EXIT pair, empty body */
static uint32_t _cal_n, _cal_cyc;           /* idle calibration */

static const char *const _name[S06_IRQ_N] = {
    "SysTick", "EXTI3", "EXTI4", "DMA1_S0", "DMA1_S1", "DMA1_S2", "DMA1_S3",
    "TIM1", "TIM2", "TIM3", "TIM4", "SPI1", "TIM8_13", "TIM5", "TIM6", "SPI4",
    "TIM15", "TIM16", "TIM17", "USART3",
};

/* Called with interrupts masked (inside S06_IRQ_EXIT) */
void s06_irq_account(S06_IrqId_t id, uint32_t excl_cyc)
{
    _irq_stat_t *s = &_st[id];
    s->sum += excl_cyc;
    s->n++;
    if (excl_cyc > s->max) s->max = excl_cyc;
}

#ifdef S06_PC_TEST
/* PC harness only (stm32h7/pc_tests/s06_load) */
uint32_t s06_test_get(S06_IrqId_t id, uint64_t *sum, uint32_t *n, uint32_t *max)
{
    *sum = _st[id].sum; *n = _st[id].n; *max = _st[id].max;
    return 0;
}
#endif

void S06Load_CountIdle(void) { _idle++; }
uint32_t S06Load_IdleCount(void) { return _idle; }

void S06Load_CalibrateOverhead(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t t0 = DWT->CYCCNT;
    for (int i = 0; i < 1000; i++) {
        S06_IRQ_ENTER();
        __NOP();
        S06_IRQ_EXIT(S06_IRQ_SYSTICK);
    }
    _ovh_cyc = (DWT->CYCCNT - t0) / 1000u;
    memset(&_st[S06_IRQ_SYSTICK], 0, sizeof _st[0]);
    __set_PRIMASK(pm);
}

void S06Load_SetIdleCal(uint32_t n_pass, uint32_t cycles)
{
    _cal_n = n_pass;
    _cal_cyc = cycles;
}

/* Window taken by S06Load_Snapshot(), printed line by line by
 * S06Load_PrintNext() (08/11, STATUS_CODE L51: printing the whole block in
 * one main-loop pass held the SPI1 reply 1-2 ms every 10 s) */
static _irq_stat_t _snap[S06_IRQ_N];
static uint32_t    _snap_win_ms, _snap_n_idle;
/* T10U-R3-1 (Codex rounds 3-5; Liam 15/11, CODE_S06 'H7 in so cua so + vong 6'): window number since boot and
 * HAL tick at the window start, printed at the END of the 'T10:' header (older parsers still match the prefix).
 * With the 'SPI link up at t=' tick (also HAL_GetTick) the PC tool tells a window partly before link up from one
 * wholly inside the link period, and sees a lost header as a gap in wn. */
static uint32_t    _wn, _snap_wn, _snap_t0_ms;
/* T10U-R6-3 (Codex round 6; Liam 15/11, CODE_S06 'Sua du + vong 7'): link-up count since boot at the snapshot,
 * printed last as ' lk=<n>'. Every header printed inside one link period carries the same lk, so the PC tool sees a
 * link lost and up again inside a run even when both 'SPI link' lines are lost; a header with wn but no lk is the
 * unflashed 60c69df build, which the tool does not accept. */
static uint32_t    _snap_lk;
/* T10U-R6-3, round 7 (Liam 15/11, CODE_S06 'Sua hep + vong 8'): tick of the first frame of the current (or last)
 * link period at the snapshot (main.c _up_first_ms, 0 before the first link up), printed last as ' up_ms=<tick>'.
 * The PC tool ties every header of a run to the run's 'SPI link up at t=' tick even when link lines are lost. */
static uint32_t    _snap_up_ms;
static int        _snap_next = -2;         /* -2 nothing to print, -1 header next, else IRQ index */

int S06Load_PollSnapshot(uint32_t lk, uint32_t up_ms, int printing)
{
    /* T10U-R6-2: the old main loop read HAL_GetTick() for the 10 s test, again for _t10_last, and the snapshot read
     * it a third time, so a window could be 9 999 ms. Here the window start is the tick the snapshot itself read
     * (_win_ms0) and the due test reads the tick BEFORE the snapshot reads it again: every window is >= 10 000 ms
     * and the next one starts exactly where it ended. No snapshot while the previous block is still being printed
     * (the snapshot would overwrite it); the window then runs longer and the PC tool flags it past WIN_MS_OK. */
    if (printing || (HAL_GetTick() - _win_ms0) < S06_WIN_MS) return 0;
    S06Load_Snapshot(lk, up_ms);
    return 1;
}

void S06Load_Snapshot(uint32_t lk, uint32_t up_ms)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t now_ms = HAL_GetTick();
    uint32_t idle = _idle;
    memcpy(_snap, _st, sizeof _snap);
    memset(_st, 0, sizeof _st);
    __set_PRIMASK(pm);

    /* window from the HAL ms tick: 10 s is longer than one CYCCNT wrap (8.9 s) */
    _snap_win_ms = now_ms - _win_ms0;
    _snap_n_idle = idle - _win_idle0;
    _snap_t0_ms = _win_ms0;
    _snap_wn = ++_wn;
    _snap_lk = lk;
    _snap_up_ms = up_ms;
    _win_ms0 = now_ms;
    _win_idle0 = idle;
    _snap_next = -1;
}

int S06Load_PrintNext(void)
{
    const uint32_t cpu = SystemCoreClock / 1000000u;
    if (_snap_next == -2) return 0;
    if (_snap_next == -1) {
        uint64_t isr_sum = 0;
        for (int i = 0; i < S06_IRQ_N; i++) isr_sum += _snap[i].sum;
        /* idle time estimate: passes x calibrated cycles per pass */
        uint64_t idle_cyc = (_cal_n > 0u) ? (uint64_t)_snap_n_idle * _cal_cyc / _cal_n : 0u;
        printf("T10: win_ms=%lu isr_us=%lu idle_pass=%lu idle_us_est=%lu cal=%lu/%lu ovh_cyc=%lu wn=%lu t0_ms=%lu lk=%lu up_ms=%lu\r\n",
               (unsigned long)_snap_win_ms, (unsigned long)(isr_sum / cpu), (unsigned long)_snap_n_idle,
               (unsigned long)(idle_cyc / cpu), (unsigned long)_cal_n, (unsigned long)_cal_cyc,
               (unsigned long)_ovh_cyc, (unsigned long)_snap_wn, (unsigned long)_snap_t0_ms,
               (unsigned long)_snap_lk, (unsigned long)_snap_up_ms);
        _snap_next = 0;
    } else {
        int i = _snap_next;
        printf("T10 %-7s n=%lu excl_us=%lu max_us=%lu.%02lu\r\n", _name[i],
               (unsigned long)_snap[i].n, (unsigned long)(_snap[i].sum / cpu),
               (unsigned long)(_snap[i].max / cpu), (unsigned long)((_snap[i].max % cpu) * 100u / cpu));
        _snap_next = i + 1;
    }
    while (_snap_next >= 0 && _snap_next < S06_IRQ_N && _snap[_snap_next].n == 0u)
        _snap_next++;
    if (_snap_next >= S06_IRQ_N) _snap_next = -2;
    return 1;
}

void S06Load_Report(uint32_t lk, uint32_t up_ms)
{
    S06Load_Snapshot(lk, up_ms);
    while (S06Load_PrintNext()) {}
}
