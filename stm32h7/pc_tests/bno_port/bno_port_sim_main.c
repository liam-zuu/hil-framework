/* PC harness for bno_emu_port.c (S06 Z15 (1), PG12 debug pin in EXTI4_IRQHandler).
 * Written by Claude (CODE_S06 29/11). tools/tests/test_h7_bno_port_z15.py builds it with the
 * current file and with the file of f5b67e4 (-DOLD_PORT: no PG12 code).
 *
 * The real bno_emu_port.c and the real core bno_emu.c run; the HAL is a stand-in
 * (stm32h7xx_hal.h next to this file). Only the two raw register accesses of the
 * debug pin are replaced: BNO_DBG_ODR_LOAD reads the modelled GPIOG ODR, and
 * BNO_DBG_BSRR_STORE applies the BSRR word to it (low half sets, high half resets)
 * and records the word, whether interrupts were masked, and the masked-section
 * number at the store. The pin init (BNO_DBG_PIN_INIT) is the real one, on the HAL
 * stand-in. CS (PE4) is driven by the harness through GPIOE IDR, and the EXTI4
 * interrupt is a direct call of EXTI4_IRQHandler.
 * Not modelled: the real interrupt latency, the order of the CYCCNT load and the
 * BSRR store inside the masked section (both are in one section; their order is
 * read from the code), real SPI4 DMA. Output: one line "PASS name" / "FAIL name: why". */
#include <stdio.h>
#include <string.h>
#include "stm32h7xx_hal.h"

GPIO_TypeDef fake_gpioe, fake_gpiog;
DWT_Type fake_dwt;
CoreDebug_Type fake_coredebug;
SYSCFG_TypeDef fake_syscfg;
EXTI_TypeDef fake_exti;
EXTI_Core_TypeDef fake_exti_d1;
uint32_t SystemCoreClock = 480000000u;
int  fake_irq_disabled;
long fake_irq_sections;

/* ── model of the PG12 register accesses ─────────────────────────────── */
#define MAX_STORES 64
static struct { uint32_t word; int masked; long section; uint32_t cyc; } stores[MAX_STORES];
static int n_stores;
__attribute__((unused)) static void fake_bsrr_store(uint32_t w)
{
    if (n_stores < MAX_STORES) {
        stores[n_stores].word = w;
        stores[n_stores].masked = fake_irq_disabled;
        stores[n_stores].section = fake_irq_sections;
        stores[n_stores].cyc = fake_dwt.CYCCNT;
    }
    n_stores++;
    fake_gpiog.ODR |= (w & 0xFFFFu);
    fake_gpiog.ODR &= ~(w >> 16);
}
#define BNO_DBG_ODR_LOAD()     (fake_gpiog.ODR)
#define BNO_DBG_BSRR_STORE(w)  fake_bsrr_store(w)

/* ── HAL stand-ins ───────────────────────────────────────────────────── */
static int nvic_enabled_at = -1, pg12_init_at = -1, call_no;
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init)
{
    call_no++;
    if (port == GPIOG && (init->Pin & GPIO_PIN_12)) {
        port->mode12 = init->Mode;
        port->inits12++;
        pg12_init_at = call_no;
    }
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s)
{
    if (s == GPIO_PIN_SET) port->ODR |= pin; else port->ODR &= ~(uint32_t)pin;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (port->IDR & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h, uint8_t *tx, uint8_t *rx, uint16_t n)
{
    (void)tx; (void)rx;
    h->hdmarx->counter = n;              /* nothing clocked yet */
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t pre, uint32_t sub) { (void)irq; (void)pre; (void)sub; }
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq) { (void)irq; }
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { (void)irq; call_no++; nvic_enabled_at = call_no; }

/* ── other modules bno_emu_port.c calls ─────────────────────────────── */
#include "spi1_handler.h"
#include "s06_log.h"
#include "s06_load.h"
volatile uint32_t s06_nest_cyc;
void s06_irq_account(S06_IrqId_t id, uint32_t excl_cyc) { (void)id; (void)excl_cyc; }
uint32_t SPI1_GetFrameCount(void) { return 0; }
void SPI1_GetImu(HIL_Imu_t *out) { memset(out, 0, sizeof *out); }
void S06Log_Push(uint8_t type, const uint8_t *payload, uint8_t len) { (void)type; (void)payload; (void)len; }
uint32_t S06Log_Dropped(void) { return 0; }
uint16_t S06_Crc16(uint16_t crc, const uint8_t *data, uint32_t len) { (void)data; (void)len; return crc; }

#include "bno_emu_port.c"

/* ── scenario ────────────────────────────────────────────────────────── */
static int fails;
static void check(int ok, const char *name, const char *why)
{
    if (ok) printf("PASS %s\n", name);
    else { printf("FAIL %s: %s\n", name, why); fails++; }
}
static void cs(int high) { if (high) fake_gpioe.IDR |= GPIO_PIN_4; else fake_gpioe.IDR &= ~GPIO_PIN_4; }
static void edge(void) { fake_dwt.CYCCNT += 48000u; EXTI4_IRQHandler(); }   /* 100 us later */
static int pg12(void) { return (fake_gpiog.ODR & GPIO_PIN_12) != 0; }
static int word_ok(int k, int set)
{
    return k < n_stores && stores[k].word == (set ? GPIO_PIN_12 : (GPIO_PIN_12 << 16)) && stores[k].masked;
}

int main(void)
{
    static SPI_TypeDef spi4;
    static DMA_HandleTypeDef dma_rx;
    static SPI_HandleTypeDef hspi4 = { &spi4, &dma_rx };
    static TIM_HandleTypeDef htim6;
    BnoPort_Stats_t st;

    fake_gpiog.ODR = GPIO_PIN_12 | (1u << 7);  /* PG12 high before init (reset state unknown), PG7 another pin */
    fake_gpiog.IDR = GPIO_PIN_3;              /* RST (PG3) high: not in reset */
    cs(1);
    BnoPort_Init(&hspi4, &htim6);
    check(fake_gpiog.inits12 == 1 && fake_gpiog.mode12 == GPIO_MODE_OUTPUT_PP && !pg12(),
          "init_pg12_output_low", "PG12 not set up once as push-pull output driven low");
    check(pg12_init_at > 0 && pg12_init_at < nvic_enabled_at, "init_before_exti4", "PG12 set up after EXTI4 enabled");
    check(n_stores == 0, "init_no_bsrr", "BSRR mark written during init");

    /* 1. normal transaction: fall then rise, each seen in time -> one mark at the rise */
    cs(0); edge();
    check(n_stores == 0, "no_mark_on_fall", "PG12 moved at the CS fall");
    cs(1); edge();
    check(n_stores == 1 && word_ok(0, 1) && pg12(), "mark_on_normal_rise", "no single masked set-half toggle at the rise");
    /* 2. second normal transaction toggles back */
    cs(0); edge(); cs(1); edge();
    check(n_stores == 2 && word_ok(1, 0) && !pg12(), "toggle_back", "second rise did not reset PG12 with the high half");
    /* 3. both edges late in one ISR (not in a transfer, CS already high): missed-edge branch, no mark */
    BnoPort_GetStats(&st);
    uint32_t missed0 = st.missed_edge;
    cs(1); edge();
    BnoPort_GetStats(&st);
    check(n_stores == 2 && st.missed_edge == missed0 + 1, "no_mark_both_edges_late", "mark on the fall+rise branch");
    /* 4. in a transfer, rise and next fall both missed (CS low again): no mark */
    cs(0); edge();
    edge();                                   /* CS still low: rise and fall missed */
    BnoPort_GetStats(&st);
    check(n_stores == 2 && st.missed_edge == missed0 + 2, "no_mark_rise_fall_missed", "mark on the rise+fall branch");
    cs(1); edge();                            /* the transfer opened by that late fall ends normally */
    check(n_stores == 3 && word_ok(2, 1) && pg12(), "mark_after_missed", "normal rise after a missed pair not marked");
    /* 5. only bit 12 / 28 written; other pins of GPIOG kept */
    int only12 = 1;
    for (int k = 0; k < n_stores && k < MAX_STORES; k++)
        if (stores[k].word != GPIO_PIN_12 && stores[k].word != (GPIO_PIN_12 << 16)) only12 = 0;
    check(only12 && (fake_gpiog.ODR & (1u << 7)), "other_pins_kept", "BSRR word touches another pin");
    /* 6. each mark in its own masked section (one store per section) */
    int own = 1;
    for (int k = 1; k < n_stores && k < MAX_STORES; k++)
        if (stores[k].section == stores[k - 1].section) own = 0;
    check(own, "one_mark_per_section", "two marks in one masked section");
    BnoPort_GetStats(&st);
#ifndef OLD_PORT
    check(st.dbg_marks == (uint32_t)n_stores, "stats_dbg_marks", "dbg_marks differs from the marks written");
#endif
    check(st.xfers == 5, "xfers_unchanged", "transaction count differs from the scenario (5 CS falls handled)");
    printf("marks %d missed %lu xfers %lu\n", n_stores, (unsigned long)st.missed_edge, (unsigned long)st.xfers);
    return fails ? 1 : 0;
}
