/* bno_emu_port.c — BNO085 emulator on SPI4 + INT/RST pins (G2)
 * The core (bno_emu.c) decides what a real BNO085 would do; this file only
 * moves bytes and pin levels. Plan Liam approved 27/10: hardware NSS + EXTI4
 * on PE4 (Q1), TIM6 10 kHz tick (Q2), plant IMU values without noise (Q3).
 *
 * MISO must be ready before the host pulls CS low, so the SPI4 DMA is armed
 * ahead with a copy of what the core would send (bno_emu_peek_tx), padded
 * with zeros. Arming happens only while CS is high and INT is high: the host
 * starts a transaction only after INT goes low. At CS rise the number of
 * bytes clocked is read from the RX DMA counter, the transfer is aborted and
 * the DMA armed again for the next transaction.
 *
 * S06 (29/10): a core event hook writes the report-build log (spec S06 v3.4
 * T1 Z3: sensor, rpt_seq, queued or dropped, epoch, imu_seq, source frame,
 * frame at build time, checksum of the IMU bytes used, CYCCNT), packet-read
 * events (Y14), reset-complete with the epoch (V3-2, V4-1), IMU loss
 * injection on/off (V3-1, MOSI fault bit 2), RST edges and a TICK record
 * every 0.5 s pairing CYCCNT with the 64-bit cycle total (L7-4).
 */

#include "bno_emu_port.h"
#include "spi1_handler.h"
#include "s06_log.h"
#include "s06_load.h"
#include "encoder_gen.h"        /* ENC_CLOCK_CAL */
#include <math.h>
#include <string.h>

#define _INT_PORT  GPIOG
#define _INT_PIN   GPIO_PIN_2
#define _RST_PORT  GPIOG
#define _RST_PIN   GPIO_PIN_3
#define _NSS_PORT  GPIOE
#define _NSS_PIN   GPIO_PIN_4

/* DMA length armed for every transaction: longest packet + 4 zero bytes
 * + margin, so a transaction never reaches the end of the DMA (no EOT). */
#define _ARM_LEN   (BNO_EMU_PKT_MAX + 4u + 16u)

/* ── Private state ───────────────────────────────────────────────────── */
static SPI_HandleTypeDef *_hspi;
static bno_emu_t _emu;
static uint8_t _tx[_ARM_LEN];
static uint8_t _rx[_ARM_LEN];

static uint8_t        _armed;          /* DMA running with _tx            */
static const uint8_t *_armed_src;      /* core buffer _tx was copied from */
static uint16_t       _armed_len;
static uint8_t        _in_xfer;        /* CS low seen, rise not yet       */
static uint8_t        _int_low;        /* level driven on PG2             */
static uint8_t        _have_imu;
static uint8_t        _last_imu_seq;

static uint32_t _n_xfers, _n_arm_mismatch, _n_missed_edge, _n_arm_fail;
static uint32_t _n_spi_errors, _max_clocked, _n_samples;

/* Microsecond time base from the DWT cycle counter, corrected like
 * EncoderGen: one real millisecond is SystemCoreClock / 1000 * ENC_CLOCK_CAL
 * cycles. ENC_CLOCK_CAL is 1.0 since 09/11 (HSE 5 MHz from the ST-LINK MCO
 * HSE/5, bug H7-CLK-HSE fixed at the source); it was 1.0064 while the H7 ran
 * 0.64 % fast on the ST-LINK HSI/2 default. Only called
 * at NVIC priority 6 (and in init), so no locking. */
static uint32_t _cyc_last;
static uint64_t _cyc_total;
static uint32_t _cyc_per_ms;

/* _now_us_at(c): the same time base from a CYCCNT value c read by the caller
 * (S06 Z15 (1): EXTI4 reads CYCCNT and drives PG12 back to back, then
 * converts). Same priority-6 rule as _now_us. */
static uint32_t _now_us_at(uint32_t c)
{
    _cyc_total += (uint32_t)(c - _cyc_last);
    _cyc_last = c;
    return (uint32_t)((_cyc_total * 1000u) / _cyc_per_ms);
}

static uint32_t _now_us(void)
{
    return _now_us_at(DWT->CYCCNT);
}

/* ── S06 Z15 (1) debug pin PG12 (EXTI4 latency calibration) ───────────────
 * Spec S06 v3.6 line 131 (Z15 (1)): a logic analyzer takes the rising edge
 * of CS (SPI4 NSS, PE4) and a H7 debug pin; the pin is driven only on the
 * normal CS-rise branch (_cs_rise after a CS fall seen in time), not on the
 * missed-edge branches; the timestamp read and the pin write are back to back
 * with interrupts off. PG12 (ZIO CN10-2 D7, Morpho CN11-65; chosen 29/10,
 * docs/2026-10-29_Thiet_ke_H7_S06.md section 4.6; not in the .ioc or other
 * code): it TOGGLES once per normal CS rise, right after the CYCCNT read that
 * gives the timestamp, so every edge of PG12 (either direction) is one mark.
 * Same pattern as PF3 in encoder_gen.c: the PC test (pc_tests/bno_port)
 * replaces only the two raw register accesses and the pin init with a model;
 * the choice of the BSRR word stays in BNO_DBG_MARK. Written by Claude
 * (CODE_S06 29/11), branch feat/s06-z15-exti4.
 * Timing (estimate, not measured): Debug build -O0, I-cache on, D-cache off
 * (main.c SCB_EnableICache only), SYSCLK 480 MHz; one ODR load, a compare and
 * one BSRR store after the CYCCNT load, about 10-20 instructions at -O0,
 * i.e. some tens of ns (spec: delta_H <= 1 us + 0.1 us); the masked section
 * adds about that much to the latency of a higher-priority IRQ (SPI1).
 * Measured on the board by the Z15 (1) run itself (tools/s06_z15_exti4.py). */
#ifndef BNO_DBG_ODR_LOAD
#define BNO_DBG_ODR_LOAD()     (GPIOG->ODR)
#define BNO_DBG_BSRR_STORE(w)  (GPIOG->BSRR = (w))
#endif
#ifndef BNO_DBG_PIN_INIT
#define BNO_DBG_PIN_INIT() do {                                               \
        GPIO_InitTypeDef g = {0};                                             \
        __HAL_RCC_GPIOG_CLK_ENABLE();                                         \
        HAL_GPIO_WritePin(GPIOG, GPIO_PIN_12, GPIO_PIN_RESET);                \
        g.Pin = GPIO_PIN_12; g.Mode = GPIO_MODE_OUTPUT_PP;                    \
        g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;                  \
        HAL_GPIO_Init(GPIOG, &g);                                             \
    } while (0)
#endif
/* toggle PG12 only: BSRR low half sets, high half resets, other GPIOG pins untouched */
#define BNO_DBG_MARK() BNO_DBG_BSRR_STORE((BNO_DBG_ODR_LOAD() & (uint32_t)GPIO_PIN_12) \
                                          ? ((uint32_t)GPIO_PIN_12 << 16) : (uint32_t)GPIO_PIN_12)
static uint32_t _n_dbg_mark;           /* PG12 toggles so far (BnoPort_GetStats) */

/* ── Helpers ─────────────────────────────────────────────────────────── */
static void _set_int(uint8_t low)
{
    _int_low = low;
    HAL_GPIO_WritePin(_INT_PORT, _INT_PIN, low ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static uint8_t _cs_high(void)
{
    return HAL_GPIO_ReadPin(_NSS_PORT, _NSS_PIN) == GPIO_PIN_SET;
}

/* Stop the running transfer (if any) and arm the DMA with what the core
 * would send now. Only with CS high. */
static void _rearm(void)
{
    HAL_SPI_Abort(_hspi);
    _armed = 0;
    _armed_src = NULL;

    uint16_t len;
    const uint8_t *src = bno_emu_peek_tx(&_emu, &len);
    if (len > _ARM_LEN) len = _ARM_LEN;
    memcpy(_tx, src, len);
    memset(&_tx[len], 0, _ARM_LEN - len);
    if (HAL_SPI_TransmitReceive_DMA(_hspi, _tx, _rx, _ARM_LEN) == HAL_OK) {
        _armed = 1;
        _armed_src = src;
        _armed_len = len;
    } else {
        _n_arm_fail++;
    }
}

/* Planar vehicle: roll and pitch rates 0, game rotation vector from yaw
 * only (G2 Q3, Liam 27/10). Noise and bias come at G3. */
static void _sample_from_imu(const HIL_Imu_t *m, bno_emu_sample_t *s)
{
    float h = 0.5f * m->yaw;
    s->ax = m->ax;  s->ay = m->ay;  s->az = m->az;
    s->gx = 0.0f;   s->gy = 0.0f;   s->gz = m->gz;
    s->qi = 0.0f;   s->qj = 0.0f;
    s->qk = sinf(h);
    s->qr = cosf(h);
    s->seq = m->imu_seq;
    s->src_nf = m->src_nf;
    s->src_crc = S06_Crc16(0xFFFFu, m->raw, sizeof m->raw);
}

/* ── S06 log (TIM6, EXTI3, EXTI4: all priority 6) ───────────────────── */
static uint8_t  _epoch;             /* reset-complete messages sent since boot */
static uint32_t _tick_n;

static void _s06_hook(void *ctx, const bno_emu_event_t *ev)
{
    (void)ctx;
    uint8_t p[S06_LOG_PAYLOAD];
    uint32_t cyc = DWT->CYCCNT;
    uint16_t nf = (uint16_t)SPI1_GetFrameCount();
    switch (ev->type) {
    case BNO_EV_REPORT:
        p[0] = ev->rpt_seq;
        p[1] = (ev->flags & BNO_EV_QUEUED) ? S06_RPT_QUEUED : S06_RPT_QFULL;
        p[2] = _epoch;
        p[3] = ev->sample->seq;
        s06_put16(p + 4, (uint16_t)ev->sample->src_nf);
        s06_put16(p + 6, nf);
        s06_put16(p + 8, ev->sample->src_crc);
        s06_put32(p + 10, cyc);
        S06Log_Push((uint8_t)(S06_REC_REPORT + ev->sensor), p, 14);
        break;
    case BNO_EV_PKT_READ:
        p[0] = ev->mask;
        memcpy(p + 1, ev->seqs, 3);
        p[4] = _epoch;
        s06_put32(p + 5, cyc);
        S06Log_Push(S06_REC_PKT_READ, p, 9);
        break;
    case BNO_EV_RESET_DONE:
        _epoch++;
        p[0] = _epoch;
        s06_put32(p + 1, cyc);
        s06_put16(p + 5, nf);
        S06Log_Push(S06_REC_RESET_DONE, p, 7);
        break;
    case BNO_EV_HOLD:
        p[0] = _epoch;
        s06_put32(p + 1, cyc);
        s06_put16(p + 5, nf);
        S06Log_Push(ev->flags ? S06_REC_HOLD_ON : S06_REC_HOLD_OFF, p, 7);
        break;
    }
}

static void _cs_fall(uint32_t now)
{
    uint16_t len;
    const uint8_t *tx = bno_emu_cs_fall(&_emu, now, &len);
    _in_xfer = 1;
    _n_xfers++;
    /* Can differ when a packet was queued after INT went low for an empty
     * read: the host then reads length 0 and the core keeps the packet. */
    if (!_armed || tx != _armed_src || len != _armed_len) _n_arm_mismatch++;
    _set_int(0);                         /* chip releases INT at CS low */
}

static void _cs_rise(uint32_t now)
{
    uint32_t n = 0;
    if (_armed) {
        /* let the RX DMA take the last byte out of the SPI FIFO */
        for (int i = 0; i < 100 && (_hspi->Instance->SR & SPI_SR_RXP); i++) { }
        n = _ARM_LEN - __HAL_DMA_GET_COUNTER(_hspi->hdmarx);
    }
    HAL_SPI_Abort(_hspi);
    _armed = 0;
    if (n > _max_clocked) _max_clocked = n;
    _in_xfer = 0;
    bno_emu_cs_rise(&_emu, _rx, (uint16_t)n, now);
    _rearm();
}

/* ── Interrupt entry points (all NVIC priority 6) ────────────────────── */
void EXTI4_IRQHandler(void)
{
    S06_IRQ_ENTER();                     /* S06 T10 */
    __HAL_GPIO_EXTI_CLEAR_IT(_NSS_PIN);
    /* S06 Z15 (1): level, timestamp and PG12 in one masked section; PG12 only
     * on the normal rise branch below (in a transfer and CS high) */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t high = _cs_high();
    uint32_t c = DWT->CYCCNT;
    if (_in_xfer && high) {
        BNO_DBG_MARK();
        _n_dbg_mark++;
    }
    __set_PRIMASK(primask);
    uint32_t now = _now_us_at(c);

    if (!_in_xfer) {
        _cs_fall(now);
        if (high) {                      /* CS already back high: both edges */
            _n_missed_edge++;
            _cs_rise(now);
        }
    } else if (high) {
        _cs_rise(now);
    } else {                             /* rise and next fall both missed */
        _n_missed_edge++;
        _cs_rise(now);
        _cs_fall(now);
    }
    S06_IRQ_EXIT(S06_IRQ_EXTI4);
}

void BnoPort_Tick(void)
{
    uint32_t now = _now_us();

    HIL_Imu_t imu;
    SPI1_GetImu(&imu);
    /* imu_seq changes with every RPi5 frame; the zero frame before the first
     * RPi5 frame is not a sample */
    if (_have_imu ? (imu.imu_seq != _last_imu_seq) : (imu.imu_seq != 0u)) {
        bno_emu_sample_t s;
        _sample_from_imu(&imu, &s);
        bno_emu_set_sample(&_emu, &s, now);
        _have_imu = 1;
        _last_imu_seq = imu.imu_seq;
        _n_samples++;
    }
    /* S06 T8: IMU loss injected by the RPi5 (latest frame) */
    bno_emu_set_hold(&_emu, (imu.fault_flags & HIL_FAULT_IMU_LOSS) != 0u, now);

    bno_emu_poll(&_emu, now);

    /* S06 L7-4: (CYCCNT, cycle total) pair every 0.5 s; _now_us() above set
     * both, and only priority-6 code (no preemption among it) updates them */
    if (++_tick_n >= 5000u) {
        uint8_t p[14];
        _tick_n = 0;
        s06_put32(p, _cyc_last);
        s06_put32(p + 4, (uint32_t)_cyc_total);
        s06_put32(p + 8, (uint32_t)(_cyc_total >> 32));
        s06_put16(p + 12, (uint16_t)S06Log_Dropped());
        S06Log_Push(S06_REC_TICK, p, sizeof p);
    }

    if (!_in_xfer && !_int_low && _cs_high()) {
        uint16_t len;
        const uint8_t *src = bno_emu_peek_tx(&_emu, &len);
        if (!_armed || src != _armed_src || len != _armed_len) _rearm();
    }

    uint8_t want_low = bno_emu_int_low(&_emu) && !_in_xfer;
    if (want_low && !_int_low) {
        if (_armed) _set_int(1);         /* announce only what is armed */
    } else if (!want_low && _int_low) {
        _set_int(0);
    }
}

void BnoPort_ExtiCallback(uint16_t pin)
{
    if (pin != _RST_PIN) return;
    uint8_t low = HAL_GPIO_ReadPin(_RST_PORT, _RST_PIN) == GPIO_PIN_RESET;
    uint8_t p[6];
    s06_put32(p, DWT->CYCCNT);
    s06_put16(p + 4, (uint16_t)SPI1_GetFrameCount());
    S06Log_Push(low ? S06_REC_RST_LOW : S06_REC_RST_HIGH, p, sizeof p);
    bno_emu_set_reset(&_emu, low, _now_us());
    _armed_src = NULL;                   /* queue cleared: tick arms again */
    if (low) _set_int(0);
}

void BnoPort_SpiError(SPI_HandleTypeDef *hspi)
{
    if (_hspi == NULL || hspi->Instance != _hspi->Instance) return;
    _n_spi_errors++;
    _armed = 0;                          /* HAL stopped the DMA */
    _armed_src = NULL;
}

/* ── Public API ──────────────────────────────────────────────────────── */
void BnoPort_Init(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim)
{
    _hspi = hspi;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;              /* unlock DWT (Cortex-M7) */
    /* not zeroed (S06): main.c started it before SPI1, frames are stamped */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    _cyc_last = DWT->CYCCNT;
    _cyc_total = 0;
    _cyc_per_ms = (uint32_t)((float)SystemCoreClock / 1000.0f * ENC_CLOCK_CAL + 0.5f);

    bno_emu_cfg_t cfg;
    bno_emu_default_cfg(&cfg);
    uint32_t now = _now_us();
    bno_emu_init(&_emu, &cfg, now);
    bno_emu_set_hook(&_emu, _s06_hook, NULL);
    if (HAL_GPIO_ReadPin(_RST_PORT, _RST_PIN) == GPIO_PIN_RESET)
        bno_emu_set_reset(&_emu, true, now);

    _set_int(0);
    _rearm();

    BNO_DBG_PIN_INIT();                  /* PG12 output, low (S06 Z15 (1)), before EXTI4 is on */

    /* EXTI4 on PE4, both edges. PE4 stays SPI4_NSS (alternate function);
     * the EXTI input still sees the pin level. */
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    SYSCFG->EXTICR[1] = (SYSCFG->EXTICR[1] & ~SYSCFG_EXTICR2_EXTI4_Msk)
                        | (4u << SYSCFG_EXTICR2_EXTI4_Pos);     /* port E */
    EXTI->RTSR1 |= EXTI_RTSR1_TR4;
    EXTI->FTSR1 |= EXTI_FTSR1_TR4;
    __HAL_GPIO_EXTI_CLEAR_IT(_NSS_PIN);
    EXTI_D1->IMR1 |= EXTI_IMR1_IM4;
    HAL_NVIC_SetPriority(EXTI4_IRQn, 6, 0);
    HAL_NVIC_ClearPendingIRQ(EXTI4_IRQn);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);

    HAL_TIM_Base_Start_IT(htim);
}

void BnoPort_GetStats(BnoPort_Stats_t *out)
{
    /* copied with interrupts masked (a few hundred cycles) so the numbers
     * belong to the same moment */
    __disable_irq();
    out->core  = _emu.st;
    out->state = (uint8_t)_emu.state;
    for (unsigned i = 0; i < BNO_EMU_N_SENSORS; i++) {
        out->period_us[i] = _emu.period_us[i];
        out->reports[i]   = _emu.last[i].count;
    }
    out->xfers        = _n_xfers;
    out->arm_mismatch = _n_arm_mismatch;
    out->missed_edge  = _n_missed_edge;
    out->arm_fail     = _n_arm_fail;
    out->spi_errors   = _n_spi_errors;
    out->max_clocked  = _max_clocked;
    out->samples      = _n_samples;
    out->dbg_marks    = _n_dbg_mark;
    __enable_irq();
}
