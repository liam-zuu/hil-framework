/* PC stand-in for the H7 HAL header, only what encoder_gen.c uses (tools/tests/
 * test_h7_encoder_gen.py). Register bit positions follow the STM32H7 TIM layout;
 * SR keeps its rc_w0 meaning through encgen_sim_main.c (it ANDs what was written). */
#ifndef FAKE_STM32H7XX_HAL_H
#define FAKE_STM32H7XX_HAL_H

#include <stdint.h>

typedef struct {
    volatile uint32_t CR1, DIER, SR, EGR, CCMR1, CCER, CNT, CCR1, CCR2, BDTR;
} TIM_TypeDef;

typedef enum {
    HAL_TIM_ACTIVE_CHANNEL_CLEARED = 0,
    HAL_TIM_ACTIVE_CHANNEL_1 = 1,
    HAL_TIM_ACTIVE_CHANNEL_2 = 2
} HAL_TIM_ActiveChannel;

typedef struct {
    TIM_TypeDef *Instance;
    HAL_TIM_ActiveChannel Channel;
} TIM_HandleTypeDef;

#define TIM_CHANNEL_1     0x0u
#define TIM_CHANNEL_2     0x4u
#define TIM_CR1_CEN       (1u << 0)
#define TIM_DIER_CC1IE    (1u << 1)
#define TIM_DIER_CC2IE    (1u << 2)
#define TIM_SR_CC1IF      (1u << 1)
#define TIM_SR_CC2IF      (1u << 2)
#define TIM_CCER_CC1E     (1u << 0)
#define TIM_CCER_CC2E     (1u << 4)
#define TIM_CCMR1_OC1M_0  (1u << 4)
#define TIM_CCMR1_OC1M_1  (1u << 5)
#define TIM_CCMR1_OC1M_2  (1u << 6)
#define TIM_CCMR1_OC1M    (TIM_CCMR1_OC1M_0 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | (1u << 16))
#define TIM_CCMR1_OC2M_0  (1u << 12)
#define TIM_CCMR1_OC2M_1  (1u << 13)
#define TIM_CCMR1_OC2M_2  (1u << 14)
#define TIM_CCMR1_OC2M    (TIM_CCMR1_OC2M_0 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | (1u << 24))
#define TIM_BDTR_MOE      (1u << 15)
#define IS_TIM_BREAK_INSTANCE(t) (0)

#define __HAL_TIM_GET_COMPARE(h, ch) ((ch) == TIM_CHANNEL_1 ? (h)->Instance->CCR1 : (h)->Instance->CCR2)
#define __HAL_TIM_SET_COMPARE(h, ch, v) \
    do { if ((ch) == TIM_CHANNEL_1) (h)->Instance->CCR1 = (v); else (h)->Instance->CCR2 = (v); } while (0)

extern int fake_irq_disabled;
extern long fake_irq_sections;
static inline uint32_t __get_PRIMASK(void) { return (uint32_t)fake_irq_disabled; }
static inline void __disable_irq(void) { fake_irq_disabled = 1; fake_irq_sections++; }
static inline void __set_PRIMASK(uint32_t m) { fake_irq_disabled = (int)m; }

/* S06 T3 (i) debug pin PF3 (encoder_gen.c). PF3-1 (Codex 15/11; Liam 'Sua ca 4 + vong 2'):
 * with ENCGEN_SIM_MARKS the real init sequence and the real toggle logic of encoder_gen.c run
 * on a pin model in encgen_sim_main.c: the HAL GPIO calls below and the two register accesses
 * ENC_RETIME_PIN_READ / _WRITE (ODR read, BSRR write) are the only stand-ins. Files built
 * without it (encgen_t3b_main.c) get no-op stand-ins. */
#ifdef ENCGEN_SIM_MARKS
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef struct { int id; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
extern GPIO_TypeDef fake_gpiof;
#define GPIOF                 (&fake_gpiof)
#define GPIO_PIN_3            ((uint16_t)0x0008u)
#define GPIO_MODE_OUTPUT_PP   0x00000001u
#define GPIO_NOPULL           0x00000000u
#define GPIO_SPEED_FREQ_LOW   0x00000000u
void fake_rcc_gpiof_enable(void);
#define __HAL_RCC_GPIOF_CLK_ENABLE() fake_rcc_gpiof_enable()
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
int  fake_pf3_read(void);
void fake_pf3_write(int hi);
#define ENC_RETIME_PIN_READ()     fake_pf3_read()
#define ENC_RETIME_PIN_WRITE(hi)  fake_pf3_write(hi)
#else
#define ENC_RETIME_PIN_INIT()     ((void)0)
#define ENC_RETIME_PIN_READ()     0
#define ENC_RETIME_PIN_WRITE(hi)  ((void)(hi))
#endif

#endif
