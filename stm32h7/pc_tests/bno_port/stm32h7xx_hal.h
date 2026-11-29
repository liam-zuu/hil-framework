/* PC stand-in for the H7 HAL header, only what bno_emu_port.c (and the headers it
 * includes) use: tools/tests/test_h7_bno_port_z15.py, S06 Z15 (1). GPIO ports keep
 * ODR / IDR words; HAL_GPIO_WritePin and the harness BSRR model change ODR the way the
 * hardware does. Written by Claude (CODE_S06 29/11). */
#ifndef FAKE_STM32H7XX_HAL_H
#define FAKE_STM32H7XX_HAL_H

#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;

typedef struct { volatile uint32_t ODR, IDR; uint32_t mode12, inits12; } GPIO_TypeDef;
extern GPIO_TypeDef fake_gpioe, fake_gpiog;
#define GPIOE (&fake_gpioe)
#define GPIOG (&fake_gpiog)
#define GPIO_PIN_2   (1u << 2)
#define GPIO_PIN_3   (1u << 3)
#define GPIO_PIN_4   (1u << 4)
#define GPIO_PIN_12  (1u << 12)

typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define GPIO_MODE_OUTPUT_PP   1u
#define GPIO_NOPULL           0u
#define GPIO_SPEED_FREQ_LOW   0u
void          HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void          HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
#define __HAL_RCC_GPIOG_CLK_ENABLE()   do { } while (0)
#define __HAL_RCC_SYSCFG_CLK_ENABLE()  do { } while (0)
#define __HAL_GPIO_EXTI_CLEAR_IT(p)    do { (void)(p); } while (0)

typedef struct { volatile uint32_t SR; } SPI_TypeDef;
#define SPI_SR_RXP  (1u << 0)
typedef struct { uint32_t counter; } DMA_HandleTypeDef;
#define __HAL_DMA_GET_COUNTER(h)  ((h)->counter)
typedef struct { SPI_TypeDef *Instance; DMA_HandleTypeDef *hdmarx; } SPI_HandleTypeDef;
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h, uint8_t *tx, uint8_t *rx, uint16_t n);
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *h);

typedef struct { int dummy; } TIM_HandleTypeDef;
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h);

typedef struct { volatile uint32_t CYCCNT, CTRL, LAR; } DWT_Type;
extern DWT_Type fake_dwt;
#define DWT (&fake_dwt)
#define DWT_CTRL_CYCCNTENA_Msk  (1u << 0)
typedef struct { volatile uint32_t DEMCR; } CoreDebug_Type;
extern CoreDebug_Type fake_coredebug;
#define CoreDebug (&fake_coredebug)
#define CoreDebug_DEMCR_TRCENA_Msk  (1u << 24)
extern uint32_t SystemCoreClock;

typedef struct { volatile uint32_t EXTICR[4]; } SYSCFG_TypeDef;
extern SYSCFG_TypeDef fake_syscfg;
#define SYSCFG (&fake_syscfg)
#define SYSCFG_EXTICR2_EXTI4_Pos  0u
#define SYSCFG_EXTICR2_EXTI4_Msk  (0xFu << 0)
typedef struct { volatile uint32_t RTSR1, FTSR1; } EXTI_TypeDef;
extern EXTI_TypeDef fake_exti;
#define EXTI (&fake_exti)
#define EXTI_RTSR1_TR4  (1u << 4)
#define EXTI_FTSR1_TR4  (1u << 4)
typedef struct { volatile uint32_t IMR1; } EXTI_Core_TypeDef;
extern EXTI_Core_TypeDef fake_exti_d1;
#define EXTI_D1 (&fake_exti_d1)
#define EXTI_IMR1_IM4  (1u << 4)

typedef enum { EXTI4_IRQn = 10 } IRQn_Type;
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t pre, uint32_t sub);
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq);
void HAL_NVIC_EnableIRQ(IRQn_Type irq);

extern int  fake_irq_disabled;
extern long fake_irq_sections;
static inline uint32_t __get_PRIMASK(void) { return (uint32_t)fake_irq_disabled; }
static inline void __disable_irq(void) { fake_irq_disabled = 1; fake_irq_sections++; }
static inline void __enable_irq(void) { fake_irq_disabled = 0; }
static inline void __set_PRIMASK(uint32_t m) { fake_irq_disabled = (int)m; }

#endif
