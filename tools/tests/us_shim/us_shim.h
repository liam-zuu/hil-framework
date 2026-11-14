/* Host stubs for AGV src/ultrasonic/ultrasonic.c (CODE_US): GPIO levels, esp_timer and the GPIO ISR are
 * driven by the test (tools/tests/us_capture_check.c). Not a model of ESP-IDF: only what ultrasonic.c calls. */
#ifndef US_SHIM_H
#define US_SHIM_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERR_INVALID_STATE 0x103
const char *esp_err_to_name(esp_err_t e);

typedef int gpio_num_t;
typedef void (*gpio_isr_t)(void *arg);
#define GPIO_MODE_OUTPUT 1
#define GPIO_MODE_INPUT 2
#define GPIO_PULLUP_DISABLE 0
#define GPIO_PULLDOWN_DISABLE 0
#define GPIO_PULLDOWN_ENABLE 1
#define GPIO_INTR_DISABLE 0
#define GPIO_INTR_ANYEDGE 3
typedef struct {
    uint64_t pin_bit_mask;
    int mode, pull_up_en, pull_down_en, intr_type;
} gpio_config_t;
esp_err_t gpio_config(const gpio_config_t *c);
esp_err_t gpio_set_level(int pin, uint32_t level);
int gpio_get_level(int pin);
esp_err_t gpio_install_isr_service(int flags);
esp_err_t gpio_isr_handler_add(int pin, gpio_isr_t h, void *arg);
esp_err_t gpio_intr_enable(int pin);
esp_err_t gpio_intr_disable(int pin);

int64_t esp_timer_get_time(void);
void esp_rom_delay_us(uint32_t us);

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
void shim_enter_critical(portMUX_TYPE *m);
void shim_exit_critical(portMUX_TYPE *m);
#define portENTER_CRITICAL(m) shim_enter_critical(m)
#define portEXIT_CRITICAL(m) shim_exit_critical(m)
#define portENTER_CRITICAL_ISR(m) shim_enter_critical(m)
#define portEXIT_CRITICAL_ISR(m) shim_exit_critical(m)
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)((ms) / 10))
void vTaskDelay(TickType_t t);

#define ESP_LOGI(tag, ...) ((void)(tag))
#define ESP_LOGE(tag, ...) ((void)(tag))

/* test side */
void shim_set_time(int64_t t);
void shim_set_level(int pin, int level);   /* sets the level and, if the pin's interrupt is enabled, runs its ISR */
int  shim_intr_enabled(int pin);
int  shim_trig_pulses(void);
int  shim_max_critical_depth_trig(void);   /* 1 when TRIG went high inside a critical section */
#endif
