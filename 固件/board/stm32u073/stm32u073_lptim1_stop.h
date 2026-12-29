#ifndef STM32U073_LPTIM1_STOP_H
#define STM32U073_LPTIM1_STOP_H

/*
 * Board-local LPTIM1 STOP2 adapter for STM32U073.
 *
 * The generated CubeMX project owns clock-tree setup, MX_LPTIM1_Init(),
 * NVIC setup, and peripheral restoration. This adapter only supplies the
 * low-speed timebase and the compare wake contract used by
 * stm32u073_board_enter_stop().
 */

#include <stdbool.h>
#include <stdint.h>

#include "node_types.h"
#include "stm32u0xx_hal.h"
#include "stm32u0xx_hal_lptim.h"
#include "stm32u0xx_hal_rcc_ex.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STM32U073_LPTIM1_STOP_PERIOD_TICKS 0xFFFFu
#define STM32U073_LPTIM1_STOP_IRQ TIM6_DAC_LPTIM1_IRQn

typedef struct {
    /*
     * This must be RCC_LPTIM1CLKSOURCE_LSI or RCC_LPTIM1CLKSOURCE_LSE.
     * PCLK1 and HSI are rejected because they stop in STOP2.
     */
    uint32_t rcc_clock_source;
    uint32_t clock_hz;
    bool lptim_sleep_clock_enabled;
    bool irq_enabled;
    uint32_t irq_number;
    uint32_t write_timeout_ms;
} stm32u073_lptim1_stop_config_t;

typedef struct {
    LPTIM_HandleTypeDef *handle;
    stm32u073_lptim1_stop_config_t config;
    uint32_t timer_hz;
    volatile uint32_t overflow_count;
    volatile bool wake_fired;
    bool configured;
    bool running;
} stm32u073_lptim1_stop_t;

/*
 * Bind a generated MX_LPTIM1 handle after MX_LPTIM1_Init() has established
 * its Init fields and after the low-speed oscillator/NVIC/sleep clock are on.
 */
node_status_t stm32u073_lptim1_stop_init(
    stm32u073_lptim1_stop_t *stop,
    LPTIM_HandleTypeDef *handle,
    const stm32u073_lptim1_stop_config_t *config);

/* Start the continuous 16-bit counter and its overflow interrupt. */
node_status_t stm32u073_lptim1_stop_start(
    stm32u073_lptim1_stop_t *stop);

/* Callbacks suitable for stm32u073_board_t. */
uint32_t stm32u073_lptim1_stop_millis(void *ctx);
int stm32u073_lptim1_stop_arm_wakeup(void *ctx, uint32_t sleep_ms);
bool stm32u073_lptim1_stop_disarm(void *ctx);

/*
 * The generated combined IRQ handler must call this function. It snapshots
 * the LPTIM flags before HAL_LPTIM_IRQHandler() clears them, so the adapter
 * does not need to replace the application's global weak HAL callbacks.
 */
void stm32u073_lptim1_stop_irq_handler(void *ctx);

bool stm32u073_lptim1_stop_wake_pending(
    const stm32u073_lptim1_stop_t *stop);
bool stm32u073_lptim1_stop_is_configured(
    const stm32u073_lptim1_stop_t *stop);

#ifdef __cplusplus
}
#endif

#endif
