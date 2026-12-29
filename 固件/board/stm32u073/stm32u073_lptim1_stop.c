#include "stm32u073_lptim1_stop.h"

#include <limits.h>
#include <stddef.h>

static bool low_speed_clock_ready(uint32_t source)
{
    if (source == RCC_LPTIM1CLKSOURCE_LSI) {
        return (RCC->CSR & RCC_CSR_LSIRDY) != 0u;
    }
    if (source == RCC_LPTIM1CLKSOURCE_LSE) {
        return (RCC->BDCR & RCC_BDCR_LSERDY) != 0u;
    }
    return false;
}

static uint32_t prescaler_divisor(uint32_t prescaler)
{
    switch (prescaler) {
    case LPTIM_PRESCALER_DIV1:
        return 1u;
    case LPTIM_PRESCALER_DIV2:
        return 2u;
    case LPTIM_PRESCALER_DIV4:
        return 4u;
    case LPTIM_PRESCALER_DIV8:
        return 8u;
    case LPTIM_PRESCALER_DIV16:
        return 16u;
    case LPTIM_PRESCALER_DIV32:
        return 32u;
    case LPTIM_PRESCALER_DIV64:
        return 64u;
    case LPTIM_PRESCALER_DIV128:
        return 128u;
    default:
        return 0u;
    }
}

static bool valid_config(const stm32u073_lptim1_stop_t *stop)
{
    if (stop == NULL || stop->handle == NULL) {
        return false;
    }
    if (stop->handle->Instance != LPTIM1 ||
        stop->handle->Init.Clock.Source !=
            LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC ||
        stop->handle->Init.CounterSource != LPTIM_COUNTERSOURCE_INTERNAL ||
        stop->handle->Init.Trigger.Source != LPTIM_TRIGSOURCE_SOFTWARE ||
        stop->handle->Init.Period != STM32U073_LPTIM1_STOP_PERIOD_TICKS) {
        return false;
    }
    if (stop->config.rcc_clock_source != RCC_LPTIM1CLKSOURCE_LSI &&
        stop->config.rcc_clock_source != RCC_LPTIM1CLKSOURCE_LSE) {
        return false;
    }
    if (stop->config.clock_hz == 0u ||
        prescaler_divisor(stop->handle->Init.Clock.Prescaler) == 0u ||
        stop->config.irq_number != STM32U073_LPTIM1_STOP_IRQ ||
        !stop->config.lptim_sleep_clock_enabled ||
        !stop->config.irq_enabled ||
        !low_speed_clock_ready(stop->config.rcc_clock_source)) {
        return false;
    }
    if ((RCC->APBSMENR1 & RCC_APBSMENR1_LPTIM1SMEN) == 0u) {
        return false;
    }
    if ((RCC->CCIPR & RCC_CCIPR_LPTIM1SEL) !=
        stop->config.rcc_clock_source) {
        return false;
    }
    if (NVIC_GetEnableIRQ((IRQn_Type)stop->config.irq_number) == 0u) {
        return false;
    }
    return stop->config.clock_hz /
               prescaler_divisor(stop->handle->Init.Clock.Prescaler) >
           0u;
}

static uint32_t write_timeout_ms(const stm32u073_lptim1_stop_t *stop)
{
    return stop->config.write_timeout_ms == 0u
               ? 10u
               : stop->config.write_timeout_ms;
}

static bool wait_for_write(const stm32u073_lptim1_stop_t *stop, uint32_t flag)
{
    uint32_t start = HAL_GetTick();
    while (__HAL_LPTIM_GET_FLAG(stop->handle, flag) == RESET) {
        if ((HAL_GetTick() - start) >= write_timeout_ms(stop)) {
            return false;
        }
    }
    return true;
}

static uint32_t read_counter(const stm32u073_lptim1_stop_t *stop)
{
    /* LPTIM runs asynchronously to the APB clock. */
    uint32_t previous;
    uint32_t current = HAL_LPTIM_ReadCounter(stop->handle);
    do {
        previous = current;
        current = HAL_LPTIM_ReadCounter(stop->handle);
    } while (current != previous);
    return current;
}

node_status_t stm32u073_lptim1_stop_init(
    stm32u073_lptim1_stop_t *stop,
    LPTIM_HandleTypeDef *handle,
    const stm32u073_lptim1_stop_config_t *config)
{
    if (stop == NULL || handle == NULL || config == NULL) {
        return NODE_ERR_INVALID;
    }

    *stop = (stm32u073_lptim1_stop_t){
        .handle = handle,
        .config = *config,
    };

    uint32_t divisor = prescaler_divisor(handle->Init.Clock.Prescaler);
    if (divisor == 0u || config->clock_hz / divisor == 0u) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    stop->timer_hz = config->clock_hz / divisor;

    if (!valid_config(stop)) {
        stop->configured = false;
        return NODE_ERR_NOT_CONFIGURED;
    }

    stop->configured = true;
    return NODE_OK;
}

node_status_t stm32u073_lptim1_stop_start(
    stm32u073_lptim1_stop_t *stop)
{
    if (stop == NULL || !stop->configured || !valid_config(stop)) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    if (stop->running) {
        return NODE_OK;
    }
    if (stop->handle->State != HAL_LPTIM_STATE_READY) {
        return NODE_ERR_STATE;
    }

    __HAL_LPTIM_CLEAR_FLAG(
        stop->handle,
        LPTIM_FLAG_CC1 | LPTIM_FLAG_ARRM | LPTIM_FLAG_ARROK |
            LPTIM_FLAG_REPOK | LPTIM_FLAG_UPDATE);
    if (HAL_LPTIM_Counter_Start_IT(stop->handle) != HAL_OK) {
        return NODE_ERR_IO;
    }

    stop->overflow_count = 0u;
    stop->wake_fired = false;
    stop->running = true;
    return NODE_OK;
}

uint32_t stm32u073_lptim1_stop_millis(void *ctx)
{
    stm32u073_lptim1_stop_t *stop =
        (stm32u073_lptim1_stop_t *)ctx;
    if (stop == NULL || !stop->configured || !stop->running) {
        return 0u;
    }

    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    uint32_t overflow_count = stop->overflow_count;
    uint32_t counter = read_counter(stop);
    if ((__HAL_LPTIM_GET_FLAG(stop->handle, LPTIM_FLAG_ARRM) != RESET) &&
        counter < (STM32U073_LPTIM1_STOP_PERIOD_TICKS / 2u)) {
        /*
         * The IRQ may be pending while application code reads the counter.
         * Account for that wrap without waiting for the combined IRQ.
         */
        ++overflow_count;
    }
    __set_PRIMASK(irq_mask);

    uint64_t ticks =
        ((uint64_t)overflow_count *
         ((uint64_t)STM32U073_LPTIM1_STOP_PERIOD_TICKS + 1u)) +
        counter;
    uint64_t milliseconds = (ticks * 1000u) / stop->timer_hz;
    return (uint32_t)(milliseconds & UINT32_MAX);
}

int stm32u073_lptim1_stop_arm_wakeup(void *ctx, uint32_t sleep_ms)
{
    stm32u073_lptim1_stop_t *stop =
        (stm32u073_lptim1_stop_t *)ctx;
    if (stop == NULL || !stop->configured || !stop->running ||
        sleep_ms == 0u || !valid_config(stop)) {
        return -1;
    }

    uint64_t requested_ticks =
        ((uint64_t)sleep_ms * stop->timer_hz + 999u) / 1000u;
    if (requested_ticks == 0u ||
        requested_ticks > STM32U073_LPTIM1_STOP_PERIOD_TICKS) {
        return -1;
    }

    uint32_t counter = read_counter(stop);
    uint32_t compare =
        (counter + (uint32_t)requested_ticks) &
        STM32U073_LPTIM1_STOP_PERIOD_TICKS;

    __HAL_LPTIM_CLEAR_FLAG(
        stop->handle, LPTIM_FLAG_CC1 | LPTIM_FLAG_CMP1OK);
    __HAL_LPTIM_COMPARE_SET(
        stop->handle, LPTIM_CHANNEL_1, compare);
    if (!wait_for_write(stop, LPTIM_FLAG_CMP1OK)) {
        return -1;
    }

    stop->wake_fired = false;
    __HAL_LPTIM_CLEAR_FLAG(stop->handle, LPTIM_FLAG_CC1 | LPTIM_FLAG_DIEROK);
    __HAL_LPTIM_ENABLE_IT(stop->handle, LPTIM_IT_CC1);
    if (!wait_for_write(stop, LPTIM_FLAG_DIEROK)) {
        __HAL_LPTIM_DISABLE_IT(stop->handle, LPTIM_IT_CC1);
        return -1;
    }

    /* A short deadline can expire while the compare is being transferred. */
    uint32_t elapsed = (read_counter(stop) - counter) &
                       STM32U073_LPTIM1_STOP_PERIOD_TICKS;
    if (elapsed >= (uint32_t)requested_ticks) {
        stop->wake_fired = true;
    }
    return 0;
}

bool stm32u073_lptim1_stop_disarm(void *ctx)
{
    stm32u073_lptim1_stop_t *stop =
        (stm32u073_lptim1_stop_t *)ctx;
    if (stop == NULL || !stop->configured || !stop->running ||
        !valid_config(stop)) {
        return false;
    }

    __HAL_LPTIM_CLEAR_FLAG(stop->handle, LPTIM_FLAG_DIEROK);
    __HAL_LPTIM_DISABLE_IT(stop->handle, LPTIM_IT_CC1);
    if (!wait_for_write(stop, LPTIM_FLAG_DIEROK)) {
        return false;
    }
    __HAL_LPTIM_CLEAR_FLAG(stop->handle, LPTIM_FLAG_CC1);
    stop->wake_fired = false;
    return true;
}

void stm32u073_lptim1_stop_irq_handler(void *ctx)
{
    stm32u073_lptim1_stop_t *stop =
        (stm32u073_lptim1_stop_t *)ctx;
    if (stop == NULL || stop->handle == NULL || !stop->configured) {
        return;
    }

    bool overflow_event =
        __HAL_LPTIM_GET_FLAG(stop->handle, LPTIM_FLAG_ARRM) != RESET &&
        __HAL_LPTIM_GET_IT_SOURCE(stop->handle, LPTIM_IT_ARRM) != RESET;
    bool compare_event =
        __HAL_LPTIM_GET_FLAG(stop->handle, LPTIM_FLAG_CC1) != RESET &&
        __HAL_LPTIM_GET_IT_SOURCE(stop->handle, LPTIM_IT_CC1) != RESET;

    HAL_LPTIM_IRQHandler(stop->handle);

    if (overflow_event) {
        ++stop->overflow_count;
    }
    if (compare_event) {
        stop->wake_fired = true;
    }
}

bool stm32u073_lptim1_stop_wake_pending(
    const stm32u073_lptim1_stop_t *stop)
{
    return stop != NULL && stop->running &&
           (stop->wake_fired ||
            __HAL_LPTIM_GET_FLAG(stop->handle, LPTIM_FLAG_CC1) != RESET ||
            __HAL_LPTIM_GET_FLAG(stop->handle, LPTIM_FLAG_ARRM) != RESET);
}

bool stm32u073_lptim1_stop_is_configured(
    const stm32u073_lptim1_stop_t *stop)
{
    return stop != NULL && stop->configured;
}
