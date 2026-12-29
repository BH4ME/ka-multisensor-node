#include "stm32u0xx_hal.h"

#include <string.h>

GPIO_TypeDef mock_gpioa;
GPIO_TypeDef mock_gpiob;
GPIO_TypeDef mock_gpioc;
GPIO_TypeDef mock_gpiof;
stm32_hal_mock_state_t stm32_hal_mock_state;

void stm32_hal_mock_reset(void)
{
    memset(&mock_gpioa, 0, sizeof(mock_gpioa));
    memset(&mock_gpiob, 0, sizeof(mock_gpiob));
    memset(&mock_gpioc, 0, sizeof(mock_gpioc));
    memset(&mock_gpiof, 0, sizeof(mock_gpiof));
    memset(&stm32_hal_mock_state, 0, sizeof(stm32_hal_mock_state));
    stm32_hal_mock_state.gpio_write_status = HAL_OK;
    stm32_hal_mock_state.uart_init_status = HAL_OK;
    stm32_hal_mock_state.uart_transmit_status = HAL_OK;
    stm32_hal_mock_state.uart_receive_status = HAL_OK;
    stm32_hal_mock_state.i2c_status = HAL_OK;
    stm32_hal_mock_state.spi_status = HAL_OK;
    stm32_hal_mock_state.init_tick_status = HAL_OK;
    stm32_hal_mock_state.uart_tc_flag = SET;
}

static void record_gpio_init(GPIO_TypeDef *port,
                             const GPIO_InitTypeDef *init)
{
    if (port == NULL || init == NULL) {
        return;
    }
    port->pin = (uint16_t)init->Pin;
    port->mode = init->Mode;
    port->pull = init->Pull;
    port->speed = init->Speed;
    port->alternate = init->Alternate;
    if (port == GPIOB && init->Pin == (GPIO_PIN_8 | GPIO_PIN_9)) {
        stm32_hal_mock_state.wind_uart_mode = init->Mode;
        stm32_hal_mock_state.wind_uart_pull = init->Pull;
        if (init->Mode == GPIO_MODE_AF_PP && init->Alternate == GPIO_AF7_USART3) {
            stm32_hal_mock_state.wind_uart_af_time = HAL_GetTick();
            ++stm32_hal_mock_state.wind_uart_af_count;
        }
    }
    port->init_count++;
    stm32_hal_mock_state.gpio_init_count++;
}

HAL_StatusTypeDef HAL_GPIO_Init(GPIO_TypeDef *port,
                                const GPIO_InitTypeDef *init)
{
    record_gpio_init(port, init);
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state)
{
    if (port == NULL) {
        return;
    }
    if (port == GPIOB && (pin & GPIO_PIN_14) != 0u &&
        (stm32_hal_mock_state.wind_uart_mode != GPIO_MODE_ANALOG ||
         stm32_hal_mock_state.wind_uart_pull != GPIO_NOPULL ||
         (port->state_mask & GPIO_PIN_1) != 0u)) {
        ++stm32_hal_mock_state.unsafe_wind_toggle_count;
    }
    port->pin = pin;
    port->state = state;
    if (state == GPIO_PIN_SET) {
        port->state_mask = (uint16_t)(port->state_mask | pin);
    } else {
        port->state_mask = (uint16_t)(port->state_mask & (uint16_t)~pin);
    }
    stm32_hal_mock_state.gpio_write_count++;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return port != NULL && (port->state_mask & pin) != 0u
               ? GPIO_PIN_SET
               : GPIO_PIN_RESET;
}

HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *handle,
                                        uint16_t address,
                                        uint32_t trials,
                                        uint32_t timeout)
{
    (void)handle;
    (void)address;
    (void)trials;
    (void)timeout;
    stm32_hal_mock_state.i2c_probe_count++;
    return stm32_hal_mock_state.i2c_status;
}

HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *handle,
                                          uint16_t address,
                                          uint8_t *data,
                                          uint16_t length,
                                          uint32_t timeout)
{
    (void)handle;
    (void)address;
    (void)data;
    (void)length;
    (void)timeout;
    stm32_hal_mock_state.i2c_transmit_count++;
    return stm32_hal_mock_state.i2c_status;
}

HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef *handle,
                                         uint16_t address,
                                         uint8_t *data,
                                         uint16_t length,
                                         uint32_t timeout)
{
    (void)handle;
    (void)address;
    (void)timeout;
    if (data != NULL) {
        memset(data, 0, length);
    }
    stm32_hal_mock_state.i2c_receive_count++;
    return stm32_hal_mock_state.i2c_status;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *handle,
                                          uint8_t *tx,
                                          uint8_t *rx,
                                          uint16_t length,
                                          uint32_t timeout)
{
    (void)handle;
    (void)timeout;
    if (rx != NULL && tx != NULL) {
        memcpy(rx, tx, length);
    }
    stm32_hal_mock_state.spi_transfer_count++;
    return stm32_hal_mock_state.spi_status;
}

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *handle)
{
    (void)handle;
    stm32_hal_mock_state.uart_init_count++;
    return stm32_hal_mock_state.uart_init_status;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *handle)
{
    stm32_hal_mock_state.uart_abort_count++;
    stm32_hal_mock_state.last_uart_abort_handle = handle;
    if (handle != NULL) {
        handle->gState = HAL_UART_STATE_READY;
        handle->RxState = HAL_UART_STATE_READY;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *handle)
{
    stm32_hal_mock_state.uart_abort_transmit_count++;
    stm32_hal_mock_state.last_uart_abort_transmit_handle = handle;
    if (handle != NULL) {
        handle->gState = HAL_UART_STATE_READY;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *handle,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout)
{
    (void)handle;
    (void)timeout;
    size_t copy_length = length < sizeof(stm32_hal_mock_state.last_uart_tx)
                             ? length
                             : sizeof(stm32_hal_mock_state.last_uart_tx);
    if (data != NULL) {
        memcpy(stm32_hal_mock_state.last_uart_tx, data, copy_length);
    }
    stm32_hal_mock_state.last_uart_tx_length = length;
    stm32_hal_mock_state.uart_transmit_count++;
    if (stm32_hal_mock_state.drop_wind_pg_on_tx) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    }
    return stm32_hal_mock_state.uart_transmit_status;
}

HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *handle,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout)
{
    (void)timeout;
    uint16_t received = stm32_hal_mock_state.receive_to_idle_length > length
                            ? length
                            : stm32_hal_mock_state.receive_to_idle_length;
    if (handle != NULL) {
        handle->RxXferSize = length;
        handle->RxXferCount = (uint16_t)(length - received);
        handle->RxState = HAL_UART_STATE_READY;
    }
    if (data != NULL) {
        memset(data, 0, received);
    }
    stm32_hal_mock_state.uart_receive_count++;
    return stm32_hal_mock_state.uart_receive_status;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *handle,
                                      uint8_t *data,
                                      uint16_t length)
{
    (void)data;
    if (handle == NULL || length == 0u) {
        return HAL_ERROR;
    }
    stm32_hal_mock_state.uart_receive_it_count++;
    stm32_hal_mock_state.uart_event_sequence++;
    stm32_hal_mock_state.uart_receive_arm_sequence =
        stm32_hal_mock_state.uart_event_sequence;
    handle->RxXferSize = length;
    handle->RxXferCount = length;
    handle->RxState = HAL_UART_STATE_BUSY_RX;
    return stm32_hal_mock_state.uart_receive_status;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle(UART_HandleTypeDef *handle,
                                           uint8_t *data,
                                           uint16_t capacity,
                                           uint16_t *received,
                                           uint32_t timeout)
{
    (void)handle;
    (void)timeout;
    if (received != NULL) {
        *received = stm32_hal_mock_state.receive_to_idle_length > capacity
                        ? capacity
                        : stm32_hal_mock_state.receive_to_idle_length;
    }
    if (data != NULL && received != NULL) {
        memset(data, 0, *received);
    }
    stm32_hal_mock_state.uart_receive_to_idle_count++;
    if (stm32_hal_mock_state.drop_wind_pg_on_rx) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    }
    return stm32_hal_mock_state.uart_receive_status;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *handle,
                                       const uint8_t *data,
                                       uint16_t length)
{
    if (handle == NULL) {
        return HAL_ERROR;
    }
    size_t copy_length = length < sizeof(stm32_hal_mock_state.last_uart_tx)
                             ? length
                             : sizeof(stm32_hal_mock_state.last_uart_tx);
    if (data != NULL) {
        memcpy(stm32_hal_mock_state.last_uart_tx, data, copy_length);
    }
    stm32_hal_mock_state.last_uart_tx_length = length;
    stm32_hal_mock_state.uart_transmit_it_count++;
    stm32_hal_mock_state.uart_event_sequence++;
    stm32_hal_mock_state.uart_transmit_start_sequence =
        stm32_hal_mock_state.uart_event_sequence;
    handle->gState = HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *handle,
                                              uint8_t *data,
                                              uint16_t capacity)
{
    (void)data;
    if (handle == NULL) {
        return HAL_ERROR;
    }
    stm32_hal_mock_state.uart_receive_to_idle_it_count++;
    stm32_hal_mock_state.uart_event_sequence++;
    stm32_hal_mock_state.uart_receive_arm_sequence =
        stm32_hal_mock_state.uart_event_sequence;
    handle->RxXferSize = capacity;
    handle->RxXferCount = capacity;
    handle->RxState = HAL_UART_STATE_BUSY_RX;
    return HAL_OK;
}

void HAL_UART_IRQHandler(UART_HandleTypeDef *handle)
{
    if (handle == NULL) {
        return;
    }
    stm32_hal_mock_state.uart_irq_count++;
    if (handle->RxState == HAL_UART_STATE_BUSY_RX) {
        uint16_t received = stm32_hal_mock_state.receive_to_idle_length;
        if (received > handle->RxXferSize) {
            received = handle->RxXferSize;
        }
        handle->RxXferCount = (uint16_t)(handle->RxXferSize - received);
        handle->RxState = HAL_UART_STATE_READY;
    }
    if (handle->gState == HAL_UART_STATE_BUSY_TX) {
        handle->gState = HAL_UART_STATE_READY;
    }
}

uint32_t HAL_GetTick(void)
{
    return stm32_hal_mock_state.tick_ms;
}

void HAL_Delay(uint32_t delay_ms)
{
    stm32_hal_mock_state.tick_ms += delay_ms;
    stm32_hal_mock_state.delay_count++;
}

void HAL_SuspendTick(void)
{
    stm32_hal_mock_state.suspend_tick_count++;
}

void HAL_ResumeTick(void)
{
    stm32_hal_mock_state.resume_tick_count++;
}

HAL_StatusTypeDef HAL_InitTick(uint32_t priority)
{
    (void)priority;
    return stm32_hal_mock_state.init_tick_status;
}

void HAL_PWREx_EnterSTOP2Mode(uint32_t entry)
{
    (void)entry;
    stm32_hal_mock_state.stop2_count++;
    if (stm32_hal_mock_state.on_stop2 != NULL) {
        stm32_hal_mock_state.on_stop2();
    }
}

uint32_t __get_PRIMASK(void)
{
    return stm32_hal_mock_state.irq_mask;
}

void __set_PRIMASK(uint32_t mask)
{
    stm32_hal_mock_state.irq_mask = mask;
}

void __disable_irq(void)
{
    __set_PRIMASK(1u);
}

void __DSB(void)
{
}

uint32_t stm32_hal_mock_uart_flag(const UART_HandleTypeDef *uart,
                                  uint32_t flag)
{
    (void)uart;
    (void)flag;
    return stm32_hal_mock_state.uart_tc_flag;
}
