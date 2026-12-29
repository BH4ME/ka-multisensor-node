#include "stm32u073_board.h"
#include "ina3221.h"

#include <string.h>

#define STM32U073_RAK_POST_SEND_AWAKE_MS 12000u
#define STM32U073_RAK_AWAKE_DELAY_SLICE_MS 10u

/*
 * CubeMX normally generates this symbol in main.c. Keep the declaration here
 * so the template documents the required clock-tree restore hook.
 */
extern void SystemClock_Config(void);

__attribute__((weak)) int stm32u073_usb_cdc_write(
    const uint8_t *data, size_t length, uint32_t timeout_ms)
{
    (void)data;
    (void)length;
    (void)timeout_ms;
    return -1;
}

__attribute__((weak)) int stm32u073_usb_cdc_read(
    uint8_t *data, size_t capacity, size_t *length)
{
    (void)data;
    (void)capacity;
    if (length != NULL) {
        *length = 0u;
    }
    return -1;
}

__attribute__((weak)) void stm32u073_usb_cdc_poll(void)
{
}

static void configure_safe_pins(stm32u073_board_t *board);
static void configure_control_outputs(stm32u073_board_t *board);
static bool valid_pin(const stm32u073_pin_t *pin);
static void board_cooperative_service(void *ctx);
static bool board_gpio_write(void *ctx, node_signal_t signal, bool level);
static bool board_uart_config_to_hal(
    const stm32u073_board_t *board,
    node_uart_id_t port,
    const node_uart_config_t *config,
    UART_HandleTypeDef **uart_out,
    uint32_t *word_length_out,
    uint32_t *stop_bits_out,
    uint32_t *parity_out);

static bool board_rak_rx_has_pending(const stm32u073_board_t *board);

static bool valid_signal(const stm32u073_board_t *board, node_signal_t signal)
{
    return board != NULL && signal < NODE_SIGNAL_COUNT &&
           valid_pin(&board->signal[signal]);
}

static bool valid_pin(const stm32u073_pin_t *pin)
{
    return pin != NULL && pin->valid && pin->port != NULL && pin->pin != 0u;
}

static bool same_physical_pin(const stm32u073_pin_t *first,
                              const stm32u073_pin_t *second)
{
    return valid_pin(first) && valid_pin(second) &&
           first->port == second->port && first->pin == second->pin;
}

static bool direct_sensor_signal_domain(node_signal_t signal,
                                        node_power_domain_t *domain)
{
    if (domain == NULL) {
        return false;
    }

    /* PB0 已用作 USB 检测。保留旧板输入的防误配检查。 */
    if (signal == NODE_SIGNAL_SDP33_IRQ) {
        *domain = NODE_DOMAIN_SENSOR_3;
        return true;
    }
    return false;
}

static bool direct_sensor_signal_is_for_domain(node_signal_t signal,
                                               node_power_domain_t domain)
{
    node_power_domain_t signal_domain;
    return direct_sensor_signal_domain(signal, &signal_domain) &&
           signal_domain == domain;
}

static bool direct_sensor_signal_has_safe_pin(
    const stm32u073_board_t *board,
    node_power_domain_t domain)
{
    if (board == NULL || domain >= NODE_DOMAIN_COUNT) {
        return false;
    }

    for (uint8_t index = 0u;
         index < board->safe_pin_count[domain] &&
         index < STM32U073_MAX_SAFE_PINS_PER_DOMAIN;
         ++index) {
        const stm32u073_pin_t *safe_pin = &board->safe_pins[domain][index];
        if (!valid_pin(safe_pin)) {
            continue;
        }
        for (node_signal_t signal = 0u;
             signal < NODE_SIGNAL_COUNT;
             ++signal) {
            if (direct_sensor_signal_is_for_domain(signal, domain) &&
                same_physical_pin(safe_pin, &board->signal[signal])) {
                return true;
            }
        }
    }
    return false;
}

static bool signal_is_direct_sensor_safe_pin(
    const stm32u073_board_t *board,
    node_signal_t signal)
{
    node_power_domain_t domain;
    if (board == NULL || !direct_sensor_signal_domain(signal, &domain)) {
        return false;
    }
    return direct_sensor_signal_has_safe_pin(board, domain) &&
           direct_sensor_signal_is_for_domain(signal, domain);
}

/* 只有 PB1 可被两个逻辑信号共用，DE 与 /RE 共用同一个电平。 */
static bool rs485_pins_valid(const stm32u073_board_t *board)
{
    if (board == NULL) {
        return false;
    }
    const stm32u073_pin_t *de = &board->signal[NODE_SIGNAL_RS485_DE];
    const stm32u073_pin_t *re = &board->signal[NODE_SIGNAL_RS485_RE];
    return same_physical_pin(de, re) && de->port == GPIOB &&
           de->pin == GPIO_PIN_1 && de->active_high && re->active_high;
}

static bool rs485_set_transmit(stm32u073_board_t *board, bool transmit)
{
    /*
     * DE and /RE are tied together by the schematic at PB1. There is only
     * one physical direction edge: high for transmit, low for receive.
     */
    if (!rs485_pins_valid(board)) {
        return false;
    }
    return board_gpio_write(board, NODE_SIGNAL_RS485_DE, transmit);
}

static bool power_signal_domain(node_signal_t signal,
                                node_power_domain_t *domain)
{
    if (domain == NULL) {
        return false;
    }
    switch (signal) {
    case NODE_SIGNAL_SENSOR_1_EN:
        *domain = NODE_DOMAIN_SENSOR_1;
        return true;
    case NODE_SIGNAL_SENSOR_2_EN:
        *domain = NODE_DOMAIN_SENSOR_2;
        return true;
    case NODE_SIGNAL_SENSOR_3_EN:
        *domain = NODE_DOMAIN_SENSOR_3;
        return true;
    default:
        return false;
    }
}

static bool power_good_domain(node_signal_t signal,
                              node_power_domain_t *domain)
{
    if (domain == NULL) {
        return false;
    }
    switch (signal) {
    case NODE_SIGNAL_SENSOR_1_PG:
        *domain = NODE_DOMAIN_SENSOR_1;
        return true;
    case NODE_SIGNAL_SENSOR_2_PG:
        *domain = NODE_DOMAIN_SENSOR_2;
        return true;
    case NODE_SIGNAL_SENSOR_3_PG:
        *domain = NODE_DOMAIN_SENSOR_3;
        return true;
    default:
        return false;
    }
}

static bool signal_is_power_good(node_signal_t signal)
{
    node_power_domain_t domain;
    return power_good_domain(signal, &domain);
}

static bool signal_is_peripheral_input(node_signal_t signal)
{
    return signal == NODE_SIGNAL_PMIC_INT ||
           signal == NODE_SIGNAL_BMP585_INT ||
           signal == NODE_SIGNAL_SDP33_IRQ;
}

static bool default_control_level(node_signal_t signal)
{
    switch (signal) {
    case NODE_SIGNAL_SPST_4_INH:
    case NODE_SIGNAL_SENSOR_2_BUS_ISO:
    case NODE_SIGNAL_SENSOR_3_BUS_ISO:
        return true;
    case NODE_SIGNAL_PMIC_CE:
        /* 逻辑禁充为 true。经过反相映射，PA10 实际输出低电平。 */
        return true;
    case NODE_SIGNAL_SPST_A:
    case NODE_SIGNAL_SPST_B:
        /* U15 channel selects stay at the deselected 00 baseline at boot. */
        return false;
    case NODE_SIGNAL_RS485_DE:
    case NODE_SIGNAL_RS485_RE:
        /* PB1 is DE and /RE together; low is the idle receive-safe state. */
        return false;
    default:
        return false;
    }
}

static bool restore_domain_pins(stm32u073_board_t *board,
                                node_power_domain_t domain)
{
    if (board == NULL || domain >= NODE_DOMAIN_COUNT ||
        board->safe_pin_count[domain] > STM32U073_MAX_SAFE_PINS_PER_DOMAIN) {
        return false;
    }
    if (board->safe_pin_count[domain] == 0u &&
        !board->domain_fully_isolated[domain]) {
        return false;
    }

    /* A fully isolated domain may have no MCU-owned bus pins to restore. */
    for (uint8_t index = 0u; index < board->safe_pin_count[domain]; ++index) {
        stm32u073_pin_t *pin = &board->safe_pins[domain][index];
        if (!valid_pin(pin) || !pin->restore_valid) {
            return false;
        }
        GPIO_InitTypeDef init = {0};
        init.Pin = pin->pin;
        init.Mode = pin->restore_mode;
        init.Pull = pin->restore_pull;
        init.Speed = pin->restore_speed;
        init.Alternate = pin->restore_alternate;
        HAL_GPIO_Init(pin->port, &init);
    }
    return true;
}

static GPIO_PinState logical_to_pin(const stm32u073_pin_t *pin, bool level)
{
    bool physical_level = pin->active_high ? level : !level;
    return physical_level ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

static bool pin_to_logical(const stm32u073_pin_t *pin, GPIO_PinState state)
{
    bool physical_level = state == GPIO_PIN_SET;
    return pin->active_high ? physical_level : !physical_level;
}

static uint32_t timeout_ms(const stm32u073_board_t *board)
{
    return board->hal_timeout_ms == 0u ? 100u : board->hal_timeout_ms;
}

static uint32_t board_millis(void *ctx)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board != NULL && board->millis_source != NULL) {
        return board->millis_source(board->callback_ctx);
    }
    return HAL_GetTick();
}

static void board_delay(void *ctx, uint32_t delay)
{
    (void)ctx;
    HAL_Delay(delay);
}

static bool board_gpio_read(void *ctx, node_signal_t signal);

/* 先回到接收态，再断开 MCU 的 TX/RX 驱动。此时不改变 PB14。 */
static void park_wind_uart(stm32u073_board_t *board)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    GPIO_InitTypeDef pins = {0};
    pins.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    pins.Mode = GPIO_MODE_ANALOG;
    pins.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &pins);
    board->wind_uart_connected = false;
}

static bool wind_power_ready(stm32u073_board_t *board)
{
    /* PB14 是电源命令。PB2 是负载侧的双路反馈，二者缺一不可。 */
    return board_gpio_read(board, NODE_SIGNAL_SENSOR_1_EN) &&
           board_gpio_read(board, NODE_SIGNAL_SENSOR_1_PG);
}

/* 仅由 power_manager 在 PB2 稳定后调用。U9 的 SEL 无需再写 GPIO。 */
static bool connect_wind_uart(void *ctx)
{
    stm32u073_board_t *board = ctx;
    if (!wind_power_ready(board)) {
        return false;
    }
    GPIO_InitTypeDef pins = {0};
    pins.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    pins.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &pins);
    board->wind_uart_connected = true;
    if (!wind_power_ready(board)) {
        park_wind_uart(board);
        return false;
    }
    return true;
}

static bool board_gpio_write(void *ctx, node_signal_t signal, bool level)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (!valid_signal(board, signal)) {
        return false;
    }
    /* R206 is a bring-up option. Keep the charge request inactive. */
    if (signal == NODE_SIGNAL_PMIC_CE && !level) {
        return false;
    }

    /* 电源管理器先确认连续 5 ms 稳定。切换瞬间再读一次，防止刚好掉电。 */
    if ((signal == NODE_SIGNAL_RS485_DE || signal == NODE_SIGNAL_RS485_RE) &&
        level && (!board->wind_uart_connected || !wind_power_ready(board))) {
        park_wind_uart(board);
        return false;
    }
    if ((signal == NODE_SIGNAL_SENSOR_2_BUS_ISO || signal == NODE_SIGNAL_SPST_4_INH) &&
        !level && (!board_gpio_read(board, NODE_SIGNAL_SENSOR_2_EN) ||
                   !board_gpio_read(board, NODE_SIGNAL_SENSOR_2_PG))) {
        return false;
    }
    if (signal == NODE_SIGNAL_SENSOR_3_BUS_ISO && !level &&
        (!board_gpio_read(board, NODE_SIGNAL_SENSOR_3_EN) ||
         !board_gpio_read(board, NODE_SIGNAL_SENSOR_3_PG))) {
        return false;
    }

    node_power_domain_t domain;
    if (level && power_signal_domain(signal, &domain)) {
        /*
         * prepare_power_down() changes these pins to analog. Restore them
         * before asserting the rail so a live sensor never sees an MCU bus
         * left in an unrelated GPIO mode.
         */
        board->domain_restore_failed[domain] =
            !restore_domain_pins(board, domain);
        if (board->domain_restore_failed[domain]) {
            return false;
        }
    } else if (!level && power_signal_domain(signal, &domain)) {
        board->domain_restore_failed[domain] = false;
    }

    if (signal == NODE_SIGNAL_SENSOR_1_EN) {
        /* 两个方向都要先高阻，避免在 TP9 爬升或下降时驱动 U9。 */
        park_wind_uart(board);
    }
    HAL_GPIO_WritePin(board->signal[signal].port, board->signal[signal].pin,
                      logical_to_pin(&board->signal[signal], level));
    return true;
}

static bool board_gpio_read(void *ctx, node_signal_t signal)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (!valid_signal(board, signal)) {
        return false;
    }

    node_power_domain_t domain;
    if (power_good_domain(signal, &domain) &&
        board->domain_restore_failed[domain]) {
        return false;
    }

    const stm32u073_pin_t *pin = &board->signal[signal];
    bool active = pin_to_logical(pin, HAL_GPIO_ReadPin(pin->port, pin->pin));
    if (!active && board->wind_uart_connected &&
        (signal == NODE_SIGNAL_SENSOR_1_PG || signal == NODE_SIGNAL_SENSOR_1_EN)) {
        park_wind_uart(board);
    }
    return active;
}

static int board_i2c_probe(void *ctx, node_i2c_id_t bus, uint8_t address)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || bus >= NODE_I2C_COUNT || board->i2c[bus] == NULL) {
        return -1;
    }
    return HAL_I2C_IsDeviceReady(board->i2c[bus], (uint16_t)address << 1,
                                 2u, timeout_ms(board)) == HAL_OK ? 0 : -1;
}

/* U61 单次最多写 3 字节。100 kHz 下留出 5 ms，不沿用通用的 100 ms。 */
static uint32_t i2c_timeout(const stm32u073_board_t *board,
                            node_i2c_id_t bus, uint8_t address)
{
    return bus == NODE_I2C_1 && address == INA3221_ADDRESS ? 5u : timeout_ms(board);
}

static int board_i2c_write(void *ctx, node_i2c_id_t bus, uint8_t address,
                             const uint8_t *data, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || bus >= NODE_I2C_COUNT || board->i2c[bus] == NULL ||
        data == NULL || length > UINT16_MAX) {
        return -1;
    }
    return HAL_I2C_Master_Transmit(board->i2c[bus], (uint16_t)address << 1,
                                  (uint8_t *)data, (uint16_t)length,
                                  i2c_timeout(board, bus, address)) == HAL_OK ? 0 : -1;
}

static int board_i2c_read(void *ctx, node_i2c_id_t bus, uint8_t address,
                            uint8_t *data, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || bus >= NODE_I2C_COUNT || board->i2c[bus] == NULL ||
        data == NULL || length > UINT16_MAX) {
        return -1;
    }
    return HAL_I2C_Master_Receive(board->i2c[bus], (uint16_t)address << 1,
                                 data, (uint16_t)length,
                                 i2c_timeout(board, bus, address)) == HAL_OK ? 0 : -1;
}

static int board_i2c_write_read(void *ctx, node_i2c_id_t bus, uint8_t address,
                                  const uint8_t *tx, size_t tx_length,
                                  uint8_t *rx, size_t rx_length)
{
    if (board_i2c_write(ctx, bus, address, tx, tx_length) != 0) {
        return -1;
    }
    return board_i2c_read(ctx, bus, address, rx, rx_length);
}

static int board_uart_configure(void *ctx,
                                node_uart_id_t port,
                                const node_uart_config_t *config)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    UART_HandleTypeDef *uart = NULL;
    uint32_t word_length = 0u;
    uint32_t stop_bits = 0u;
    uint32_t parity = 0u;
    if (!board_uart_config_to_hal(board, port, config, &uart,
                                  &word_length, &stop_bits, &parity)) {
        return -1;
    }

    uart->Init.BaudRate = config->baud;
    uart->Init.WordLength = word_length;
    uart->Init.StopBits = stop_bits;
    uart->Init.Parity = parity;
    if (uart->Init.Mode == 0u) {
        uart->Init.Mode = UART_MODE_TX_RX;
    }
    return HAL_UART_Init(uart) == HAL_OK ? 0 : -1;
}

static bool board_uart_config_to_hal(
    const stm32u073_board_t *board,
    node_uart_id_t port,
    const node_uart_config_t *config,
    UART_HandleTypeDef **uart_out,
    uint32_t *word_length_out,
    uint32_t *stop_bits_out,
    uint32_t *parity_out)
{
    if (board == NULL || config == NULL || uart_out == NULL ||
        word_length_out == NULL || stop_bits_out == NULL ||
        parity_out == NULL || port >= NODE_UART_COUNT ||
        board->uart[port] == NULL || config->baud == 0u ||
        (config->stop_bits != 1u && config->stop_bits != 2u)) {
        return false;
    }

    uint32_t parity;
    switch (config->parity) {
    case NODE_UART_PARITY_NONE:
        parity = UART_PARITY_NONE;
        break;
    case NODE_UART_PARITY_EVEN:
        parity = UART_PARITY_EVEN;
        break;
    case NODE_UART_PARITY_ODD:
        parity = UART_PARITY_ODD;
        break;
    default:
        return false;
    }

    uint32_t word_length;
    switch (config->data_bits) {
    case 8u:
        /*
         * STM32 UART word length includes the parity bit. An 8-bit payload
         * with parity therefore uses the 9-bit hardware word length.
         */
        word_length = config->parity == NODE_UART_PARITY_NONE
                          ? UART_WORDLENGTH_8B
                          : UART_WORDLENGTH_9B;
        break;
    case 9u:
        if (config->parity != NODE_UART_PARITY_NONE) {
            return false;
        }
        word_length = UART_WORDLENGTH_9B;
        break;
    case 7u:
#ifdef UART_WORDLENGTH_7B
        if (config->parity != NODE_UART_PARITY_NONE) {
            return false;
        }
        word_length = UART_WORDLENGTH_7B;
        break;
#else
        return false;
#endif
    default:
        return false;
    }

    *uart_out = board->uart[port];
    *word_length_out = word_length;
    *stop_bits_out = config->stop_bits == 1u
                         ? UART_STOPBITS_1
                         : UART_STOPBITS_2;
    *parity_out = parity;
    return true;
}

static int board_spi_transfer(void *ctx, node_spi_id_t bus, const uint8_t *tx,
                               uint8_t *rx, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || bus >= NODE_SPI_COUNT || board->spi[bus] == NULL ||
        tx == NULL || rx == NULL || length > UINT16_MAX) {
        return -1;
    }
    stm32u073_usb_cdc_poll();
    if (board->nor_cs_valid && board->nor_cs_port != NULL) {
        HAL_GPIO_WritePin(board->nor_cs_port, board->nor_cs_pin, GPIO_PIN_RESET);
    }
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(board->spi[bus],
                                                       (uint8_t *)tx, rx,
                                                       (uint16_t)length,
                                                       timeout_ms(board));
    if (board->nor_cs_valid && board->nor_cs_port != NULL) {
        HAL_GPIO_WritePin(board->nor_cs_port, board->nor_cs_pin, GPIO_PIN_SET);
    }
    stm32u073_usb_cdc_poll();
    return status == HAL_OK ? 0 : -1;
}

static size_t board_uart_received_count(const UART_HandleTypeDef *uart)
{
    if (uart == NULL || uart->RxXferSize < uart->RxXferCount) {
        return 0u;
    }
    return (size_t)(uart->RxXferSize - uart->RxXferCount);
}

/*
 * USART4 has no hardware FIFO on STM32U073. Arm the fixed-length receive
 * before transmitting so a fast Huashenke response cannot overrun the
 * single-byte RDR register. Receive-to-idle is deliberately not used here:
 * the request itself leaves RX idle for several character times and would
 * terminate the reception before the slave response starts. USART4 IRQ is
 * serviced here because this shared, transaction-owned UART is not routed
 * through a background ISR.
 */
static int board_sensor2_uart_transfer(UART_HandleTypeDef *uart,
                                        const uint8_t *tx, uint16_t tx_length,
                                        uint8_t *rx, uint16_t rx_capacity,
                                        size_t *rx_length, uint32_t timeout)
{
    if (uart == NULL || rx == NULL || rx_capacity == 0u) {
        return -1;
    }

    HAL_StatusTypeDef status = HAL_UART_Receive_IT(uart, rx, rx_capacity);
    if (status != HAL_OK) {
        (void)HAL_UART_Abort(uart);
        return -1;
    }

    if (tx_length > 0u) {
        status = HAL_UART_Transmit_IT(uart, tx, tx_length);
        if (status != HAL_OK) {
            (void)HAL_UART_Abort(uart);
            return -1;
        }
    }

    uint32_t start = HAL_GetTick();
    for (;;) {
        HAL_UART_IRQHandler(uart);
        stm32u073_usb_cdc_poll();

        if (uart->gState == HAL_UART_STATE_READY &&
            uart->RxState == HAL_UART_STATE_READY) {
            break;
        }
        if ((HAL_GetTick() - start) > timeout) {
            if (rx_length != NULL) {
                *rx_length = board_uart_received_count(uart);
            }
            (void)HAL_UART_Abort(uart);
            return 0;
        }
    }

    if (rx_length != NULL) {
        *rx_length = board_uart_received_count(uart);
    }
    return 0;
}

bool stm32u073_rak_rx_start(stm32u073_board_t *board)
{
    if (board == NULL || board->uart[NODE_UART_RAK3172] == NULL) {
        return false;
    }
    UART_HandleTypeDef *uart = board->uart[NODE_UART_RAK3172];
    if (board->rak_rx_armed && uart->RxState == HAL_UART_STATE_BUSY_RX) {
        return true;
    }
    board->rak_rx_armed = false;
    if (uart->RxState == HAL_UART_STATE_BUSY_RX) {
        board->rak_rx_armed = true;
        return true;
    }
    if (uart->RxState != HAL_UART_STATE_READY ||
        HAL_UART_Receive_IT(uart, &board->rak_rx_irq_byte, 1u) != HAL_OK) {
        board->rak_rx_error = true;
        return false;
    }
    board->rak_rx_armed = true;
    return true;
}

void stm32u073_rak_rx_complete(stm32u073_board_t *board)
{
    if (board == NULL) {
        return;
    }
    board->rak_rx_armed = false;
    uint16_t next = (uint16_t)(
        (board->rak_rx_head + 1u) % STM32U073_RAK_RX_CAPACITY);
    if (next == board->rak_rx_tail) {
        board->rak_rx_overflow = true;
    } else {
        board->rak_rx[board->rak_rx_head] = board->rak_rx_irq_byte;
        board->rak_rx_head = next;
    }
    (void)stm32u073_rak_rx_start(board);
}

void stm32u073_rak_rx_error(stm32u073_board_t *board)
{
    if (board == NULL) {
        return;
    }
    board->rak_rx_armed = false;
    board->rak_rx_error = true;
    (void)stm32u073_rak_rx_start(board);
}

static size_t board_rak_rx_drain(stm32u073_board_t *board,
                                 uint8_t *rx,
                                 size_t rx_capacity)
{
    if (board == NULL || rx == NULL || rx_capacity == 0u) {
        return 0u;
    }
    size_t received = 0u;
    uint16_t tail = board->rak_rx_tail;
    while (tail != board->rak_rx_head && received < rx_capacity) {
        rx[received++] = board->rak_rx[tail];
        tail = (uint16_t)((tail + 1u) % STM32U073_RAK_RX_CAPACITY);
    }
    board->rak_rx_tail = tail;
    return received;
}

static bool board_rak_rx_has_pending(const stm32u073_board_t *board)
{
    return board != NULL && board->rak_rx_head != board->rak_rx_tail;
}

static bool board_rak_is_send_command(const uint8_t *tx, uint16_t tx_length)
{
    static const uint8_t prefix[] = "AT+SEND=";
    return tx != NULL && tx_length >= sizeof(prefix) - 1u &&
           memcmp(tx, prefix, sizeof(prefix) - 1u) == 0;
}

static int board_rak_uart_transfer(stm32u073_board_t *board,
                                   UART_HandleTypeDef *uart,
                                   const uint8_t *tx, uint16_t tx_length,
                                   uint8_t *rx, uint16_t rx_capacity,
                                   size_t *rx_length, uint32_t timeout)
{
    if (board == NULL || uart == NULL || !stm32u073_rak_rx_start(board)) {
        return -1;
    }
    if (rx_length != NULL) {
        *rx_length = 0u;
    }

    if (tx_length > 0u && uart->gState != HAL_UART_STATE_READY &&
        HAL_UART_AbortTransmit(uart) != HAL_OK) {
        return -1;
    }
    if (tx_length > 0u &&
        HAL_UART_Transmit(uart, (uint8_t *)tx, tx_length, timeout) != HAL_OK) {
        return -1;
    }
    if (board_rak_is_send_command(tx, tx_length)) {
        board->rak_rx_awake_until_ms =
            board_millis(board) + STM32U073_RAK_POST_SEND_AWAKE_MS;
    }
    if (rx == NULL || rx_capacity == 0u) {
        return 0;
    }

    uint32_t start_ms = board_millis(board);
    for (;;) {
        if (board->rak_rx_overflow || board->rak_rx_error) {
            board->rak_rx_tail = board->rak_rx_head;
            board->rak_rx_overflow = false;
            board->rak_rx_error = false;
            return -1;
        }
        size_t received = board_rak_rx_drain(board, rx, rx_capacity);
        if (received > 0u) {
            if (rx_length != NULL) {
                *rx_length = received;
            }
            return 0;
        }
        if ((uint32_t)(board_millis(board) - start_ms) >= timeout) {
            return 0;
        }
        HAL_Delay(1u);
    }
}

static int board_uart_transfer(void *ctx, node_uart_id_t port, const uint8_t *tx,
                                 size_t tx_length, uint8_t *rx, size_t rx_capacity,
                                 size_t *rx_length, uint32_t transfer_timeout_ms)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (rx_length != NULL) {
        *rx_length = 0u;
    }
    /* WS302 必须经过带供电检查和方向控制的 board_rs485_transfer。 */
    if (board == NULL || port == NODE_UART_WS302 ||
        port >= NODE_UART_COUNT || board->uart[port] == NULL ||
        (tx_length > 0u && tx == NULL) || tx_length > UINT16_MAX ||
        rx_capacity > UINT16_MAX) {
        return -1;
    }

    if (port == NODE_UART_SENSOR_2 &&
        HAL_UART_Abort(board->uart[port]) != HAL_OK) {
        /*
         * Sensor 2 is behind a switched power and bus-isolation domain.
         * Clear a prior ReceiveToIdle operation, error flags, and RX FIFO
         * after the domain is powered and before sending a new Modbus frame.
         */
        return -1;
    }
    uint32_t wait = transfer_timeout_ms == 0u ? timeout_ms(board) : transfer_timeout_ms;
    if (port == NODE_UART_SENSOR_2 && rx != NULL && rx_capacity > 0u) {
        return board_sensor2_uart_transfer(
            board->uart[port], tx, (uint16_t)tx_length, rx,
            (uint16_t)rx_capacity, rx_length, wait);
    }
    if (port == NODE_UART_RAK3172) {
        return board_rak_uart_transfer(board, board->uart[port], tx,
                                       (uint16_t)tx_length, rx,
                                       (uint16_t)rx_capacity, rx_length, wait);
    }
    if (tx_length > 0u &&
        HAL_UART_Transmit(board->uart[port], (uint8_t *)tx,
                          (uint16_t)tx_length, wait) != HAL_OK) {
        return -1;
    }
    if (rx == NULL || rx_capacity == 0u) {
        return 0;
    }
    /*
     * RAK3172 replies and debug frames are variable-length lines. A fixed
     * HAL_UART_Receive() would wait for the entire 768-byte buffer and make
     * every normal response time out. Receive-to-idle returns the bytes
     * already present and also makes a zero-length poll inexpensive.
     */
    uint16_t received = 0u;
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle(
        board->uart[port], rx, (uint16_t)rx_capacity, &received, wait);
    if (status != HAL_OK && status != HAL_TIMEOUT) {
        return -1;
    }
    if (rx_length != NULL) {
        *rx_length = received;
    }
    return 0;
}

static int board_rs485_transfer(void *ctx, node_uart_id_t port,
                                const uint8_t *tx, size_t tx_length,
                                uint8_t *rx, size_t rx_capacity,
                                size_t *rx_length, uint32_t transfer_timeout_ms)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (rx_length != NULL) {
        *rx_length = 0u;
    }
    if (board == NULL || tx == NULL || tx_length == 0u ||
        tx_length > UINT16_MAX || rx_capacity > UINT16_MAX ||
        port != NODE_UART_WS302 || board->uart[port] == NULL) {
        return -1;
    }

    /*
     * THVD1450 direction control: DE high while transmitting and /RE low
     * while receiving. The final UART TC flag is required before DE drops.
     * CubeMX projects may replace this blocking implementation with DMA.
     */
    uint32_t wait = transfer_timeout_ms == 0u
                        ? timeout_ms(board)
                        : transfer_timeout_ms;
    bool direction_ready = rs485_set_transmit(board, true);
    if (!direction_ready) {
        (void)rs485_set_transmit(board, false);
        return -1;
    }
    int result = HAL_UART_Transmit(board->uart[port], (uint8_t *)tx,
                                   (uint16_t)tx_length, wait) == HAL_OK
                     ? 0
                     : -1;
    if (result == 0) {
        uint32_t start = board_millis(board);
        while (__HAL_UART_GET_FLAG(board->uart[port], UART_FLAG_TC) == RESET) {
            if (board_millis(board) - start >= wait) {
                result = -1;
                break;
            }
        }
    }
    /* 发完或超时均先释放 PB1，再检查负载供电。 */
    if (!rs485_set_transmit(board, false) || !wind_power_ready(board)) {
        return -1;
    }
    if (result != 0 || rx == NULL || rx_capacity == 0u) {
        return result;
    }

    /*
     * PB1 only changes DE and /RE. U9 remains under hardware TP9_OK control.
     * On this board that transition can leave the final TX byte in USART3's
     * receive register.  Give the analog path one character time to settle,
     * then discard only the transition residue before arming RX.  Modbus RTU
     * requires an inter-frame gap longer than this guard at 9600 baud, so a
     * valid slave reply is not consumed by the cleanup.
     */
    HAL_Delay(1u);
    if (HAL_UART_Abort(board->uart[port]) != HAL_OK || !wind_power_ready(board)) {
        return -1;
    }
    uint16_t received = 0u;
    HAL_StatusTypeDef receive_status = HAL_UARTEx_ReceiveToIdle(
        board->uart[port], rx, (uint16_t)rx_capacity, &received, wait);
    if (!wind_power_ready(board) ||
        (receive_status != HAL_OK && receive_status != HAL_TIMEOUT)) {
        return -1;
    }
    if (rx_length != NULL) {
        *rx_length = received;
    }
    return 0;
}

static int board_debug_write(void *ctx, const uint8_t *data, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || data == NULL || length > UINT16_MAX) {
        return -1;
    }
    int cdc_written =
        stm32u073_usb_cdc_write(data, length, timeout_ms(board));
    if (cdc_written > 0) {
        return cdc_written;
    }
    if (board->debug_uart == NULL) {
        return -1;
    }
    return HAL_UART_Transmit(board->debug_uart, (uint8_t *)data, (uint16_t)length,
                              timeout_ms(board)) == HAL_OK ? (int)length : -1;
}

static int board_debug_read(void *ctx, uint8_t *data, size_t capacity, size_t *length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (length != NULL) {
        *length = 0u;
    }
    if (board == NULL || data == NULL || capacity == 0u) {
        return -1;
    }
    size_t count = 0u;
    (void)stm32u073_usb_cdc_read(data, capacity, &count);
    while (count < capacity && board->debug_rx_tail != board->debug_rx_head) {
        data[count++] = board->debug_rx[board->debug_rx_tail];
        board->debug_rx_tail = (board->debug_rx_tail + 1u) % STM32U073_DEBUG_RX_CAPACITY;
    }
    if (length != NULL) {
        *length = count;
    }
    return 0;
}

static int board_internal_flash_program(void *ctx, uint32_t address,
                                      const uint8_t *data, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->internal_flash_program != NULL
               ? board->internal_flash_program(board->peripheral_ctx, address, data, length)
               : -1;
}

static int board_internal_flash_read(void *ctx, uint32_t address, uint8_t *data, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->internal_flash_read != NULL
               ? board->internal_flash_read(board->peripheral_ctx, address, data, length)
               : -1;
}

static int board_internal_flash_erase(void *ctx, uint32_t address)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->internal_flash_erase_page != NULL
               ? board->internal_flash_erase_page(board->peripheral_ctx, address)
               : -1;
}

static int board_nor_program(void *ctx, uint32_t address, const uint8_t *data, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->nor_program != NULL
               ? board->nor_program(board->peripheral_ctx, address, data, length) : -1;
}

static int board_nor_read(void *ctx, uint32_t address, uint8_t *data, size_t length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->nor_read != NULL
               ? board->nor_read(board->peripheral_ctx, address, data, length) : -1;
}

static int board_nor_erase_sector(void *ctx, uint32_t address)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->nor_erase_sector != NULL
               ? board->nor_erase_sector(board->peripheral_ctx, address) : -1;
}

static int board_lorawan_join(void *ctx, uint32_t timeout_ms)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->lorawan_join != NULL
               ? board->lorawan_join(board->peripheral_ctx, timeout_ms) : -1;
}

static int board_lorawan_send(void *ctx,
                              const uint8_t *data,
                              size_t length,
                              bool confirmed,
                              uint32_t ack_timeout_ms)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->lorawan_send != NULL
               ? board->lorawan_send(board->peripheral_ctx, data, length,
                                     confirmed, ack_timeout_ms)
               : -1;
}

static int board_lorawan_send_port(void *ctx,
                                   uint8_t port,
                                   const uint8_t *data,
                                   size_t length,
                                   bool confirmed,
                                   uint32_t ack_timeout_ms)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->lorawan_send_port != NULL
               ? board->lorawan_send_port(board->peripheral_ctx, port, data,
                                          length, confirmed, ack_timeout_ms)
               : -1;
}

static int board_lorawan_receive(void *ctx, uint8_t *data, size_t capacity, size_t *length)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->lorawan_receive != NULL
               ? board->lorawan_receive(board->peripheral_ctx, data, capacity, length) : -1;
}

static int board_lorawan_rssi(void *ctx, int32_t *rssi_dbm)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->lorawan_get_rssi != NULL
               ? board->lorawan_get_rssi(board->peripheral_ctx, rssi_dbm) : -1;
}

static int board_environment(void *ctx, int32_t *temperature_centi_c,
                                int32_t *humidity_centi_pct, int32_t *pressure_pa)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->read_environment != NULL
               ? board->read_environment(board->peripheral_ctx, temperature_centi_c,
                                          humidity_centi_pct, pressure_pa) : -1;
}

static int board_humidity(void *ctx, int32_t *humidity_centi_pct)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->read_humidity != NULL
               ? board->read_humidity(board->peripheral_ctx, humidity_centi_pct) : -1;
}

static int board_battery(void *ctx, int32_t *battery_mv, int32_t *battery_ma,
                           int32_t *soc_permille)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board != NULL && board->read_battery != NULL
               ? board->read_battery(board->peripheral_ctx, battery_mv, battery_ma,
                                      soc_permille) : -1;
}

static bool board_system_power_present(void *ctx)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    return board == NULL || board->system_power_present == NULL
               ? true
               : board->system_power_present(board->peripheral_ctx);
}

static bool board_prepare_power_down(void *ctx, node_power_domain_t domain)
{
    return stm32u073_board_prepare_power_down(ctx, domain);
}

static void board_enter_stop(void *ctx, uint32_t sleep_ms)
{
    stm32u073_board_enter_stop(ctx, sleep_ms);
}

static bool signal_is_valid(const stm32u073_board_t *board,
                            node_signal_t signal)
{
    return board != NULL && signal < NODE_SIGNAL_COUNT &&
           board->signal[signal].valid &&
           board->signal[signal].port != NULL &&
           board->signal[signal].pin != 0u;
}

static bool safe_pin_table_is_valid(const stm32u073_board_t *board,
                                    node_power_domain_t domain)
{
    if (board == NULL || domain >= NODE_DOMAIN_COUNT ||
        board->safe_pin_count[domain] > STM32U073_MAX_SAFE_PINS_PER_DOMAIN) {
        return false;
    }

    if (board->safe_pin_count[domain] == 0u &&
        !board->domain_fully_isolated[domain]) {
        return false;
    }

    for (uint8_t index = 0u; index < board->safe_pin_count[domain]; ++index) {
        const stm32u073_pin_t *pin = &board->safe_pins[domain][index];
        if (!valid_pin(pin) || !pin->restore_valid) {
            return false;
        }

        if (board->nor_cs_valid && board->nor_cs_port == pin->port &&
            board->nor_cs_pin == pin->pin) {
            return false;
        }

        for (size_t signal_index = 0u;
             signal_index < NODE_SIGNAL_COUNT;
             ++signal_index) {
            const stm32u073_pin_t *signal =
                &board->signal[signal_index];
            if (valid_pin(signal) && signal->port == pin->port &&
                signal->pin == pin->pin) {
                /*
                 * A direct powered-domain sideband input is intentionally
                 * listed both as a logical signal and as a safe pin. Any
                 * other signal/control overlap remains invalid.
                 */
                if (!direct_sensor_signal_is_for_domain(
                        (node_signal_t)signal_index, domain)) {
                    return false;
                }
            }
        }

        for (node_power_domain_t previous = NODE_DOMAIN_SENSOR_1;
             previous < NODE_DOMAIN_COUNT;
             ++previous) {
            uint8_t limit = previous == domain
                                ? index
                                : board->safe_pin_count[previous];
            for (uint8_t previous_index = 0u;
                 previous_index < limit;
                 ++previous_index) {
                const stm32u073_pin_t *other =
                    &board->safe_pins[previous][previous_index];
                if (valid_pin(other) && other->port == pin->port &&
                    other->pin == pin->pin) {
                    return false;
                }
            }
        }
    }

    /*
     * A direct powered-domain signal must be represented in safe_pins.
     * This prevents a binding from claiming full isolation while leaving
     * the known SDP33 IRQ connection as a normal MCU input.
     */
    for (node_signal_t signal = 0u;
         signal < NODE_SIGNAL_COUNT;
         ++signal) {
        node_power_domain_t signal_domain;
        if (direct_sensor_signal_domain(signal, &signal_domain) &&
            signal_domain == domain &&
            valid_pin(&board->signal[signal])) {
            if (board->domain_fully_isolated[domain] ||
                !direct_sensor_signal_has_safe_pin(board, domain)) {
                return false;
            }
        }
    }
    return true;
}

static bool control_pin_table_is_valid(const stm32u073_board_t *board)
{
    if (board == NULL) {
        return false;
    }

    if (board->nor_cs_valid &&
        (board->nor_cs_port == NULL || board->nor_cs_pin == 0u)) {
        return false;
    }

    if (!rs485_pins_valid(board)) {
        return false;
    }
    const stm32u073_pin_t *bus2 = &board->signal[NODE_SIGNAL_SENSOR_2_BUS_ISO];
    const stm32u073_pin_t *bus3 = &board->signal[NODE_SIGNAL_SENSOR_3_BUS_ISO];
    const stm32u073_pin_t *charge = &board->signal[NODE_SIGNAL_PMIC_CE];
    if (!valid_pin(bus2) || bus2->port != GPIOF || bus2->pin != GPIO_PIN_0 || bus2->active_high ||
        !valid_pin(bus3) || bus3->port != GPIOF || bus3->pin != GPIO_PIN_1 || bus3->active_high ||
        !valid_pin(charge) || charge->port != GPIOA || charge->pin != GPIO_PIN_10 || charge->active_high ||
        valid_pin(&board->signal[NODE_SIGNAL_SDP33_IRQ])) {
        return false;
    }

    for (size_t first_index = 0u;
         first_index < NODE_SIGNAL_COUNT;
         ++first_index) {
        const stm32u073_pin_t *first = &board->signal[first_index];
        if (!valid_pin(first)) {
            continue;
        }
        if (board->nor_cs_valid && board->nor_cs_port == first->port &&
            board->nor_cs_pin == first->pin) {
            return false;
        }
        for (size_t second_index = first_index + 1u;
             second_index < NODE_SIGNAL_COUNT;
             ++second_index) {
            if (same_physical_pin(first, &board->signal[second_index])) {
                if (first_index != NODE_SIGNAL_RS485_DE ||
                    second_index != NODE_SIGNAL_RS485_RE) {
                    return false;
                }
            }
        }
    }
    return true;
}

node_status_t stm32u073_board_validate(stm32u073_board_t *board)
{
    if (board == NULL) {
        return NODE_ERR_INVALID;
    }

    board->validation_errors = 0u;

    static const node_signal_t required_signals[] = {
        NODE_SIGNAL_SENSOR_2_EN,
        NODE_SIGNAL_SENSOR_3_EN,
        NODE_SIGNAL_SENSOR_1_EN,
        NODE_SIGNAL_SPST_4_INH,
        NODE_SIGNAL_SPST_A,
        NODE_SIGNAL_SPST_B,
        NODE_SIGNAL_RS485_DE,
        NODE_SIGNAL_RS485_RE,
        NODE_SIGNAL_SENSOR_2_BUS_ISO,
        NODE_SIGNAL_SENSOR_3_BUS_ISO,
        NODE_SIGNAL_SENSOR_1_PG,
        NODE_SIGNAL_SENSOR_2_PG,
        NODE_SIGNAL_SENSOR_3_PG,
        NODE_SIGNAL_PMIC_CE,
        NODE_SIGNAL_PMIC_INT,
        NODE_SIGNAL_BMP585_INT
    };
    for (size_t index = 0u;
         index < sizeof(required_signals) / sizeof(required_signals[0]);
         ++index) {
        if (!signal_is_valid(board, required_signals[index])) {
            board->validation_errors |= STM32U073_BOARD_MISSING_CONTROL_PINS;
            break;
        }
    }
    if (!control_pin_table_is_valid(board)) {
        board->validation_errors |= STM32U073_BOARD_PIN_OWNERSHIP_CONFLICT;
    }

    for (node_power_domain_t domain = NODE_DOMAIN_SENSOR_1;
         domain < NODE_DOMAIN_COUNT;
         ++domain) {
        if (!safe_pin_table_is_valid(board, domain)) {
            board->validation_errors |= STM32U073_BOARD_MISSING_SAFE_PINS;
            break;
        }
    }

    if (board->i2c[NODE_I2C_1] == NULL ||
        board->i2c[NODE_I2C_2] == NULL ||
        board->spi[NODE_SPI_1] == NULL ||
        board->uart[NODE_UART_WS302] == NULL ||
        board->uart[NODE_UART_SENSOR_2] == NULL ||
        board->debug_uart == NULL ||
        !board->nor_cs_valid ||
        board->nor_cs_port == NULL ||
        board->nor_cs_pin == 0u) {
        board->validation_errors |= STM32U073_BOARD_MISSING_PERIPHERAL_HANDLES;
    }

    if (board->internal_flash_program == NULL ||
        board->internal_flash_read == NULL ||
        board->internal_flash_erase_page == NULL ||
        board->internal_flash_page_size == 0u ||
        board->internal_flash_capacity == 0u) {
        board->validation_errors |= STM32U073_BOARD_MISSING_STORAGE;
    }

    if (board->disable_domain_drivers == NULL) {
        board->validation_errors |= STM32U073_BOARD_MISSING_DRIVER_DISABLE;
    }

    bool custom_lorawan_ready =
        board->lorawan_join != NULL &&
        board->lorawan_send != NULL &&
        board->lorawan_receive != NULL &&
        board->lorawan_get_rssi != NULL;
    bool custom_lorawan_configured =
        board->lorawan_join != NULL ||
        board->lorawan_send != NULL ||
        board->lorawan_receive != NULL ||
        board->lorawan_get_rssi != NULL;
    bool rak3172_uart_ready = true;
    if (board->rak3172_adapter_enabled) {
        /*
         * Match rak3172_lorawan_init() defaults before asking the STM32
         * adapter whether this serial format is representable.
         */
        node_uart_config_t uart_config = board->rak3172_config.uart;
        if (uart_config.baud == 0u) {
            uart_config.baud = RAK3172_AT_DEFAULT_BAUD;
        }
        if (uart_config.data_bits == 0u) {
            uart_config.data_bits = 8u;
        }
        if (uart_config.stop_bits == 0u) {
            uart_config.stop_bits = 1u;
        }

        UART_HandleTypeDef *unused_uart = NULL;
        uint32_t unused_word_length = 0u;
        uint32_t unused_stop_bits = 0u;
        uint32_t unused_parity = 0u;
        rak3172_uart_ready =
            board_uart_config_to_hal(
                board, board->rak3172_config.uart_port, &uart_config,
                &unused_uart, &unused_word_length, &unused_stop_bits,
                &unused_parity);
        if (!rak3172_uart_ready) {
            board->validation_errors |=
                STM32U073_BOARD_INVALID_RAK3172_UART_CONFIG;
        }
    }
    bool rak3172_ready =
        board->rak3172_adapter_enabled &&
        rak3172_uart_ready;

    /*
     * The adapter installs all four LoRaWAN callbacks in
     * rak3172_lorawan_attach_hal(). Reject any mixed configuration before
     * board_init() can install or overwrite a callback.
     */
    if (board->rak3172_adapter_enabled && custom_lorawan_configured) {
        board->validation_errors |= STM32U073_BOARD_LORAWAN_BACKEND_CONFLICT;
    } else if (!custom_lorawan_ready && !rak3172_ready) {
        board->validation_errors |= STM32U073_BOARD_MISSING_LORAWAN;
    }

    /*
     * The default application path uses BMP585 for temperature/pressure and
     * a board callback for humidity. A board may instead supply all three
     * channels through read_environment().
     */
    if (board->read_environment == NULL && board->read_humidity == NULL) {
        board->validation_errors |= STM32U073_BOARD_MISSING_SENSOR_CALLBACK;
    }

    if (board->millis_source == NULL ||
        board->arm_stop_wakeup == NULL ||
        board->resume_after_stop == NULL) {
        board->validation_errors |= STM32U073_BOARD_MISSING_STOP_TIMEBASE;
    }

    return board->validation_errors == 0u ? NODE_OK : NODE_ERR_NOT_CONFIGURED;
}

node_status_t stm32u073_board_init(node_hal_t *hal, stm32u073_board_t *board)
{
    if (hal == NULL || board == NULL) {
        return NODE_ERR_INVALID;
    }

    if (stm32u073_board_validate(board) != NODE_OK) {
        /*
         * A malformed map may overlap a bus safe pin with a control signal.
         * Keep only the direct sensor-bus pins high-Z; do not configure any
         * control output until the complete map has passed validation.
         */
        configure_safe_pins(board);
        memset(hal, 0, sizeof(*hal));
        return NODE_ERR_NOT_CONFIGURED;
    }
    stm32u073_board_configure_control_pins(board);
    memset(hal, 0, sizeof(*hal));
    hal->ctx = board;
    hal->millis = board_millis;
    hal->delay_ms = board_delay;
    hal->gpio_write = board_gpio_write;
    hal->gpio_read = board_gpio_read;
    hal->prepare_power_down = board_prepare_power_down;
    hal->i2c_probe = board_i2c_probe;
    hal->i2c_write = board_i2c_write;
    hal->i2c_read = board_i2c_read;
    hal->i2c_write_read = board_i2c_write_read;
    hal->spi_transfer = board_spi_transfer;
    hal->uart_configure = board_uart_configure;
    hal->uart_transfer = board_uart_transfer;
    hal->rs485_transfer = board_rs485_transfer;
    hal->connect_wind_uart = connect_wind_uart;
    hal->debug_write = board_debug_write;
    hal->debug_read = board_debug_read;
    hal->flash_program = board_internal_flash_program;
    hal->flash_read = board_internal_flash_read;
    hal->flash_erase_page = board_internal_flash_erase;
    hal->nor_program = board_nor_program;
    hal->nor_read = board_nor_read;
    hal->nor_erase_sector = board_nor_erase_sector;
    hal->lorawan_join = board_lorawan_join;
    hal->lorawan_send = board_lorawan_send;
    hal->lorawan_send_port = board->lorawan_send_port != NULL
                                 ? board_lorawan_send_port
                                 : NULL;
    hal->lorawan_receive = board_lorawan_receive;
    hal->lorawan_get_rssi = board_lorawan_rssi;
    /* Leave this NULL when the board has no combined THP sensor callback. */
    hal->read_environment = board->read_environment != NULL
                                ? board_environment
                                : NULL;
    hal->read_humidity = board_humidity;
    hal->read_battery = board_battery;
    hal->system_power_present = board_system_power_present;
    hal->internal_flash_base = board->internal_flash_base;
    hal->internal_flash_page_size = board->internal_flash_page_size;
    hal->internal_flash_capacity = board->internal_flash_capacity;
    hal->enter_stop = board_enter_stop;

    if (board->rak3172_adapter_enabled) {
        node_status_t status = rak3172_lorawan_attach_hal(
            hal, &board->rak3172_adapter, &board->rak3172_config);
        if (status != NODE_OK) {
            /*
             * RAK3172 is an optional transport. Keep the validated board HAL
             * alive when the fitted module rejects the selected radio profile
             * (for example, a 900 MHz module on a 470 MHz gateway). The
             * adapter remains strictly failed; only the local USB, storage,
             * power and sensor paths are allowed to continue.
             */
            board->rak3172_adapter_enabled = false;
            board->rak3172_adapter.initialized = false;
            board->rak3172_adapter.service_fn = NULL;
            board->rak3172_adapter.service_context = NULL;
            hal->lorawan_ctx = NULL;
            hal->lorawan_join = NULL;
            hal->lorawan_send = NULL;
            hal->lorawan_send_port = NULL;
            hal->lorawan_receive = NULL;
            hal->lorawan_get_rssi = NULL;
        }
        if (board->rak3172_adapter_enabled) {
            rak3172_lorawan_set_service_hook(
                &board->rak3172_adapter, board_cooperative_service, board);
        }
    }

    return NODE_OK;
}

void stm32u073_board_set_cooperative_service(
    stm32u073_board_t *board,
    stm32u073_cooperative_service_fn service_fn,
    void *service_context)
{
    if (board == NULL) {
        return;
    }
    board->cooperative_service = service_fn;
    board->cooperative_service_ctx = service_context;
}

static void board_cooperative_service(void *ctx)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL) {
        return;
    }

    /* Keep the USB text console alive while RAK3172 waits for an event. */
    stm32u073_usb_cdc_poll();
    if (board->cooperative_service != NULL) {
        board->cooperative_service(board->cooperative_service_ctx);
    }
}

static void configure_safe_pins(stm32u073_board_t *board)
{
    if (board == NULL) {
        return;
    }

    /*
     * Put direct sensor-bus pins in high-Z. Control outputs are configured
     * separately and only after the complete board map passes validation.
     */
    for (node_power_domain_t domain = NODE_DOMAIN_SENSOR_1;
         domain < NODE_DOMAIN_COUNT;
         ++domain) {
        for (uint8_t index = 0u;
             index < board->safe_pin_count[domain] &&
             index < STM32U073_MAX_SAFE_PINS_PER_DOMAIN;
             ++index) {
            stm32u073_pin_t *pin = &board->safe_pins[domain][index];
            if (!valid_pin(pin)) {
                continue;
            }
            GPIO_InitTypeDef init = {0};
            init.Pin = pin->pin;
            init.Mode = GPIO_MODE_ANALOG;
            init.Pull = GPIO_NOPULL;
            init.Speed = GPIO_SPEED_FREQ_LOW;
            HAL_GPIO_Init(pin->port, &init);
        }
    }

    /*
     * Keep known direct powered-domain inputs safe even when validation
     * fails because an integrator forgot to list the pin. A failed board map
     * must not leave SDP33_IRQ as a normal MCU input beside an unpowered rail.
     */
    for (node_signal_t signal = 0u;
         signal < NODE_SIGNAL_COUNT;
         ++signal) {
        node_power_domain_t domain;
        if (!direct_sensor_signal_domain(signal, &domain) ||
            !valid_pin(&board->signal[signal])) {
            continue;
        }
        GPIO_InitTypeDef init = {0};
        init.Pin = board->signal[signal].pin;
        init.Mode = GPIO_MODE_ANALOG;
        init.Pull = GPIO_NOPULL;
        init.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(board->signal[signal].port, &init);
    }

}

static void configure_control_outputs(stm32u073_board_t *board)
{
    if (board == NULL) {
        return;
    }

    park_wind_uart(board);
    for (size_t index = 0u; index < NODE_SIGNAL_COUNT; ++index) {
        stm32u073_pin_t *pin = &board->signal[index];
        if (!valid_pin(pin)) {
            continue;
        }
        GPIO_InitTypeDef init = {0};
        init.Pin = pin->pin;
        bool direct_sensor_pin =
            signal_is_direct_sensor_safe_pin(board, (node_signal_t)index);
        init.Mode = direct_sensor_pin
                        ? GPIO_MODE_ANALOG
                        : (signal_is_power_good((node_signal_t)index) ||
                           signal_is_peripheral_input((node_signal_t)index)
                               ? GPIO_MODE_INPUT
                               : GPIO_MODE_OUTPUT_PP);
        init.Pull = GPIO_NOPULL;
        init.Speed = GPIO_SPEED_FREQ_LOW;
        if (init.Mode == GPIO_MODE_OUTPUT_PP) {
            /*
             * Load the safe output latch before enabling push-pull, then
             * repeat the write after initialization to avoid reset glitches.
             */
            HAL_GPIO_WritePin(pin->port, pin->pin,
                              logical_to_pin(pin, default_control_level(
                                                    (node_signal_t)index)));
        }
        HAL_GPIO_Init(pin->port, &init);
        if (init.Mode == GPIO_MODE_OUTPUT_PP) {
            HAL_GPIO_WritePin(pin->port, pin->pin,
                              logical_to_pin(pin, default_control_level(
                                                    (node_signal_t)index)));
        }
    }

    memset(board->domain_restore_failed, 0,
           sizeof(board->domain_restore_failed));

    if (board->nor_cs_valid && board->nor_cs_port != NULL) {
        GPIO_InitTypeDef init = {0};
        init.Pin = board->nor_cs_pin;
        init.Mode = GPIO_MODE_OUTPUT_PP;
        init.Pull = GPIO_NOPULL;
        init.Speed = GPIO_SPEED_FREQ_LOW;
        /* Preload inactive-high before switching the pin to push-pull. */
        HAL_GPIO_WritePin(board->nor_cs_port, board->nor_cs_pin, GPIO_PIN_SET);
        HAL_GPIO_Init(board->nor_cs_port, &init);
        HAL_GPIO_WritePin(board->nor_cs_port, board->nor_cs_pin, GPIO_PIN_SET);
    }
}

void stm32u073_board_configure_control_pins(stm32u073_board_t *board)
{
    if (board == NULL) {
        return;
    }
    configure_safe_pins(board);
    if (stm32u073_board_validate(board) != NODE_OK) {
        return;
    }
    configure_control_outputs(board);
}

void stm32u073_board_enable_rak3172(
    stm32u073_board_t *board,
    const rak3172_lorawan_config_t *config)
{
    if (board == NULL) {
        return;
    }

    rak3172_lorawan_config_set_defaults(&board->rak3172_config);
    if (config != NULL) {
        board->rak3172_config = *config;
    }
    board->rak3172_adapter_enabled = true;
}

bool stm32u073_board_prepare_power_down(void *ctx,
                                        node_power_domain_t domain)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || domain >= NODE_DOMAIN_COUNT) {
        return false;
    }
    if (domain == NODE_DOMAIN_SENSOR_1) {
        park_wind_uart(board);
    }
    if (!safe_pin_table_is_valid(board, domain)) {
        return false;
    }
    /*
     * power_manager has already asserted the bus isolation/inhibit barrier.
     * Stop active drivers next, then make only domain-connected pins analog.
     */
    if (board->disable_domain_drivers == NULL ||
        !board->disable_domain_drivers(board->callback_ctx, domain)) {
        return false;
    }

    if (domain == NODE_DOMAIN_SENSOR_1) {
        /* Defensive fallback if a driver callback left RS485 enabled. */
        if (!rs485_set_transmit(board, false)) {
            return false;
        }
    }

    for (uint8_t index = 0u; index < board->safe_pin_count[domain] &&
                       index < STM32U073_MAX_SAFE_PINS_PER_DOMAIN; ++index) {
        stm32u073_pin_t *pin = &board->safe_pins[domain][index];
        if (!valid_pin(pin)) {
            continue;
        }
        GPIO_InitTypeDef init = {0};
        init.Pin = pin->pin;
        init.Mode = GPIO_MODE_ANALOG;
        init.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(pin->port, &init);
    }
    return true;
}

void stm32u073_board_enter_stop(void *ctx, uint32_t sleep_ms)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || sleep_ms == 0u || __get_PRIMASK() != 0u) {
        return;
    }

    if (board->rak3172_adapter_enabled) {
        uint32_t current_ms = board_millis(board);
        bool post_send_awake =
            (int32_t)(board->rak_rx_awake_until_ms - current_ms) > 0;
        if (post_send_awake || board_rak_rx_has_pending(board) ||
            board->rak3172_adapter.transaction_active) {
            uint32_t delay_ms = sleep_ms;
            if (delay_ms > STM32U073_RAK_AWAKE_DELAY_SLICE_MS) {
                delay_ms = STM32U073_RAK_AWAKE_DELAY_SLICE_MS;
            }
            HAL_Delay(delay_ms);
            return;
        }
    }

    /*
     * Enter STOP2 only while the wake and restore contract is healthy. Once a
     * board reports a fault, stay on the deterministic delay path until the
     * board is reinitialized; this prevents repeated unsafe STOP2 attempts.
     */
    if (board->stop_fault_latched || board->arm_stop_wakeup == NULL ||
        board->arm_stop_wakeup(board->callback_ctx, sleep_ms) != 0) {
        board->stop_fault_latched = true;
        HAL_Delay(sleep_ms);
        return;
    }

    HAL_SuspendTick();
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    board->last_stop_wake_sources = board->read_stop_wake_sources != NULL
        ? board->read_stop_wake_sources(board->callback_ctx) : 0u;
    bool enter_stop = board->last_stop_wake_sources == 0u;
    if (enter_stop) {
        /* A pending IRQ wakes Cortex-M0+ WFI even while PRIMASK defers its ISR. */
        __DSB();
        HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);
        if (board->read_stop_wake_sources != NULL) {
            board->last_stop_wake_sources =
                board->read_stop_wake_sources(board->callback_ctx);
        }
    }
    HAL_ResumeTick();
    __set_PRIMASK(irq_mask);

    HAL_StatusTypeDef tick_status = HAL_OK;
    if (enter_stop) {
        SystemClock_Config();
#ifdef TICK_INT_PRIORITY
        tick_status = HAL_InitTick(TICK_INT_PRIORITY);
#else
        tick_status = HAL_InitTick(0u);
#endif
    }

    bool wake_ok = board->finish_stop_wakeup == NULL ||
                   board->finish_stop_wakeup(board->callback_ctx);
    if (!enter_stop) {
        board->stop_fault_latched = !wake_ok;
        return;
    }

    bool resume_ok = board->resume_after_stop != NULL &&
                     board->resume_after_stop(board->callback_ctx);
    bool rak_rx_ok = !board->rak3172_adapter_enabled ||
                     stm32u073_rak_rx_start(board);
    if (tick_status != HAL_OK || !wake_ok || !resume_ok || !rak_rx_ok) {
        board->stop_fault_latched = true;
    }
}

bool stm32u073_board_stop_faulted(const stm32u073_board_t *board)
{
    return board != NULL && board->stop_fault_latched;
}

void stm32u073_debug_rx_push(stm32u073_board_t *board, uint8_t byte)
{
    if (board == NULL) {
        return;
    }
    uint16_t next = (uint16_t)((board->debug_rx_head + 1u) % STM32U073_DEBUG_RX_CAPACITY);
    if (next == board->debug_rx_tail) {
        /* Drop newest byte on overflow; debug transport must resynchronize. */
        return;
    }
    board->debug_rx[board->debug_rx_head] = byte;
    board->debug_rx_head = next;
}
