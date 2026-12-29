#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32u0xx_hal.h"
#include "bq25798.h"
#include "node_app.h"

#include "../board/stm32u073/stm32u073_board.h"

static I2C_HandleTypeDef i2c1;
static I2C_HandleTypeDef i2c2;
static SPI_HandleTypeDef spi1;
static UART_HandleTypeDef uart_rak;
static UART_HandleTypeDef uart_ws302;
static UART_HandleTypeDef uart_gas;
static UART_HandleTypeDef uart_debug;

typedef struct {
    bool driver_disable_result;
    uint32_t driver_disable_count;
    uint32_t resume_count;
    uint32_t wake_count;
    uint32_t finish_wake_count;
    bool finish_wake_result;
    bool resume_result;
    int wake_result;
    uint8_t pmic_registers[BQ25798_REG_PART_INFORMATION + 1u];
    bool pmic_fail_profile_readback;
} board_test_context_t;

static void system_clock_config(void)
{
}

void SystemClock_Config(void)
{
    system_clock_config();
}

static int memory_program(void *ctx,
                          uint32_t address,
                          const uint8_t *data,
                          size_t length)
{
    (void)ctx;
    (void)address;
    (void)data;
    (void)length;
    return 0;
}

static int memory_read(void *ctx,
                       uint32_t address,
                       uint8_t *data,
                       size_t length)
{
    (void)ctx;
    (void)address;
    if (data != NULL) {
        memset(data, 0, length);
    }
    return 0;
}

static int memory_erase(void *ctx, uint32_t address)
{
    (void)ctx;
    (void)address;
    return 0;
}

static int lorawan_join(void *ctx, uint32_t timeout_ms)
{
    (void)ctx;
    (void)timeout_ms;
    return 0;
}

static int lorawan_send(void *ctx,
                        const uint8_t *data,
                        size_t length,
                        bool confirmed,
                        uint32_t ack_timeout_ms)
{
    (void)ctx;
    (void)data;
    (void)length;
    (void)confirmed;
    (void)ack_timeout_ms;
    return 0;
}

static int lorawan_receive(void *ctx,
                           uint8_t *data,
                           size_t capacity,
                           size_t *length)
{
    (void)ctx;
    (void)data;
    (void)capacity;
    if (length != NULL) {
        *length = 0u;
    }
    return 0;
}

static int lorawan_rssi(void *ctx, int32_t *rssi_dbm)
{
    (void)ctx;
    if (rssi_dbm != NULL) {
        *rssi_dbm = -80;
    }
    return 0;
}

static int environment(void *ctx,
                       int32_t *temperature_centi_c,
                       int32_t *humidity_centi_pct,
                       int32_t *pressure_pa)
{
    (void)ctx;
    if (temperature_centi_c != NULL) {
        *temperature_centi_c = 2500;
    }
    if (humidity_centi_pct != NULL) {
        *humidity_centi_pct = 5000;
    }
    if (pressure_pa != NULL) {
        *pressure_pa = 101325;
    }
    return 0;
}

static int battery(void *ctx,
                   int32_t *battery_mv,
                   int32_t *battery_ma,
                   int32_t *soc_permille)
{
    (void)ctx;
    if (battery_mv != NULL) {
        *battery_mv = 6600;
    }
    if (battery_ma != NULL) {
        *battery_ma = 100;
    }
    if (soc_permille != NULL) {
        *soc_permille = 500;
    }
    return 0;
}

static int humidity_unavailable(void *ctx, int32_t *humidity_centi_pct)
{
    (void)ctx;
    if (humidity_centi_pct != NULL) {
        *humidity_centi_pct = -1;
    }
    return -1;
}

static bool disable_domain_drivers(void *ctx, node_power_domain_t domain)
{
    board_test_context_t *test = (board_test_context_t *)ctx;
    (void)domain;
    test->driver_disable_count++;
    return test->driver_disable_result;
}

static uint32_t millis_source(void *ctx)
{
    (void)ctx;
    return stm32_hal_mock_state.tick_ms;
}

static int arm_stop_wakeup(void *ctx, uint32_t sleep_ms)
{
    board_test_context_t *test = (board_test_context_t *)ctx;
    (void)sleep_ms;
    test->wake_count++;
    return test->wake_result;
}

static bool resume_after_stop(void *ctx)
{
    board_test_context_t *test = (board_test_context_t *)ctx;
    test->resume_count++;
    return test->resume_result;
}

static uint8_t pending_stop_sources;

static uint8_t read_stop_wake_sources(void *ctx)
{
    (void)ctx;
    assert(__get_PRIMASK() == 1u);
    return pending_stop_sources;
}

static bool finish_stop_wakeup(void *ctx)
{
    board_test_context_t *test = (board_test_context_t *)ctx;
    assert(__get_PRIMASK() == 0u);
    test->finish_wake_count++;
    pending_stop_sources = 0u;
    return test->finish_wake_result;
}

static void timer_wakeup_at_wfi(void)
{
    assert(__get_PRIMASK() == 1u);
    pending_stop_sources = STM32U073_STOP_WAKE_LPTIM;
}

static void usb_wakeup_at_wfi(void)
{
    assert(__get_PRIMASK() == 1u);
    pending_stop_sources = STM32U073_STOP_WAKE_USB;
}

static void both_wakeups_at_wfi(void)
{
    assert(__get_PRIMASK() == 1u);
    pending_stop_sources = STM32U073_STOP_WAKE_LPTIM | STM32U073_STOP_WAKE_USB;
}

static stm32u073_pin_t output_pin(GPIO_TypeDef *port,
                                  uint16_t pin,
                                  bool active_high)
{
    stm32u073_pin_t result = {0};
    result.port = port;
    result.pin = pin;
    result.valid = true;
    result.active_high = active_high;
    return result;
}

static stm32u073_pin_t input_pin(GPIO_TypeDef *port,
                                 uint16_t pin,
                                 bool active_high)
{
    return output_pin(port, pin, active_high);
}


static void fill_valid_board(stm32u073_board_t *board,
                             board_test_context_t *test)
{
    memset(board, 0, sizeof(*board));
    memset(test, 0, sizeof(*test));
    test->driver_disable_result = true;
    test->resume_result = true;

    board->i2c[NODE_I2C_1] = &i2c1;
    board->i2c[NODE_I2C_2] = &i2c2;
    board->spi[NODE_SPI_1] = &spi1;
    board->uart[NODE_UART_RAK3172] = &uart_rak;
    board->uart[NODE_UART_WS302] = &uart_ws302;
    board->uart[NODE_UART_SENSOR_2] = &uart_gas;
    board->uart[NODE_UART_DEBUG] = &uart_debug;
    board->debug_uart = &uart_debug;

    board->signal[NODE_SIGNAL_SENSOR_2_EN] =
        output_pin(GPIOB, GPIO_PIN_12, true);
    board->signal[NODE_SIGNAL_SENSOR_3_EN] =
        output_pin(GPIOB, GPIO_PIN_13, true);
    board->signal[NODE_SIGNAL_SENSOR_1_EN] =
        output_pin(GPIOB, GPIO_PIN_14, true);
    board->signal[NODE_SIGNAL_SPST_4_INH] =
        output_pin(GPIOB, GPIO_PIN_15, true);
    board->signal[NODE_SIGNAL_SPST_A] =
        output_pin(GPIOA, GPIO_PIN_15, true);
    board->signal[NODE_SIGNAL_SPST_B] =
        output_pin(GPIOA, GPIO_PIN_8, true);
    board->signal[NODE_SIGNAL_RS485_DE] =
        output_pin(GPIOB, GPIO_PIN_1, true);
    board->signal[NODE_SIGNAL_RS485_RE] =
        output_pin(GPIOB, GPIO_PIN_1, true);
    board->signal[NODE_SIGNAL_SENSOR_2_BUS_ISO] =
        output_pin(GPIOF, GPIO_PIN_0, false);
    board->signal[NODE_SIGNAL_SENSOR_3_BUS_ISO] =
        output_pin(GPIOF, GPIO_PIN_1, false);
    board->signal[NODE_SIGNAL_SENSOR_1_PG] =
        input_pin(GPIOB, GPIO_PIN_2, true);
    board->signal[NODE_SIGNAL_SENSOR_2_PG] =
        input_pin(GPIOB, GPIO_PIN_3, true);
    board->signal[NODE_SIGNAL_SENSOR_3_PG] =
        input_pin(GPIOC, GPIO_PIN_13, true);
    board->signal[NODE_SIGNAL_PMIC_CE] =
        output_pin(GPIOA, GPIO_PIN_10, false);
    board->signal[NODE_SIGNAL_PMIC_INT] =
        input_pin(GPIOB, GPIO_PIN_4, true);
    board->signal[NODE_SIGNAL_BMP585_INT] =
        input_pin(GPIOB, GPIO_PIN_5, true);

    board->domain_fully_isolated[NODE_DOMAIN_SENSOR_1] = true;
    board->domain_fully_isolated[NODE_DOMAIN_SENSOR_2] = true;
    board->domain_fully_isolated[NODE_DOMAIN_SENSOR_3] = true;

    board->nor_cs_valid = true;
    board->nor_cs_port = GPIOA;
    board->nor_cs_pin = GPIO_PIN_4;
    board->hal_timeout_ms = 20u;
    board->callback_ctx = test;
    board->peripheral_ctx = test;
    board->disable_domain_drivers = disable_domain_drivers;
    board->millis_source = millis_source;
    board->arm_stop_wakeup = arm_stop_wakeup;
    board->resume_after_stop = resume_after_stop;
    board->internal_flash_program = memory_program;
    board->internal_flash_read = memory_read;
    board->internal_flash_erase_page = memory_erase;
    board->nor_program = memory_program;
    board->nor_read = memory_read;
    board->nor_erase_sector = memory_erase;
    board->lorawan_join = lorawan_join;
    board->lorawan_send = lorawan_send;
    board->lorawan_receive = lorawan_receive;
    board->lorawan_get_rssi = lorawan_rssi;
    board->read_environment = environment;
    board->read_battery = battery;
    board->internal_flash_base = 0x0801C000u;
    board->internal_flash_page_size = 2048u;
    board->internal_flash_capacity = 16u * 1024u;
}

static void test_board_validation_and_safe_start(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);

    assert(stm32u073_board_validate(&board) == NODE_OK);
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_SET);
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_0 | GPIO_PIN_1) == GPIO_PIN_RESET);
    assert(!hal.gpio_write(hal.ctx, NODE_SIGNAL_PMIC_CE, false));
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET);
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET);
    assert(hal.ctx == &board);
    assert(hal.prepare_power_down != NULL);

    assert(hal.prepare_power_down(hal.ctx, NODE_DOMAIN_SENSOR_3));
    assert(hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_3_EN, true));
    assert(!hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_3_BUS_ISO, false));
    assert(HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_1) == GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    assert(hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_3_BUS_ISO, false));
    assert(HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_1) == GPIO_PIN_SET);
    assert(hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_3_BUS_ISO, true));
    assert(HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_1) == GPIO_PIN_RESET);
    assert(hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_3_EN, false));
    assert(hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_2_EN, true));
    assert(!hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_2_BUS_ISO, false));
    assert(!hal.gpio_write(hal.ctx, NODE_SIGNAL_SPST_4_INH, false));
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
    assert(hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_2_BUS_ISO, false));
    assert(HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_0) == GPIO_PIN_SET);
    assert(hal.gpio_write(hal.ctx, NODE_SIGNAL_SENSOR_2_BUS_ISO, true));
    assert(HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_0) == GPIO_PIN_RESET);
}

static void test_rak3172_failure_keeps_non_radio_hal_alive(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;

    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    board.lorawan_join = NULL;
    board.lorawan_send = NULL;
    board.lorawan_receive = NULL;
    board.lorawan_get_rssi = NULL;
    board.rak3172_adapter_enabled = true;
    rak3172_lorawan_config_set_cn470(&board.rak3172_config);
    board.rak3172_config.command_timeout_ms = 2u;

    /*
     * The UART mock returns no AT response, which represents the fitted
     * module rejecting or not answering the selected radio profile.
     */
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);
    assert(!board.rak3172_adapter_enabled);
    assert(hal.ctx == &board);
    assert(hal.i2c_probe != NULL);
    assert(hal.spi_transfer != NULL);
    assert(hal.uart_transfer != NULL);
    assert(hal.flash_read != NULL);
    assert(hal.prepare_power_down != NULL);
    assert(hal.lorawan_ctx == NULL);
    assert(hal.lorawan_join == NULL);
    assert(hal.lorawan_send == NULL);
    assert(hal.lorawan_receive == NULL);
    assert(hal.lorawan_get_rssi == NULL);
}

static void test_bmp585_fallback_is_not_masked_by_board_wrapper(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    int32_t humidity = 0;

    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    board.read_environment = NULL;
    board.read_humidity = humidity_unavailable;

    assert(stm32u073_board_init(&hal, &board) == NODE_OK);
    assert(hal.read_environment == NULL);
    assert(hal.read_humidity != NULL);
    assert(hal.read_humidity(hal.ctx, &humidity) == -1);
    assert(humidity == -1);
}

static uint32_t wind_millis(void *ctx)
{
    (void)ctx;
    return HAL_GetTick();
}

static void test_shared_rs485_and_uart_configuration(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    uint8_t tx[] = {0x01u, 0x02u};
    uint8_t rx[8] = {0};
    size_t rx_length = 0u;
    node_uart_config_t ws302 = {
        .baud = 9600u,
        .data_bits = 8u,
        .stop_bits = 1u,
        .parity = NODE_UART_PARITY_EVEN,
    };
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);
    assert(hal.uart_configure(hal.ctx, NODE_UART_WS302, &ws302) == 0);
    assert(uart_ws302.Init.WordLength == UART_WORDLENGTH_9B);
    assert(uart_ws302.Init.Parity == UART_PARITY_EVEN);
    assert(stm32_hal_mock_state.wind_uart_mode == GPIO_MODE_ANALOG);
    assert(stm32_hal_mock_state.wind_uart_pull == GPIO_NOPULL);
    assert(hal.rs485_transfer(hal.ctx, NODE_UART_WS302, tx, sizeof(tx),
                              rx, sizeof(rx), &rx_length, 10u) != 0);
    assert(stm32_hal_mock_state.uart_transmit_count == 0u);
    assert(!hal.gpio_write(hal.ctx, NODE_SIGNAL_RS485_DE, true));
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET);

    power_manager_t power;
    board.millis_source = wind_millis;
    power_manager_init(&power, &hal);
    assert(power_manager_prepare_sensor_1(&power) == NODE_ERR_TIMEOUT);
    assert(stm32_hal_mock_state.wind_uart_af_count == 0u);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
    uint32_t start = HAL_GetTick();
    assert(power_manager_prepare_sensor_1(&power) == NODE_OK);
    assert(stm32_hal_mock_state.wind_uart_af_count == 1u);
    assert(stm32_hal_mock_state.wind_uart_af_time >= start + 5u);
    assert(stm32_hal_mock_state.wind_uart_mode == GPIO_MODE_AF_PP);
    assert(stm32_hal_mock_state.wind_uart_pull == GPIO_NOPULL);
    uint32_t delays = stm32_hal_mock_state.delay_count;
    assert(hal.rs485_transfer(hal.ctx, NODE_UART_WS302, tx, sizeof(tx),
                              rx, sizeof(rx), &rx_length, 10u) == 0);
    assert(rx_length == 0u);
    assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET);
    assert(stm32_hal_mock_state.uart_transmit_count == 1u);
    assert(stm32_hal_mock_state.uart_abort_count == 1u);
    assert(stm32_hal_mock_state.last_uart_abort_handle == &uart_ws302);
    assert(stm32_hal_mock_state.delay_count == delays + 1u);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    assert(power_manager_release_sensor_1(&power) == NODE_OK);
    assert(stm32_hal_mock_state.wind_uart_mode == GPIO_MODE_ANALOG);
    assert(stm32_hal_mock_state.unsafe_wind_toggle_count == 0u);
}

static void test_wind_power_lost_during_frame(void)
{
    for (int during_tx = 0; during_tx <= 1; ++during_tx) {
        stm32u073_board_t board;
        board_test_context_t test;
        node_hal_t hal;
        power_manager_t power;
        uint8_t tx[] = {1u, 2u};
        uint8_t rx[8];
        size_t size = sizeof(rx);

        stm32_hal_mock_reset();
        fill_valid_board(&board, &test);
        board.millis_source = wind_millis;
        assert(stm32u073_board_init(&hal, &board) == NODE_OK);
        power_manager_init(&power, &hal);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
        assert(power_manager_prepare_sensor_1(&power) == NODE_OK);
        stm32_hal_mock_state.drop_wind_pg_on_tx = during_tx;
        stm32_hal_mock_state.drop_wind_pg_on_rx = !during_tx;
        stm32_hal_mock_state.receive_to_idle_length = 4u;
        assert(hal.rs485_transfer(hal.ctx, NODE_UART_WS302, tx, sizeof(tx),
                                  rx, sizeof(rx), &size, 10u) != 0);
        assert(size == 0u);
        assert(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET);
        assert(stm32_hal_mock_state.wind_uart_mode == GPIO_MODE_ANALOG);
        assert(stm32_hal_mock_state.wind_uart_pull == GPIO_NOPULL);
        assert(power_manager_release_sensor_1(&power) == NODE_OK);
        assert(stm32_hal_mock_state.unsafe_wind_toggle_count == 0u);
    }
}

static void test_sensor2_uart_cleanup_is_scoped(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    uint8_t tx[] = {0x01u};
    uint8_t rx[8] = {0};
    size_t rx_length = 0u;

    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);

    assert(hal.uart_transfer(hal.ctx, NODE_UART_SENSOR_2, tx, sizeof(tx),
                             rx, sizeof(rx), &rx_length, 10u) == 0);
    assert(stm32_hal_mock_state.uart_abort_count == 1u);
    assert(stm32_hal_mock_state.last_uart_abort_handle == &uart_gas);

    stm32_hal_mock_reset();
    uart_rak.gState = HAL_UART_STATE_READY;
    uart_rak.RxState = HAL_UART_STATE_READY;
    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, tx, sizeof(tx),
                             rx, sizeof(rx), &rx_length, 10u) == 0);
    assert(stm32_hal_mock_state.uart_abort_count == 0u);
    assert(stm32_hal_mock_state.uart_abort_transmit_count == 0u);
    assert(stm32_hal_mock_state.uart_receive_count == 0u);
    assert(stm32_hal_mock_state.uart_receive_it_count == 1u);
    assert(stm32_hal_mock_state.uart_receive_to_idle_count == 0u);

    stm32_hal_mock_reset();
    uart_rak.gState = HAL_UART_STATE_BUSY_TX;
    uart_rak.RxState = HAL_UART_STATE_BUSY_RX;
    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, tx, sizeof(tx),
                             rx, sizeof(rx), &rx_length, 10u) == 0);
    assert(stm32_hal_mock_state.uart_abort_count == 0u);
    assert(stm32_hal_mock_state.uart_abort_transmit_count == 1u);
    assert(stm32_hal_mock_state.last_uart_abort_transmit_handle == &uart_rak);
    assert(stm32_hal_mock_state.uart_receive_count == 0u);

    stm32_hal_mock_reset();
    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, tx, 0u,
                             rx, sizeof(rx), &rx_length, 10u) == 0);
    assert(stm32_hal_mock_state.uart_abort_count == 0u);
    assert(stm32_hal_mock_state.uart_abort_transmit_count == 0u);
    assert(stm32_hal_mock_state.uart_receive_count == 0u);
    assert(stm32_hal_mock_state.uart_receive_to_idle_count == 0u);
}

static void test_rak3172_uart_keeps_background_rx_armed(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    uint8_t rx[8] = {0};
    size_t rx_length = 0u;

    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    uart_rak.gState = HAL_UART_STATE_READY;
    uart_rak.RxState = HAL_UART_STATE_READY;
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);

    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, NULL, 0u,
                             rx, sizeof(rx), &rx_length, 2u) == 0);
    assert(rx_length == 0u);
    assert(stm32_hal_mock_state.uart_receive_it_count == 1u);
    assert(stm32_hal_mock_state.uart_receive_count == 0u);
    assert(uart_rak.RxState == HAL_UART_STATE_BUSY_RX);

    uart_rak.RxState = HAL_UART_STATE_READY;
    board.rak_rx_irq_byte = 0x11u;
    stm32u073_rak_rx_complete(&board);
    uart_rak.RxState = HAL_UART_STATE_READY;
    board.rak_rx_irq_byte = 0x22u;
    stm32u073_rak_rx_complete(&board);
    assert(stm32_hal_mock_state.uart_receive_it_count == 3u);
    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, NULL, 0u,
                             rx, sizeof(rx), &rx_length, 2u) == 0);
    assert(rx_length == 2u);
    assert(rx[0] == 0x11u && rx[1] == 0x22u);

    for (size_t index = 0u; index < STM32U073_RAK_RX_CAPACITY; ++index) {
        uart_rak.RxState = HAL_UART_STATE_READY;
        board.rak_rx_irq_byte = (uint8_t)index;
        stm32u073_rak_rx_complete(&board);
    }
    assert(board.rak_rx_overflow);
    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, NULL, 0u,
                             rx, sizeof(rx), &rx_length, 2u) == -1);
    assert(!board.rak_rx_overflow);
    assert(board.rak_rx_head == board.rak_rx_tail);

    uart_rak.RxState = HAL_UART_STATE_READY;
    stm32u073_rak_rx_error(&board);
    assert(board.rak_rx_armed);
    assert(board.rak_rx_error);
    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, NULL, 0u,
                             rx, sizeof(rx), &rx_length, 2u) == -1);
    assert(!board.rak_rx_error);
}

static void test_rak3172_post_send_stop_guard_and_rearm(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    uint8_t command[] = "AT+SEND=2:CAFE\r\n";
    size_t rx_length = 0u;

    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    uart_rak.gState = HAL_UART_STATE_READY;
    uart_rak.RxState = HAL_UART_STATE_READY;
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);

    assert(hal.uart_transfer(hal.ctx, NODE_UART_RAK3172, command,
                             sizeof(command) - 1u, NULL, 0u,
                             &rx_length, 2u) == 0);
    board.rak3172_adapter_enabled = true;
    uint32_t stop_count = stm32_hal_mock_state.stop2_count;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == stop_count);
    assert(stm32_hal_mock_state.delay_count == 1u);

    board.rak_rx_awake_until_ms = 0u;
    uart_rak.RxState = HAL_UART_STATE_READY;
    uint32_t arm_count = stm32_hal_mock_state.uart_receive_it_count;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == stop_count + 1u);
    assert(test.resume_count == 1u);
    assert(stm32_hal_mock_state.uart_receive_it_count == arm_count + 1u);
    assert(board.rak_rx_armed);
    assert(uart_rak.RxState == HAL_UART_STATE_BUSY_RX);
    assert(!stm32u073_board_stop_faulted(&board));
}

static void test_sensor2_uart_uses_fixed_length_receive_before_transmit(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    uint8_t tx[] = {0x01u, 0x03u, 0x00u, 0x00u};
    uint8_t rx[25] = {0};
    size_t rx_length = 0u;

    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    stm32_hal_mock_state.receive_to_idle_length = 25u;
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);

    assert(hal.uart_transfer(hal.ctx, NODE_UART_SENSOR_2, tx, sizeof(tx),
                             rx, sizeof(rx), &rx_length, 10u) == 0);
    assert(rx_length == 25u);
    assert(stm32_hal_mock_state.uart_receive_it_count == 1u);
    assert(stm32_hal_mock_state.uart_receive_to_idle_it_count == 0u);
    assert(stm32_hal_mock_state.uart_transmit_it_count == 1u);
    assert(stm32_hal_mock_state.uart_receive_arm_sequence <
           stm32_hal_mock_state.uart_transmit_start_sequence);
    assert(stm32_hal_mock_state.uart_irq_count > 0u);
}

static void test_debug_spi_and_power_down_barrier(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    uint8_t rx[4] = {0};
    size_t rx_length = 0u;
    uint8_t tx[] = {0xA5u, 0x5Au};
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);

    stm32u073_debug_rx_push(&board, 0x11u);
    stm32u073_debug_rx_push(&board, 0x22u);
    assert(hal.debug_read(hal.ctx, rx, sizeof(rx), &rx_length) == 0);
    assert(rx_length == 2u && rx[0] == 0x11u && rx[1] == 0x22u);

    assert(hal.spi_transfer(hal.ctx, NODE_SPI_1, tx, rx, sizeof(tx)) == 0);
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET);
    assert(stm32_hal_mock_state.spi_transfer_count == 1u);

    assert(hal.prepare_power_down(hal.ctx, NODE_DOMAIN_SENSOR_2));
    assert(test.driver_disable_count == 1u);
    test.driver_disable_result = false;
    assert(!hal.prepare_power_down(hal.ctx, NODE_DOMAIN_SENSOR_2));
    assert(test.driver_disable_count == 2u);
}

static void test_stop2_success_and_fault_latch(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);

    test.wake_result = 1;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == 0u);
    assert(stm32_hal_mock_state.delay_count == 1u);
    assert(stm32u073_board_stop_faulted(&board));

    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    test.wake_result = 0;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == 1u);
    assert(test.wake_count == 1u);
    assert(test.resume_count == 1u);
    assert(!stm32u073_board_stop_faulted(&board));

    test.resume_result = false;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32u073_board_stop_faulted(&board));
    uint32_t stop_count = stm32_hal_mock_state.stop2_count;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == stop_count);
    assert(stm32_hal_mock_state.delay_count == 1u);
}

static void test_stop2_external_wakeup(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    board.read_stop_wake_sources = read_stop_wake_sources;
    board.finish_stop_wakeup = finish_stop_wakeup;
    test.finish_wake_result = true;

    /* VBUS arrived after the main-loop check, before the final WFI guard. */
    pending_stop_sources = STM32U073_STOP_WAKE_USB;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == 0u);
    assert(test.finish_wake_count == 1u);
    assert(test.resume_count == 0u);
    assert(board.last_stop_wake_sources == STM32U073_STOP_WAKE_USB);
    assert(!stm32u073_board_stop_faulted(&board));

    stm32_hal_mock_state.on_stop2 = usb_wakeup_at_wfi;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == 1u);
    assert(test.finish_wake_count == 2u);
    assert(test.resume_count == 1u);
    assert(board.last_stop_wake_sources == STM32U073_STOP_WAKE_USB);
    assert(!stm32u073_board_stop_faulted(&board));

    stm32_hal_mock_state.on_stop2 = both_wakeups_at_wfi;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == 2u);
    assert(test.resume_count == 2u);
    assert(board.last_stop_wake_sources ==
           (STM32U073_STOP_WAKE_LPTIM | STM32U073_STOP_WAKE_USB));
    assert(!stm32u073_board_stop_faulted(&board));

    stm32_hal_mock_state.on_stop2 = timer_wakeup_at_wfi;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == 3u);
    assert(test.resume_count == 3u);
    assert(board.last_stop_wake_sources == STM32U073_STOP_WAKE_LPTIM);
    assert(!stm32u073_board_stop_faulted(&board));

    /* A timer write failure still latches a fault on a valid USB wake. */
    test.finish_wake_result = false;
    stm32_hal_mock_state.on_stop2 = usb_wakeup_at_wfi;
    stm32u073_board_enter_stop(&board, 25u);
    assert(stm32_hal_mock_state.stop2_count == 4u);
    assert(test.resume_count == 4u);
    assert(board.last_stop_wake_sources == STM32U073_STOP_WAKE_USB);
    assert(stm32u073_board_stop_faulted(&board));
    assert(stm32_hal_mock_state.resume_tick_count ==
           stm32_hal_mock_state.suspend_tick_count);
    assert(__get_PRIMASK() == 0u);
}

static void test_driver_disable_is_required(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    board.disable_domain_drivers = NULL;
    assert(stm32u073_board_validate(&board) == NODE_ERR_NOT_CONFIGURED);
    assert((board.validation_errors &
            STM32U073_BOARD_MISSING_DRIVER_DISABLE) != 0u);
}

static void test_sensor_3_irq_and_alias_are_rejected(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);

    board.signal[NODE_SIGNAL_SDP33_IRQ] = input_pin(GPIOB, GPIO_PIN_0, true);
    assert(stm32u073_board_validate(&board) == NODE_ERR_NOT_CONFIGURED);
    assert((board.validation_errors & STM32U073_BOARD_PIN_OWNERSHIP_CONFLICT) != 0u);

    fill_valid_board(&board, &test);
    board.signal[NODE_SIGNAL_SENSOR_3_BUS_ISO] = output_pin(GPIOB, GPIO_PIN_13, false);
    assert(stm32u073_board_validate(&board) == NODE_ERR_NOT_CONFIGURED);
    assert((board.validation_errors & STM32U073_BOARD_PIN_OWNERSHIP_CONFLICT) != 0u);
}

static int mock_pmic_probe(void *ctx, node_i2c_id_t bus, uint8_t address)
{
    (void)ctx;
    return bus == NODE_I2C_1 && address == BQ25798_I2C_ADDRESS ? 0 : -1;
}

static int mock_pmic_write(void *ctx, node_i2c_id_t bus, uint8_t address,
                           const uint8_t *data, size_t length)
{
    stm32u073_board_t *board = ctx;
    board_test_context_t *test = board->peripheral_ctx;
    if (mock_pmic_probe(ctx, bus, address) != 0) {
        return -1;
    }
    assert(length >= 2u && data[0] + length - 1u <= sizeof(test->pmic_registers));
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET);
    if (data[0] == BQ25798_REG_CHARGER_CONTROL_0) {
        assert((data[1] & 0x20u) == 0u);
    }
    memcpy(&test->pmic_registers[data[0]], &data[1], length - 1u);
    return 0;
}

static int mock_pmic_read(void *ctx, node_i2c_id_t bus, uint8_t address,
                          const uint8_t *tx, size_t tx_length,
                          uint8_t *rx, size_t rx_length)
{
    stm32u073_board_t *board = ctx;
    board_test_context_t *test = board->peripheral_ctx;
    if (mock_pmic_probe(ctx, bus, address) != 0) {
        return -1;
    }
    assert(tx_length == 1u && tx[0] + rx_length <= sizeof(test->pmic_registers));
    if (test->pmic_fail_profile_readback && tx[0] == BQ25798_REG_CHARGE_VOLTAGE) {
        return -1;
    }
    memcpy(rx, &test->pmic_registers[tx[0]], rx_length);
    return 0;
}

static void test_boot_and_reconfigure_with_pmic_charge_disabled(void)
{
    stm32u073_board_t board;
    board_test_context_t test;
    node_hal_t hal;
    stm32_hal_mock_reset();
    fill_valid_board(&board, &test);
    assert(stm32u073_board_init(&hal, &board) == NODE_OK);
    hal.i2c_probe = mock_pmic_probe;
    hal.i2c_write = mock_pmic_write;
    hal.i2c_write_read = mock_pmic_read;
    test.pmic_registers[BQ25798_REG_PART_INFORMATION] = BQ25798_PART_NUMBER;
    test.pmic_registers[BQ25798_REG_CHARGER_CONTROL_0] = 0xA2u;

    node_app_t app;
    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.initialized && app.pmic_present && app.pmic_configured);
    assert((app.error_flags & NODE_ERROR_PMIC_CONFIG) == 0u);
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET);
    assert((test.pmic_registers[BQ25798_REG_CHARGER_CONTROL_0] & 0x20u) == 0u);

    config.charge_voltage_mv = 7200u;
    test.pmic_fail_profile_readback = true;
    assert(node_app_apply_config(&app, &config) == NODE_ERR_IO);
    assert(!app.pmic_configured && app.config.charge_voltage_mv != 7200u);
    assert(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET);
    assert((test.pmic_registers[BQ25798_REG_CHARGER_CONTROL_0] & 0x20u) == 0u);

    test.pmic_fail_profile_readback = false;
    assert(node_app_apply_config(&app, &config) == NODE_OK);
    assert(app.pmic_configured && app.config.charge_voltage_mv == 7200u);
    assert((test.pmic_registers[BQ25798_REG_CHARGER_CONTROL_0] & 0x20u) == 0u);
}

int main(void)
{
    test_board_validation_and_safe_start();
    test_rak3172_failure_keeps_non_radio_hal_alive();
    test_bmp585_fallback_is_not_masked_by_board_wrapper();
    test_shared_rs485_and_uart_configuration();
    test_wind_power_lost_during_frame();
    test_sensor2_uart_cleanup_is_scoped();
    test_rak3172_uart_keeps_background_rx_armed();
    test_rak3172_post_send_stop_guard_and_rearm();
    test_sensor2_uart_uses_fixed_length_receive_before_transmit();
    test_debug_spi_and_power_down_barrier();
    test_stop2_success_and_fault_latch();
    test_stop2_external_wakeup();
    test_driver_disable_is_required();
    test_sensor_3_irq_and_alias_are_rejected();
    test_boot_and_reconfigure_with_pmic_charge_disabled();
    return 0;
}
