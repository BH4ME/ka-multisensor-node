#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ws302_modbus.h"

typedef struct {
    bool called;
    bool direction_safe;
    bool configured;
    bool corrupt_response;
    node_uart_config_t uart_config;
} rs485_test_context_t;

static uint16_t crc16_modbus(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    for (size_t index = 0u; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 1u) != 0u
                      ? (uint16_t)((crc >> 1u) ^ 0xA001u)
                      : (uint16_t)(crc >> 1u);
        }
    }
    return crc;
}

static int test_rs485_transfer(void *context,
                               node_uart_id_t port,
                               const uint8_t *tx,
                               size_t tx_length,
                               uint8_t *rx,
                               size_t rx_capacity,
                               size_t *rx_length,
                               uint32_t timeout_ms)
{
    rs485_test_context_t *test = context;
    (void)timeout_ms;
    assert(port == NODE_UART_WS302);
    assert(tx != NULL);
    assert(tx_length == 8u);
    assert(rx != NULL);
    assert(rx_capacity >= 5u + WS302_MODBUS_REGISTER_COUNT * 2u);
    test->called = true;
    test->direction_safe = true;

    size_t register_count = ((size_t)tx[4] << 8u) | tx[5];
    assert(register_count >= 4u && register_count <= WS302_MODBUS_REGISTER_COUNT);
    size_t response_length = 5u + register_count * 2u;
    memset(rx, 0, response_length);
    rx[0] = tx[0];
    rx[1] = 0x03u;
    rx[2] = (uint8_t)(register_count * 2u);
    /* Status includes a valid true-direction flag, which needs a longer reply. */
    rx[3] = 0x08u;
    rx[4] = 0x02u;
    rx[6] = 123u;
    /* Speed 1.5 m/s is 0x3FC00000, sent as the words 0x0000 and 0x3FC0. */
    rx[9] = 0x3Fu;
    rx[10] = 0xC0u;
    uint16_t crc = crc16_modbus(rx, response_length - 2u);
    rx[response_length - 2u] = (uint8_t)crc;
    rx[response_length - 1u] = (uint8_t)(crc >> 8u);
    if (test->corrupt_response) {
        rx[response_length - 1u] ^= 1u;
    }
    *rx_length = response_length;
    return 0;
}

static int test_uart_configure(void *context,
                               node_uart_id_t port,
                               const node_uart_config_t *config)
{
    rs485_test_context_t *test = context;
    assert(port == NODE_UART_WS302);
    assert(config != NULL);
    test->configured = true;
    test->uart_config = *config;
    return 0;
}

int main(void)
{
    rs485_test_context_t context = {0};
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = &context;
    hal.uart_configure = test_uart_configure;
    hal.rs485_transfer = test_rs485_transfer;

    ws302_config_t config;
    ws302_config_set_defaults(&config);
    ws302_reading_t reading;
    assert(ws302_read(&hal, &config, &reading) == NODE_OK);
    assert(context.called);
    assert(context.direction_safe);
    assert(context.configured);
    assert(context.uart_config.baud == WS302_MODBUS_BAUD);
    assert(context.uart_config.data_bits == WS302_MODBUS_DATA_BITS);
    assert(context.uart_config.stop_bits == WS302_MODBUS_STOP_BITS);
    assert(context.uart_config.parity == NODE_UART_PARITY_EVEN);
    assert(reading.direction_deg == 123u);
    assert(reading.relative_valid && reading.relative_speed_mps == 1.5f);
    assert(reading.true_direction_valid);

    config.register_count = 4u;
    assert(ws302_read(&hal, &config, &reading) == NODE_OK);
    assert(reading.relative_valid && reading.relative_speed_mps == 1.5f);
    assert(!reading.true_direction_valid);

    reading.direction_deg = 321u;
    context.corrupt_response = true;
    assert(ws302_read(&hal, &config, &reading) == NODE_ERR_CRC);
    assert(reading.direction_deg == 321u);
    return 0;
}
