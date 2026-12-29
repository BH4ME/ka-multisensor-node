#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "gas_module.h"

typedef enum {
    GAS_RESPONSE_NORMAL = 0,
    GAS_RESPONSE_BAD_CRC,
    GAS_RESPONSE_BAD_LENGTH,
    GAS_RESPONSE_EXCEPTION,
    GAS_RESPONSE_BAD_FUNCTION
} gas_response_mode_t;

typedef struct {
    node_signal_t signal;
    bool level;
} gas_event_t;

typedef struct {
    bool gpio_level[NODE_SIGNAL_COUNT];
    gas_event_t events[128];
    size_t event_count;
    bool uart_configured;
    node_uart_config_t uart_config;
    gas_response_mode_t response_mode;
    uint16_t format;
    uint8_t gas_type;
    uint8_t status;
    bool gpio_write_fail;
    node_signal_t gpio_write_fail_signal;
} gas_test_context_t;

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

static bool test_gpio_write(void *context, node_signal_t signal, bool level)
{
    gas_test_context_t *test = context;
    if (test->event_count < sizeof(test->events) / sizeof(test->events[0])) {
        test->events[test->event_count++] = (gas_event_t){signal, level};
    }
    if (test->gpio_write_fail && signal == test->gpio_write_fail_signal) {
        return false;
    }
    test->gpio_level[signal] = level;
    return true;
}

static void test_delay(void *context, uint32_t delay_ms)
{
    (void)context;
    (void)delay_ms;
}

static int test_uart_configure(void *context,
                               node_uart_id_t port,
                               const node_uart_config_t *config)
{
    gas_test_context_t *test = context;
    assert(port == NODE_UART_SENSOR_2);
    assert(config != NULL);
    test->uart_configured = true;
    test->uart_config = *config;
    return 0;
}

static void encode_registers(uint8_t *rx,
                             uint16_t format,
                             uint8_t gas_type,
                             uint8_t status)
{
    uint16_t registers[HUASHENKE_MODBUS_REGISTER_COUNT] = {
        format,
        500u,
        100u,
        1000u,
        5000u,
        status,
        0x1234u,
        750u,
        (uint16_t)gas_type << 8u,
        455u
    };

    rx[0] = HUASHENKE_MODBUS_ADDRESS;
    rx[1] = HUASHENKE_MODBUS_FUNCTION_READ_HOLDING;
    rx[2] = HUASHENKE_MODBUS_REGISTER_COUNT * 2u;
    for (size_t index = 0u; index < HUASHENKE_MODBUS_REGISTER_COUNT; ++index) {
        rx[3u + index * 2u] = (uint8_t)(registers[index] >> 8u);
        rx[4u + index * 2u] = (uint8_t)registers[index];
    }
}

static int test_uart_transfer(void *context,
                              node_uart_id_t port,
                              const uint8_t *tx,
                              size_t tx_length,
                              uint8_t *rx,
                              size_t rx_capacity,
                              size_t *rx_length,
                              uint32_t timeout_ms)
{
    gas_test_context_t *test = context;
    assert(port == NODE_UART_SENSOR_2);
    assert(tx_length == HUASHENKE_MODBUS_REQUEST_BYTES);
    assert(rx_capacity >= HUASHENKE_MODBUS_RESPONSE_BYTES);
    assert(timeout_ms > 0u);
    assert(memcmp(tx, (const uint8_t[]){0x01u, 0x03u, 0x00u, 0x00u,
                                        0x00u, 0x0Au, 0xC5u, 0xCDu},
                  HUASHENKE_MODBUS_REQUEST_BYTES) == 0);

    memset(rx, 0, rx_capacity);
    if (test->response_mode == GAS_RESPONSE_EXCEPTION) {
        rx[0] = HUASHENKE_MODBUS_ADDRESS;
        rx[1] = (uint8_t)(HUASHENKE_MODBUS_FUNCTION_READ_HOLDING | 0x80u);
        rx[2] = 0x02u;
        *rx_length = 5u;
    } else {
        *rx_length = HUASHENKE_MODBUS_RESPONSE_BYTES;
        encode_registers(rx, test->format, test->gas_type, test->status);
        if (test->response_mode == GAS_RESPONSE_BAD_FUNCTION) {
            rx[1] = 0x04u;
        } else if (test->response_mode == GAS_RESPONSE_BAD_LENGTH) {
            *rx_length = HUASHENKE_MODBUS_RESPONSE_BYTES - 1u;
        }
    }

    uint16_t crc = crc16_modbus(rx, *rx_length - 2u);
    rx[*rx_length - 2u] = (uint8_t)crc;
    rx[*rx_length - 1u] = (uint8_t)(crc >> 8u);
    if (test->response_mode == GAS_RESPONSE_BAD_CRC) {
        rx[*rx_length - 1u] ^= 0xFFu;
    }
    return 0;
}

static size_t first_event_from(const gas_test_context_t *context,
                               size_t start,
                               node_signal_t signal,
                               bool level)
{
    for (size_t index = start; index < context->event_count; ++index) {
        if (context->events[index].signal == signal &&
            context->events[index].level == level) {
            return index;
        }
    }
    return sizeof(context->events) / sizeof(context->events[0]);
}

static uint8_t expected_type_for_id(node_gas_id_t gas_id)
{
    switch (gas_id) {
    case NODE_GAS_CO:
        return HUASHENKE_GAS_TYPE_CO;
    case NODE_GAS_NO2:
        return HUASHENKE_GAS_TYPE_NO2;
    case NODE_GAS_SO2:
        return HUASHENKE_GAS_TYPE_SO2;
    case NODE_GAS_EXTRA:
        return HUASHENKE_GAS_TYPE_EXTRA;
    default:
        return 0u;
    }
}

static void test_all_gas_ids_share_huashenke_contract(void)
{
    static const bool expected_a[] = {false, false, true, true};
    static const bool expected_b[] = {false, true, false, true};

    for (node_gas_id_t gas_id = NODE_GAS_CO;
         gas_id < NODE_GAS_COUNT;
         ++gas_id) {
        gas_test_context_t context = {0};
        node_hal_t hal;
        memset(&hal, 0, sizeof(hal));
        hal.ctx = &context;
        hal.gpio_write = test_gpio_write;
        hal.delay_ms = test_delay;
        hal.uart_configure = test_uart_configure;
        hal.uart_transfer = test_uart_transfer;

        gas_module_config_t config;
        gas_module_config_set_huashenke_defaults(&config, gas_id);
        assert(config.gas_id == gas_id);
        assert(config.protocol == NODE_GAS_PROTOCOL_MODBUS_RTU);
        assert(config.validated_from_manual);
        assert(config.uart_channel == (uint8_t)gas_id);
        assert(config.slave_address == HUASHENKE_MODBUS_ADDRESS);
        assert(config.register_address == HUASHENKE_MODBUS_REGISTER_START);
        assert(config.register_count == HUASHENKE_MODBUS_REGISTER_COUNT);

        context.format = 0x0800u;
        context.gas_type = expected_type_for_id(gas_id);
        context.status = HUASHENKE_STATUS_NORMAL;

        assert(gas_module_select_raw(&hal, gas_id) == NODE_OK);
        assert(context.gpio_level[NODE_SIGNAL_SPST_4_INH]);
        assert(context.gpio_level[NODE_SIGNAL_SPST_A] == expected_a[gas_id]);
        assert(context.gpio_level[NODE_SIGNAL_SPST_B] == expected_b[gas_id]);
        assert(gas_module_release_raw(&hal) == NODE_OK);

        gas_module_reading_t reading;
        assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_OK);
        assert(reading.valid);
        assert(reading.gas_id == (uint8_t)gas_id);
        assert(reading.gas_type == expected_type_for_id(gas_id));
        assert(reading.concentration_ppm > 4.99f &&
               reading.concentration_ppm < 5.01f);

        if (gas_id != NODE_GAS_EXTRA) {
            context.gas_type = expected_type_for_id(gas_id) ==
                                       HUASHENKE_GAS_TYPE_CO
                                   ? HUASHENKE_GAS_TYPE_NO2
                                   : HUASHENKE_GAS_TYPE_CO;
            assert(gas_module_poll_raw(&hal, &config, &reading) ==
                   NODE_ERR_IO);
            assert(!reading.valid);
        } else {
            context.gas_type = HUASHENKE_GAS_TYPE_CO;
            assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_OK);
            assert(reading.valid);
        }
    }
}

static void test_four_channel_selection_and_power_order(void)
{
    const node_gas_id_t gas_ids[] = {
        NODE_GAS_CO, NODE_GAS_NO2, NODE_GAS_SO2, NODE_GAS_EXTRA
    };
    for (size_t index = 0u; index < sizeof(gas_ids) / sizeof(gas_ids[0]);
         ++index) {
        gas_test_context_t context = {0};
        node_hal_t hal;
        memset(&hal, 0, sizeof(hal));
        hal.ctx = &context;
        hal.gpio_write = test_gpio_write;
        hal.delay_ms = test_delay;

        size_t start = context.event_count;
        assert(gas_module_select_raw(&hal, gas_ids[index]) == NODE_OK);
        assert(context.gpio_level[NODE_SIGNAL_SPST_4_INH]);
        static const bool expected_a[] = {false, false, true, true};
        static const bool expected_b[] = {false, true, false, true};
        assert(context.gpio_level[NODE_SIGNAL_SPST_A] ==
               expected_a[index]);
        assert(context.gpio_level[NODE_SIGNAL_SPST_B] ==
               expected_b[index]);

        size_t inhibit_on =
            first_event_from(&context, start, NODE_SIGNAL_SPST_4_INH, true);
        assert(inhibit_on < sizeof(context.events) / sizeof(context.events[0]));
        for (size_t event = start; event < context.event_count; ++event) {
            if (context.events[event].signal == NODE_SIGNAL_SPST_A ||
                context.events[event].signal == NODE_SIGNAL_SPST_B) {
                assert(inhibit_on < event);
            }
        }
    }

    gas_test_context_t context = {0};
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = &context;
    hal.gpio_write = test_gpio_write;
    hal.delay_ms = test_delay;
    assert(gas_module_select_raw(&hal, NODE_GAS_NO2) == NODE_OK);
    test_gpio_write(&context, NODE_SIGNAL_SENSOR_2_EN, true);
    test_gpio_write(&context, NODE_SIGNAL_SENSOR_2_PG, true);
    test_gpio_write(&context, NODE_SIGNAL_SENSOR_2_BUS_ISO, false);
    assert(gas_module_release_raw(&hal) == NODE_OK);

    size_t inhibit_on =
        first_event_from(&context, 0u, NODE_SIGNAL_SPST_4_INH, true);
    size_t channel_a =
        first_event_from(&context, 0u, NODE_SIGNAL_SPST_A, false);
    size_t channel_b =
        first_event_from(&context, 0u, NODE_SIGNAL_SPST_B, true);
    size_t power_on =
        first_event_from(&context, 0u, NODE_SIGNAL_SENSOR_2_EN, true);
    size_t pg =
        first_event_from(&context, 0u, NODE_SIGNAL_SENSOR_2_PG, true);
    size_t bus_release =
        first_event_from(&context, 0u, NODE_SIGNAL_SENSOR_2_BUS_ISO, false);
    size_t inhibit_release =
        first_event_from(&context, 0u, NODE_SIGNAL_SPST_4_INH, false);
    assert(inhibit_on < channel_a);
    assert(inhibit_on < channel_b);
    assert(channel_a < power_on);
    assert(channel_b < power_on);
    assert(power_on < pg);
    assert(pg < bus_release);
    assert(bus_release < inhibit_release);
}

int main(void)
{
    test_four_channel_selection_and_power_order();
    test_all_gas_ids_share_huashenke_contract();

    gas_test_context_t context = {0};
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = &context;
    hal.gpio_write = test_gpio_write;
    hal.delay_ms = test_delay;
    hal.uart_configure = test_uart_configure;
    hal.uart_transfer = test_uart_transfer;

    gas_module_config_t config;
    gas_module_config_set_huashenke_defaults(&config, NODE_GAS_NO2);
    context.format = 0x0800u;
    context.gas_type = HUASHENKE_GAS_TYPE_NO2;
    context.status = HUASHENKE_STATUS_NORMAL;

    /*
     * Channel and power sequencing belong to the application/power manager.
     * The driver is called only after the selected channel is powered and
     * must leave U15 inhibited again when the transaction ends.
     */
    assert(gas_module_select_raw(&hal, NODE_GAS_NO2) == NODE_OK);
    assert(context.gpio_level[NODE_SIGNAL_SPST_4_INH]);
    assert(!context.gpio_level[NODE_SIGNAL_SPST_A]);
    assert(context.gpio_level[NODE_SIGNAL_SPST_B]);
    assert(gas_module_release_raw(&hal) == NODE_OK);
    assert(!context.gpio_level[NODE_SIGNAL_SPST_4_INH]);

    gas_module_reading_t reading;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_OK);
    assert(context.uart_configured);
    assert(context.uart_config.baud == HUASHENKE_MODBUS_BAUD);
    assert(context.uart_config.data_bits == 8u);
    assert(context.uart_config.stop_bits == 1u);
    assert(context.uart_config.parity == NODE_UART_PARITY_NONE);
    assert(context.gpio_level[NODE_SIGNAL_SPST_4_INH]);
    assert(!context.gpio_level[NODE_SIGNAL_SPST_A]);
    assert(!context.gpio_level[NODE_SIGNAL_SPST_B]);
    assert(reading.gas_id == NODE_GAS_NO2);
    assert(reading.unit_code == HUASHENKE_UNIT_PPM);
    assert(reading.decimal_places == 2u);
    assert(reading.concentration_raw == 500u);
    assert(reading.concentration > 4.99f && reading.concentration < 5.01f);
    assert(reading.concentration_ppm > 4.99f &&
           reading.concentration_ppm < 5.01f);
    assert(reading.status == HUASHENKE_STATUS_NORMAL);
    assert(reading.valid);
    assert(reading.temperature_c > 24.9f && reading.temperature_c < 25.1f);
    assert(reading.humidity_pct > 45.4f && reading.humidity_pct < 45.6f);

    context.response_mode = GAS_RESPONSE_BAD_CRC;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_CRC);
    assert(context.gpio_level[NODE_SIGNAL_SPST_4_INH]);

    context.response_mode = GAS_RESPONSE_BAD_LENGTH;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_IO);

    context.response_mode = GAS_RESPONSE_EXCEPTION;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_IO);

    context.response_mode = GAS_RESPONSE_BAD_FUNCTION;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_IO);

    context.response_mode = GAS_RESPONSE_NORMAL;
    context.gas_type = HUASHENKE_GAS_TYPE_CO;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_IO);

    context.gas_type = HUASHENKE_GAS_TYPE_NO2;
    context.format = 0x2800u;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_STATE);
    assert(!reading.valid);

    context.format = 0x0800u;
    context.status = HUASHENKE_STATUS_PREHEAT;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_STATE);
    assert(!reading.valid);

    context.status = HUASHENKE_STATUS_SENSOR_FAULT;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_STATE);
    assert(!reading.valid);

    context.status = HUASHENKE_STATUS_LOW_ALARM;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_STATE);
    assert(!reading.valid);

    gas_module_config_set_unconfirmed(&config, NODE_GAS_NO2);
    context.gpio_write_fail = true;
    context.gpio_write_fail_signal = NODE_SIGNAL_SPST_4_INH;
    assert(gas_module_poll_raw(&hal, &config, &reading) == NODE_ERR_IO);

    gas_module_config_set_huashenke_defaults(&config, NODE_GAS_CO);
    assert(config.warmup_ms == HUASHENKE_MIN_WARMUP_MS);
    return 0;
}
