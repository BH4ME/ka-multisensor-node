#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "sps30.h"

enum {
    TEST_SPS30_POWER_ON_SETTLE_MS = 100u,
    TEST_SPS30_START_STOP_DELAY_MS = 20u,
    TEST_SPS30_FLOAT_COUNT = 10,
    TEST_SPS30_RESPONSE_BYTES = TEST_SPS30_FLOAT_COUNT * 6,
    TEST_SPS30_READY_RESPONSE_BYTES = 3,
    TEST_SPS30_MAX_TRANSACTIONS = 32
};

typedef struct {
    uint8_t response[TEST_SPS30_RESPONSE_BYTES];
    bool ready_values[TEST_SPS30_MAX_TRANSACTIONS];
    size_t ready_count;
    size_t ready_index;
    uint8_t writes[TEST_SPS30_MAX_TRANSACTIONS][8];
    size_t write_lengths[TEST_SPS30_MAX_TRANSACTIONS];
    size_t write_count;
    uint8_t read_commands[TEST_SPS30_MAX_TRANSACTIONS][2];
    size_t read_lengths[TEST_SPS30_MAX_TRANSACTIONS];
    size_t read_count;
    uint32_t delayed_ms;
} test_context_t;

static uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0xFFu;
    for (size_t index = 0u; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x80u) != 0u
                      ? (uint8_t)((crc << 1u) ^ 0x31u)
                      : (uint8_t)(crc << 1u);
        }
    }
    return crc;
}

static int test_i2c_write(void *context,
                          node_i2c_id_t bus,
                          uint8_t address,
                          const uint8_t *data,
                          size_t length)
{
    test_context_t *test = context;
    assert(test != NULL);
    assert(bus == NODE_I2C_2);
    assert(address == SPS30_I2C_ADDRESS);
    assert(data != NULL);
    assert(length <= sizeof(test->writes[0]));
    assert(test->write_count < TEST_SPS30_MAX_TRANSACTIONS);
    if (test->write_count == 0u) {
        assert(test->delayed_ms == TEST_SPS30_POWER_ON_SETTLE_MS);
    }
    memcpy(test->writes[test->write_count], data, length);
    test->write_lengths[test->write_count] = length;
    ++test->write_count;
    return 0;
}

static int test_i2c_write_read(void *context,
                               node_i2c_id_t bus,
                               uint8_t address,
                               const uint8_t *tx,
                               size_t tx_length,
                               uint8_t *rx,
                               size_t rx_length)
{
    test_context_t *test = context;
    assert(test != NULL);
    assert(bus == NODE_I2C_2);
    assert(address == SPS30_I2C_ADDRESS);
    assert(tx != NULL);
    assert(tx_length == 2u);
    assert(rx != NULL);
    assert(test->read_count < TEST_SPS30_MAX_TRANSACTIONS);
    memcpy(test->read_commands[test->read_count], tx, 2u);
    test->read_lengths[test->read_count] = rx_length;
    ++test->read_count;

    if (tx[0] == 0x02u && tx[1] == 0x02u) {
        assert(rx_length == TEST_SPS30_READY_RESPONSE_BYTES);
        bool ready = test->ready_count == 0u
                         ? true
                         : test->ready_values[test->ready_index < test->ready_count
                                                   ? test->ready_index
                                                   : test->ready_count - 1u];
        if (test->ready_index < test->ready_count) {
            ++test->ready_index;
        }
        rx[0] = 0x00u;
        rx[1] = ready ? 0x01u : 0x00u;
        rx[2] = crc8(rx, 2u);
        return 0;
    }

    assert(tx[0] == 0x03u);
    assert(tx[1] == 0x00u);
    assert(rx_length == TEST_SPS30_RESPONSE_BYTES);
    memcpy(rx, test->response, sizeof(test->response));
    return 0;
}

static void test_delay_ms(void *context, uint32_t delay_ms)
{
    test_context_t *test = context;
    assert(test != NULL);
    test->delayed_ms += delay_ms;
}

static void set_float_response(uint8_t *response,
                               size_t index,
                               uint32_t bits)
{
    size_t offset = index * 6u;
    response[offset] = (uint8_t)(bits >> 24u);
    response[offset + 1u] = (uint8_t)(bits >> 16u);
    response[offset + 2u] = crc8(&response[offset], 2u);
    response[offset + 3u] = (uint8_t)(bits >> 8u);
    response[offset + 4u] = (uint8_t)bits;
    response[offset + 5u] = crc8(&response[offset + 3u], 2u);
}

static void set_valid_response(test_context_t *test)
{
    memset(test->response, 0, sizeof(test->response));
    for (size_t index = 0u; index < TEST_SPS30_FLOAT_COUNT; ++index) {
        set_float_response(test->response, index,
                           0x3F800000u + ((uint32_t)index << 23u));
    }
    /* Keep the four values under test easy to recognize: 1, 2, 3, 4. */
    set_float_response(test->response, 0u, 0x3F800000u);
    set_float_response(test->response, 1u, 0x40000000u);
    set_float_response(test->response, 2u, 0x40400000u);
    set_float_response(test->response, 3u, 0x40800000u);
}

static node_hal_t make_test_hal(test_context_t *test)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = test;
    hal.delay_ms = test_delay_ms;
    hal.i2c_write = test_i2c_write;
    hal.i2c_write_read = test_i2c_write_read;
    return hal;
}

static void start_sensor(test_context_t *test,
                         node_hal_t *hal,
                         sps30_t *sensor)
{
    set_valid_response(test);
    test->ready_values[0] = true;
    test->ready_count = 1u;
    assert(sps30_init(sensor, hal) == NODE_OK);
    assert(sps30_start(sensor) == NODE_OK);
    assert(test->write_count == 1u);
    assert(test->write_lengths[0] == 5u);
    assert(test->writes[0][0] == 0x00u);
    assert(test->writes[0][1] == 0x10u);
    assert(test->writes[0][2] == 0x03u);
    assert(test->writes[0][3] == 0x00u);
    assert(test->writes[0][4] == 0xACu);
    assert(test->delayed_ms == TEST_SPS30_POWER_ON_SETTLE_MS +
                                  TEST_SPS30_START_STOP_DELAY_MS);
}

static void test_valid_measurement_uses_full_protocol(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);
    sps30_t sensor;
    sps30_measurement_t measurement;

    start_sensor(&context, &hal, &sensor);
    assert(sps30_read(&sensor, &measurement) == NODE_OK);
    assert(measurement.valid);
    assert(measurement.pm1_0_ug_m3 == 1.0f);
    assert(measurement.pm2_5_ug_m3 == 2.0f);
    assert(measurement.pm4_0_ug_m3 == 3.0f);
    assert(measurement.pm10_ug_m3 == 4.0f);
    assert(context.read_count == 2u);
    assert(context.read_commands[0][0] == 0x02u);
    assert(context.read_commands[0][1] == 0x02u);
    assert(context.read_lengths[0] == 3u);
    assert(context.read_commands[1][0] == 0x03u);
    assert(context.read_commands[1][1] == 0x00u);
    assert(context.read_lengths[1] == TEST_SPS30_RESPONSE_BYTES);
}

static void test_data_ready_is_polled(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    context.ready_values[0] = false;
    context.ready_values[1] = true;
    context.ready_count = 2u;
    node_hal_t hal = make_test_hal(&context);
    sps30_t sensor;
    sps30_measurement_t measurement;

    set_valid_response(&context);
    assert(sps30_init(&sensor, &hal) == NODE_OK);
    assert(sps30_start(&sensor) == NODE_OK);
    assert(sps30_read(&sensor, &measurement) == NODE_OK);
    assert(context.read_count == 3u);
    assert(context.delayed_ms > 0u);
}

static void test_data_ready_timeout_does_not_read_measurement(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    context.ready_values[0] = false;
    context.ready_count = 1u;
    node_hal_t hal = make_test_hal(&context);
    sps30_t sensor;
    sps30_measurement_t measurement;

    set_valid_response(&context);
    assert(sps30_init(&sensor, &hal) == NODE_OK);
    assert(sps30_start(&sensor) == NODE_OK);
    assert(sps30_read(&sensor, &measurement) == NODE_ERR_TIMEOUT);
    assert(context.read_count > 0u);
    assert(context.read_commands[context.read_count - 1u][0] == 0x02u);
    assert(context.read_commands[context.read_count - 1u][1] == 0x02u);
}

static void test_every_measurement_word_crc_is_required(void)
{
    for (size_t word = 0u; word < TEST_SPS30_FLOAT_COUNT * 2u; ++word) {
        test_context_t context;
        memset(&context, 0, sizeof(context));
        context.ready_values[0] = true;
        context.ready_count = 1u;
        set_valid_response(&context);
        context.response[word / 2u * 6u + (word % 2u == 0u ? 2u : 5u)] ^= 0x01u;
        node_hal_t hal = make_test_hal(&context);
        sps30_t sensor;
        sps30_measurement_t measurement;

        assert(sps30_init(&sensor, &hal) == NODE_OK);
        assert(sps30_start(&sensor) == NODE_OK);
        memset(&measurement, 0, sizeof(measurement));
        assert(sps30_read(&sensor, &measurement) == NODE_ERR_CRC);
        assert(!measurement.valid);
    }
}

int main(void)
{
    test_valid_measurement_uses_full_protocol();
    test_data_ready_is_polled();
    test_data_ready_timeout_does_not_read_measurement();
    test_every_measurement_word_crc_is_required();
    return 0;
}
