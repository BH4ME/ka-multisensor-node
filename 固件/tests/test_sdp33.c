#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "sdp33.h"

enum {
    TEST_SDP33_POWER_ON_SETTLE_MS = 100u,
    TEST_SDP33_START_SETTLE_MS = 10u,
    TEST_SDP33_STOP_SETTLE_MS = 1u,
    TEST_SDP33_RESPONSE_BYTES = 9u,
    TEST_SDP33_MAX_WRITES = 4u
};

typedef struct {
    uint8_t writes[TEST_SDP33_MAX_WRITES][2];
    size_t write_lengths[TEST_SDP33_MAX_WRITES];
    size_t write_count;
    size_t read_count;
    bool corrupt_scale_crc;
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
    assert(address == SDP33_I2C_ADDRESS);
    assert(data != NULL);
    assert(length == 2u);
    assert(test->write_count < TEST_SDP33_MAX_WRITES);
    if (test->write_count == 0u) {
        /* The first bus transaction must follow rail stabilization. */
        assert(test->delayed_ms == TEST_SDP33_POWER_ON_SETTLE_MS);
        assert(data[0] == 0x36u);
        assert(data[1] == 0x15u);
    } else if (test->write_count == 1u) {
        assert(data[0] == 0x3Fu);
        assert(data[1] == 0xF9u);
    }
    memcpy(test->writes[test->write_count], data, length);
    test->write_lengths[test->write_count] = length;
    ++test->write_count;
    return 0;
}

static int test_i2c_read(void *context,
                         node_i2c_id_t bus,
                         uint8_t address,
                         uint8_t *rx,
                         size_t rx_length)
{
    test_context_t *test = context;
    assert(test != NULL);
    assert(bus == NODE_I2C_2);
    assert(address == SDP33_I2C_ADDRESS);
    assert(rx != NULL);
    assert(rx_length == TEST_SDP33_RESPONSE_BYTES);

    /* Pressure = 50 Pa, temperature = 25 C, scale factor = 120. */
    rx[0] = 0x17u;
    rx[1] = 0x70u;
    rx[2] = crc8(rx, 2u);
    rx[3] = 0x13u;
    rx[4] = 0x88u;
    rx[5] = crc8(&rx[3], 2u);
    rx[6] = 0x00u;
    rx[7] = 0x78u;
    rx[8] = crc8(&rx[6], 2u);
    if (test->corrupt_scale_crc) {
        rx[8] ^= 0x01u;
    }
    ++test->read_count;
    return 0;
}

static void test_delay_ms(void *context, uint32_t delay_ms)
{
    test_context_t *test = context;
    assert(test != NULL);
    test->delayed_ms += delay_ms;
}

static node_hal_t make_test_hal(test_context_t *test)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = test;
    hal.delay_ms = test_delay_ms;
    hal.i2c_write = test_i2c_write;
    hal.i2c_read = test_i2c_read;
    return hal;
}

static void test_start_read_stop_sequence(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);
    sdp33_t sensor;
    sdp33_measurement_t measurement;

    assert(sdp33_init(&sensor, &hal) == NODE_OK);
    assert(sdp33_start(&sensor) == NODE_OK);
    assert(sensor.measuring);
    assert(context.write_count == 1u);
    assert(context.delayed_ms == TEST_SDP33_POWER_ON_SETTLE_MS +
                                    TEST_SDP33_START_SETTLE_MS);

    assert(sdp33_read(&sensor, &measurement) == NODE_OK);
    assert(measurement.valid);
    assert(measurement.differential_pressure_pa > 49.9f);
    assert(measurement.differential_pressure_pa < 50.1f);
    assert(measurement.temperature_c > 24.9f);
    assert(measurement.temperature_c < 25.1f);
    assert(context.read_count == 1u);

    assert(sdp33_stop(&sensor) == NODE_OK);
    assert(!sensor.measuring);
    assert(context.write_count == 2u);
    assert(context.write_lengths[1] == 2u);
    assert(context.writes[1][0] == 0x3Fu);
    assert(context.writes[1][1] == 0xF9u);
    assert(context.delayed_ms == TEST_SDP33_POWER_ON_SETTLE_MS +
                                    TEST_SDP33_START_SETTLE_MS +
                                    TEST_SDP33_STOP_SETTLE_MS);
}

static void test_rejects_invalid_scale_factor_crc(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    context.corrupt_scale_crc = true;
    node_hal_t hal = make_test_hal(&context);
    sdp33_t sensor;
    sdp33_measurement_t measurement;

    assert(sdp33_init(&sensor, &hal) == NODE_OK);
    assert(sdp33_start(&sensor) == NODE_OK);
    assert(sdp33_read(&sensor, &measurement) == NODE_ERR_CRC);
}

int main(void)
{
    test_start_read_stop_sequence();
    test_rejects_invalid_scale_factor_crc();
    return 0;
}
