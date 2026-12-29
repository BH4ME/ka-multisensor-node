#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "sht40.h"

typedef struct {
    bool present;
    bool fail_write;
    bool fail_read;
    uint8_t response[6];
    uint8_t last_command;
    size_t write_count;
    size_t read_count;
    uint32_t last_delay_ms;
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

static int test_i2c_probe(void *context,
                          node_i2c_id_t bus,
                          uint8_t address)
{
    test_context_t *test = context;
    return test->present && bus == NODE_I2C_1 &&
                   address == SHT40_I2C_ADDRESS
               ? 0
               : -1;
}

static int test_i2c_write(void *context,
                          node_i2c_id_t bus,
                          uint8_t address,
                          const uint8_t *data,
                          size_t length)
{
    test_context_t *test = context;
    if (test->fail_write || bus != NODE_I2C_1 ||
        address != SHT40_I2C_ADDRESS || data == NULL || length != 1u) {
        return -1;
    }
    test->last_command = data[0];
    ++test->write_count;
    return 0;
}

static int test_i2c_read(void *context,
                         node_i2c_id_t bus,
                         uint8_t address,
                         uint8_t *data,
                         size_t length)
{
    test_context_t *test = context;
    if (test->fail_read || bus != NODE_I2C_1 ||
        address != SHT40_I2C_ADDRESS || data == NULL || length != 6u) {
        return -1;
    }
    memcpy(data, test->response, length);
    ++test->read_count;
    return 0;
}

static void test_delay(void *context, uint32_t delay_ms)
{
    test_context_t *test = context;
    test->last_delay_ms = delay_ms;
}

static node_hal_t make_test_hal(test_context_t *test)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = test;
    hal.i2c_probe = test_i2c_probe;
    hal.i2c_write = test_i2c_write;
    hal.i2c_read = test_i2c_read;
    hal.delay_ms = test_delay;
    return hal;
}

static void set_response(test_context_t *test,
                         uint16_t temperature_raw,
                         uint16_t humidity_raw)
{
    test->response[0] = (uint8_t)(temperature_raw >> 8u);
    test->response[1] = (uint8_t)temperature_raw;
    test->response[2] = crc8(test->response, 2u);
    test->response[3] = (uint8_t)(humidity_raw >> 8u);
    test->response[4] = (uint8_t)humidity_raw;
    test->response[5] = crc8(&test->response[3], 2u);
}

static void test_optional_device_absence(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);
    sht40_t sensor;
    assert(sht40_init(&sensor, &hal) == NODE_ERR_NOT_FOUND);
    assert(!sensor.initialized);
}

static void test_valid_measurement(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    context.present = true;
    set_response(&context, 0x6666u, 0x8000u);

    node_hal_t hal = make_test_hal(&context);
    sht40_t sensor;
    sht40_sample_t sample;
    assert(sht40_init(&sensor, &hal) == NODE_OK);
    assert(sensor.present);
    assert(sht40_read(&sensor, &sample) == NODE_OK);
    assert(sample.valid);
    assert(sample.temperature_centi_c >= 2499);
    assert(sample.temperature_centi_c <= 2501);
    assert(sample.humidity_centi_pct >= 5649);
    assert(sample.humidity_centi_pct <= 5651);
    assert(context.last_command == SHT40_MEASURE_HIGH_PRECISION);
    assert(context.write_count == 1u);
    assert(context.read_count == 1u);
    assert(context.last_delay_ms == SHT40_MEASURE_DELAY_MS);
}

static void test_crc_is_required(void)
{
    test_context_t context;
    memset(&context, 0, sizeof(context));
    context.present = true;
    set_response(&context, 0x6666u, 0x8000u);
    context.response[5] ^= 0x01u;

    node_hal_t hal = make_test_hal(&context);
    sht40_t sensor;
    sht40_sample_t sample;
    assert(sht40_init(&sensor, &hal) == NODE_OK);
    assert(sht40_read(&sensor, &sample) == NODE_ERR_CRC);
    assert(!sample.valid);
}

int main(void)
{
    test_optional_device_absence();
    test_valid_measurement();
    test_crc_is_required();
    return 0;
}
