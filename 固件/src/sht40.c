#include "sht40.h"

#include <string.h>

static uint8_t sht40_crc8(const uint8_t *data, size_t length)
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

static int32_t scale_temperature(uint16_t raw)
{
    int64_t value = -4500 + ((int64_t)17500 * raw + 32767) / 65535;
    return (int32_t)value;
}

static int32_t scale_humidity(uint16_t raw)
{
    int64_t value = -600 + ((int64_t)12500 * raw + 32767) / 65535;
    if (value < 0) {
        value = 0;
    } else if (value > 10000) {
        value = 10000;
    }
    return (int32_t)value;
}

node_status_t sht40_init(sht40_t *sensor, node_hal_t *hal)
{
    if (sensor == NULL || hal == NULL || hal->i2c_write == NULL ||
        hal->i2c_read == NULL) {
        return NODE_ERR_INVALID;
    }

    memset(sensor, 0, sizeof(*sensor));
    sensor->hal = hal;
    sensor->address = SHT40_I2C_ADDRESS;
    if (hal->i2c_probe != NULL &&
        hal->i2c_probe(hal->ctx, NODE_I2C_1, sensor->address) != 0) {
        return NODE_ERR_NOT_FOUND;
    }
    sensor->present = true;
    sensor->initialized = true;
    return NODE_OK;
}

node_status_t sht40_read(sht40_t *sensor, sht40_sample_t *sample)
{
    if (sensor == NULL || sensor->hal == NULL || sample == NULL ||
        !sensor->initialized || sensor->hal->i2c_write == NULL ||
        sensor->hal->i2c_read == NULL) {
        return NODE_ERR_STATE;
    }

    memset(sample, 0, sizeof(*sample));
    const uint8_t command = SHT40_MEASURE_HIGH_PRECISION;
    if (sensor->hal->i2c_write(sensor->hal->ctx, NODE_I2C_1,
                               sensor->address, &command, 1u) != 0) {
        return NODE_ERR_IO;
    }
    if (sensor->hal->delay_ms != NULL) {
        sensor->hal->delay_ms(sensor->hal->ctx, SHT40_MEASURE_DELAY_MS);
    }

    uint8_t response[6] = {0u};
    if (sensor->hal->i2c_read(sensor->hal->ctx, NODE_I2C_1,
                              sensor->address, response, sizeof(response)) !=
        0) {
        return NODE_ERR_IO;
    }
    if (sht40_crc8(response, 2u) != response[2] ||
        sht40_crc8(&response[3], 2u) != response[5]) {
        return NODE_ERR_CRC;
    }

    uint16_t temperature_raw = ((uint16_t)response[0] << 8u) | response[1];
    uint16_t humidity_raw = ((uint16_t)response[3] << 8u) | response[4];
    sample->temperature_centi_c = scale_temperature(temperature_raw);
    sample->humidity_centi_pct = scale_humidity(humidity_raw);
    sample->valid = true;
    return NODE_OK;
}
