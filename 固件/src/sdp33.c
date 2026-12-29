#include "sdp33.h"

#include <string.h>

enum {
    SDP33_START_SETTLE_MS = 10u,
    SDP33_STOP_SETTLE_MS = 1u,
    SDP33_RESPONSE_BYTES = 9u
};

static uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0xFFu;
    for (size_t index = 0u; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x80u) != 0u ? (uint8_t)((crc << 1u) ^ 0x31u) : (uint8_t)(crc << 1u);
        }
    }
    return crc;
}

static node_status_t command(sdp33_t *sensor, uint8_t high, uint8_t low)
{
    uint8_t frame[2] = {high, low};
    return sensor->hal->i2c_write(sensor->hal->ctx, NODE_I2C_2, sensor->address, frame, sizeof(frame)) == 0
               ? NODE_OK
               : NODE_ERR_IO;
}

node_status_t sdp33_init(sdp33_t *sensor, node_hal_t *hal)
{
    if (sensor == NULL || hal == NULL || hal->i2c_write == NULL ||
        hal->i2c_read == NULL) {
        return NODE_ERR_INVALID;
    }
    sensor->hal = hal;
    sensor->address = SDP33_I2C_ADDRESS;
    sensor->measuring = false;
    return NODE_OK;
}

node_status_t sdp33_probe(node_hal_t *hal)
{
    if (hal == NULL || hal->i2c_probe == NULL) {
        return NODE_ERR_INVALID;
    }
    if (hal->delay_ms == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    /*
     * Sensor 3 has no Power-Good feedback. The driver-level probe therefore
     * owns the fixed rail-to-interface settling barrier before I2C ACK.
     */
    hal->delay_ms(hal->ctx, SDP33_POWER_ON_SETTLE_MS);
    return hal->i2c_probe(hal->ctx, NODE_I2C_2, SDP33_I2C_ADDRESS) == 0
               ? NODE_OK
               : NODE_ERR_NOT_FOUND;
}

node_status_t sdp33_start(sdp33_t *sensor)
{
    if (sensor == NULL || sensor->hal == NULL) {
        return NODE_ERR_INVALID;
    }
    /* Sensor 3's rail assertion precedes the SDP33 interface-ready state. */
    if (sensor->hal->delay_ms != NULL) {
        sensor->hal->delay_ms(sensor->hal->ctx, SDP33_POWER_ON_SETTLE_MS);
    }
    node_status_t status = command(sensor, 0x36u, 0x15u);
    if (status == NODE_OK) {
        sensor->measuring = true;
        if (sensor->hal->delay_ms != NULL) {
            sensor->hal->delay_ms(sensor->hal->ctx, SDP33_START_SETTLE_MS);
        }
    }
    return status;
}

node_status_t sdp33_stop(sdp33_t *sensor)
{
    if (sensor == NULL || sensor->hal == NULL) {
        return NODE_ERR_INVALID;
    }
    node_status_t status = command(sensor, 0x3Fu, 0xF9u);
    if (status == NODE_OK) {
        sensor->measuring = false;
        if (sensor->hal->delay_ms != NULL) {
            sensor->hal->delay_ms(sensor->hal->ctx, SDP33_STOP_SETTLE_MS);
        }
    }
    return status;
}

node_status_t sdp33_read(sdp33_t *sensor, sdp33_measurement_t *measurement)
{
    if (sensor == NULL || sensor->hal == NULL || measurement == NULL ||
        sensor->hal->i2c_read == NULL || !sensor->measuring) {
        return NODE_ERR_STATE;
    }

    /* SDP3x continuous mode exposes the result through a pure read. */
    uint8_t response[SDP33_RESPONSE_BYTES] = {0};
    if (sensor->hal->i2c_read(sensor->hal->ctx, NODE_I2C_2, sensor->address,
                              response, sizeof(response)) != 0) {
        return NODE_ERR_IO;
    }
    if (crc8(response, 2u) != response[2] ||
        crc8(&response[3], 2u) != response[5] ||
        crc8(&response[6], 2u) != response[8]) {
        return NODE_ERR_CRC;
    }

    int16_t pressure_raw = (int16_t)(((uint16_t)response[0] << 8u) | response[1]);
    int16_t temperature_raw = (int16_t)(((uint16_t)response[3] << 8u) | response[4]);
    uint16_t pressure_scale = ((uint16_t)response[6] << 8u) | response[7];
    if (pressure_scale == 0u) {
        return NODE_ERR_INVALID;
    }
    measurement->differential_pressure_pa =
        (float)pressure_raw / (float)pressure_scale;
    measurement->temperature_c = (float)temperature_raw / 200.0f;
    measurement->valid = true;
    return NODE_OK;
}
