#include "sps30.h"

#include <string.h>

enum {
    SPS30_START_STOP_DELAY_MS = 20u,
    SPS30_DATA_READY_POLL_MS = 50u,
    SPS30_DATA_READY_TIMEOUT_MS = 1500u,
    SPS30_MEASUREMENT_WORD_COUNT = 20u,
    SPS30_MEASUREMENT_RESPONSE_BYTES = SPS30_MEASUREMENT_WORD_COUNT * 3u,
    SPS30_DATA_READY_RESPONSE_BYTES = 3u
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

static node_status_t write_command(sps30_t *sensor,
                                   uint8_t command_high,
                                   uint8_t command_low,
                                   const uint8_t *payload,
                                   size_t payload_length)
{
    uint8_t frame[12] = {0};
    size_t length = 2u;
    frame[0] = command_high;
    frame[1] = command_low;
    if (payload_length > 4u) {
        return NODE_ERR_INVALID;
    }
    if (payload_length > 0u) {
        if ((payload_length & 1u) != 0u) {
            return NODE_ERR_INVALID;
        }
        memcpy(&frame[length], payload, payload_length);
        length += payload_length;
        for (size_t index = 0u; index < payload_length; index += 2u) {
            frame[length++] = crc8(&frame[2u + index], 2u);
        }
    }
    return sensor->hal->i2c_write(sensor->hal->ctx, NODE_I2C_2, sensor->address, frame, length) == 0
               ? NODE_OK
               : NODE_ERR_IO;
}

node_status_t sps30_init(sps30_t *sensor, node_hal_t *hal)
{
    if (sensor == NULL || hal == NULL || hal->i2c_write == NULL ||
        hal->i2c_write_read == NULL) {
        return NODE_ERR_INVALID;
    }
    sensor->hal = hal;
    sensor->address = SPS30_I2C_ADDRESS;
    sensor->measuring = false;
    return NODE_OK;
}

node_status_t sps30_probe(node_hal_t *hal)
{
    if (hal == NULL || hal->i2c_probe == NULL) {
        return NODE_ERR_INVALID;
    }
    if (hal->delay_ms == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    /*
     * SPS30 may acknowledge only after its switched rail and internal
     * interface have settled. Keep boot discovery on the same rail-to-bus
     * timing contract as the normal start path.
     */
    hal->delay_ms(hal->ctx, SPS30_POWER_ON_SETTLE_MS);
    return hal->i2c_probe(hal->ctx, NODE_I2C_2, SPS30_I2C_ADDRESS) == 0
               ? NODE_OK
               : NODE_ERR_NOT_FOUND;
}

node_status_t sps30_start(sps30_t *sensor)
{
    static const uint8_t data_format[] = {0x03u, 0x00u};
    if (sensor == NULL || sensor->hal == NULL) {
        return NODE_ERR_INVALID;
    }
    /* The rail PG edge precedes the SPS30's interface-ready state. */
    if (sensor->hal->delay_ms != NULL) {
        sensor->hal->delay_ms(sensor->hal->ctx,
                              SPS30_POWER_ON_SETTLE_MS);
    }
    node_status_t status = write_command(sensor, 0x00u, 0x10u,
                                         data_format, sizeof(data_format));
    if (status == NODE_OK) {
        sensor->measuring = true;
        if (sensor->hal->delay_ms != NULL) {
            sensor->hal->delay_ms(sensor->hal->ctx,
                                  SPS30_START_STOP_DELAY_MS);
        }
    }
    return status;
}

node_status_t sps30_stop(sps30_t *sensor)
{
    if (sensor == NULL || sensor->hal == NULL) {
        return NODE_ERR_INVALID;
    }
    node_status_t status = write_command(sensor, 0x01u, 0x04u, NULL, 0u);
    if (status == NODE_OK) {
        sensor->measuring = false;
        if (sensor->hal->delay_ms != NULL) {
            sensor->hal->delay_ms(sensor->hal->ctx,
                                  SPS30_START_STOP_DELAY_MS);
        }
    }
    return status;
}

node_status_t sps30_sleep(sps30_t *sensor)
{
    if (sensor == NULL || sensor->hal == NULL) {
        return NODE_ERR_INVALID;
    }
    node_status_t status = write_command(sensor, 0x10u, 0x01u, NULL, 0u);
    if (status == NODE_OK) {
        sensor->measuring = false;
        if (sensor->hal->delay_ms != NULL) {
            sensor->hal->delay_ms(sensor->hal->ctx,
                                  SPS30_START_STOP_DELAY_MS);
        }
    }
    return status;
}

static node_status_t read_data_ready(sps30_t *sensor, bool *ready)
{
    static const uint8_t command[] = {0x02u, 0x02u};
    uint8_t response[SPS30_DATA_READY_RESPONSE_BYTES] = {0u};

    if (sensor == NULL || sensor->hal == NULL || ready == NULL ||
        sensor->hal->i2c_write_read == NULL) {
        return NODE_ERR_INVALID;
    }
    if (sensor->hal->i2c_write_read(sensor->hal->ctx, NODE_I2C_2,
                                    sensor->address, command, sizeof(command),
                                    response, sizeof(response)) != 0) {
        return NODE_ERR_IO;
    }
    if (crc8(response, 2u) != response[2]) {
        return NODE_ERR_CRC;
    }

    *ready = response[0] != 0u || response[1] != 0u;
    return NODE_OK;
}

static node_status_t wait_for_data_ready(sps30_t *sensor)
{
    uint32_t waited_ms = 0u;

    for (;;) {
        bool ready = false;
        node_status_t status = read_data_ready(sensor, &ready);
        if (status != NODE_OK) {
            return status;
        }
        if (ready) {
            return NODE_OK;
        }
        if (waited_ms >= SPS30_DATA_READY_TIMEOUT_MS ||
            sensor->hal->delay_ms == NULL) {
            return NODE_ERR_TIMEOUT;
        }

        uint32_t delay_ms = SPS30_DATA_READY_POLL_MS;
        if (delay_ms > SPS30_DATA_READY_TIMEOUT_MS - waited_ms) {
            delay_ms = SPS30_DATA_READY_TIMEOUT_MS - waited_ms;
        }
        sensor->hal->delay_ms(sensor->hal->ctx, delay_ms);
        waited_ms += delay_ms;
    }
}

node_status_t sps30_read(sps30_t *sensor, sps30_measurement_t *measurement)
{
    if (sensor == NULL || sensor->hal == NULL || measurement == NULL ||
        sensor->hal->i2c_write_read == NULL || !sensor->measuring) {
        return NODE_ERR_STATE;
    }

    node_status_t ready_status = wait_for_data_ready(sensor);
    if (ready_status != NODE_OK) {
        return ready_status;
    }

    const uint8_t command[] = {0x03u, 0x00u};
    uint8_t response[SPS30_MEASUREMENT_RESPONSE_BYTES] = {0u};
    if (sensor->hal->i2c_write_read(sensor->hal->ctx, NODE_I2C_2, sensor->address,
                                    command, sizeof(command), response,
                                    sizeof(response)) != 0) {
        return NODE_ERR_IO;
    }

    memset(measurement, 0, sizeof(*measurement));
    float *values[] = {
        &measurement->pm1_0_ug_m3,
        &measurement->pm2_5_ug_m3,
        &measurement->pm4_0_ug_m3,
        &measurement->pm10_ug_m3
    };
    for (size_t index = 0u;
         index < sizeof(values) / sizeof(values[0]); ++index) {
        size_t offset = index * 6u;
        if (crc8(&response[offset], 2u) != response[offset + 2u] ||
            crc8(&response[offset + 3u], 2u) != response[offset + 5u]) {
            return NODE_ERR_CRC;
        }
        /* Assemble the network-order bytes into the host float bit pattern. */
        uint32_t bits = ((uint32_t)response[offset] << 24u) |
                        ((uint32_t)response[offset + 1u] << 16u) |
                        ((uint32_t)response[offset + 3u] << 8u) |
                        response[offset + 4u];
        memcpy(values[index], &bits, sizeof(bits));
    }

    /* Validate the remaining number-concentration and particle-size words. */
    for (size_t index = 4u; index < SPS30_MEASUREMENT_WORD_COUNT / 2u;
         ++index) {
        size_t offset = index * 6u;
        if (crc8(&response[offset], 2u) != response[offset + 2u] ||
            crc8(&response[offset + 3u], 2u) != response[offset + 5u]) {
            return NODE_ERR_CRC;
        }
    }
    measurement->valid = true;
    return NODE_OK;
}
