#include "node_chirpstack_telemetry.h"

#include <limits.h>
#include <stdbool.h>

#include "protocol.h"

static void put_u16_le(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8u);
}

static void put_u32_le(uint8_t *out, uint32_t value)
{
    for (size_t index = 0u; index < 4u; ++index) {
        out[index] = (uint8_t)(value >> (index * 8u));
    }
}

static void put_i16_le(uint8_t *out, int16_t value)
{
    put_u16_le(out, (uint16_t)value);
}

static void put_i32_le(uint8_t *out, int32_t value)
{
    put_u32_le(out, (uint32_t)value);
}

static bool encode_i16_value(const node_value_i32_t *value,
                             uint8_t *out,
                             uint16_t *valid_mask,
                             uint16_t field)
{
    if (value == NULL || out == NULL || valid_mask == NULL) {
        return false;
    }
    if (!value->valid) {
        put_i16_le(out, 0);
        return true;
    }
    if (value->value < INT16_MIN || value->value > INT16_MAX) {
        return false;
    }
    put_i16_le(out, (int16_t)value->value);
    *valid_mask |= field;
    return true;
}

static bool encode_i32_value(const node_value_i32_t *value,
                             uint8_t *out,
                             uint16_t *valid_mask,
                             uint16_t field)
{
    if (value == NULL || out == NULL || valid_mask == NULL) {
        return false;
    }
    put_i32_le(out, value->valid ? value->value : 0);
    if (value->valid) {
        *valid_mask |= field;
    }
    return true;
}

static bool encode_pm_value(const node_value_i32_t *value,
                            uint8_t *out,
                            uint16_t *valid_mask,
                            uint16_t field)
{
    if (value == NULL || out == NULL || valid_mask == NULL) {
        return false;
    }
    if (!value->valid) {
        put_u16_le(out, 0u);
        return true;
    }
    /* Firmware stores PM values in milli-ug/m3; the summary uses 0.1 ug/m3. */
    if (value->value < 0 || value->value > (int32_t)UINT16_MAX * 100 - 50) {
        return false;
    }
    uint32_t deci_ug_m3 = ((uint32_t)value->value + 50u) / 100u;
    if (deci_ug_m3 > UINT16_MAX) {
        return false;
    }
    put_u16_le(out, (uint16_t)deci_ug_m3);
    *valid_mask |= field;
    return true;
}

node_status_t node_chirpstack_telemetry_encode(const node_telemetry_t *telemetry,
                                               uint8_t *out,
                                               size_t capacity,
                                               size_t *length)
{
    if (telemetry == NULL || out == NULL || length == NULL ||
        capacity < NODE_CHIRPSTACK_TELEMETRY_BYTES) {
        return NODE_ERR_INVALID;
    }

    size_t offset = 0u;
    out[offset++] = NODE_CHIRPSTACK_TELEMETRY_MAGIC;
    out[offset++] = NODE_CHIRPSTACK_TELEMETRY_VERSION;
    size_t valid_mask_offset = offset;
    offset += 2u;
    put_u32_le(&out[offset], telemetry->time.sequence);
    offset += 4u;
    put_u32_le(&out[offset], telemetry->time.time_valid
                                 ? (uint32_t)telemetry->time.epoch_s
                                 : 0u);
    offset += 4u;
    uint32_t public_error_flags = telemetry->error_flags &
                                  ~NODE_ERROR_FUEL_GAUGE;
    put_u32_le(&out[offset], public_error_flags);
    offset += 4u;

    uint16_t valid_mask = 0u;
    if (!encode_i16_value(&telemetry->temperature_centi_c, &out[offset],
                          &valid_mask, NODE_CHIRP_FIELD_TEMPERATURE)) {
        return NODE_ERR_INVALID;
    }
    offset += 2u;
    if (!encode_i32_value(&telemetry->pressure_pa, &out[offset], &valid_mask,
                          NODE_CHIRP_FIELD_PRESSURE)) {
        return NODE_ERR_INVALID;
    }
    offset += 4u;
    if (!encode_pm_value(&telemetry->pm1_0_ug_m3_milli, &out[offset],
                         &valid_mask, NODE_CHIRP_FIELD_PM1_0)) {
        return NODE_ERR_INVALID;
    }
    offset += 2u;
    if (!encode_pm_value(&telemetry->pm2_5_ug_m3_milli, &out[offset],
                         &valid_mask, NODE_CHIRP_FIELD_PM2_5)) {
        return NODE_ERR_INVALID;
    }
    offset += 2u;
    if (!encode_pm_value(&telemetry->pm4_0_ug_m3_milli, &out[offset],
                         &valid_mask, NODE_CHIRP_FIELD_PM4_0)) {
        return NODE_ERR_INVALID;
    }
    offset += 2u;
    if (!encode_pm_value(&telemetry->pm10_ug_m3_milli, &out[offset],
                         &valid_mask, NODE_CHIRP_FIELD_PM10)) {
        return NODE_ERR_INVALID;
    }
    offset += 2u;
    if (!encode_i32_value(&telemetry->sdp33_pressure_pa_milli, &out[offset],
                          &valid_mask, NODE_CHIRP_FIELD_SDP33_PRESSURE)) {
        return NODE_ERR_INVALID;
    }
    offset += 4u;
    if (!encode_i16_value(&telemetry->sdp33_temperature_centi_c, &out[offset],
                          &valid_mask, NODE_CHIRP_FIELD_SDP33_TEMPERATURE)) {
        return NODE_ERR_INVALID;
    }
    offset += 2u;
    if (!encode_i32_value(&telemetry->gas_ppm[NODE_GAS_CO], &out[offset],
                          &valid_mask, NODE_CHIRP_FIELD_CO)) {
        return NODE_ERR_INVALID;
    }
    offset += 4u;
    if (!encode_i32_value(&telemetry->gas_ppm[NODE_GAS_NO2], &out[offset],
                          &valid_mask, NODE_CHIRP_FIELD_NO2)) {
        return NODE_ERR_INVALID;
    }
    offset += 4u;
    if (!encode_i32_value(&telemetry->gas_ppm[NODE_GAS_SO2], &out[offset],
                          &valid_mask, NODE_CHIRP_FIELD_SO2)) {
        return NODE_ERR_INVALID;
    }
    offset += 4u;

    put_u16_le(&out[valid_mask_offset], valid_mask);
    uint16_t crc = node_crc16(out, offset);
    put_u16_le(&out[offset], crc);
    offset += 2u;
    *length = offset;
    return offset == NODE_CHIRPSTACK_TELEMETRY_BYTES ? NODE_OK : NODE_ERR_STATE;
}
