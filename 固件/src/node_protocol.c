#include "protocol.h"

#include <string.h>

_Static_assert(NODE_PAYLOAD_LOG_PAGE_HEADER_BYTES == 20u,
               "log page wire header must remain <BBHIIIHH>");

static bool message_type_is_valid(uint8_t message_type)
{
    return message_type >= NODE_MSG_HELLO &&
           message_type <= NODE_MSG_POWER_SNAPSHOT;
}

static bool wire_bool_is_valid(uint8_t value)
{
    return value == 0u || value == 1u;
}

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

static void put_u64_le(uint8_t *out, uint64_t value)
{
    for (size_t index = 0u; index < 8u; ++index) {
        out[index] = (uint8_t)(value >> (index * 8u));
    }
}

static uint16_t get_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8u);
}

static uint32_t get_u32_le(const uint8_t *data)
{
    uint32_t value = 0u;
    for (size_t index = 0u; index < 4u; ++index) {
        value |= (uint32_t)data[index] << (index * 8u);
    }
    return value;
}

static uint64_t get_u64_le(const uint8_t *data)
{
    uint64_t value = 0u;
    for (size_t index = 0u; index < 8u; ++index) {
        value |= (uint64_t)data[index] << (index * 8u);
    }
    return value;
}

static bool log_source_is_valid(uint8_t source)
{
    return source == NODE_LOG_SOURCE_INTERNAL_FLASH ||
           source == NODE_LOG_SOURCE_NOR;
}

static void put_i32_le(uint8_t *out, int32_t value)
{
    put_u32_le(out, (uint32_t)value);
}

static int32_t get_i32_le(const uint8_t *data)
{
    return (int32_t)get_u32_le(data);
}

static void put_bool(uint8_t *out, bool value)
{
    *out = value ? 1u : 0u;
}

static bool get_bool(const uint8_t *data)
{
    return *data != 0u;
}

/*
 * Command payloads share one fixed wire layout, but each command owns only
 * part of that layout. Keep the command semantics in one validator so encode
 * and decode cannot accidentally accept different representations.
 */
static bool command_parameters_are_zero(const node_command_t *command)
{
    return !command->enabled &&
           command->interval_s == 0u &&
           command->warmup_ms == 0u &&
           command->active_ms == 0u &&
           command->start_epoch_s == 0u &&
           command->duration_ms == 0u;
}

static bool command_is_valid(const node_command_t *command)
{
    if (command == NULL) {
        return false;
    }

    switch (command->command) {
    case NODE_CMD_NOOP:
    case NODE_CMD_REQUEST_STATUS:
    case NODE_CMD_SAVE_CONFIG:
    case NODE_CMD_FACTORY_DEFAULTS:
    case NODE_CMD_FORCE_SAMPLE:
        /*
         * These commands have no command-specific arguments. The module byte
         * is intentionally not checked; see node_command_t.
         */
        return command_parameters_are_zero(command);

    case NODE_CMD_SET_MODULE:
        /*
         * Keep these limits aligned with node_config_validate(). There is no
         * Keep the interval limit aligned with node_config_validate() so a
         * command cannot bypass the overflow guard in the scheduler.
         */
        return command->module < NODE_MODULE_COUNT &&
               command->interval_s > 0u &&
               command->interval_s <= NODE_CONFIG_MAX_INTERVAL_S &&
               command->warmup_ms <= 300000u &&
               command->active_ms > 0u &&
               command->active_ms <= 300000u &&
               command->start_epoch_s == 0u &&
               command->duration_ms == 0u;

    case NODE_CMD_SET_TIME:
        /*
         * A zero epoch is not a usable synchronization value. All scheduling
         * fields are reserved for this command and must be zero.
         */
        return !command->enabled &&
               command->interval_s == 0u &&
               command->warmup_ms == 0u &&
               command->active_ms == 0u &&
               command->start_epoch_s != 0u &&
               command->duration_ms == 0u;

    default:
        return false;
    }
}

uint16_t node_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    if (data == NULL) {
        return crc;
    }
    for (size_t index = 0u; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 1u) != 0u ? (uint16_t)((crc >> 1u) ^ 0xA001u) : (uint16_t)(crc >> 1u);
        }
    }
    return crc;
}

size_t node_frame_encoded_size(size_t payload_length)
{
    return node_frame_encoded_size_for_flags(payload_length, 0u);
}

size_t node_frame_encoded_size_for_flags(size_t payload_length,
                                         uint8_t flags)
{
    size_t auth_length =
        (flags & NODE_FRAME_FLAG_ENCRYPTED) != 0u
            ? NODE_FRAME_AUTH_BYTES
            : 0u;
    return NODE_FRAME_HEADER_BYTES + payload_length + auth_length +
           NODE_FRAME_CRC_BYTES;
}

static bool auth_tags_equal(const uint8_t *left, const uint8_t *right)
{
    uint8_t difference = 0u;
    for (size_t index = 0u; index < NODE_FRAME_AUTH_BYTES; ++index) {
        difference |= (uint8_t)(left[index] ^ right[index]);
    }
    return difference == 0u;
}

node_status_t node_frame_encode(const node_frame_t *frame,
                                const uint8_t *payload,
                                const uint8_t *key,
                                size_t key_length,
                                uint8_t *out,
                                size_t out_capacity,
                                size_t *out_length)
{
    bool encrypted = (frame != NULL &&
                      (frame->flags & NODE_FRAME_FLAG_ENCRYPTED) != 0u);
    bool key_present = key != NULL && key_length > 0u;
    if (frame == NULL || out == NULL || out_length == NULL ||
        frame->version != NODE_PROTOCOL_VERSION ||
        !message_type_is_valid(frame->message_type) ||
        (frame->flags & (uint8_t)~NODE_FRAME_FLAG_MASK) != 0u ||
        frame->payload_length > NODE_MAX_PAYLOAD_BYTES ||
        (frame->payload_length > 0u && payload == NULL) ||
        encrypted != key_present ||
        out_capacity < node_frame_encoded_size_for_flags(frame->payload_length,
                                                          frame->flags)) {
        return NODE_ERR_INVALID;
    }

    size_t offset = 0u;
    out[offset++] = NODE_FRAME_SYNC_0;
    out[offset++] = NODE_FRAME_SYNC_1;
    out[offset++] = frame->version;
    out[offset++] = frame->message_type;
    out[offset++] = frame->flags;
    out[offset++] = 0u;
    put_u64_le(&out[offset], frame->device_id);
    offset += 8u;
    put_u32_le(&out[offset], frame->sequence);
    offset += 4u;
    put_u16_le(&out[offset], frame->payload_length);
    offset += 2u;

    if (frame->payload_length > 0u) {
        memcpy(&out[offset], payload, frame->payload_length);
        if (encrypted) {
            node_stream_xor(key, key_length, frame->device_id, frame->sequence,
                            frame->message_type, &out[offset], frame->payload_length);
        }
        offset += frame->payload_length;
    }

    if (encrypted) {
        uint8_t tag[NODE_FRAME_AUTH_BYTES];
        node_frame_auth_tag(key, key_length, &out[2], offset - 2u, tag);
        memcpy(&out[offset], tag, sizeof(tag));
        offset += sizeof(tag);
    }

    uint16_t crc = node_crc16(&out[2], offset - 2u);
    put_u16_le(&out[offset], crc);
    offset += 2u;
    *out_length = offset;
    return NODE_OK;
}

node_status_t node_frame_decode(const uint8_t *encoded,
                                size_t encoded_length,
                                const uint8_t *key,
                                size_t key_length,
                                node_frame_t *frame,
                                uint8_t *payload,
                                size_t payload_capacity)
{
    if (encoded == NULL || frame == NULL || encoded_length < NODE_FRAME_HEADER_BYTES + NODE_FRAME_CRC_BYTES ||
        encoded[0] != NODE_FRAME_SYNC_0 || encoded[1] != NODE_FRAME_SYNC_1) {
        return NODE_ERR_INVALID;
    }

    frame->version = encoded[2];
    frame->message_type = encoded[3];
    frame->flags = encoded[4];
    frame->device_id = get_u64_le(&encoded[6]);
    frame->sequence = get_u32_le(&encoded[14]);
    frame->payload_length = get_u16_le(&encoded[18]);

    bool encrypted = (frame->flags & NODE_FRAME_FLAG_ENCRYPTED) != 0u;
    bool key_present = key != NULL && key_length > 0u;
    size_t expected_length = node_frame_encoded_size_for_flags(
        frame->payload_length, frame->flags);
    if (frame->version != NODE_PROTOCOL_VERSION ||
        !message_type_is_valid(frame->message_type) ||
        encoded[5] != 0u ||
        (frame->flags & (uint8_t)~NODE_FRAME_FLAG_MASK) != 0u ||
        frame->payload_length > NODE_MAX_PAYLOAD_BYTES ||
        expected_length != encoded_length ||
        frame->payload_length > payload_capacity ||
        (frame->payload_length > 0u && payload == NULL) ||
        encrypted != key_present) {
        return NODE_ERR_INVALID;
    }

    uint16_t expected_crc = node_crc16(&encoded[2], encoded_length - 4u);
    uint16_t received_crc = get_u16_le(&encoded[encoded_length - 2u]);
    if (expected_crc != received_crc) {
        return NODE_ERR_CRC;
    }

    if (encrypted) {
        const uint8_t *received_tag =
            &encoded[NODE_FRAME_HEADER_BYTES + frame->payload_length];
        uint8_t expected_tag[NODE_FRAME_AUTH_BYTES];
        node_frame_auth_tag(key, key_length, encoded + 2u,
                            NODE_FRAME_HEADER_BYTES - 2u +
                                frame->payload_length,
                            expected_tag);
        if (!auth_tags_equal(received_tag, expected_tag)) {
            return NODE_ERR_CRC;
        }
    }

    if (frame->payload_length > 0u) {
        memcpy(payload, &encoded[NODE_FRAME_HEADER_BYTES], frame->payload_length);
        if (encrypted) {
            node_stream_xor(key, key_length, frame->device_id, frame->sequence,
                            frame->message_type, payload, frame->payload_length);
        }
    }
    return NODE_OK;
}

node_status_t node_payload_encode_config(const node_config_t *config,
                                          uint8_t *out,
                                          size_t capacity,
                                          size_t *length)
{
    if (config == NULL || out == NULL || length == NULL ||
        capacity < NODE_PAYLOAD_CONFIG_BYTES || !node_config_validate(config)) {
        return NODE_ERR_INVALID;
    }

    size_t offset = 0u;
    put_u16_le(&out[offset], config->format_version); offset += 2u;
    put_u32_le(&out[offset], config->report_interval_s); offset += 4u;
    put_u32_le(&out[offset], config->thp_window_s); offset += 4u;
    put_u32_le(&out[offset], config->thp_sample_period_ms); offset += 4u;
    put_u32_le(&out[offset], config->ws302_interval_s); offset += 4u;
    put_u32_le(&out[offset], config->lorawan_join_timeout_s); offset += 4u;
    put_u32_le(&out[offset], config->lorawan_ack_timeout_s); offset += 4u;
    put_bool(&out[offset], config->probe_on_boot); offset += 1u;
    memcpy(&out[offset], config->device_id, NODE_DEVICE_ID_BYTES); offset += NODE_DEVICE_ID_BYTES;
    memcpy(&out[offset], config->app_key, NODE_APP_KEY_BYTES); offset += NODE_APP_KEY_BYTES;
    put_bool(&out[offset], config->app_key_valid); offset += 1u;
    out[offset++] = config->battery_cells;
    out[offset++] = (uint8_t)config->battery_chemistry;
    put_u16_le(&out[offset], config->charge_voltage_mv); offset += 2u;
    put_u16_le(&out[offset], config->charge_current_ma); offset += 2u;
    put_u16_le(&out[offset], config->input_current_ma); offset += 2u;

    for (size_t index = 0u; index < NODE_MODULE_COUNT; ++index) {
        const node_module_schedule_t *module = &config->modules[index];
        put_bool(&out[offset], module->enabled); offset += 1u;
        put_u32_le(&out[offset], module->interval_s); offset += 4u;
        put_u32_le(&out[offset], module->warmup_ms); offset += 4u;
        put_u32_le(&out[offset], module->active_ms); offset += 4u;
        out[offset++] = module->uart_channel;
    }
    *length = offset;
    return offset == NODE_PAYLOAD_CONFIG_BYTES ? NODE_OK : NODE_ERR_STATE;
}

node_status_t node_payload_decode_config(const uint8_t *payload,
                                          size_t length,
                                          node_config_t *config)
{
    if (payload == NULL || config == NULL || length != NODE_PAYLOAD_CONFIG_BYTES) {
        return NODE_ERR_INVALID;
    }

    node_config_t decoded;
    memset(&decoded, 0, sizeof(decoded));
    size_t offset = 0u;
    decoded.format_version = get_u16_le(&payload[offset]); offset += 2u;
    decoded.report_interval_s = get_u32_le(&payload[offset]); offset += 4u;
    decoded.thp_window_s = get_u32_le(&payload[offset]); offset += 4u;
    decoded.thp_sample_period_ms = get_u32_le(&payload[offset]); offset += 4u;
    decoded.ws302_interval_s = get_u32_le(&payload[offset]); offset += 4u;
    decoded.lorawan_join_timeout_s = get_u32_le(&payload[offset]); offset += 4u;
    decoded.lorawan_ack_timeout_s = get_u32_le(&payload[offset]); offset += 4u;
    if (!wire_bool_is_valid(payload[offset])) {
        return NODE_ERR_INVALID;
    }
    decoded.probe_on_boot = get_bool(&payload[offset++]);
    memcpy(decoded.device_id, &payload[offset], NODE_DEVICE_ID_BYTES); offset += NODE_DEVICE_ID_BYTES;
    memcpy(decoded.app_key, &payload[offset], NODE_APP_KEY_BYTES); offset += NODE_APP_KEY_BYTES;
    if (!wire_bool_is_valid(payload[offset])) {
        return NODE_ERR_INVALID;
    }
    decoded.app_key_valid = get_bool(&payload[offset++]);
    decoded.battery_cells = payload[offset++];
    decoded.battery_chemistry = (node_battery_chemistry_t)payload[offset++];
    decoded.charge_voltage_mv = get_u16_le(&payload[offset]); offset += 2u;
    decoded.charge_current_ma = get_u16_le(&payload[offset]); offset += 2u;
    decoded.input_current_ma = get_u16_le(&payload[offset]); offset += 2u;

    for (size_t index = 0u; index < NODE_MODULE_COUNT; ++index) {
        node_module_schedule_t *module = &decoded.modules[index];
        if (!wire_bool_is_valid(payload[offset])) {
            return NODE_ERR_INVALID;
        }
        module->enabled = get_bool(&payload[offset++]);
        module->interval_s = get_u32_le(&payload[offset]); offset += 4u;
        module->warmup_ms = get_u32_le(&payload[offset]); offset += 4u;
        module->active_ms = get_u32_le(&payload[offset]); offset += 4u;
        module->uart_channel = payload[offset++];
    }
    if (offset != NODE_PAYLOAD_CONFIG_BYTES || !node_config_validate(&decoded)) {
        return NODE_ERR_INVALID;
    }
    *config = decoded;
    return NODE_OK;
}

static size_t encode_value(uint8_t *out, const node_value_i32_t *value)
{
    put_bool(out, value->valid);
    put_i32_le(out + 1u, value->value);
    return 5u;
}

static size_t encode_unavailable_value(uint8_t *out)
{
    const node_value_i32_t unavailable = {false, 0};
    return encode_value(out, &unavailable);
}

static size_t decode_value(const uint8_t *payload, node_value_i32_t *value)
{
    if (payload == NULL || value == NULL || !wire_bool_is_valid(payload[0])) {
        return 0u;
    }
    value->valid = get_bool(payload);
    value->value = get_i32_le(payload + 1u);
    return 5u;
}

static bool decode_value_at(const uint8_t *payload,
                            size_t payload_length,
                            size_t *offset,
                            node_value_i32_t *value)
{
    if (payload == NULL || offset == NULL || value == NULL ||
        *offset > payload_length ||
        payload_length - *offset < 5u) {
        return false;
    }
    size_t consumed = decode_value(payload + *offset, value);
    if (consumed == 0u) {
        return false;
    }
    *offset += consumed;
    return true;
}

node_status_t node_payload_encode_telemetry(const node_telemetry_t *telemetry,
                                             uint8_t *out,
                                             size_t capacity,
                                             size_t *length)
{
    if (telemetry == NULL || out == NULL || length == NULL ||
        capacity < NODE_PAYLOAD_TELEMETRY_BYTES) {
        return NODE_ERR_INVALID;
    }
    size_t offset = 0u;
    put_u32_le(&out[offset], telemetry->time.sequence); offset += 4u;
    put_bool(&out[offset], telemetry->time.time_valid); offset += 1u;
    put_u64_le(&out[offset], telemetry->time.epoch_s); offset += 8u;
    uint32_t public_status_flags =
        telemetry->status_flags &
        ~(NODE_STATUS_FUEL_GAUGE_PRESENT |
          NODE_STATUS_FUEL_GAUGE_SOC_PROVISIONAL |
          NODE_STATUS_FUEL_GAUGE_DATA_READY);
    uint32_t public_error_flags =
        telemetry->error_flags & ~NODE_ERROR_FUEL_GAUGE;
    put_u32_le(&out[offset], public_status_flags); offset += 4u;
    put_u32_le(&out[offset], public_error_flags); offset += 4u;
    offset += encode_value(&out[offset], &telemetry->temperature_centi_c);
    offset += encode_value(&out[offset], &telemetry->humidity_centi_pct);
    offset += encode_value(&out[offset], &telemetry->pressure_pa);
    offset += encode_value(&out[offset], &telemetry->wind_direction_centi_deg);
    offset += encode_value(&out[offset], &telemetry->wind_speed_mmps);
    offset += encode_unavailable_value(&out[offset]);
    offset += encode_unavailable_value(&out[offset]);
    offset += encode_unavailable_value(&out[offset]);
    offset += encode_value(&out[offset], &telemetry->lorawan_rssi_dbm);
    offset += encode_value(&out[offset], &telemetry->pm1_0_ug_m3_milli);
    offset += encode_value(&out[offset], &telemetry->pm2_5_ug_m3_milli);
    offset += encode_value(&out[offset], &telemetry->pm4_0_ug_m3_milli);
    offset += encode_value(&out[offset], &telemetry->pm10_ug_m3_milli);
    offset += encode_value(&out[offset], &telemetry->sdp33_pressure_pa_milli);
    offset += encode_value(&out[offset], &telemetry->sdp33_temperature_centi_c);
    put_bool(&out[offset], telemetry->lorawan_joined); offset += 1u;
    put_bool(&out[offset], telemetry->lorawan_uplink_ok); offset += 1u;
    put_u32_le(&out[offset], telemetry->present_modules_mask); offset += 4u;
    for (size_t index = 0u; index < NODE_GAS_COUNT; ++index) {
        offset += encode_value(&out[offset], &telemetry->gas_ppm[index]);
    }
    offset += encode_unavailable_value(&out[offset]);
    offset += encode_unavailable_value(&out[offset]);
    *length = offset;
    return offset == NODE_PAYLOAD_TELEMETRY_BYTES ? NODE_OK : NODE_ERR_STATE;
}

node_status_t node_payload_decode_telemetry(const uint8_t *payload,
                                             size_t length,
                                             node_telemetry_t *telemetry)
{
    if (payload == NULL || telemetry == NULL || length != NODE_PAYLOAD_TELEMETRY_BYTES) {
        return NODE_ERR_INVALID;
    }
    memset(telemetry, 0, sizeof(*telemetry));
    size_t offset = 0u;
    telemetry->time.sequence = get_u32_le(&payload[offset]); offset += 4u;
    if (!wire_bool_is_valid(payload[offset])) {
        return NODE_ERR_INVALID;
    }
    telemetry->time.time_valid = get_bool(&payload[offset++]);
    telemetry->time.epoch_s = get_u64_le(&payload[offset]); offset += 8u;
    telemetry->status_flags = get_u32_le(&payload[offset]); offset += 4u;
    telemetry->error_flags = get_u32_le(&payload[offset]); offset += 4u;
    if (!decode_value_at(payload, length, &offset,
                         &telemetry->temperature_centi_c) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->humidity_centi_pct) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->pressure_pa) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->wind_direction_centi_deg) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->wind_speed_mmps) ||
        !decode_value_at(payload, length, &offset, &telemetry->battery_mv) ||
        !decode_value_at(payload, length, &offset, &telemetry->battery_ma) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->battery_soc_permille) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->lorawan_rssi_dbm) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->pm1_0_ug_m3_milli) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->pm2_5_ug_m3_milli) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->pm4_0_ug_m3_milli) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->pm10_ug_m3_milli) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->sdp33_pressure_pa_milli) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->sdp33_temperature_centi_c)) {
        return NODE_ERR_INVALID;
    }
    if (!wire_bool_is_valid(payload[offset]) ||
        !wire_bool_is_valid(payload[offset + 1u])) {
        return NODE_ERR_INVALID;
    }
    telemetry->lorawan_joined = get_bool(&payload[offset++]);
    telemetry->lorawan_uplink_ok = get_bool(&payload[offset++]);
    telemetry->present_modules_mask = get_u32_le(&payload[offset]); offset += 4u;
    for (size_t index = 0u; index < NODE_GAS_COUNT; ++index) {
        if (!decode_value_at(payload, length, &offset,
                             &telemetry->gas_ppm[index])) {
            return NODE_ERR_INVALID;
        }
    }
    if (!decode_value_at(payload, length, &offset,
                         &telemetry->battery_rep_cap_mah) ||
        !decode_value_at(payload, length, &offset,
                         &telemetry->battery_full_cap_rep_mah)) {
        return NODE_ERR_INVALID;
    }
    return offset == NODE_PAYLOAD_TELEMETRY_BYTES ? NODE_OK : NODE_ERR_STATE;
}

node_status_t node_payload_encode_status(const node_status_snapshot_t *status,
                                         uint8_t *out,
                                         size_t capacity,
                                         size_t *length)
{
    if (status == NULL || out == NULL || length == NULL ||
        capacity < NODE_PAYLOAD_STATUS_BYTES) {
        return NODE_ERR_INVALID;
    }

    size_t offset = 0u;
    out[offset++] = status->firmware_version_major;
    out[offset++] = status->firmware_version_minor;
    out[offset++] = status->firmware_version_patch;
    put_u64_le(&out[offset], status->device_id); offset += 8u;
    put_u32_le(&out[offset], status->present_modules_mask); offset += 4u;
    uint32_t public_status_flags =
        status->status_flags &
        ~(NODE_STATUS_FUEL_GAUGE_PRESENT |
          NODE_STATUS_FUEL_GAUGE_SOC_PROVISIONAL |
          NODE_STATUS_FUEL_GAUGE_DATA_READY);
    uint32_t public_error_flags =
        status->error_flags & ~NODE_ERROR_FUEL_GAUGE;
    put_u32_le(&out[offset], public_status_flags); offset += 4u;
    put_u32_le(&out[offset], public_error_flags); offset += 4u;
    put_bool(&out[offset++], status->config_dirty);
    put_bool(&out[offset++], status->lorawan_joined);
    put_bool(&out[offset++], status->lorawan_uplink_ok);
    put_bool(&out[offset++], status->time_valid);
    put_u32_le(&out[offset], status->time_sequence); offset += 4u;
    put_u32_le(&out[offset], status->tx_sequence); offset += 4u;
    offset += encode_unavailable_value(&out[offset]);
    offset += encode_unavailable_value(&out[offset]);
    offset += encode_unavailable_value(&out[offset]);
    put_u64_le(&out[offset], status->epoch_s); offset += 8u;
    put_bool(&out[offset++], status->cycle_active);
    out[offset++] = status->power_domain_mask;
    offset += encode_unavailable_value(&out[offset]);
    offset += encode_unavailable_value(&out[offset]);

    *length = offset;
    return offset == NODE_PAYLOAD_STATUS_BYTES ? NODE_OK : NODE_ERR_STATE;
}

node_status_t node_payload_decode_status(const uint8_t *payload,
                                         size_t length,
                                         node_status_snapshot_t *status)
{
    if (payload == NULL || status == NULL ||
        length != NODE_PAYLOAD_STATUS_BYTES) {
        return NODE_ERR_INVALID;
    }

    memset(status, 0, sizeof(*status));
    size_t offset = 0u;
    status->firmware_version_major = payload[offset++];
    status->firmware_version_minor = payload[offset++];
    status->firmware_version_patch = payload[offset++];
    status->device_id = get_u64_le(&payload[offset]); offset += 8u;
    status->present_modules_mask = get_u32_le(&payload[offset]); offset += 4u;
    status->status_flags = get_u32_le(&payload[offset]); offset += 4u;
    status->error_flags = get_u32_le(&payload[offset]); offset += 4u;
    if (!wire_bool_is_valid(payload[offset]) ||
        !wire_bool_is_valid(payload[offset + 1u]) ||
        !wire_bool_is_valid(payload[offset + 2u]) ||
        !wire_bool_is_valid(payload[offset + 3u])) {
        return NODE_ERR_INVALID;
    }
    status->config_dirty = get_bool(&payload[offset++]);
    status->lorawan_joined = get_bool(&payload[offset++]);
    status->lorawan_uplink_ok = get_bool(&payload[offset++]);
    status->time_valid = get_bool(&payload[offset++]);
    status->time_sequence = get_u32_le(&payload[offset]); offset += 4u;
    status->tx_sequence = get_u32_le(&payload[offset]); offset += 4u;
    if (!decode_value_at(payload, length, &offset, &status->battery_mv) ||
        !decode_value_at(payload, length, &offset, &status->battery_ma) ||
        !decode_value_at(payload, length, &offset,
                         &status->battery_soc_permille)) {
        return NODE_ERR_INVALID;
    }
    status->epoch_s = get_u64_le(&payload[offset]); offset += 8u;
    if (!wire_bool_is_valid(payload[offset])) {
        return NODE_ERR_INVALID;
    }
    status->cycle_active = get_bool(&payload[offset++]);
    status->power_domain_mask = payload[offset++];
    if (!decode_value_at(payload, length, &offset,
                         &status->battery_rep_cap_mah) ||
        !decode_value_at(payload, length, &offset,
                         &status->battery_full_cap_rep_mah)) {
        return NODE_ERR_INVALID;
    }

    return offset == NODE_PAYLOAD_STATUS_BYTES ? NODE_OK : NODE_ERR_STATE;
}

node_status_t node_payload_encode_time(uint64_t epoch_s,
                                        uint32_t sequence,
                                        uint8_t *out,
                                        size_t capacity,
                                        size_t *length)
{
    if (out == NULL || length == NULL || capacity < NODE_PAYLOAD_TIME_BYTES) {
        return NODE_ERR_INVALID;
    }
    put_u64_le(out, epoch_s);
    put_u32_le(out + 8u, sequence);
    *length = NODE_PAYLOAD_TIME_BYTES;
    return NODE_OK;
}

node_status_t node_payload_decode_time(const uint8_t *payload,
                                        size_t length,
                                        uint64_t *epoch_s,
                                        uint32_t *sequence)
{
    if (payload == NULL || length != NODE_PAYLOAD_TIME_BYTES ||
        epoch_s == NULL || sequence == NULL) {
        return NODE_ERR_INVALID;
    }
    *epoch_s = get_u64_le(payload);
    *sequence = get_u32_le(payload + 8u);
    return NODE_OK;
}

node_status_t node_payload_encode_ack(const node_ack_t *ack,
                                      uint8_t *out,
                                      size_t capacity,
                                      size_t *length)
{
    if (ack == NULL || out == NULL || length == NULL ||
        capacity < NODE_PAYLOAD_ACK_BYTES ||
        !message_type_is_valid(ack->original_message_type) ||
        ack->reserved != 0u ||
        (ack->success && ack->error_code != 0u)) {
        return NODE_ERR_INVALID;
    }

    out[0] = ack->original_message_type;
    out[1] = ack->success ? 0u : 1u;
    out[2] = ack->error_code;
    out[3] = ack->reserved;
    put_u32_le(out + 4u, ack->request_sequence);
    *length = NODE_PAYLOAD_ACK_BYTES;
    return NODE_OK;
}

node_status_t node_payload_decode_ack(const uint8_t *payload,
                                      size_t length,
                                      node_ack_t *ack)
{
    if (payload == NULL || ack == NULL || length != NODE_PAYLOAD_ACK_BYTES ||
        !message_type_is_valid(payload[0]) ||
        !wire_bool_is_valid(payload[1]) ||
        payload[3] != 0u) {
        return NODE_ERR_INVALID;
    }

    ack->original_message_type = payload[0];
    ack->success = payload[1] == 0u;
    ack->error_code = payload[2];
    ack->reserved = payload[3];
    ack->request_sequence = get_u32_le(payload + 4u);
    if ((ack->success && ack->error_code != 0u) ||
        (!ack->success && ack->error_code == 0u)) {
        return NODE_ERR_INVALID;
    }
    return NODE_OK;
}

node_status_t node_payload_encode_log_read_request(
    const node_log_read_request_t *request,
    uint8_t *out,
    size_t capacity,
    size_t *length)
{
    if (request == NULL || out == NULL || length == NULL ||
        capacity < NODE_PAYLOAD_LOG_READ_REQUEST_BYTES ||
        !log_source_is_valid((uint8_t)request->source)) {
        return NODE_ERR_INVALID;
    }

    out[0] = (uint8_t)request->source;
    out[1] = 0u;
    put_u16_le(&out[2], 0u);
    put_u32_le(&out[4], request->cursor);
    *length = NODE_PAYLOAD_LOG_READ_REQUEST_BYTES;
    return NODE_OK;
}

node_status_t node_payload_decode_log_read_request(
    const uint8_t *payload,
    size_t length,
    node_log_read_request_t *request)
{
    if (payload == NULL || request == NULL ||
        length != NODE_PAYLOAD_LOG_READ_REQUEST_BYTES ||
        !log_source_is_valid(payload[0]) ||
        payload[1] != 0u || payload[2] != 0u || payload[3] != 0u) {
        return NODE_ERR_INVALID;
    }

    request->source = (node_log_source_t)payload[0];
    request->cursor = get_u32_le(&payload[4]);
    return NODE_OK;
}

node_status_t node_payload_encode_log_page(const node_log_page_t *page,
                                           uint8_t *out,
                                           size_t capacity,
                                           size_t *length)
{
    if (page == NULL || out == NULL || length == NULL ||
        !log_source_is_valid((uint8_t)page->source) ||
        page->length > NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES ||
        (!page->end_of_log && page->length == 0u) ||
        (page->end_of_log && page->length != 0u) ||
        capacity < NODE_PAYLOAD_LOG_PAGE_HEADER_BYTES + page->length) {
        return NODE_ERR_INVALID;
    }

    size_t offset = 0u;
    out[offset++] = (uint8_t)page->source;
    out[offset++] = page->end_of_log ? 1u : 0u;
    put_u16_le(&out[offset], 0u); offset += 2u;
    put_u32_le(&out[offset], page->next_cursor); offset += 4u;
    put_u32_le(&out[offset], page->sequence); offset += 4u;
    put_u32_le(&out[offset], page->timestamp_or_sequence); offset += 4u;
    put_u16_le(&out[offset], page->type); offset += 2u;
    put_u16_le(&out[offset], page->length); offset += 2u;
    if (page->length > 0u) {
        memcpy(&out[offset], page->payload, page->length);
        offset += page->length;
    }
    *length = offset;
    return NODE_OK;
}

node_status_t node_payload_decode_log_page(const uint8_t *payload,
                                           size_t length,
                                           node_log_page_t *page)
{
    if (payload == NULL || page == NULL ||
        length < NODE_PAYLOAD_LOG_PAGE_HEADER_BYTES ||
        length > NODE_MAX_PAYLOAD_BYTES ||
        !log_source_is_valid(payload[0]) ||
        !wire_bool_is_valid(payload[1]) ||
        payload[2] != 0u || payload[3] != 0u) {
        return NODE_ERR_INVALID;
    }

    memset(page, 0, sizeof(*page));
    size_t offset = 0u;
    page->source = (node_log_source_t)payload[offset++];
    page->end_of_log = get_bool(&payload[offset++]);
    offset += 2u;
    page->next_cursor = get_u32_le(&payload[offset]); offset += 4u;
    page->sequence = get_u32_le(&payload[offset]); offset += 4u;
    page->timestamp_or_sequence = get_u32_le(&payload[offset]); offset += 4u;
    page->type = get_u16_le(&payload[offset]); offset += 2u;
    page->length = get_u16_le(&payload[offset]); offset += 2u;
    if (page->length > NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES ||
        page->length != length - NODE_PAYLOAD_LOG_PAGE_HEADER_BYTES ||
        (page->end_of_log && page->length != 0u) ||
        (!page->end_of_log && page->length == 0u)) {
        return NODE_ERR_INVALID;
    }
    if (page->length > 0u) {
        memcpy(page->payload, &payload[offset], page->length);
    }
    return NODE_OK;
}

node_status_t node_payload_encode_command(const node_command_t *command,
                                           uint8_t *out,
                                           size_t capacity,
                                           size_t *length)
{
    if (command == NULL || out == NULL || length == NULL ||
        capacity < NODE_PAYLOAD_COMMAND_BYTES ||
        !command_is_valid(command)) {
        return NODE_ERR_INVALID;
    }
    size_t offset = 0u;
    out[offset++] = (uint8_t)command->command;
    out[offset++] = (uint8_t)command->module;
    put_bool(&out[offset], command->enabled); offset += 1u;
    put_u32_le(&out[offset], command->interval_s); offset += 4u;
    put_u32_le(&out[offset], command->warmup_ms); offset += 4u;
    put_u32_le(&out[offset], command->active_ms); offset += 4u;
    put_u64_le(&out[offset], command->start_epoch_s); offset += 8u;
    put_u32_le(&out[offset], command->duration_ms); offset += 4u;
    *length = offset;
    return offset == NODE_PAYLOAD_COMMAND_BYTES ? NODE_OK : NODE_ERR_STATE;
}

node_status_t node_payload_decode_command(const uint8_t *payload,
                                           size_t length,
                                           node_command_t *command)
{
    if (payload == NULL || command == NULL || length != NODE_PAYLOAD_COMMAND_BYTES) {
        return NODE_ERR_INVALID;
    }
    memset(command, 0, sizeof(*command));
    size_t offset = 0u;
    command->command = (node_command_id_t)payload[offset++];
    command->module = (node_module_id_t)payload[offset++];
    uint8_t enabled = payload[offset++];
    if (enabled > 1u) {
        return NODE_ERR_INVALID;
    }
    command->enabled = enabled != 0u;
    command->interval_s = get_u32_le(&payload[offset]); offset += 4u;
    command->warmup_ms = get_u32_le(&payload[offset]); offset += 4u;
    command->active_ms = get_u32_le(&payload[offset]); offset += 4u;
    command->start_epoch_s = get_u64_le(&payload[offset]); offset += 8u;
    command->duration_ms = get_u32_le(&payload[offset]); offset += 4u;
    if (offset != NODE_PAYLOAD_COMMAND_BYTES || !command_is_valid(command)) {
        return NODE_ERR_INVALID;
    }
    return NODE_OK;
}
