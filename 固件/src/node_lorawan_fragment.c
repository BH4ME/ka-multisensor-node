#include "node_lorawan_fragment.h"

#include <string.h>

static uint16_t get_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8u);
}

static void put_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8u);
}

static uint32_t get_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8u) |
           ((uint32_t)data[2] << 16u) |
           ((uint32_t)data[3] << 24u);
}

static void put_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8u);
    data[2] = (uint8_t)(value >> 16u);
    data[3] = (uint8_t)(value >> 24u);
}

static uint8_t mask_for_count(uint8_t count)
{
    return count == 8u ? 0xFFu : (uint8_t)((1u << count) - 1u);
}

size_t node_lorawan_fragment_count(size_t frame_length)
{
    if (frame_length == 0u ||
        frame_length > NODE_LORAWAN_FRAGMENT_MAX_FRAME_BYTES) {
        return 0u;
    }
    if (frame_length <= NODE_LORAWAN_FRAGMENT_DIRECT_MAX_BYTES) {
        return 1u;
    }
    return (frame_length + NODE_LORAWAN_FRAGMENT_DATA_BYTES - 1u) /
           NODE_LORAWAN_FRAGMENT_DATA_BYTES;
}

node_status_t node_lorawan_fragment_encode(uint32_t message_id,
                                            size_t fragment_index,
                                            const uint8_t *frame,
                                            size_t frame_length,
                                            uint8_t *out,
                                            size_t out_capacity,
                                            size_t *out_length)
{
    if (frame == NULL || out == NULL || out_length == NULL ||
        frame_length == 0u ||
        frame_length > NODE_LORAWAN_FRAGMENT_MAX_FRAME_BYTES) {
        return NODE_ERR_INVALID;
    }

    size_t count = node_lorawan_fragment_count(frame_length);
    if (count == 0u || fragment_index >= count) {
        return NODE_ERR_INVALID;
    }

    if (frame_length <= NODE_LORAWAN_FRAGMENT_DIRECT_MAX_BYTES) {
        if (fragment_index != 0u || out_capacity < frame_length) {
            return NODE_ERR_FULL;
        }
        memcpy(out, frame, frame_length);
        *out_length = frame_length;
        return NODE_OK;
    }

    size_t offset = fragment_index * NODE_LORAWAN_FRAGMENT_DATA_BYTES;
    size_t data_length = frame_length - offset;
    if (data_length > NODE_LORAWAN_FRAGMENT_DATA_BYTES) {
        data_length = NODE_LORAWAN_FRAGMENT_DATA_BYTES;
    }
    if (out_capacity < NODE_LORAWAN_FRAGMENT_HEADER_BYTES + data_length ||
        count > UINT8_MAX || frame_length > UINT16_MAX ||
        offset > UINT16_MAX || data_length > UINT8_MAX) {
        return NODE_ERR_FULL;
    }

    out[0] = NODE_LORAWAN_FRAGMENT_MAGIC_0;
    out[1] = NODE_LORAWAN_FRAGMENT_MAGIC_1;
    out[2] = NODE_LORAWAN_FRAGMENT_VERSION;
    put_u32_le(&out[3], message_id);
    out[7] = (uint8_t)fragment_index;
    out[8] = (uint8_t)count;
    put_u16_le(&out[9], (uint16_t)frame_length);
    put_u16_le(&out[11], (uint16_t)offset);
    out[13] = (uint8_t)data_length;
    memcpy(&out[NODE_LORAWAN_FRAGMENT_HEADER_BYTES], &frame[offset],
           data_length);
    *out_length = NODE_LORAWAN_FRAGMENT_HEADER_BYTES + data_length;
    return NODE_OK;
}

void node_lorawan_reassembler_reset(node_lorawan_reassembler_t *reassembler)
{
    if (reassembler != NULL) {
        memset(reassembler, 0, sizeof(*reassembler));
    }
}

static bool fragment_header_present(const uint8_t *fragment,
                                    size_t fragment_length)
{
    return fragment != NULL && fragment_length >= 2u &&
           fragment[0] == NODE_LORAWAN_FRAGMENT_MAGIC_0 &&
           fragment[1] == NODE_LORAWAN_FRAGMENT_MAGIC_1;
}

node_status_t node_lorawan_reassembler_accept(
    node_lorawan_reassembler_t *reassembler,
    const uint8_t *fragment,
    size_t fragment_length,
    uint32_t now_ms,
    uint8_t *frame,
    size_t frame_capacity,
    size_t *frame_length,
    bool *complete)
{
    if (reassembler == NULL || fragment == NULL || fragment_length == 0u ||
        frame == NULL || frame_length == NULL || complete == NULL) {
        return NODE_ERR_INVALID;
    }
    *frame_length = 0u;
    *complete = false;

    if (reassembler->active &&
        (uint32_t)(now_ms - reassembler->last_update_ms) >=
            NODE_LORAWAN_FRAGMENT_TIMEOUT_MS) {
        node_lorawan_reassembler_reset(reassembler);
    }

    if (!fragment_header_present(fragment, fragment_length)) {
        if (frame_capacity < fragment_length ||
            fragment_length > NODE_LORAWAN_FRAGMENT_MAX_FRAME_BYTES) {
            return NODE_ERR_FULL;
        }
        memcpy(frame, fragment, fragment_length);
        *frame_length = fragment_length;
        *complete = true;
        node_lorawan_reassembler_reset(reassembler);
        return NODE_OK;
    }

    if (fragment_length < NODE_LORAWAN_FRAGMENT_HEADER_BYTES) {
        return NODE_ERR_INVALID;
    }
    if (fragment[2] != NODE_LORAWAN_FRAGMENT_VERSION) {
        return NODE_ERR_INVALID;
    }

    uint32_t message_id = get_u32_le(&fragment[3]);
    uint8_t index = fragment[7];
    uint8_t count = fragment[8];
    uint16_t total_length = get_u16_le(&fragment[9]);
    uint16_t offset = get_u16_le(&fragment[11]);
    uint8_t data_length = fragment[13];
    size_t expected_count = node_lorawan_fragment_count(total_length);
    if (count < 2u || count > NODE_LORAWAN_FRAGMENT_MAX_COUNT ||
        index >= count || total_length <= NODE_LORAWAN_FRAGMENT_DIRECT_MAX_BYTES ||
        expected_count != count || data_length == 0u ||
        data_length > NODE_LORAWAN_FRAGMENT_DATA_BYTES ||
        fragment_length != NODE_LORAWAN_FRAGMENT_HEADER_BYTES + data_length ||
        offset != (uint16_t)(index * NODE_LORAWAN_FRAGMENT_DATA_BYTES) ||
        (size_t)offset + data_length > total_length) {
        return NODE_ERR_INVALID;
    }

    size_t expected_data_length = total_length - offset;
    if (expected_data_length > NODE_LORAWAN_FRAGMENT_DATA_BYTES) {
        expected_data_length = NODE_LORAWAN_FRAGMENT_DATA_BYTES;
    }
    if (data_length != expected_data_length) {
        return NODE_ERR_INVALID;
    }

    if (!reassembler->active || reassembler->message_id != message_id ||
        reassembler->fragment_count != count ||
        reassembler->total_length != total_length) {
        node_lorawan_reassembler_reset(reassembler);
        reassembler->active = true;
        reassembler->message_id = message_id;
        reassembler->fragment_count = count;
        reassembler->total_length = total_length;
    }
    reassembler->last_update_ms = now_ms;

    uint8_t bit = (uint8_t)(1u << index);
    const uint8_t *data = &fragment[NODE_LORAWAN_FRAGMENT_HEADER_BYTES];
    if ((reassembler->received_mask & bit) != 0u) {
        if (memcmp(&reassembler->frame[offset], data, data_length) != 0) {
            node_lorawan_reassembler_reset(reassembler);
            return NODE_ERR_CRC;
        }
    } else {
        memcpy(&reassembler->frame[offset], data, data_length);
        reassembler->received_mask |= bit;
    }

    if (reassembler->received_mask != mask_for_count(count)) {
        return NODE_ERR_NOT_FOUND;
    }
    if (frame_capacity < total_length) {
        return NODE_ERR_FULL;
    }
    memcpy(frame, reassembler->frame, total_length);
    *frame_length = total_length;
    *complete = true;
    node_lorawan_reassembler_reset(reassembler);
    return NODE_OK;
}
