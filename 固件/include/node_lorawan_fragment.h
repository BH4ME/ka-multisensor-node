#ifndef NODE_LORAWAN_FRAGMENT_H
#define NODE_LORAWAN_FRAGMENT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

/*
 * The RAK3172 CN470 path currently rejects the 170-byte encrypted telemetry
 * frame as one AT+SEND payload. Keep each application fragment below the
 * conservative 51-byte CN470 limit while leaving the authenticated node frame
 * unchanged inside the transport fragments.
 */
#define NODE_LORAWAN_FRAGMENT_MAGIC_0 0xF3u
#define NODE_LORAWAN_FRAGMENT_MAGIC_1 0x7Au
#define NODE_LORAWAN_FRAGMENT_VERSION 1u
#define NODE_LORAWAN_FRAGMENT_HEADER_BYTES 14u
#define NODE_LORAWAN_FRAGMENT_DATA_BYTES 32u
#define NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES \
    (NODE_LORAWAN_FRAGMENT_HEADER_BYTES + NODE_LORAWAN_FRAGMENT_DATA_BYTES)
#define NODE_LORAWAN_FRAGMENT_DIRECT_MAX_BYTES \
    NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES
#define NODE_LORAWAN_TRANSPORT_MAX_BYTES 256u
#define NODE_LORAWAN_FRAGMENT_MAX_FRAME_BYTES \
    (NODE_FRAME_HEADER_BYTES + NODE_MAX_PAYLOAD_BYTES + \
     NODE_FRAME_AUTH_BYTES + NODE_FRAME_CRC_BYTES)
#define NODE_LORAWAN_FRAGMENT_MAX_COUNT \
    ((NODE_LORAWAN_FRAGMENT_MAX_FRAME_BYTES + \
      NODE_LORAWAN_FRAGMENT_DATA_BYTES - 1u) / \
     NODE_LORAWAN_FRAGMENT_DATA_BYTES)
#define NODE_LORAWAN_FRAGMENT_TIMEOUT_MS 120000u

typedef struct {
    bool active;
    uint32_t message_id;
    uint8_t fragment_count;
    uint16_t total_length;
    uint8_t received_mask;
    uint32_t last_update_ms;
    uint8_t frame[NODE_LORAWAN_FRAGMENT_MAX_FRAME_BYTES];
} node_lorawan_reassembler_t;

size_t node_lorawan_fragment_count(size_t frame_length);

node_status_t node_lorawan_fragment_encode(uint32_t message_id,
                                            size_t fragment_index,
                                            const uint8_t *frame,
                                            size_t frame_length,
                                            uint8_t *out,
                                            size_t out_capacity,
                                            size_t *out_length);

void node_lorawan_reassembler_reset(node_lorawan_reassembler_t *reassembler);

/*
 * Accept one RAK3172 application payload. Complete legacy node frames are
 * returned immediately; fragmented frames return NODE_ERR_NOT_FOUND until all
 * fragments arrive. A single message may be in flight at a time.
 */
node_status_t node_lorawan_reassembler_accept(
    node_lorawan_reassembler_t *reassembler,
    const uint8_t *fragment,
    size_t fragment_length,
    uint32_t now_ms,
    uint8_t *frame,
    size_t frame_capacity,
    size_t *frame_length,
    bool *complete);

#endif
