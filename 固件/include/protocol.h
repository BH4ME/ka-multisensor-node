#ifndef NODE_PROTOCOL_H
#define NODE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "node_config.h"
#include "node_types.h"

#define NODE_FRAME_SYNC_0 0xA5u
#define NODE_FRAME_SYNC_1 0x5Au
#define NODE_PROTOCOL_VERSION 4u
#define NODE_FRAME_HEADER_BYTES 20u
#define NODE_FRAME_CRC_BYTES 2u
#define NODE_FRAME_AUTH_BYTES 16u
#define NODE_MAX_PAYLOAD_BYTES 192u
#define NODE_PAYLOAD_CONFIG_BYTES 188u
#define NODE_PAYLOAD_TELEMETRY_BYTES 132u
#define NODE_PAYLOAD_STATUS_BYTES 70u
#define NODE_PAYLOAD_POWER_BYTES 72u
#define NODE_PAYLOAD_TIME_BYTES 12u
#define NODE_PAYLOAD_COMMAND_BYTES 27u
#define NODE_PAYLOAD_ACK_BYTES 8u
#define NODE_PAYLOAD_LOG_READ_REQUEST_BYTES 8u
/* <BBHIIIHH>: source, end flag, reserved, cursor, sequence,
 * timestamp/sequence, record type and record length. */
#define NODE_PAYLOAD_LOG_PAGE_HEADER_BYTES 20u
#define NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES \
    (NODE_MAX_PAYLOAD_BYTES - NODE_PAYLOAD_LOG_PAGE_HEADER_BYTES)

enum {
    NODE_FRAME_FLAG_ENCRYPTED = 1u << 0,
    NODE_FRAME_FLAG_MASK = NODE_FRAME_FLAG_ENCRYPTED
};

typedef enum {
    NODE_MSG_HELLO = 1,
    NODE_MSG_GET_CONFIG = 2,
    NODE_MSG_CONFIG = 3,
    NODE_MSG_STATUS = 4,
    NODE_MSG_TELEMETRY = 5,
    NODE_MSG_SET_TIME = 6,
    NODE_MSG_COMMAND = 7,
    NODE_MSG_ACK = 8,
    NODE_MSG_NACK = 9,
    NODE_MSG_LOG_READ_REQUEST = 10,
    NODE_MSG_LOG_PAGE = 11,
    NODE_MSG_POWER_SNAPSHOT = 12   /* 本地调试口只读 */
} node_message_type_t;

typedef enum {
    NODE_CMD_NOOP = 0,
    NODE_CMD_REQUEST_STATUS = 1,
    NODE_CMD_FORCE_SAMPLE = 2,
    NODE_CMD_SET_MODULE = 3,
    NODE_CMD_SAVE_CONFIG = 4,
    NODE_CMD_FACTORY_DEFAULTS = 5,
    NODE_CMD_SET_TIME = 6
} node_command_id_t;

typedef enum {
    NODE_LOG_SOURCE_INTERNAL_FLASH = 0,
    NODE_LOG_SOURCE_NOR = 1
} node_log_source_t;

typedef struct {
    uint8_t version;
    uint8_t message_type;
    uint8_t flags;
    uint64_t device_id;
    uint32_t sequence;
    uint16_t payload_length;
} node_frame_t;

typedef struct {
    node_command_id_t command;
    /*
     * The module byte is meaningful only for NODE_CMD_SET_MODULE. It is
     * reserved and ignored for all other commands, but remains on the wire
     * to preserve the fixed 27-byte command payload.
     */
    node_module_id_t module;
    bool enabled;
    uint32_t interval_s;
    uint32_t warmup_ms;
    uint32_t active_ms;
    uint64_t start_epoch_s;
    uint32_t duration_ms;
} node_command_t;

typedef struct {
    uint8_t original_message_type;
    bool success;
    uint8_t error_code;
    uint8_t reserved;
    uint32_t request_sequence;
} node_ack_t;

typedef struct {
    node_log_source_t source;
    uint32_t cursor;
} node_log_read_request_t;

typedef struct {
    node_log_source_t source;
    bool end_of_log;
    uint32_t next_cursor;
    uint32_t sequence;
    uint32_t timestamp_or_sequence;
    uint16_t type;
    uint16_t length;
    uint8_t payload[NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES];
} node_log_page_t;

uint16_t node_crc16(const uint8_t *data, size_t length);
size_t node_frame_encoded_size(size_t payload_length);
size_t node_frame_encoded_size_for_flags(size_t payload_length,
                                         uint8_t flags);
node_status_t node_frame_encode(const node_frame_t *frame, const uint8_t *payload, const uint8_t *key, size_t key_length, uint8_t *out, size_t out_capacity, size_t *out_length);
node_status_t node_frame_decode(const uint8_t *encoded, size_t encoded_length, const uint8_t *key, size_t key_length, node_frame_t *frame, uint8_t *payload, size_t payload_capacity);
node_status_t node_payload_encode_config(const node_config_t *config, uint8_t *out, size_t capacity, size_t *length);
node_status_t node_payload_decode_config(const uint8_t *payload, size_t length, node_config_t *config);
node_status_t node_payload_encode_telemetry(const node_telemetry_t *telemetry, uint8_t *out, size_t capacity, size_t *length);
node_status_t node_payload_decode_telemetry(const uint8_t *payload, size_t length, node_telemetry_t *telemetry);
node_status_t node_payload_encode_status(const node_status_snapshot_t *status, uint8_t *out, size_t capacity, size_t *length);
node_status_t node_payload_decode_status(const uint8_t *payload, size_t length, node_status_snapshot_t *status);
node_status_t node_payload_encode_time(uint64_t epoch_s, uint32_t sequence, uint8_t *out, size_t capacity, size_t *length);
node_status_t node_payload_decode_time(const uint8_t *payload, size_t length, uint64_t *epoch_s, uint32_t *sequence);
node_status_t node_payload_encode_command(const node_command_t *command, uint8_t *out, size_t capacity, size_t *length);
node_status_t node_payload_decode_command(const uint8_t *payload, size_t length, node_command_t *command);
node_status_t node_payload_encode_ack(const node_ack_t *ack, uint8_t *out, size_t capacity, size_t *length);
node_status_t node_payload_decode_ack(const uint8_t *payload, size_t length, node_ack_t *ack);
node_status_t node_payload_encode_log_read_request(
    const node_log_read_request_t *request,
    uint8_t *out,
    size_t capacity,
    size_t *length);
node_status_t node_payload_decode_log_read_request(
    const uint8_t *payload,
    size_t length,
    node_log_read_request_t *request);
node_status_t node_payload_encode_log_page(const node_log_page_t *page,
                                           uint8_t *out,
                                           size_t capacity,
                                           size_t *length);
node_status_t node_payload_decode_log_page(const uint8_t *payload,
                                           size_t length,
                                           node_log_page_t *page);

/*
 * HMAC-SHA256 is used as a deterministic keystream. Encrypted frames also
 * carry the first NODE_FRAME_AUTH_BYTES of HMAC-SHA256 over their header and
 * ciphertext, before the outer CRC16.
 */
void node_stream_xor(const uint8_t *key, size_t key_length, uint64_t device_id, uint32_t sequence, uint8_t message_type, uint8_t *data, size_t length);
void node_frame_auth_tag(const uint8_t *key,
                         size_t key_length,
                         const uint8_t *data,
                         size_t length,
                         uint8_t tag[NODE_FRAME_AUTH_BYTES]);

#endif
