#ifndef RAK3172_AT_H
#define RAK3172_AT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "node_types.h"

#define RAK3172_AT_DEFAULT_BAUD 115200u
#define RAK3172_AT_DEFAULT_PORT 2u
#define RAK3172_AT_MAX_PORT 233u
#define RAK3172_AT_MAX_PAYLOAD_BYTES 256u
#define RAK3172_AT_COMMAND_MAX_BYTES 560u

typedef enum {
    RAK3172_EVENT_NONE = 0,
    RAK3172_EVENT_JOINED,
    RAK3172_EVENT_JOIN_FAILED,
    RAK3172_EVENT_SEND_OK,
    RAK3172_EVENT_SEND_FAILED
} rak3172_event_t;

typedef struct {
    uint8_t port;
    uint8_t payload[RAK3172_AT_MAX_PAYLOAD_BYTES];
    size_t payload_length;
} rak3172_downlink_t;

node_status_t rak3172_at_build_join(char *out,
                                    size_t capacity,
                                    uint32_t retry_interval_s,
                                    uint32_t retry_count,
                                    size_t *length);

node_status_t rak3172_at_build_send(uint8_t port,
                                    const uint8_t *payload,
                                    size_t payload_length,
                                    char *out,
                                    size_t capacity,
                                    size_t *length);

node_status_t rak3172_at_build_query(const char *command,
                                     char *out,
                                     size_t capacity,
                                     size_t *length);

node_status_t rak3172_at_build_band_set(uint8_t band,
                                        char *out,
                                        size_t capacity,
                                        size_t *length);

node_status_t rak3172_at_build_mask_set(uint16_t channel_mask,
                                        char *out,
                                        size_t capacity,
                                        size_t *length);

rak3172_event_t rak3172_at_parse_event(const uint8_t *response,
                                       size_t length);

node_status_t rak3172_at_parse_join_status(const uint8_t *response,
                                           size_t length,
                                           bool *joined);

node_status_t rak3172_at_parse_rssi(const uint8_t *response,
                                    size_t length,
                                    int32_t *rssi_dbm);

node_status_t rak3172_at_parse_band(const uint8_t *response,
                                    size_t length,
                                    uint8_t *band);

node_status_t rak3172_at_parse_mask(const uint8_t *response,
                                    size_t length,
                                    uint16_t *channel_mask);

node_status_t rak3172_at_parse_downlink(const uint8_t *response,
                                        size_t length,
                                        rak3172_downlink_t *downlink);

#endif
