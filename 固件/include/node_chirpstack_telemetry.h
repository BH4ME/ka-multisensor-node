#ifndef NODE_CHIRPSTACK_TELEMETRY_H
#define NODE_CHIRPSTACK_TELEMETRY_H

#include <stddef.h>
#include <stdint.h>

#include "node_types.h"

#define NODE_CHIRPSTACK_TELEMETRY_PORT 3u
#define NODE_CHIRPSTACK_TELEMETRY_MAGIC 0xC3u
#define NODE_CHIRPSTACK_TELEMETRY_VERSION 1u
#define NODE_CHIRPSTACK_TELEMETRY_BYTES 50u

enum {
    NODE_CHIRP_FIELD_TEMPERATURE = 1u << 0,
    NODE_CHIRP_FIELD_PRESSURE = 1u << 1,
    NODE_CHIRP_FIELD_PM1_0 = 1u << 2,
    NODE_CHIRP_FIELD_PM2_5 = 1u << 3,
    NODE_CHIRP_FIELD_PM4_0 = 1u << 4,
    NODE_CHIRP_FIELD_PM10 = 1u << 5,
    NODE_CHIRP_FIELD_SDP33_PRESSURE = 1u << 6,
    NODE_CHIRP_FIELD_SDP33_TEMPERATURE = 1u << 7,
    NODE_CHIRP_FIELD_CO = 1u << 8,
    NODE_CHIRP_FIELD_NO2 = 1u << 9,
    NODE_CHIRP_FIELD_SO2 = 1u << 10
};

/*
 * Encode the current last-known telemetry snapshot for the ChirpStack
 * application codec. Battery runtime values are intentionally not part of
 * this public summary.
 */
node_status_t node_chirpstack_telemetry_encode(const node_telemetry_t *telemetry,
                                               uint8_t *out,
                                               size_t capacity,
                                               size_t *length);

#endif
