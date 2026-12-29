#ifndef NODE_DEBUG_SERVICE_H
#define NODE_DEBUG_SERVICE_H

#include <stddef.h>
#include <stdint.h>

#include "node_types.h"
#include "protocol.h"

#define NODE_DEBUG_FRAME_BYTES  (NODE_FRAME_HEADER_BYTES + NODE_MAX_PAYLOAD_BYTES + NODE_FRAME_AUTH_BYTES + NODE_FRAME_CRC_BYTES)
#define NODE_DEBUG_READ_CHUNK_BYTES 64u

struct node_app;

typedef struct {
    uint8_t frame[NODE_DEBUG_FRAME_BYTES];
    size_t length;
    size_t expected_length;
} node_debug_service_t;

void debug_service_init(node_debug_service_t *service);
node_status_t debug_service_poll(node_debug_service_t *service,
                                 struct node_app *app);

#endif
