#include "debug_service.h"

#include "hal_port.h"
#include "node_app.h"
#include "protocol.h"

static void reset_parser(node_debug_service_t *service)
{
    service->length = 0u;
    service->expected_length = 0u;
}

static void resync_after_byte(node_debug_service_t *service, uint8_t byte)
{
    reset_parser(service);
    if (byte == NODE_FRAME_SYNC_0) {
        service->frame[0] = byte;
        service->length = 1u;
    }
}

static node_status_t write_response(node_app_t *app,
                                    const uint8_t *response,
                                    size_t response_length)
{
    if (response_length == 0u) {
        return NODE_OK;
    }
    if (app->hal.debug_write == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    size_t offset = 0u;
    while (offset < response_length) {
        int written = app->hal.debug_write(app->hal.ctx,
                                           &response[offset],
                                           response_length - offset);
        if (written <= 0) {
            return NODE_ERR_IO;
        }
        if ((size_t)written > response_length - offset) {
            return NODE_ERR_IO;
        }
        offset += (size_t)written;
    }
    return NODE_OK;
}

static node_status_t consume_frame(node_debug_service_t *service,
                                   node_app_t *app)
{
    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    node_status_t status = node_app_handle_frame(
        app,
        service->frame,
        service->length,
        response,
        sizeof(response),
        &response_length);

    reset_parser(service);
    if (status != NODE_OK && response_length == 0u) {
        return status;
    }
    return write_response(app, response, response_length);
}

static node_status_t feed_byte(node_debug_service_t *service,
                               node_app_t *app,
                               uint8_t byte)
{
    if (service->length == 0u) {
        if (byte == NODE_FRAME_SYNC_0) {
            service->frame[0] = byte;
            service->length = 1u;
        }
        return NODE_OK;
    }

    if (service->length == 1u) {
        if (byte != NODE_FRAME_SYNC_1) {
            resync_after_byte(service, byte);
            return NODE_OK;
        }
        service->frame[service->length++] = byte;
        return NODE_OK;
    }

    if (service->length >= sizeof(service->frame)) {
        resync_after_byte(service, byte);
        return NODE_ERR_INVALID;
    }
    service->frame[service->length++] = byte;

    if (service->length == NODE_FRAME_HEADER_BYTES) {
        uint16_t payload_length =
            (uint16_t)service->frame[18] |
            ((uint16_t)service->frame[19] << 8u);
        if (payload_length > NODE_MAX_PAYLOAD_BYTES) {
            resync_after_byte(service, byte);
            return NODE_ERR_INVALID;
        }
        service->expected_length = node_frame_encoded_size_for_flags(
            payload_length, service->frame[4]);
    }

    if (service->expected_length != 0u &&
        service->length == service->expected_length) {
        return consume_frame(service, app);
    }
    return NODE_OK;
}

void debug_service_init(node_debug_service_t *service)
{
    if (service != NULL) {
        reset_parser(service);
    }
}

node_status_t debug_service_poll(node_debug_service_t *service,
                                 struct node_app *app)
{
    if (service == NULL || app == NULL || !app->initialized) {
        return NODE_ERR_INVALID;
    }
    if (app->hal.debug_read == NULL) {
        return NODE_OK;
    }

    uint8_t chunk[NODE_DEBUG_READ_CHUNK_BYTES];
    size_t length = 0u;
    int read_status = app->hal.debug_read(app->hal.ctx, chunk,
                                          sizeof(chunk), &length);
    if (read_status != 0) {
        return NODE_ERR_IO;
    }
    if (length > sizeof(chunk)) {
        return NODE_ERR_INVALID;
    }

    node_status_t result = NODE_OK;
    for (size_t index = 0u; index < length; ++index) {
        node_status_t status = feed_byte(service, app, chunk[index]);
        if (status != NODE_OK) {
            result = status;
        }
    }
    return result;
}
