#include "rak3172_at.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static node_status_t format_command(char *out,
                                    size_t capacity,
                                    size_t *length,
                                    const char *format,
                                    ...)
{
    if (out == NULL || length == NULL || format == NULL || capacity == 0u) {
        return NODE_ERR_INVALID;
    }

    va_list arguments;
    va_start(arguments, format);
    int written = vsnprintf(out, capacity, format, arguments);
    va_end(arguments);
    if (written < 0 || (size_t)written >= capacity) {
        return NODE_ERR_FULL;
    }
    *length = (size_t)written;
    return NODE_OK;
}

static bool is_hex_digit(char value)
{
    return (value >= '0' && value <= '9') ||
           (value >= 'a' && value <= 'f') ||
           (value >= 'A' && value <= 'F');
}

static uint8_t hex_value(char value)
{
    if (value >= '0' && value <= '9') {
        return (uint8_t)(value - '0');
    }
    if (value >= 'a' && value <= 'f') {
        return (uint8_t)(value - 'a' + 10);
    }
    return (uint8_t)(value - 'A' + 10);
}

static bool token_present(const uint8_t *response,
                          size_t length,
                          const char *token)
{
    if (response == NULL || token == NULL) {
        return false;
    }
    size_t token_length = strlen(token);
    if (token_length == 0u || token_length > length) {
        return false;
    }
    for (size_t offset = 0u; offset + token_length <= length; ++offset) {
        if (memcmp(&response[offset], token, token_length) == 0) {
            return true;
        }
    }
    return false;
}

static bool next_line(const uint8_t *response,
                      size_t length,
                      size_t *offset,
                      const uint8_t **line,
                      size_t *line_length)
{
    if (response == NULL || offset == NULL || line == NULL ||
        line_length == NULL || *offset >= length) {
        return false;
    }

    size_t start = *offset;
    size_t end = start;
    while (end < length && response[end] != '\r' && response[end] != '\n') {
        ++end;
    }
    *line = &response[start];
    *line_length = end - start;
    while (end < length && (response[end] == '\r' || response[end] == '\n')) {
        ++end;
    }
    *offset = end;
    return true;
}

static bool line_equals(const uint8_t *line,
                        size_t length,
                        const char *text)
{
    size_t text_length = text == NULL ? 0u : strlen(text);
    return text_length == length && text != NULL &&
           memcmp(line, text, length) == 0;
}

static node_status_t parse_unsigned_line(const uint8_t *line,
                                         size_t length,
                                         uint32_t *value)
{
    if (line == NULL || value == NULL || length == 0u || length >= 16u) {
        return NODE_ERR_INVALID;
    }

    char text[16];
    memcpy(text, line, length);
    text[length] = '\0';
    char *end = NULL;
    unsigned long parsed = strtoul(text, &end, 10);
    if (end == text || *end != '\0' || parsed > UINT32_MAX) {
        return NODE_ERR_INVALID;
    }
    *value = (uint32_t)parsed;
    return NODE_OK;
}

node_status_t rak3172_at_build_join(char *out,
                                    size_t capacity,
                                    uint32_t retry_interval_s,
                                    uint32_t retry_count,
                                    size_t *length)
{
    if (retry_interval_s == 0u) {
        retry_interval_s = 8u;
    }
    if (retry_interval_s < 7u || retry_interval_s > 255u ||
        retry_count > 255u) {
        return NODE_ERR_INVALID;
    }
    return format_command(out, capacity, length, "AT+JOIN=1:0:%lu:%lu\r\n",
                          (unsigned long)retry_interval_s,
                          (unsigned long)retry_count);
}

node_status_t rak3172_at_build_send(uint8_t port,
                                    const uint8_t *payload,
                                    size_t payload_length,
                                    char *out,
                                    size_t capacity,
                                    size_t *length)
{
    if (port == 0u || port > RAK3172_AT_MAX_PORT || payload == NULL ||
        payload_length == 0u || payload_length > RAK3172_AT_MAX_PAYLOAD_BYTES ||
        out == NULL || length == NULL) {
        return NODE_ERR_INVALID;
    }
    char prefix[16];
    int prefix_length = snprintf(prefix, sizeof(prefix), "AT+SEND=%u:", port);
    if (prefix_length < 0 || (size_t)prefix_length >= sizeof(prefix)) {
        return NODE_ERR_FULL;
    }
    size_t required = (size_t)prefix_length + payload_length * 2u + 2u + 1u;
    if (required > capacity) {
        return NODE_ERR_FULL;
    }
    size_t offset = (size_t)prefix_length;
    memcpy(out, prefix, offset);
    static const char digits[] = "0123456789ABCDEF";
    for (size_t index = 0u; index < payload_length; ++index) {
        out[offset++] = digits[payload[index] >> 4u];
        out[offset++] = digits[payload[index] & 0x0Fu];
    }
    out[offset++] = '\r';
    out[offset++] = '\n';
    out[offset] = '\0';
    *length = offset;
    return NODE_OK;
}

node_status_t rak3172_at_build_query(const char *command,
                                     char *out,
                                     size_t capacity,
                                     size_t *length)
{
    if (command == NULL || command[0] == '\0') {
        return NODE_ERR_INVALID;
    }
    return format_command(out, capacity, length, "%s\r\n", command);
}

node_status_t rak3172_at_build_band_set(uint8_t band,
                                        char *out,
                                        size_t capacity,
                                        size_t *length)
{
    if (band == 0u) {
        return NODE_ERR_INVALID;
    }
    return format_command(out, capacity, length, "AT+BAND=%u\r\n", band);
}

node_status_t rak3172_at_build_mask_set(uint16_t channel_mask,
                                        char *out,
                                        size_t capacity,
                                        size_t *length)
{
    if (channel_mask == 0u) {
        return NODE_ERR_INVALID;
    }
    return format_command(out, capacity, length, "AT+MASK=%04lX\r\n",
                          (unsigned long)channel_mask);
}

rak3172_event_t rak3172_at_parse_event(const uint8_t *response, size_t length)
{
    if (token_present(response, length, "+EVT:JOINED")) {
        return RAK3172_EVENT_JOINED;
    }
    if (token_present(response, length, "+EVT:JOIN FAILED") ||
        token_present(response, length, "+EVT:JOIN_FAILED")) {
        return RAK3172_EVENT_JOIN_FAILED;
    }
    if (token_present(response, length, "+EVT:SEND CONFIRMED OK") ||
        token_present(response, length, "+EVT:SEND_CONFIRMED_OK") ||
        token_present(response, length, "+EVT:SEND OK") ||
        token_present(response, length, "+EVT:TX_DONE")) {
        return RAK3172_EVENT_SEND_OK;
    }
    if (token_present(response, length, "+EVT:SEND CONFIRMED FAILED") ||
        token_present(response, length, "+EVT:SEND_CONFIRMED_FAILED") ||
        token_present(response, length, "+EVT:SEND FAILED")) {
        return RAK3172_EVENT_SEND_FAILED;
    }
    return RAK3172_EVENT_NONE;
}

node_status_t rak3172_at_parse_join_status(const uint8_t *response,
                                           size_t length,
                                           bool *joined)
{
    if (response == NULL || joined == NULL) {
        return NODE_ERR_INVALID;
    }

    size_t offset = 0u;
    const uint8_t *line = NULL;
    size_t line_length = 0u;
    while (next_line(response, length, &offset, &line, &line_length)) {
        const uint8_t *value = line;
        size_t value_length = line_length;
        static const char prefix[] = "AT+NJS=";
        if (line_length > sizeof(prefix) - 1u &&
            memcmp(line, prefix, sizeof(prefix) - 1u) == 0) {
            value += sizeof(prefix) - 1u;
            value_length -= sizeof(prefix) - 1u;
        }
        if (value_length == 1u && (value[0] == '0' || value[0] == '1')) {
            *joined = value[0] == '1';
            return NODE_OK;
        }
    }
    return NODE_ERR_NOT_FOUND;
}

node_status_t rak3172_at_parse_rssi(const uint8_t *response,
                                    size_t length,
                                    int32_t *rssi_dbm)
{
    if (response == NULL || rssi_dbm == NULL) {
        return NODE_ERR_INVALID;
    }
    size_t offset = 0u;
    const uint8_t *line = NULL;
    size_t line_length = 0u;
    while (next_line(response, length, &offset, &line, &line_length)) {
        if (line_equals(line, line_length, "OK") ||
            line_equals(line, line_length, "AT+RSSI=?")) {
            continue;
        }
        if (line_length == 0u || line_length >= 16u) {
            continue;
        }
        char text[16];
        memcpy(text, line, line_length);
        text[line_length] = '\0';
        char *end = NULL;
        long parsed = strtol(text, &end, 10);
        if (end != text && *end == '\0' && parsed >= INT32_MIN &&
            parsed <= INT32_MAX) {
            *rssi_dbm = (int32_t)parsed;
            return NODE_OK;
        }
    }
    return NODE_ERR_NOT_FOUND;
}

static node_status_t parse_downlink_fields(const uint8_t *body,
                                           size_t body_length,
                                           rak3172_downlink_t *downlink)
{
    if (body == NULL || downlink == NULL) {
        return NODE_ERR_INVALID;
    }
    const uint8_t *colon = memchr(body, ':', body_length);
    if (colon == NULL) {
        return NODE_ERR_INVALID;
    }

    size_t port_length = (size_t)(colon - body);
    uint32_t port = 0u;
    if (parse_unsigned_line(body, port_length, &port) != NODE_OK ||
        port > UINT8_MAX) {
        return NODE_ERR_INVALID;
    }

    const uint8_t *hex = colon + 1;
    size_t hex_length = body_length - port_length - 1u;
    if (port == 0u || hex_length == 0u) {
        return NODE_ERR_NOT_FOUND;
    }
    if (port > RAK3172_AT_MAX_PORT) {
        return NODE_ERR_INVALID;
    }
    if ((hex_length & 1u) != 0u ||
        hex_length / 2u > RAK3172_AT_MAX_PAYLOAD_BYTES) {
        return NODE_ERR_INVALID;
    }
    for (size_t index = 0u; index < hex_length; ++index) {
        if (!is_hex_digit((char)hex[index])) {
            return NODE_ERR_INVALID;
        }
    }
    downlink->port = (uint8_t)port;
    downlink->payload_length = hex_length / 2u;
    for (size_t index = 0u; index < downlink->payload_length; ++index) {
        downlink->payload[index] =
            (uint8_t)((hex_value((char)hex[index * 2u]) << 4u) |
                      hex_value((char)hex[index * 2u + 1u]));
    }
    return NODE_OK;
}

static node_status_t parse_rui3_downlink(const uint8_t *line,
                                         size_t line_length,
                                         rak3172_downlink_t *downlink)
{
    static const char rx1_prefix[] = "+EVT:RX_1:";
    static const char rx2_prefix[] = "+EVT:RX_2:";
    const char *prefix = NULL;
    size_t prefix_length = 0u;
    if (line_length > sizeof(rx1_prefix) - 1u &&
        memcmp(line, rx1_prefix, sizeof(rx1_prefix) - 1u) == 0) {
        prefix = rx1_prefix;
        prefix_length = sizeof(rx1_prefix) - 1u;
    } else if (line_length > sizeof(rx2_prefix) - 1u &&
               memcmp(line, rx2_prefix, sizeof(rx2_prefix) - 1u) == 0) {
        prefix = rx2_prefix;
        prefix_length = sizeof(rx2_prefix) - 1u;
    }
    if (prefix == NULL) {
        return NODE_ERR_NOT_FOUND;
    }

    const uint8_t *body = line + prefix_length;
    size_t body_length = line_length - prefix_length;
    size_t colon_count = 0u;
    for (size_t index = 0u; index < body_length; ++index) {
        if (body[index] != ':') {
            continue;
        }
        ++colon_count;
        /* RSSI, SNR, and type precede the port:hex pair. */
        if (colon_count == 3u) {
            const uint8_t *port_body = body + index + 1u;
            size_t port_body_length = body_length - index - 1u;
            return parse_downlink_fields(port_body, port_body_length,
                                         downlink);
        }
    }
    return NODE_ERR_INVALID;
}

node_status_t rak3172_at_parse_downlink(const uint8_t *response,
                                        size_t length,
                                        rak3172_downlink_t *downlink)
{
    if (response == NULL || downlink == NULL) {
        return NODE_ERR_INVALID;
    }
    memset(downlink, 0, sizeof(*downlink));

    size_t offset = 0u;
    const uint8_t *line = NULL;
    size_t line_length = 0u;
    while (next_line(response, length, &offset, &line, &line_length)) {
        node_status_t status = parse_rui3_downlink(line, line_length,
                                                   downlink);
        if (status != NODE_ERR_NOT_FOUND) {
            return status;
        }

        static const char prefix[] = "AT+RECV=";
        if (line_length > sizeof(prefix) - 1u &&
            memcmp(line, prefix, sizeof(prefix) - 1u) == 0) {
            const uint8_t *body = line + sizeof(prefix) - 1u;
            size_t body_length = line_length - (sizeof(prefix) - 1u);
            if (memchr(body, ':', body_length) != NULL) {
                return parse_downlink_fields(body, body_length, downlink);
            }
            continue;
        }

        /* RUI3 AT+RECV=? replies with a bare port:hex line. */
        if (line_length > 0u && line[0] >= '0' && line[0] <= '9' &&
            memchr(line, ':', line_length) != NULL) {
            return parse_downlink_fields(line, line_length, downlink);
        }
    }
    return NODE_ERR_NOT_FOUND;
}

static node_status_t parse_prefixed_unsigned(const uint8_t *line,
                                             size_t line_length,
                                             const char *prefix,
                                             int base,
                                             uint32_t maximum,
                                             uint32_t *value)
{
    if (line == NULL || prefix == NULL || value == NULL || line_length == 0u) {
        return NODE_ERR_INVALID;
    }
    size_t prefix_length = strlen(prefix);
    if (line_length <= prefix_length ||
        memcmp(line, prefix, prefix_length) != 0) {
        return NODE_ERR_NOT_FOUND;
    }
    size_t value_length = line_length - prefix_length;
    if (value_length >= 16u) {
        return NODE_ERR_INVALID;
    }
    char text[16];
    memcpy(text, line + prefix_length, value_length);
    text[value_length] = '\0';
    char *end = NULL;
    unsigned long parsed = strtoul(text, &end, base);
    if (end == text || *end != '\0' || parsed > maximum) {
        return NODE_ERR_INVALID;
    }
    *value = (uint32_t)parsed;
    return NODE_OK;
}

node_status_t rak3172_at_parse_band(const uint8_t *response,
                                    size_t length,
                                    uint8_t *band)
{
    if (response == NULL || band == NULL) {
        return NODE_ERR_INVALID;
    }
    size_t offset = 0u;
    const uint8_t *line = NULL;
    size_t line_length = 0u;
    while (next_line(response, length, &offset, &line, &line_length)) {
        if (line_length == 0u || line_equals(line, line_length, "AT+BAND=?") ||
            line_equals(line, line_length, "OK")) {
            continue;
        }
        uint32_t parsed = 0u;
        node_status_t status = parse_prefixed_unsigned(
            line, line_length, "AT+BAND=", 10, UINT8_MAX, &parsed);
        if (status == NODE_OK) {
            *band = (uint8_t)parsed;
            return NODE_OK;
        }
        if (status == NODE_ERR_INVALID) {
            return status;
        }
    }
    return NODE_ERR_NOT_FOUND;
}

node_status_t rak3172_at_parse_mask(const uint8_t *response,
                                    size_t length,
                                    uint16_t *channel_mask)
{
    if (response == NULL || channel_mask == NULL) {
        return NODE_ERR_INVALID;
    }
    size_t offset = 0u;
    const uint8_t *line = NULL;
    size_t line_length = 0u;
    while (next_line(response, length, &offset, &line, &line_length)) {
        if (line_length == 0u || line_equals(line, line_length, "AT+MASK=?") ||
            line_equals(line, line_length, "OK")) {
            continue;
        }
        uint32_t parsed = 0u;
        node_status_t status = parse_prefixed_unsigned(
            line, line_length, "AT+MASK=", 16, UINT16_MAX, &parsed);
        if (status == NODE_OK) {
            *channel_mask = (uint16_t)parsed;
            return NODE_OK;
        }
        if (status == NODE_ERR_INVALID) {
            return status;
        }
    }
    return NODE_ERR_NOT_FOUND;
}
