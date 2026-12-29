#include "rak3172_lorawan.h"

#include <string.h>

typedef enum {
    RAK3172_WAIT_OK = 0,
    RAK3172_WAIT_JOIN,
    RAK3172_WAIT_JOIN_STATUS,
    RAK3172_WAIT_JOIN_ASYNC,
    RAK3172_WAIT_SEND,
    RAK3172_WAIT_RSSI,
    RAK3172_WAIT_BAND,
    RAK3172_WAIT_MASK
} rak3172_wait_mode_t;

/* The HAL accepts a non-NULL pointer even when tx_length is zero. */
static const uint8_t receive_poll_token = 0u;

static node_status_t map_uart_result(int result)
{
    switch (result) {
    case 0:
        return NODE_OK;
    case NODE_ERR_TIMEOUT:
        return NODE_ERR_TIMEOUT;
    case NODE_ERR_FULL:
        return NODE_ERR_FULL;
    default:
        return NODE_ERR_IO;
    }
}

static bool line_equals(const uint8_t *line,
                        size_t length,
                        const char *text)
{
    size_t text_length = text == NULL ? 0u : strlen(text);
    return text != NULL && text_length == length &&
           (length == 0u || memcmp(line, text, length) == 0);
}

static bool token_present(const uint8_t *data,
                          size_t length,
                          const char *token)
{
    if (data == NULL || token == NULL) {
        return false;
    }

    size_t token_length = strlen(token);
    if (token_length == 0u || token_length > length) {
        return false;
    }
    for (size_t offset = 0u; offset + token_length <= length; ++offset) {
        if (memcmp(&data[offset], token, token_length) == 0) {
            return true;
        }
    }
    return false;
}

static uint32_t adapter_millis(const rak3172_lorawan_t *adapter)
{
    if (adapter == NULL || adapter->transport_hal.millis == NULL) {
        return 0u;
    }
    return adapter->transport_hal.millis(adapter->transport_hal.ctx);
}

static bool timeout_expired(const rak3172_lorawan_t *adapter,
                            uint32_t start_ms,
                            uint32_t timeout_ms,
                            size_t poll_count)
{
    if (adapter == NULL || timeout_ms == 0u) {
        return true;
    }
    if (adapter->transport_hal.millis != NULL) {
        return (uint32_t)(adapter_millis(adapter) - start_ms) >= timeout_ms;
    }
    return poll_count > 0u;
}

static uint32_t remaining_timeout(const rak3172_lorawan_t *adapter,
                                  uint32_t start_ms,
                                  uint32_t timeout_ms)
{
    if (adapter == NULL || adapter->transport_hal.millis == NULL) {
        return timeout_ms;
    }

    uint32_t elapsed = (uint32_t)(adapter_millis(adapter) - start_ms);
    return elapsed >= timeout_ms ? 1u : timeout_ms - elapsed;
}

static void service_hook(rak3172_lorawan_t *adapter)
{
    if (adapter != NULL && adapter->service_fn != NULL) {
        adapter->service_fn(adapter->service_context);
    }
}

static void reset_transaction(rak3172_lorawan_t *adapter,
                              rak3172_wait_mode_t mode)
{
    /* A partial RUI3 line may continue after the next AT transaction starts. */
    adapter->transaction_event = RAK3172_EVENT_NONE;
    adapter->transaction_ok = false;
    adapter->transaction_error = false;
    adapter->transaction_busy_error = false;
    adapter->transaction_join_status_valid = false;
    adapter->transaction_joined = false;
    adapter->transaction_rssi_valid = false;
    adapter->transaction_rssi_dbm = 0;
    adapter->transaction_radio_band_valid = false;
    adapter->transaction_radio_band = 0u;
    adapter->transaction_radio_mask_valid = false;
    adapter->transaction_radio_mask = 0u;
    adapter->capture_join_status = mode == RAK3172_WAIT_JOIN ||
                                   mode == RAK3172_WAIT_JOIN_STATUS ||
                                   mode == RAK3172_WAIT_JOIN_ASYNC;
    adapter->capture_rssi = mode == RAK3172_WAIT_RSSI;
    adapter->capture_radio_band = mode == RAK3172_WAIT_BAND;
    adapter->capture_radio_mask = mode == RAK3172_WAIT_MASK;
}

static bool enqueue_downlink(rak3172_lorawan_t *adapter,
                             const rak3172_downlink_t *downlink)
{
    if (adapter == NULL || downlink == NULL) {
        return false;
    }
    if (adapter->downlink_count >= RAK3172_LORAWAN_DOWNLINK_QUEUE_DEPTH) {
        adapter->downlink_overflow = true;
        return false;
    }

    adapter->downlink_queue[adapter->downlink_tail] = *downlink;
    adapter->downlink_tail =
        (adapter->downlink_tail + 1u) %
        RAK3172_LORAWAN_DOWNLINK_QUEUE_DEPTH;
    ++adapter->downlink_count;
    return true;
}

static node_status_t pop_downlink(rak3172_lorawan_t *adapter,
                                  rak3172_downlink_t *downlink)
{
    if (adapter == NULL || downlink == NULL) {
        return NODE_ERR_INVALID;
    }
    if (adapter->downlink_count == 0u) {
        return adapter->downlink_overflow ? NODE_ERR_FULL : NODE_ERR_NOT_FOUND;
    }

    *downlink = adapter->downlink_queue[adapter->downlink_head];
    adapter->downlink_head =
        (adapter->downlink_head + 1u) %
        RAK3172_LORAWAN_DOWNLINK_QUEUE_DEPTH;
    --adapter->downlink_count;
    if (adapter->downlink_count == 0u) {
        adapter->downlink_overflow = false;
    }
    return NODE_OK;
}

static void process_line(rak3172_lorawan_t *adapter,
                         const uint8_t *line,
                         size_t length)
{
    if (adapter == NULL || line == NULL || length == 0u) {
        return;
    }

    rak3172_event_t event = rak3172_at_parse_event(line, length);
    if (event != RAK3172_EVENT_NONE) {
        adapter->transaction_event = event;
    }

    if (line_equals(line, length, "OK")) {
        adapter->transaction_ok = true;
    }
    if (token_present(line, length, "AT_BUSY_ERROR")) {
        adapter->transaction_busy_error = true;
        adapter->transaction_error = true;
    } else if (token_present(line, length, "ERROR") ||
               token_present(line, length, "AT_PARAM_ERROR")) {
        adapter->transaction_error = true;
    }

    if (adapter->capture_join_status) {
        bool joined = false;
        if (rak3172_at_parse_join_status(line, length, &joined) == NODE_OK) {
            adapter->transaction_join_status_valid = true;
            adapter->transaction_joined = joined;
        }
    }

    if (adapter->capture_rssi) {
        int32_t rssi_dbm = 0;
        if (rak3172_at_parse_rssi(line, length, &rssi_dbm) == NODE_OK) {
            adapter->transaction_rssi_valid = true;
            adapter->transaction_rssi_dbm = rssi_dbm;
        }
    }

    if (adapter->capture_radio_band) {
        uint8_t band = 0u;
        if (rak3172_at_parse_band(line, length, &band) == NODE_OK) {
            adapter->transaction_radio_band_valid = true;
            adapter->transaction_radio_band = band;
        }
    }

    if (adapter->capture_radio_mask) {
        uint16_t channel_mask = 0u;
        if (rak3172_at_parse_mask(line, length, &channel_mask) == NODE_OK) {
            adapter->transaction_radio_mask_valid = true;
            adapter->transaction_radio_mask = channel_mask;
        }
    }

    rak3172_downlink_t downlink;
    if (rak3172_at_parse_downlink(line, length, &downlink) == NODE_OK) {
        (void)enqueue_downlink(adapter, &downlink);
    }
}

static void process_transaction_tokens(rak3172_lorawan_t *adapter,
                                       const uint8_t *data,
                                       size_t length)
{
    if (adapter == NULL || data == NULL || length == 0u) {
        return;
    }

    rak3172_event_t event = rak3172_at_parse_event(data, length);
    if (event != RAK3172_EVENT_NONE) {
        adapter->transaction_event = event;
    }
    if (token_present(data, length, "AT_BUSY_ERROR")) {
        adapter->transaction_busy_error = true;
        adapter->transaction_error = true;
    } else if (token_present(data, length, "ERROR") ||
               token_present(data, length, "AT_PARAM_ERROR")) {
        adapter->transaction_error = true;
    }
}

static bool consume_complete_unterminated_event(rak3172_lorawan_t *adapter)
{
    static const char *const terminal_events[] = {
        "+EVT:JOINED",
        "+EVT:TX_DONE",
        "+EVT:SEND CONFIRMED OK",
        "+EVT:SEND_CONFIRMED_OK",
        "+EVT:SEND OK",
        "+EVT:SEND CONFIRMED FAILED",
        "+EVT:SEND_CONFIRMED_FAILED",
        "+EVT:SEND FAILED",
    };

    if (adapter == NULL || adapter->line_length == 0u) {
        return false;
    }

    for (size_t index = 0u;
         index < sizeof(terminal_events) / sizeof(terminal_events[0]);
         ++index) {
        if (!line_equals(adapter->line_buffer, adapter->line_length,
                         terminal_events[index])) {
            continue;
        }
        process_line(adapter, adapter->line_buffer, adapter->line_length);
        adapter->line_length = 0u;
        return true;
    }
    return false;
}

static void process_rx_chunk(rak3172_lorawan_t *adapter,
                             const uint8_t *data,
                             size_t length)
{
    if (adapter == NULL || data == NULL) {
        return;
    }

    for (size_t index = 0u; index < length; ++index) {
        uint8_t byte = data[index];
        if (byte == '\r' || byte == '\n') {
            if (adapter->line_length > 0u) {
                process_line(adapter, adapter->line_buffer,
                             adapter->line_length);
                adapter->line_length = 0u;
            }
            continue;
        }

        if (adapter->line_length < sizeof(adapter->line_buffer)) {
            adapter->line_buffer[adapter->line_length++] = byte;
        } else {
            /*
             * Discard an overlong line at its next delimiter. The command
             * transaction will then time out or report an invalid response.
             */
            continue;
        }
    }

    /*
     * RUI3 can expose an idle-delimited asynchronous event without the line
     * ending in the same receive window. Transaction completion must not wait
     * for a later CR/LF that may arrive after the deadline.
     */
    if (adapter->line_length > 0u) {
        if (!consume_complete_unterminated_event(adapter)) {
            process_transaction_tokens(adapter, adapter->line_buffer,
                                       adapter->line_length);
        }
    }
}

static node_status_t transaction_status(const rak3172_lorawan_t *adapter,
                                         rak3172_wait_mode_t mode)
{
    if (adapter == NULL) {
        return NODE_ERR_INVALID;
    }
    if (adapter->transaction_error) {
        return NODE_ERR_STATE;
    }

    switch (mode) {
    case RAK3172_WAIT_OK:
        return adapter->transaction_ok ? NODE_OK : NODE_ERR_NOT_FOUND;
    case RAK3172_WAIT_JOIN:
        if (adapter->transaction_event == RAK3172_EVENT_JOINED ||
            (adapter->transaction_join_status_valid &&
             adapter->transaction_joined)) {
            return NODE_OK;
        }
        if (adapter->transaction_event == RAK3172_EVENT_JOIN_FAILED) {
            return NODE_ERR_STATE;
        }
        return NODE_ERR_NOT_FOUND;
    case RAK3172_WAIT_JOIN_STATUS:
        if (adapter->transaction_join_status_valid) {
            return adapter->transaction_joined ? NODE_OK : NODE_ERR_STATE;
        }
        return NODE_ERR_NOT_FOUND;
    case RAK3172_WAIT_JOIN_ASYNC:
        if (adapter->transaction_event == RAK3172_EVENT_JOINED ||
            (adapter->transaction_join_status_valid &&
             adapter->transaction_joined)) {
            return NODE_OK;
        }
        if (adapter->transaction_event == RAK3172_EVENT_JOIN_FAILED) {
            return NODE_ERR_STATE;
        }
        return NODE_ERR_NOT_FOUND;
    case RAK3172_WAIT_SEND:
        if (adapter->transaction_event == RAK3172_EVENT_SEND_OK) {
            return NODE_OK;
        }
        if (adapter->transaction_event == RAK3172_EVENT_SEND_FAILED) {
            return NODE_ERR_STATE;
        }
        return NODE_ERR_NOT_FOUND;
    case RAK3172_WAIT_RSSI:
        return adapter->transaction_rssi_valid ? NODE_OK : NODE_ERR_NOT_FOUND;
    case RAK3172_WAIT_BAND:
        return adapter->transaction_radio_band_valid ? NODE_OK
                                                      : NODE_ERR_NOT_FOUND;
    case RAK3172_WAIT_MASK:
        return adapter->transaction_radio_mask_valid ? NODE_OK
                                                      : NODE_ERR_NOT_FOUND;
    default:
        return NODE_ERR_INVALID;
    }
}

static node_status_t wait_for_transaction(rak3172_lorawan_t *adapter,
                                           const uint8_t *command,
                                           size_t command_length,
                                           rak3172_wait_mode_t mode,
                                           uint32_t timeout_ms)
{
    if (adapter == NULL || !adapter->initialized ||
        adapter->transport_hal.uart_transfer == NULL ||
        (command_length > 0u && command == NULL) || timeout_ms == 0u) {
        return NODE_ERR_INVALID;
    }

    reset_transaction(adapter, mode);
    uint32_t start_ms = adapter_millis(adapter);
    size_t poll_count = 0u;
    size_t no_progress_count = 0u;
    bool first_transfer = true;
    node_status_t result_status = NODE_ERR_TIMEOUT;
    adapter->transaction_active = true;

    for (;;) {
        uint8_t response[RAK3172_LORAWAN_TRANSFER_BUFFER_BYTES];
        size_t response_length = 0u;
        uint32_t transfer_timeout = remaining_timeout(adapter, start_ms,
                                                      timeout_ms);
        if (transfer_timeout > RAK3172_LORAWAN_SERVICE_SLICE_MS) {
            transfer_timeout = RAK3172_LORAWAN_SERVICE_SLICE_MS;
        }
        const uint8_t *tx = first_transfer ? command : &receive_poll_token;
        size_t tx_length = first_transfer ? command_length : 0u;
        int transfer_result = adapter->transport_hal.uart_transfer(
            adapter->transport_hal.ctx, adapter->config.uart_port, tx,
            tx_length,
            response, sizeof(response), &response_length, transfer_timeout);
        node_status_t transfer_status = map_uart_result(transfer_result);
        if (transfer_status != NODE_OK && transfer_status != NODE_ERR_TIMEOUT) {
            result_status = transfer_status;
            break;
        }
        bool received_progress = false;
        if (transfer_status == NODE_OK) {
            if (response_length > sizeof(response)) {
                result_status = NODE_ERR_FULL;
                break;
            }
            if (response_length > 0u) {
                process_rx_chunk(adapter, response, response_length);
                received_progress = true;
            }

            node_status_t status = transaction_status(adapter, mode);
            if (status != NODE_ERR_NOT_FOUND) {
                result_status = status;
                break;
            }
        }

        if (timeout_expired(adapter, start_ms, timeout_ms, poll_count)) {
            result_status = NODE_ERR_TIMEOUT;
            break;
        }
        if (received_progress) {
            first_transfer = false;
            ++poll_count;
            continue;
        }

        service_hook(adapter);

        first_transfer = false;
        ++poll_count;
        uint32_t before_delay = adapter_millis(adapter);
        if (adapter->transport_hal.delay_ms != NULL) {
            adapter->transport_hal.delay_ms(adapter->transport_hal.ctx, 1u);
        }
        if (adapter->transport_hal.millis == NULL) {
            result_status = NODE_ERR_TIMEOUT;
            break;
        }
        if (adapter_millis(adapter) == before_delay) {
            ++no_progress_count;
            if (no_progress_count >= 64u) {
                result_status = NODE_ERR_TIMEOUT;
                break;
            }
        } else {
            no_progress_count = 0u;
        }
    }

    adapter->transaction_active = false;
    return result_status;
}

static node_status_t wait_for_retryable_control_transaction(
    rak3172_lorawan_t *adapter,
    const uint8_t *command,
    size_t command_length,
    rak3172_wait_mode_t mode,
    uint32_t timeout_ms)
{
    if (adapter == NULL || adapter->transport_hal.millis == NULL ||
        adapter->transport_hal.delay_ms == NULL) {
        return wait_for_transaction(adapter, command, command_length, mode,
                                    timeout_ms);
    }

    uint32_t start_ms = adapter_millis(adapter);
    for (;;) {
        uint32_t elapsed = (uint32_t)(adapter_millis(adapter) - start_ms);
        if (elapsed >= timeout_ms) {
            return NODE_ERR_TIMEOUT;
        }
        uint32_t remaining_ms = timeout_ms - elapsed;
        node_status_t status = wait_for_transaction(
            adapter, command, command_length, mode, remaining_ms);
        if (status != NODE_ERR_STATE || !adapter->transaction_busy_error) {
            return status;
        }

        elapsed = (uint32_t)(adapter_millis(adapter) - start_ms);
        if (elapsed >= timeout_ms) {
            return status;
        }
        uint32_t delay_ms = RAK3172_LORAWAN_BUSY_RETRY_DELAY_MS;
        uint32_t remaining_after_error = timeout_ms - elapsed;
        if (delay_ms > remaining_after_error) {
            delay_ms = remaining_after_error;
        }
        if (delay_ms == 0u) {
            return status;
        }
        adapter->transport_hal.delay_ms(adapter->transport_hal.ctx, delay_ms);
    }
}

static node_status_t poll_for_downlink(rak3172_lorawan_t *adapter)
{
    if (adapter == NULL || !adapter->initialized ||
        adapter->transport_hal.uart_transfer == NULL) {
        return NODE_ERR_INVALID;
    }

    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t command_length = 0u;
    node_status_t command_status = rak3172_at_build_query(
        "AT+RECV=?", command, sizeof(command), &command_length);
    if (command_status != NODE_OK) {
        return command_status;
    }

    uint8_t response[RAK3172_LORAWAN_TRANSFER_BUFFER_BYTES];
    size_t response_length = 0u;
    int result = adapter->transport_hal.uart_transfer(
        adapter->transport_hal.ctx, adapter->config.uart_port,
        (const uint8_t *)command, command_length,
        response, sizeof(response), &response_length,
        adapter->config.receive_poll_timeout_ms);
    node_status_t transfer_status = map_uart_result(result);
    if (transfer_status == NODE_ERR_TIMEOUT) {
        return NODE_ERR_NOT_FOUND;
    }
    if (transfer_status != NODE_OK) {
        return transfer_status;
    }
    if (response_length > sizeof(response)) {
        return NODE_ERR_FULL;
    }
    if (response_length > 0u) {
        process_rx_chunk(adapter, response, response_length);
    }
    return NODE_OK;
}

static node_status_t peek_downlink(const rak3172_lorawan_t *adapter,
                                   rak3172_downlink_t *downlink)
{
    if (adapter == NULL || downlink == NULL) {
        return NODE_ERR_INVALID;
    }
    if (adapter->downlink_count == 0u) {
        return adapter->downlink_overflow ? NODE_ERR_FULL : NODE_ERR_NOT_FOUND;
    }
    *downlink = adapter->downlink_queue[adapter->downlink_head];
    return NODE_OK;
}

static node_status_t ensure_downlink_available(rak3172_lorawan_t *adapter)
{
    rak3172_downlink_t ignored;
    node_status_t status = peek_downlink(adapter, &ignored);
    if (status == NODE_OK || status == NODE_ERR_FULL) {
        return status;
    }
    status = poll_for_downlink(adapter);
    if (status != NODE_OK) {
        return status;
    }
    return peek_downlink(adapter, &ignored);
}

void rak3172_lorawan_config_set_defaults(rak3172_lorawan_config_t *config)
{
    if (config == NULL) {
        return;
    }

    memset(config, 0, sizeof(*config));
    config->uart_port = NODE_UART_RAK3172;
    config->uart.baud = RAK3172_AT_DEFAULT_BAUD;
    config->uart.data_bits = 8u;
    config->uart.stop_bits = 1u;
    config->uart.parity = NODE_UART_PARITY_NONE;
    config->uplink_port = RAK3172_LORAWAN_DEFAULT_UPLINK_PORT;
    config->command_timeout_ms =
        RAK3172_LORAWAN_DEFAULT_COMMAND_TIMEOUT_MS;
    config->join_timeout_ms = RAK3172_LORAWAN_DEFAULT_JOIN_TIMEOUT_MS;
    config->receive_poll_timeout_ms =
        RAK3172_LORAWAN_DEFAULT_RECEIVE_POLL_TIMEOUT_MS;
    config->join_retry_interval_s =
        RAK3172_LORAWAN_DEFAULT_JOIN_RETRY_INTERVAL_S;
    config->join_retry_count = RAK3172_LORAWAN_DEFAULT_JOIN_RETRY_COUNT;
}

void rak3172_lorawan_config_set_us915(rak3172_lorawan_config_t *config)
{
    if (config == NULL) {
        return;
    }
    config->radio_profile.enabled = true;
    config->radio_profile.band = RAK3172_LORAWAN_US915_BAND;
    config->radio_profile.channel_mask = RAK3172_LORAWAN_US915_CHANNEL_MASK;
}

void rak3172_lorawan_config_set_cn470(rak3172_lorawan_config_t *config)
{
    if (config == NULL) {
        return;
    }
    config->radio_profile.enabled = true;
    config->radio_profile.band = RAK3172_LORAWAN_CN470_BAND;
    config->radio_profile.channel_mask = RAK3172_LORAWAN_CN470_CHANNEL_MASK;
}

static node_status_t configure_radio_value(rak3172_lorawan_t *adapter,
                                            const char *command,
                                            rak3172_wait_mode_t mode,
                                            uint32_t timeout_ms)
{
    char buffer[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t length = 0u;
    node_status_t status = rak3172_at_build_query(
        command, buffer, sizeof(buffer), &length);
    if (status != NODE_OK) {
        return status;
    }
    return wait_for_retryable_control_transaction(
        adapter, (const uint8_t *)buffer, length, mode, timeout_ms);
}

node_status_t rak3172_lorawan_configure_radio(rak3172_lorawan_t *adapter)
{
    if (adapter == NULL || !adapter->initialized) {
        return NODE_ERR_INVALID;
    }
    const rak3172_radio_profile_t *profile = &adapter->config.radio_profile;
    if (!profile->enabled) {
        return NODE_OK;
    }
    if (profile->band == 0u || profile->channel_mask == 0u) {
        return NODE_ERR_INVALID;
    }

    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t command_length = 0u;
    node_status_t status = rak3172_at_build_band_set(
        profile->band, command, sizeof(command), &command_length);
    if (status != NODE_OK) {
        return status;
    }
    status = wait_for_retryable_control_transaction(
        adapter, (const uint8_t *)command, command_length, RAK3172_WAIT_OK,
        adapter->config.command_timeout_ms);
    if (status != NODE_OK) {
        return status;
    }

    status = configure_radio_value(adapter, "AT+BAND=?", RAK3172_WAIT_BAND,
                                   adapter->config.command_timeout_ms);
    if (status != NODE_OK ||
        adapter->transaction_radio_band != profile->band) {
        return status == NODE_OK ? NODE_ERR_STATE : status;
    }

    status = rak3172_at_build_mask_set(
        profile->channel_mask, command, sizeof(command), &command_length);
    if (status != NODE_OK) {
        return status;
    }
    status = wait_for_retryable_control_transaction(
        adapter, (const uint8_t *)command, command_length, RAK3172_WAIT_OK,
        adapter->config.command_timeout_ms);
    if (status != NODE_OK) {
        return status;
    }

    status = configure_radio_value(adapter, "AT+MASK=?", RAK3172_WAIT_MASK,
                                   adapter->config.command_timeout_ms);
    if (status != NODE_OK ||
        adapter->transaction_radio_mask != profile->channel_mask) {
        return status == NODE_OK ? NODE_ERR_STATE : status;
    }
    return NODE_OK;
}

node_status_t rak3172_lorawan_init(rak3172_lorawan_t *adapter,
                                   node_hal_t *hal,
                                   const rak3172_lorawan_config_t *config)
{
    if (adapter == NULL || hal == NULL || hal->uart_configure == NULL ||
        hal->uart_transfer == NULL) {
        return NODE_ERR_INVALID;
    }

    rak3172_lorawan_config_t normalized;
    rak3172_lorawan_config_set_defaults(&normalized);
    if (config != NULL) {
        normalized = *config;
        if (normalized.uart.baud == 0u) {
            normalized.uart.baud = RAK3172_AT_DEFAULT_BAUD;
        }
        if (normalized.uart.data_bits == 0u) {
            normalized.uart.data_bits = 8u;
        }
        if (normalized.uart.stop_bits == 0u) {
            normalized.uart.stop_bits = 1u;
        }
        if (normalized.uplink_port == 0u) {
            normalized.uplink_port = RAK3172_LORAWAN_DEFAULT_UPLINK_PORT;
        }
        if (normalized.command_timeout_ms == 0u) {
            normalized.command_timeout_ms =
                RAK3172_LORAWAN_DEFAULT_COMMAND_TIMEOUT_MS;
        }
        if (normalized.join_timeout_ms == 0u) {
            normalized.join_timeout_ms =
                RAK3172_LORAWAN_DEFAULT_JOIN_TIMEOUT_MS;
        }
        if (normalized.join_retry_interval_s == 0u) {
            normalized.join_retry_interval_s =
                RAK3172_LORAWAN_DEFAULT_JOIN_RETRY_INTERVAL_S;
        }
    }

    if (normalized.uart_port >= NODE_UART_COUNT ||
        normalized.uart.baud == 0u ||
        normalized.uart.data_bits < 5u ||
        normalized.uart.data_bits > 9u ||
        (normalized.uart.stop_bits != 1u &&
         normalized.uart.stop_bits != 2u) ||
        normalized.uart.parity > NODE_UART_PARITY_ODD ||
        normalized.uplink_port == 0u ||
        normalized.uplink_port > RAK3172_AT_MAX_PORT ||
        normalized.command_timeout_ms == 0u ||
        normalized.join_timeout_ms == 0u ||
        normalized.join_retry_interval_s < 7u ||
         normalized.join_retry_interval_s > 255u ||
         normalized.join_retry_count > 255u ||
         (normalized.radio_profile.enabled &&
          (normalized.radio_profile.band == 0u ||
           normalized.radio_profile.channel_mask == 0u))) {
        return NODE_ERR_INVALID;
    }

    memset(adapter, 0, sizeof(*adapter));
    adapter->transport_hal = *hal;
    adapter->config = normalized;
    if (adapter->transport_hal.uart_configure(
            adapter->transport_hal.ctx, normalized.uart_port,
            &normalized.uart) != 0) {
        return NODE_ERR_IO;
    }
    adapter->initialized = true;
    if (adapter->config.radio_profile.enabled) {
        node_status_t radio_status = rak3172_lorawan_configure_radio(adapter);
        if (radio_status != NODE_OK) {
            adapter->initialized = false;
            return radio_status;
        }
    }
    return NODE_OK;
}

node_status_t rak3172_lorawan_attach_hal(
    node_hal_t *hal,
    rak3172_lorawan_t *adapter,
    const rak3172_lorawan_config_t *config)
{
    if (hal == NULL || adapter == NULL) {
        return NODE_ERR_INVALID;
    }

    node_status_t status = rak3172_lorawan_init(adapter, hal, config);
    if (status != NODE_OK) {
        return status;
    }

    hal->lorawan_ctx = adapter;
    hal->lorawan_join = rak3172_lorawan_hal_join;
    hal->lorawan_send = rak3172_lorawan_hal_send;
    hal->lorawan_send_port = rak3172_lorawan_hal_send_port;
    hal->lorawan_receive = rak3172_lorawan_hal_receive;
    hal->lorawan_get_rssi = rak3172_lorawan_hal_get_rssi;
    return NODE_OK;
}

void rak3172_lorawan_set_service_hook(
    rak3172_lorawan_t *adapter,
    rak3172_lorawan_service_fn service_fn,
    void *service_context)
{
    if (adapter == NULL) {
        return;
    }
    adapter->service_fn = service_fn;
    adapter->service_context = service_context;
}

node_status_t rak3172_lorawan_join(rak3172_lorawan_t *adapter,
                                   uint32_t timeout_ms)
{
    if (adapter == NULL || !adapter->initialized) {
        return NODE_ERR_INVALID;
    }
    if (adapter->joined) {
        return NODE_OK;
    }
    if (timeout_ms == 0u) {
        timeout_ms = adapter->config.join_timeout_ms;
    }

    uint32_t start_ms = adapter_millis(adapter);
    char status_command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t status_command_length = 0u;
    node_status_t status = rak3172_at_build_query(
        "AT+NJS=?", status_command, sizeof(status_command),
        &status_command_length);
    if (status != NODE_OK) {
        return status;
    }

    /*
     * RAK3172 keeps its LoRaWAN MAC state across an STM32 reset. Query it
     * before starting a new Join so a joined module is adopted locally and an
     * in-progress asynchronous Join is never duplicated with AT+JOIN.
     */
    status = wait_for_transaction(
        adapter, (const uint8_t *)status_command, status_command_length,
        RAK3172_WAIT_JOIN_STATUS, timeout_ms);
    if (status == NODE_OK && adapter->transaction_join_status_valid) {
        if (adapter->transaction_joined) {
            adapter->joined = true;
            return NODE_OK;
        }
    } else if (status == NODE_ERR_STATE && adapter->transaction_busy_error) {
        uint32_t elapsed = (uint32_t)(adapter_millis(adapter) - start_ms);
        if (elapsed >= timeout_ms) {
            adapter->joined = false;
            return NODE_ERR_TIMEOUT;
        }
        status = wait_for_transaction(
            adapter, &receive_poll_token, 0u, RAK3172_WAIT_JOIN_ASYNC,
            timeout_ms - elapsed);
        if (status == NODE_OK) {
            adapter->joined = true;
        } else {
            adapter->joined = false;
        }
        return status;
    } else if (status != NODE_ERR_STATE ||
               !adapter->transaction_join_status_valid) {
        adapter->joined = false;
        return status;
    }

    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t command_length = 0u;
    status = rak3172_at_build_join(
        command, sizeof(command), adapter->config.join_retry_interval_s,
        adapter->config.join_retry_count, &command_length);
    if (status != NODE_OK) {
        return status;
    }

    uint32_t elapsed = (uint32_t)(adapter_millis(adapter) - start_ms);
    if (elapsed >= timeout_ms) {
        adapter->joined = false;
        return NODE_ERR_TIMEOUT;
    }
    status = wait_for_transaction(
        adapter, (const uint8_t *)command, command_length, RAK3172_WAIT_JOIN,
        timeout_ms - elapsed);
    if (status == NODE_ERR_STATE && adapter->transaction_busy_error) {
        elapsed = (uint32_t)(adapter_millis(adapter) - start_ms);
        if (elapsed >= timeout_ms) {
            adapter->joined = false;
            return NODE_ERR_TIMEOUT;
        }
        status = wait_for_transaction(
            adapter, &receive_poll_token, 0u, RAK3172_WAIT_JOIN_ASYNC,
            timeout_ms - elapsed);
    }
    if (status == NODE_OK) {
        adapter->joined = true;
    } else {
        adapter->joined = false;
    }
    return status;
}

static node_status_t set_confirmed_mode(rak3172_lorawan_t *adapter,
                                         bool confirmed,
                                         uint32_t timeout_ms)
{
    if (adapter->confirmed_mode_valid &&
        adapter->confirmed_mode == confirmed) {
        return NODE_OK;
    }

    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t command_length = 0u;
    const char *mode = confirmed ? "AT+CFM=1" : "AT+CFM=0";
    node_status_t status = rak3172_at_build_query(
        mode, command, sizeof(command), &command_length);
    if (status != NODE_OK) {
        return status;
    }
    status = wait_for_transaction(adapter, (const uint8_t *)command,
                                  command_length, RAK3172_WAIT_OK,
                                  timeout_ms);
    if (status == NODE_OK) {
        adapter->confirmed_mode_valid = true;
        adapter->confirmed_mode = confirmed;
    }
    return status;
}

node_status_t rak3172_lorawan_send_port(rak3172_lorawan_t *adapter,
                                        uint8_t port,
                                        const uint8_t *data,
                                        size_t length,
                                        bool confirmed,
                                        uint32_t ack_timeout_ms)
{
    if (adapter == NULL || !adapter->initialized ||
        (data == NULL && length > 0u) || length == 0u ||
        length > RAK3172_AT_MAX_PAYLOAD_BYTES || port == 0u ||
        port > RAK3172_AT_MAX_PORT) {
        return NODE_ERR_INVALID;
    }

    uint32_t timeout_ms =
        ack_timeout_ms == 0u ? adapter->config.command_timeout_ms
                             : ack_timeout_ms;
    node_status_t status = set_confirmed_mode(adapter, confirmed, timeout_ms);
    if (status != NODE_OK) {
        return status;
    }

    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t command_length = 0u;
    status = rak3172_at_build_send(
        port, data, length, command,
        sizeof(command), &command_length);
    if (status != NODE_OK) {
        return status;
    }
    return wait_for_retryable_control_transaction(
        adapter, (const uint8_t *)command, command_length, RAK3172_WAIT_SEND,
        timeout_ms);
}

node_status_t rak3172_lorawan_send(rak3172_lorawan_t *adapter,
                                   const uint8_t *data,
                                   size_t length,
                                   bool confirmed,
                                   uint32_t ack_timeout_ms)
{
    if (adapter == NULL) {
        return NODE_ERR_INVALID;
    }
    return rak3172_lorawan_send_port(
        adapter, adapter->config.uplink_port, data, length, confirmed,
        ack_timeout_ms);
}

node_status_t rak3172_lorawan_receive_downlink(
    rak3172_lorawan_t *adapter,
    rak3172_downlink_t *downlink)
{
    if (adapter == NULL || downlink == NULL || !adapter->initialized) {
        return NODE_ERR_INVALID;
    }

    node_status_t status = ensure_downlink_available(adapter);
    if (status != NODE_OK) {
        return status;
    }
    return pop_downlink(adapter, downlink);
}

node_status_t rak3172_lorawan_receive(rak3172_lorawan_t *adapter,
                                      uint8_t *data,
                                      size_t capacity,
                                      size_t *length)
{
    if (adapter == NULL || length == NULL ||
        (data == NULL && capacity > 0u) || !adapter->initialized) {
        return NODE_ERR_INVALID;
    }
    *length = 0u;

    rak3172_downlink_t downlink;
    node_status_t status = ensure_downlink_available(adapter);
    if (status != NODE_OK) {
        return status;
    }
    status = peek_downlink(adapter, &downlink);
    if (status != NODE_OK) {
        return status;
    }
    if (capacity < downlink.payload_length ||
        (downlink.payload_length > 0u && data == NULL)) {
        return NODE_ERR_FULL;
    }
    memcpy(data, downlink.payload, downlink.payload_length);
    status = pop_downlink(adapter, &downlink);
    if (status != NODE_OK) {
        *length = 0u;
        return status;
    }
    *length = downlink.payload_length;
    return NODE_OK;
}

node_status_t rak3172_lorawan_get_rssi(rak3172_lorawan_t *adapter,
                                       int32_t *rssi_dbm)
{
    if (adapter == NULL || rssi_dbm == NULL || !adapter->initialized) {
        return NODE_ERR_INVALID;
    }

    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t command_length = 0u;
    node_status_t status = rak3172_at_build_query(
        "AT+RSSI=?", command, sizeof(command), &command_length);
    if (status != NODE_OK) {
        return status;
    }

    status = wait_for_transaction(
        adapter, (const uint8_t *)command, command_length,
        RAK3172_WAIT_RSSI, adapter->config.command_timeout_ms);
    if (status == NODE_OK) {
        *rssi_dbm = adapter->transaction_rssi_dbm;
    }
    return status;
}

bool rak3172_lorawan_is_joined(const rak3172_lorawan_t *adapter)
{
    return adapter != NULL && adapter->initialized && adapter->joined;
}

int rak3172_lorawan_hal_join(void *context, uint32_t timeout_ms)
{
    rak3172_lorawan_t *adapter = (rak3172_lorawan_t *)context;
    return rak3172_lorawan_join(adapter, timeout_ms) == NODE_OK ? 0 : -1;
}

int rak3172_lorawan_hal_send(void *context,
                             const uint8_t *data,
                             size_t length,
                             bool confirmed,
                             uint32_t ack_timeout_ms)
{
    rak3172_lorawan_t *adapter = (rak3172_lorawan_t *)context;
    return rak3172_lorawan_send(adapter, data, length, confirmed,
                                ack_timeout_ms) == NODE_OK
               ? 0
               : -1;
}

int rak3172_lorawan_hal_send_port(void *context,
                                  uint8_t port,
                                  const uint8_t *data,
                                  size_t length,
                                  bool confirmed,
                                  uint32_t ack_timeout_ms)
{
    rak3172_lorawan_t *adapter = (rak3172_lorawan_t *)context;
    return rak3172_lorawan_send_port(adapter, port, data, length, confirmed,
                                      ack_timeout_ms) == NODE_OK
               ? 0
               : -1;
}

int rak3172_lorawan_hal_receive(void *context,
                                uint8_t *data,
                                size_t capacity,
                                size_t *length)
{
    rak3172_lorawan_t *adapter = (rak3172_lorawan_t *)context;
    node_status_t status = rak3172_lorawan_receive(
        adapter, data, capacity, length);
    if (status == NODE_OK || status == NODE_ERR_NOT_FOUND) {
        if (status == NODE_ERR_NOT_FOUND && length != NULL) {
            *length = 0u;
        }
        return 0;
    }
    return -1;
}

int rak3172_lorawan_hal_get_rssi(void *context, int32_t *rssi_dbm)
{
    rak3172_lorawan_t *adapter = (rak3172_lorawan_t *)context;
    return rak3172_lorawan_get_rssi(adapter, rssi_dbm) == NODE_OK ? 0 : -1;
}
