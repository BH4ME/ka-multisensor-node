#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "rak3172_lorawan.h"

#define TEST_SCRIPT_CAPACITY 32u
#define TEST_COMMAND_CAPACITY 600u

typedef struct {
    uint32_t now_ms;
    node_uart_config_t configured_uart;
    size_t configure_count;
    const char *responses[TEST_SCRIPT_CAPACITY];
    int results[TEST_SCRIPT_CAPACITY];
    size_t script_count;
    size_t script_index;
    char commands[TEST_SCRIPT_CAPACITY][TEST_COMMAND_CAPACITY];
    size_t command_count;
    uint32_t service_count;
    uint32_t delay_count;
    uint32_t max_transfer_timeout_ms;
} test_hal_context_t;

static uint32_t test_millis(void *context)
{
    const test_hal_context_t *test = (const test_hal_context_t *)context;
    return test->now_ms;
}

static void test_delay(void *context, uint32_t delay_ms)
{
    test_hal_context_t *test = (test_hal_context_t *)context;
    test->now_ms += delay_ms;
    ++test->delay_count;
}

static int test_uart_configure(void *context,
                               node_uart_id_t port,
                               const node_uart_config_t *config)
{
    test_hal_context_t *test = (test_hal_context_t *)context;
    if (port != NODE_UART_RAK3172 || config == NULL) {
        return -1;
    }
    test->configured_uart = *config;
    ++test->configure_count;
    return 0;
}

static int test_uart_transfer(void *context,
                              node_uart_id_t port,
                              const uint8_t *tx,
                              size_t tx_length,
                              uint8_t *rx,
                              size_t rx_capacity,
                              size_t *rx_length,
                              uint32_t timeout_ms)
{
    test_hal_context_t *test = (test_hal_context_t *)context;
    if (port != NODE_UART_RAK3172 || rx == NULL || rx_length == NULL ||
        (tx_length > 0u && tx == NULL) ||
        test->command_count >= TEST_SCRIPT_CAPACITY) {
        return -1;
    }
    if (timeout_ms > test->max_transfer_timeout_ms) {
        test->max_transfer_timeout_ms = timeout_ms;
    }

    if (tx_length > 0u) {
        if (tx_length >= TEST_COMMAND_CAPACITY) {
            return -1;
        }
        memcpy(test->commands[test->command_count], tx, tx_length);
        test->commands[test->command_count][tx_length] = '\0';
        ++test->command_count;
    }

    *rx_length = 0u;
    if (test->script_index >= test->script_count) {
        return 0;
    }

    size_t script_index = test->script_index++;
    if (test->results[script_index] != 0) {
        return test->results[script_index];
    }
    const char *response = test->responses[script_index];
    size_t response_length =
        response == NULL ? 0u : strlen(response);
    if (response_length > rx_capacity) {
        return -1;
    }
    if (response_length > 0u) {
        memcpy(rx, response, response_length);
    }
    *rx_length = response_length;
    return 0;
}

static void test_service_hook(void *context)
{
    test_hal_context_t *test = (test_hal_context_t *)context;
    if (test != NULL) {
        ++test->service_count;
    }
}

static node_hal_t make_test_hal(test_hal_context_t *test)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = test;
    hal.millis = test_millis;
    hal.delay_ms = test_delay;
    hal.uart_configure = test_uart_configure;
    hal.uart_transfer = test_uart_transfer;
    return hal;
}

static void append_response(test_hal_context_t *test,
                            const char *response)
{
    assert(test->script_count < TEST_SCRIPT_CAPACITY);
    test->responses[test->script_count] = response;
    test->results[test->script_count] = 0;
    ++test->script_count;
}

static void append_result(test_hal_context_t *test, int result)
{
    assert(test->script_count < TEST_SCRIPT_CAPACITY);
    test->responses[test->script_count] = NULL;
    test->results[test->script_count] = result;
    ++test->script_count;
}

static rak3172_lorawan_t init_adapter(test_hal_context_t *test,
                                      node_hal_t *hal)
{
    rak3172_lorawan_t adapter;
    rak3172_lorawan_config_t config;
    rak3172_lorawan_config_set_defaults(&config);
    config.command_timeout_ms = 8u;
    config.join_timeout_ms = 20u;
    *hal = make_test_hal(test);
    assert(rak3172_lorawan_init(&adapter, hal, &config) == NODE_OK);
    return adapter;
}

static void test_us915_radio_profile_is_written_and_verified(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "AT+BAND=5\r\nOK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "AT+MASK=00FF\r\nOK\r\n");

    node_hal_t hal = make_test_hal(&test);
    rak3172_lorawan_config_t config;
    rak3172_lorawan_config_set_defaults(&config);
    rak3172_lorawan_config_set_us915(&config);
    config.command_timeout_ms = 8u;
    rak3172_lorawan_t adapter;
    assert(rak3172_lorawan_init(&adapter, &hal, &config) == NODE_OK);
    assert(test.command_count == 4u);
    assert(strcmp(test.commands[0], "AT+BAND=5\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+BAND=?\r\n") == 0);
    assert(strcmp(test.commands[2], "AT+MASK=00FF\r\n") == 0);
    assert(strcmp(test.commands[3], "AT+MASK=?\r\n") == 0);
}

static void test_cn470_radio_profile_is_written_and_verified(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "AT+BAND=1\r\nOK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "AT+MASK=0001\r\nOK\r\n");

    node_hal_t hal = make_test_hal(&test);
    rak3172_lorawan_config_t config;
    rak3172_lorawan_config_set_defaults(&config);
    rak3172_lorawan_config_set_cn470(&config);
    config.command_timeout_ms = 8u;
    rak3172_lorawan_t adapter;
    assert(rak3172_lorawan_init(&adapter, &hal, &config) == NODE_OK);
    assert(test.command_count == 4u);
    assert(strcmp(test.commands[0], "AT+BAND=1\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+BAND=?\r\n") == 0);
    assert(strcmp(test.commands[2], "AT+MASK=0001\r\n") == 0);
    assert(strcmp(test.commands[3], "AT+MASK=?\r\n") == 0);
}

static void test_init_and_join(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "AT+NJS=0\r\nOK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:JOINED\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    assert(test.configure_count == 1u);
    assert(test.configured_uart.baud == 115200u);
    assert(test.configured_uart.data_bits == 8u);
    assert(test.configured_uart.stop_bits == 1u);
    assert(test.configured_uart.parity == NODE_UART_PARITY_NONE);
    assert(rak3172_lorawan_join(&adapter, 20u) == NODE_OK);
    assert(rak3172_lorawan_is_joined(&adapter));
    assert(strcmp(test.commands[0], "AT+NJS=?\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+JOIN=1:0:8:1\r\n") == 0);
    assert(test.command_count == 2u);
}

static void test_join_waits_for_existing_async_transaction(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "AT_BUSY_ERROR\r\n");
    append_response(&test, "+EVT:JOINED\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    assert(rak3172_lorawan_join(&adapter, 1000u) == NODE_OK);
    assert(rak3172_lorawan_is_joined(&adapter));
    assert(test.command_count == 1u);
    assert(strcmp(test.commands[0], "AT+NJS=?\r\n") == 0);
}

static void test_join_adopts_existing_module_session(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "AT+NJS=1\r\nOK\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    assert(rak3172_lorawan_join(&adapter, 20u) == NODE_OK);
    assert(rak3172_lorawan_is_joined(&adapter));
    assert(test.command_count == 1u);
    assert(strcmp(test.commands[0], "AT+NJS=?\r\n") == 0);
}

static void test_attach_hal_installs_dedicated_context(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "AT+NJS=0\r\nOK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:JOINED\r\n");

    node_hal_t hal = make_test_hal(&test);
    rak3172_lorawan_t adapter;
    rak3172_lorawan_config_t config;
    rak3172_lorawan_config_set_defaults(&config);
    config.join_timeout_ms = 20u;

    assert(rak3172_lorawan_attach_hal(&hal, &adapter, &config) == NODE_OK);
    assert(hal.ctx == &test);
    assert(hal.lorawan_ctx == &adapter);
    assert(hal.lorawan_join != NULL);
    assert(hal.lorawan_send != NULL);
    assert(hal.lorawan_receive != NULL);
    assert(hal.lorawan_get_rssi != NULL);
    assert(hal.lorawan_join(hal.lorawan_ctx, 20u) == 0);
    assert(rak3172_lorawan_is_joined(&adapter));
}

static void test_confirmed_send_and_cached_downlink(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "AT+NJS=0\r\nOK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:JOINED\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test,
                    "\r\n+EVT:SEND CONFIRMED OK\r\n"
                    "AT+RECV=45:112233\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    assert(rak3172_lorawan_join(&adapter, 20u) == NODE_OK);
    const uint8_t payload[] = {0xA5u, 0x5Au};
    assert(rak3172_lorawan_send(&adapter, payload, sizeof(payload), true,
                                20u) == NODE_OK);
    assert(strcmp(test.commands[2], "AT+CFM=1\r\n") == 0);
    assert(strcmp(test.commands[3], "AT+SEND=2:A55A\r\n") == 0);

    uint8_t received[3] = {0u};
    size_t received_length = 0u;
    assert(rak3172_lorawan_receive(&adapter, received, sizeof(received),
                                   &received_length) == NODE_OK);
    assert(received_length == 3u);
    assert(memcmp(received, (const uint8_t[]){0x11u, 0x22u, 0x33u}, 3u) ==
           0);
    assert(test.script_index == 5u);
}

static void test_explicit_port_send_uses_requested_port(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:TX_DONE\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t payload[] = {0xC3u, 0x01u};
    assert(rak3172_lorawan_send_port(&adapter, 3u, payload, sizeof(payload),
                                     false, 20u) == NODE_OK);
    assert(strcmp(test.commands[0], "AT+CFM=0\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+SEND=3:C301\r\n") == 0);
}

static void test_split_downlink_is_cached_across_polls(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "AT+RECV=7:AB");
    append_response(&test, "CD\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    uint8_t received[2] = {0u};
    size_t received_length = 0u;

    assert(rak3172_lorawan_receive(&adapter, received, sizeof(received),
                                   &received_length) ==
           NODE_ERR_NOT_FOUND);
    assert(rak3172_lorawan_receive(&adapter, received, sizeof(received),
                                   &received_length) == NODE_OK);
    assert(received_length == 2u);
    assert(received[0] == 0xABu);
    assert(received[1] == 0xCDu);
    assert(strcmp(test.commands[0], "AT+RECV=?\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+RECV=?\r\n") == 0);
}

static void test_rui3_receive_query_and_event_downlink(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:TX_DONE\r\n");
    append_response(&test, "45:112233\r\nOK\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t payload[] = {0xA5u};
    assert(rak3172_lorawan_send(&adapter, payload, sizeof(payload), false,
                                20u) == NODE_OK);

    uint8_t received[3] = {0u};
    size_t received_length = 0u;
    assert(rak3172_lorawan_receive(&adapter, received, sizeof(received),
                                   &received_length) == NODE_OK);
    assert(received_length == 3u);
    assert(memcmp(received, (const uint8_t[]){0x11u, 0x22u, 0x33u}, 3u) ==
           0);
    assert(strcmp(test.commands[1], "AT+SEND=2:A5\r\n") == 0);
    assert(strcmp(test.commands[2], "AT+RECV=?\r\n") == 0);
}

static void test_unterminated_rui3_send_event_completes_transaction(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:TX_DONE");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t payload[] = {0xA5u};
    assert(rak3172_lorawan_send(&adapter, payload, sizeof(payload), false,
                                20u) == NODE_OK);
    assert(adapter.transaction_event == RAK3172_EVENT_SEND_OK);
    assert(adapter.line_length == 0u);
    assert(strcmp(test.commands[0], "AT+CFM=0\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+SEND=2:A5\r\n") == 0);
}

static void test_unterminated_send_event_is_not_reused_by_next_send(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:TX_DONE");
    append_response(&test, "OK\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t first_payload[] = {0xA5u};
    const uint8_t second_payload[] = {0x5Au};
    assert(rak3172_lorawan_send(&adapter, first_payload,
                                sizeof(first_payload), false, 20u) == NODE_OK);
    assert(rak3172_lorawan_send(&adapter, second_payload,
                                sizeof(second_payload), false, 20u) ==
           NODE_ERR_TIMEOUT);
    assert(strcmp(test.commands[1], "AT+SEND=2:A5\r\n") == 0);
    assert(strcmp(test.commands[2], "AT+SEND=2:5A\r\n") == 0);
}

static void test_send_retries_transient_busy_error(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "AT_BUSY_ERROR\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:TX_DONE\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t payload[] = {0xA5u};
    assert(rak3172_lorawan_send(&adapter, payload, sizeof(payload), false,
                                1000u) == NODE_OK);
    assert(test.command_count == 3u);
    assert(strcmp(test.commands[0], "AT+CFM=0\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+SEND=2:A5\r\n") == 0);
    assert(strcmp(test.commands[2], "AT+SEND=2:A5\r\n") == 0);
    assert(test.now_ms >= RAK3172_LORAWAN_BUSY_RETRY_DELAY_MS);
}

static void test_split_unterminated_rui3_send_event_completes_transaction(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+");
    append_response(&test, "EVT:TX_DONE");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t payload[] = {0xA5u};
    assert(rak3172_lorawan_send(&adapter, payload, sizeof(payload), false,
                                20u) == NODE_OK);
    assert(adapter.transaction_event == RAK3172_EVENT_SEND_OK);
    assert(strcmp(test.commands[0], "AT+CFM=0\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+SEND=2:A5\r\n") == 0);
}

static void test_partial_rui3_event_repolls_without_delay(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:TX_DO");
    append_response(&test, "NE\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t payload[] = {0xA5u};
    assert(rak3172_lorawan_send(&adapter, payload, sizeof(payload), false,
                                20u) == NODE_OK);
    assert(adapter.transaction_event == RAK3172_EVENT_SEND_OK);
    assert(test.delay_count == 0u);
    assert(strcmp(test.commands[0], "AT+CFM=0\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+SEND=2:A5\r\n") == 0);
}

static void test_partial_downlink_survives_next_send_transaction(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "OK\r\n");
    append_response(&test, "OK\r\n");
    append_response(
        &test,
        "+EVT:TX_DONE\r\n+EVT:RX_1:-33:9:UNICAST:2:CA");
    append_response(&test, "FE\r\nOK\r\n");
    append_response(&test, "+EVT:TX_DONE\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    const uint8_t first_payload[] = {0xA5u};
    const uint8_t second_payload[] = {0x5Au};
    assert(rak3172_lorawan_send(&adapter, first_payload,
                                sizeof(first_payload), false, 20u) == NODE_OK);
    assert(adapter.line_length > 0u);

    assert(rak3172_lorawan_send(&adapter, second_payload,
                                sizeof(second_payload), false, 20u) == NODE_OK);

    uint8_t received[2] = {0u};
    size_t received_length = 0u;
    assert(rak3172_lorawan_receive(&adapter, received, sizeof(received),
                                   &received_length) == NODE_OK);
    assert(received_length == 2u);
    assert(received[0] == 0xCAu);
    assert(received[1] == 0xFEu);
    assert(test.command_count == 3u);
    assert(strcmp(test.commands[0], "AT+CFM=0\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+SEND=2:A5\r\n") == 0);
    assert(strcmp(test.commands[2], "AT+SEND=2:5A\r\n") == 0);
}

static void test_rssi_and_unconfirmed_mode(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "\r\nAT+RSSI=?\r\n-99\r\nOK\r\n");
    append_response(&test, "OK\r\n");
    append_response(&test, "+EVT:SEND OK\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    int32_t rssi_dbm = 0;
    assert(rak3172_lorawan_get_rssi(&adapter, &rssi_dbm) == NODE_OK);
    assert(rssi_dbm == -99);

    const uint8_t payload[] = {0x01u};
    assert(rak3172_lorawan_send(&adapter, payload, sizeof(payload), false,
                                20u) == NODE_OK);
    assert(strcmp(test.commands[0], "AT+RSSI=?\r\n") == 0);
    assert(strcmp(test.commands[1], "AT+CFM=0\r\n") == 0);
    assert(strcmp(test.commands[2], "AT+SEND=2:01\r\n") == 0);
}

static void test_timeout_and_io_errors(void)
{
    test_hal_context_t timeout_test;
    memset(&timeout_test, 0, sizeof(timeout_test));
    node_hal_t timeout_hal;
    rak3172_lorawan_t timeout_adapter =
        init_adapter(&timeout_test, &timeout_hal);
    int32_t rssi_dbm = 0;
    assert(rak3172_lorawan_get_rssi(&timeout_adapter, &rssi_dbm) ==
           NODE_ERR_TIMEOUT);

    test_hal_context_t io_test;
    memset(&io_test, 0, sizeof(io_test));
    append_result(&io_test, -1);
    node_hal_t io_hal;
    rak3172_lorawan_t io_adapter = init_adapter(&io_test, &io_hal);
    assert(rak3172_lorawan_get_rssi(&io_adapter, &rssi_dbm) == NODE_ERR_IO);

    test_hal_context_t explicit_timeout_test;
    memset(&explicit_timeout_test, 0, sizeof(explicit_timeout_test));
    append_result(&explicit_timeout_test, NODE_ERR_TIMEOUT);
    node_hal_t explicit_timeout_hal;
    rak3172_lorawan_t explicit_timeout_adapter =
        init_adapter(&explicit_timeout_test, &explicit_timeout_hal);
    assert(rak3172_lorawan_get_rssi(&explicit_timeout_adapter, &rssi_dbm) ==
           NODE_ERR_TIMEOUT);
}

static void test_long_transaction_services_background_work(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    rak3172_lorawan_set_service_hook(&adapter, test_service_hook, &test);

    assert(rak3172_lorawan_join(&adapter, 100u) == NODE_ERR_TIMEOUT);
    assert(test.service_count > 0u);
    assert(test.max_transfer_timeout_ms <=
           RAK3172_LORAWAN_SERVICE_SLICE_MS);
    assert(!adapter.transaction_active);
}

static void test_rejected_join_and_send(void)
{
    test_hal_context_t join_test;
    memset(&join_test, 0, sizeof(join_test));
    append_response(&join_test, "AT+NJS=0\r\nOK\r\n");
    append_response(&join_test, "+EVT:JOIN FAILED\r\n");
    node_hal_t join_hal;
    rak3172_lorawan_t join_adapter = init_adapter(&join_test, &join_hal);
    assert(rak3172_lorawan_join(&join_adapter, 20u) == NODE_ERR_STATE);
    assert(!rak3172_lorawan_is_joined(&join_adapter));

    test_hal_context_t send_test;
    memset(&send_test, 0, sizeof(send_test));
    append_response(&send_test, "OK\r\n");
    append_response(&send_test, "+EVT:SEND CONFIRMED FAILED\r\n");
    node_hal_t send_hal;
    rak3172_lorawan_t send_adapter = init_adapter(&send_test, &send_hal);
    const uint8_t payload[] = {0x55u};
    assert(rak3172_lorawan_send(&send_adapter, payload, sizeof(payload), true,
                                20u) == NODE_ERR_STATE);
}

static void test_small_receive_buffer_does_not_drop_downlink(void)
{
    test_hal_context_t test;
    memset(&test, 0, sizeof(test));
    append_response(&test, "AT+RECV=3:CAFE\r\n");

    node_hal_t hal;
    rak3172_lorawan_t adapter = init_adapter(&test, &hal);
    uint8_t small[1] = {0u};
    size_t length = 0u;
    assert(rak3172_lorawan_receive(&adapter, small, sizeof(small),
                                   &length) == NODE_ERR_FULL);

    uint8_t data[2] = {0u};
    assert(rak3172_lorawan_receive(&adapter, data, sizeof(data), &length) ==
           NODE_OK);
    assert(length == 2u);
    assert(data[0] == 0xCAu);
    assert(data[1] == 0xFEu);
}

int main(void)
{
    test_us915_radio_profile_is_written_and_verified();
    test_cn470_radio_profile_is_written_and_verified();
    test_init_and_join();
    test_join_waits_for_existing_async_transaction();
    test_join_adopts_existing_module_session();
    test_attach_hal_installs_dedicated_context();
    test_confirmed_send_and_cached_downlink();
    test_explicit_port_send_uses_requested_port();
    test_split_downlink_is_cached_across_polls();
    test_rui3_receive_query_and_event_downlink();
    test_unterminated_rui3_send_event_completes_transaction();
    test_unterminated_send_event_is_not_reused_by_next_send();
    test_send_retries_transient_busy_error();
    test_split_unterminated_rui3_send_event_completes_transaction();
    test_partial_rui3_event_repolls_without_delay();
    test_partial_downlink_survives_next_send_transaction();
    test_rssi_and_unconfirmed_mode();
    test_timeout_and_io_errors();
    test_long_transaction_services_background_work();
    test_rejected_join_and_send();
    test_small_receive_buffer_does_not_drop_downlink();
    return 0;
}
