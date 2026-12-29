#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "rak3172_at.h"

static void test_build_join_and_queries(void)
{
    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t length = 0u;
    assert(rak3172_at_build_join(command, sizeof(command), 10u, 8u,
                                 &length) == NODE_OK);
    assert(strcmp(command, "AT+JOIN=1:0:10:8\r\n") == 0);
    assert(length == strlen(command));

    assert(rak3172_at_build_query("AT+NJS=?", command, sizeof(command),
                                  &length) == NODE_OK);
    assert(strcmp(command, "AT+NJS=?\r\n") == 0);

    assert(rak3172_at_build_band_set(5u, command, sizeof(command), &length) ==
           NODE_OK);
    assert(strcmp(command, "AT+BAND=5\r\n") == 0);

    assert(rak3172_at_build_mask_set(0x00FFu, command, sizeof(command),
                                     &length) == NODE_OK);
    assert(strcmp(command, "AT+MASK=00FF\r\n") == 0);
    assert(rak3172_at_build_mask_set(0u, command, sizeof(command), &length) ==
           NODE_ERR_INVALID);
}

static void test_parse_radio_profile(void)
{
    static const uint8_t band_response[] =
        "\r\nAT+BAND=?\r\nAT+BAND=5\r\nOK\r\n";
    uint8_t band = 0u;
    assert(rak3172_at_parse_band(band_response, sizeof(band_response) - 1u,
                                 &band) == NODE_OK);
    assert(band == 5u);

    static const uint8_t mask_response[] =
        "\r\nAT+MASK=?\r\nAT+MASK=00FF\r\nOK\r\n";
    uint16_t channel_mask = 0u;
    assert(rak3172_at_parse_mask(mask_response,
                                 sizeof(mask_response) - 1u,
                                 &channel_mask) == NODE_OK);
    assert(channel_mask == 0x00FFu);
}

static void test_build_send_hex(void)
{
    const uint8_t payload[] = {0x00u, 0xA5u, 0xFFu};
    char command[RAK3172_AT_COMMAND_MAX_BYTES];
    size_t length = 0u;
    assert(rak3172_at_build_send(12u, payload, sizeof(payload), command,
                                 sizeof(command), &length) == NODE_OK);
    assert(strcmp(command, "AT+SEND=12:00A5FF\r\n") == 0);
    assert(length == strlen(command));

    assert(rak3172_at_build_send(0u, payload, sizeof(payload), command,
                                 sizeof(command), &length) == NODE_ERR_INVALID);

    const uint8_t one_byte[] = {0xABu};
    char exact[16];
    assert(rak3172_at_build_send(1u, one_byte, sizeof(one_byte), exact,
                                 sizeof(exact), &length) == NODE_OK);
    assert(strcmp(exact, "AT+SEND=1:AB\r\n") == 0);

    char too_small[14];
    assert(rak3172_at_build_send(1u, one_byte, sizeof(one_byte), too_small,
                                 sizeof(too_small), &length) == NODE_ERR_FULL);
}

static void test_parse_join_and_send_events(void)
{
    static const uint8_t joined[] =
        "\r\nAT+JOIN=1:0:10:8\r\nOK\r\n+EVT:JOINED\r\n";
    assert(rak3172_at_parse_event(joined, sizeof(joined) - 1u) ==
           RAK3172_EVENT_JOINED);

    static const uint8_t failed[] = "\r\n+EVT:SEND CONFIRMED FAILED\r\n";
    assert(rak3172_at_parse_event(failed, sizeof(failed) - 1u) ==
           RAK3172_EVENT_SEND_FAILED);

    static const uint8_t rui3_join_failed[] =
        "\r\n+EVT:JOIN_FAILED_RX_TIMEOUT\r\n";
    assert(rak3172_at_parse_event(rui3_join_failed,
                                  sizeof(rui3_join_failed) - 1u) ==
           RAK3172_EVENT_JOIN_FAILED);

    static const uint8_t rui3_tx_done[] = "\r\n+EVT:TX_DONE\r\n";
    assert(rak3172_at_parse_event(rui3_tx_done, sizeof(rui3_tx_done) - 1u) ==
           RAK3172_EVENT_SEND_OK);

    static const uint8_t rui3_confirmed[] =
        "\r\n+EVT:SEND_CONFIRMED_OK\r\n";
    assert(rak3172_at_parse_event(rui3_confirmed,
                                  sizeof(rui3_confirmed) - 1u) ==
           RAK3172_EVENT_SEND_OK);
}

static void test_parse_status_rssi_and_downlink(void)
{
    static const uint8_t status[] = "\r\nAT+NJS=1\r\nOK\r\n";
    bool joined = false;
    assert(rak3172_at_parse_join_status(status, sizeof(status) - 1u,
                                        &joined) == NODE_OK);
    assert(joined);

    static const uint8_t rssi_response[] =
        "\r\nAT+RSSI=?\r\n-97\r\nOK\r\n";
    int32_t rssi_dbm = 0;
    assert(rak3172_at_parse_rssi(rssi_response, sizeof(rssi_response) - 1u,
                                 &rssi_dbm) == NODE_OK);
    assert(rssi_dbm == -97);

    static const uint8_t response[] =
        "\r\nAT+RECV=45:112233\r\nOK\r\n";
    rak3172_downlink_t downlink;
    assert(rak3172_at_parse_downlink(response, sizeof(response) - 1u,
                                     &downlink) == NODE_OK);
    assert(downlink.port == 45u);
    assert(downlink.payload_length == 3u);
    assert(downlink.payload[0] == 0x11u);
    assert(downlink.payload[1] == 0x22u);
    assert(downlink.payload[2] == 0x33u);

    static const uint8_t rui3_event[] =
        "\r\n+EVT:RX_1:-70:8:UNICAST:7:CAFE\r\n";
    assert(rak3172_at_parse_downlink(rui3_event, sizeof(rui3_event) - 1u,
                                     &downlink) == NODE_OK);
    assert(downlink.port == 7u);
    assert(downlink.payload_length == 2u);
    assert(downlink.payload[0] == 0xCAu);
    assert(downlink.payload[1] == 0xFEu);

    static const uint8_t rui3_query[] = "\r\n45:112233\r\nOK\r\n";
    assert(rak3172_at_parse_downlink(rui3_query, sizeof(rui3_query) - 1u,
                                     &downlink) == NODE_OK);
    assert(downlink.port == 45u);
    assert(downlink.payload_length == 3u);

    static const uint8_t empty[] = "\r\nAT+RECV=0:\r\nOK\r\n";
    assert(rak3172_at_parse_downlink(empty, sizeof(empty) - 1u, &downlink) ==
           NODE_ERR_NOT_FOUND);

    static const uint8_t invalid_port[] = "\r\nAT+RECV=234:AA\r\n";
    assert(rak3172_at_parse_downlink(invalid_port,
                                     sizeof(invalid_port) - 1u,
                                     &downlink) == NODE_ERR_INVALID);
}

int main(void)
{
    test_build_join_and_queries();
    test_parse_radio_profile();
    test_build_send_hex();
    test_parse_join_and_send_events();
    test_parse_status_rssi_and_downlink();
    return 0;
}
