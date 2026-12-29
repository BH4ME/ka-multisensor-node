#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "node_lorawan_fragment.h"

static void test_out_of_order_and_duplicate_reassembly(void)
{
    uint8_t original[170];
    for (size_t index = 0u; index < sizeof(original); ++index) {
        original[index] = (uint8_t)(index * 13u + 7u);
    }

    assert(node_lorawan_fragment_count(sizeof(original)) == 6u);
    uint8_t fragments[6][NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES];
    size_t lengths[6] = {0u};
    for (size_t index = 0u; index < 6u; ++index) {
        assert(node_lorawan_fragment_encode(
                   0x12345678u, index, original, sizeof(original),
                   fragments[index], sizeof(fragments[index]), &lengths[index]) ==
               NODE_OK);
        assert(lengths[index] ==
               NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES || index == 5u);
    }

    node_lorawan_reassembler_t reassembler;
    node_lorawan_reassembler_reset(&reassembler);
    uint8_t output[sizeof(original)];
    size_t output_length = 0u;
    bool complete = false;
    const size_t order[] = {3u, 0u, 5u, 1u, 3u, 2u, 4u};
    for (size_t item = 0u; item < sizeof(order) / sizeof(order[0]); ++item) {
        size_t index = order[item];
        node_status_t status = node_lorawan_reassembler_accept(
            &reassembler, fragments[index], lengths[index], 100u + (uint32_t)item,
            output, sizeof(output), &output_length, &complete);
        if (item + 1u < sizeof(order) / sizeof(order[0])) {
            assert(status == NODE_ERR_NOT_FOUND);
            assert(!complete);
        } else {
            assert(status == NODE_OK);
            assert(complete);
        }
    }
    assert(output_length == sizeof(original));
    assert(memcmp(output, original, sizeof(original)) == 0);
}

static void test_legacy_payload_and_timeout(void)
{
    const uint8_t legacy[] = {0xA5u, 0x5Au, 0x04u, 0x08u, 0x00u};
    node_lorawan_reassembler_t reassembler;
    node_lorawan_reassembler_reset(&reassembler);
    uint8_t output[64];
    size_t output_length = 0u;
    bool complete = false;
    assert(node_lorawan_reassembler_accept(
               &reassembler, legacy, sizeof(legacy), 0u, output, sizeof(output),
               &output_length, &complete) == NODE_OK);
    assert(complete && output_length == sizeof(legacy));

    uint8_t original[70];
    memset(original, 0xA5, sizeof(original));
    uint8_t first[NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES];
    size_t first_length = 0u;
    assert(node_lorawan_fragment_encode(
               9u, 0u, original, sizeof(original), first, sizeof(first),
               &first_length) == NODE_OK);
    assert(node_lorawan_reassembler_accept(
               &reassembler, first, first_length, 1u, output, sizeof(output),
               &output_length, &complete) == NODE_ERR_NOT_FOUND);
    assert(!complete);

    uint8_t second[NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES];
    size_t second_length = 0u;
    assert(node_lorawan_fragment_encode(
               9u, 1u, original, sizeof(original), second, sizeof(second),
               &second_length) == NODE_OK);
    assert(node_lorawan_reassembler_accept(
               &reassembler, second, second_length,
               NODE_LORAWAN_FRAGMENT_TIMEOUT_MS + 1u, output, sizeof(output),
               &output_length, &complete) == NODE_ERR_NOT_FOUND);
    assert(!complete);
}

static void test_malformed_and_conflicting_duplicate(void)
{
    uint8_t original[70];
    memset(original, 0x11, sizeof(original));
    uint8_t fragment[NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES];
    size_t fragment_length = 0u;
    assert(node_lorawan_fragment_encode(
               1u, 0u, original, sizeof(original), fragment, sizeof(fragment),
               &fragment_length) == NODE_OK);

    node_lorawan_reassembler_t reassembler;
    node_lorawan_reassembler_reset(&reassembler);
    uint8_t output[sizeof(original)];
    size_t output_length = 0u;
    bool complete = false;
    uint8_t bad[sizeof(fragment)];
    memcpy(bad, fragment, fragment_length);
    bad[2] = 2u;
    assert(node_lorawan_reassembler_accept(
               &reassembler, bad, fragment_length, 0u, output, sizeof(output),
               &output_length, &complete) == NODE_ERR_INVALID);

    assert(node_lorawan_reassembler_accept(
               &reassembler, fragment, fragment_length, 1u, output, sizeof(output),
               &output_length, &complete) == NODE_ERR_NOT_FOUND);
    bad[2] = NODE_LORAWAN_FRAGMENT_VERSION;
    bad[14] ^= 0xFFu;
    assert(node_lorawan_reassembler_accept(
               &reassembler, bad, fragment_length, 2u, output, sizeof(output),
               &output_length, &complete) == NODE_ERR_CRC);
}

int main(void)
{
    test_out_of_order_and_duplicate_reassembly();
    test_legacy_payload_and_timeout();
    test_malformed_and_conflicting_duplicate();
    return 0;
}
