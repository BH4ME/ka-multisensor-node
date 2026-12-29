#include "ws302_modbus.h"

#include <string.h>

#define MODBUS_READ_HOLDING_REGISTERS 0x03u
#define MODBUS_RESPONSE_HEADER_BYTES 3u
#define MODBUS_CRC_BYTES 2u

static uint16_t crc16_modbus(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    for (size_t index = 0u; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 1u) != 0u ? (uint16_t)((crc >> 1u) ^ 0xA001u) : (uint16_t)(crc >> 1u);
        }
    }
    return crc;
}

static float decode_ws302_float(uint16_t low_word, uint16_t high_word)
{
    /* WS302 sends the low 16-bit word first, with big-endian bytes in each word. */
    uint32_t bits = ((uint32_t)high_word << 16u) | low_word;
    float value = 0.0f;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void decode_reading(ws302_reading_t *reading, const uint8_t *register_bytes,
                           size_t register_count)
{
    memset(reading, 0, sizeof(*reading));
    for (size_t index = 0u; index < register_count; ++index) {
        size_t offset = index * 2u;
        reading->registers[index] = ((uint16_t)register_bytes[offset] << 8u) |
                                    register_bytes[offset + 1u];
    }

    const uint16_t *registers = reading->registers;
    reading->state1 = registers[0];
    reading->direction_deg = registers[1];
    reading->relative_speed_mps = decode_ws302_float(registers[2], registers[3]);
    reading->relative_valid = (reading->state1 & (1u << 1u)) != 0u;

    /* Short requests leave the extended measurements and their flags at zero. */
    if (register_count > 40u) {
        reading->true_direction_deg = decode_ws302_float(registers[35], registers[36]);
        reading->true_speed_mps = decode_ws302_float(registers[39], registers[40]);
        reading->true_direction_valid = (reading->state1 & (1u << 11u)) != 0u;
        reading->true_speed_valid = (reading->state1 & (1u << 12u)) != 0u;
    }
    if (register_count > 51u) {
        reading->state2 = registers[51];
    }
    if (register_count > 75u) {
        reading->gust_mps = decode_ws302_float(registers[73], registers[74]);
        reading->gust_valid = (reading->state2 & (1u << 4u)) != 0u;
    }
}

void ws302_config_set_defaults(ws302_config_t *config)
{
    if (config == NULL) {
        return;
    }
    config->address = WS302_MODBUS_ADDRESS;
    config->register_start = 0u;
    config->register_count = WS302_MODBUS_REGISTER_COUNT;
    config->timeout_ms = 450u;
}

node_status_t ws302_read(node_hal_t *hal,
                         const ws302_config_t *config,
                         ws302_reading_t *reading)
{
    if (hal == NULL || config == NULL || reading == NULL ||
        hal->uart_configure == NULL ||
        (hal->uart_transfer == NULL && hal->rs485_transfer == NULL) ||
        config->address == 0u || config->address > 247u ||
        config->register_count == 0u || config->register_count > WS302_MODBUS_REGISTER_COUNT) {
        return NODE_ERR_INVALID;
    }

    const node_uart_config_t uart_config = {
        .baud = WS302_MODBUS_BAUD,
        .data_bits = WS302_MODBUS_DATA_BITS,
        .stop_bits = WS302_MODBUS_STOP_BITS,
        .parity = NODE_UART_PARITY_EVEN
    };
    if (hal->uart_configure(hal->ctx, NODE_UART_WS302, &uart_config) != 0) {
        return NODE_ERR_IO;
    }

    uint8_t request[8] = {
        config->address,
        MODBUS_READ_HOLDING_REGISTERS,
        (uint8_t)(config->register_start >> 8u),
        (uint8_t)config->register_start,
        (uint8_t)(config->register_count >> 8u),
        (uint8_t)config->register_count,
        0u,
        0u
    };
    /* Register addresses use high byte first. The Modbus CRC uses low byte first. */
    uint16_t request_crc = crc16_modbus(request, sizeof(request) - MODBUS_CRC_BYTES);
    request[6] = (uint8_t)request_crc;
    request[7] = (uint8_t)(request_crc >> 8u);

    uint8_t response[MODBUS_RESPONSE_HEADER_BYTES +
                     WS302_MODBUS_REGISTER_COUNT * 2u + MODBUS_CRC_BYTES];
    size_t response_length = 0u;
    int result;
    /* On the board, the RS485 callback switches DE back to receive even on error. */
    if (hal->rs485_transfer != NULL) {
        result = hal->rs485_transfer(
            hal->ctx, NODE_UART_WS302, request, sizeof(request), response,
            sizeof(response), &response_length, config->timeout_ms);
    } else {
        result = hal->uart_transfer(
            hal->ctx, NODE_UART_WS302, request, sizeof(request), response,
            sizeof(response), &response_length, config->timeout_ms);
    }
    if (result != 0) {
        return NODE_ERR_IO;
    }
    size_t register_byte_count = (size_t)config->register_count * 2u;
    size_t expected_length = MODBUS_RESPONSE_HEADER_BYTES + register_byte_count + MODBUS_CRC_BYTES;
    if (response_length != expected_length ||
        response[0] != config->address || response[1] != MODBUS_READ_HOLDING_REGISTERS ||
        response[2] != register_byte_count) {
        return NODE_ERR_IO;
    }

    size_t crc_offset = response_length - MODBUS_CRC_BYTES;
    uint16_t response_crc = (uint16_t)response[crc_offset] |
                            ((uint16_t)response[crc_offset + 1u] << 8u);
    if (crc16_modbus(response, crc_offset) != response_crc) {
        return NODE_ERR_CRC;
    }

    /* Publish readings only after the complete reply passes the CRC check. */
    decode_reading(reading, &response[MODBUS_RESPONSE_HEADER_BYTES], config->register_count);
    return NODE_OK;
}
