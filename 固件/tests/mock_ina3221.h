#ifndef MOCK_INA3221_H
#define MOCK_INA3221_H
#include "ina3221.h"

/* 正常板的最小寄存器模型。超时和故障注入见 test_ina3221.c。 */
static uint16_t mock_config;
static uint16_t mock_tp5_mv = 5000;
static uint16_t mock_tp10_mv = 3296;
static unsigned mock_starts;
static unsigned mock_sag_at;

static int mock_ina_write(void *ctx, node_i2c_id_t bus, uint8_t address,
                          const uint8_t *data, size_t length)
{
    (void)ctx;
    if (bus != NODE_I2C_1 || address != 0x40 || length != 3 || data[0] != 0) {
        return -1;
    }
    mock_config = ((uint16_t)data[1] << 8) | data[2];
    if (mock_config == 0x7123) {
        ++mock_starts;
    }
    return 0;
}

static int mock_ina_read(void *ctx, node_i2c_id_t bus, uint8_t address,
                         const uint8_t *tx, size_t n, uint8_t *rx, size_t length)
{
    (void)ctx;
    if (bus != NODE_I2C_1 || address != 0x40 || length != 2 || n != 1) {
        return -1;
    }
    uint16_t data;
    switch (tx[0]) {
    case 0xfe: data = 0x5449; break;
    case 0xff: data = 0x3220; break;
    case 0x00: data = mock_config; break;
    case 0x0f: data = mock_config == 0x7123; break;
    case 0x01: data = 0xc180; break;
    case 0x02: data = 5000; break;
    case 0x03: data = 50 * 8; break;
    case 0x04: data = mock_tp5_mv; break;
    case 0x05: data = 55 * 8; break;
    case 0x06: data = mock_sag_at && mock_starts == mock_sag_at ? 3096 : mock_tp10_mv; break;
    default: return -1;
    }
    rx[0] = data >> 8;
    rx[1] = (uint8_t)data;
    return 0;
}
#endif
