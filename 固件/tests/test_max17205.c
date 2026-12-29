#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "max17205.h"

typedef struct {
    uint16_t regs[256];
    size_t write_count;
    uint8_t last_write_reg;
    uint16_t last_write_value;
} max17205_test_context_t;

static int test_i2c_write(void *context,
                          node_i2c_id_t bus,
                          uint8_t address,
                          const uint8_t *data,
                          size_t length)
{
    max17205_test_context_t *test = context;
    assert(test != NULL);
    assert(bus == NODE_I2C_1);
    assert(address == MAX17205_I2C_ADDRESS);
    assert(data != NULL);
    assert(length == 3u);
    uint16_t value = (uint16_t)data[1] | (uint16_t)((uint16_t)data[2] << 8u);
    test->regs[data[0]] = value;
    test->last_write_reg = data[0];
    test->last_write_value = value;
    ++test->write_count;
    return 0;
}

static int test_i2c_write_read(void *context,
                               node_i2c_id_t bus,
                               uint8_t address,
                               const uint8_t *tx,
                               size_t tx_length,
                               uint8_t *rx,
                               size_t rx_length)
{
    max17205_test_context_t *test = context;
    assert(test != NULL);
    assert(bus == NODE_I2C_1);
    assert(tx != NULL);
    assert(tx_length == 1u);
    assert(rx != NULL);
    assert(rx_length == 2u);
    uint8_t expected_address =
        (tx[0] == MAX17205_REG_NPACK_CFG ||
         tx[0] == MAX17205_REG_NRSENSE)
            ? MAX17205_NVM_I2C_ADDRESS
            : MAX17205_I2C_ADDRESS;
    assert(address == expected_address);
    uint16_t value = test->regs[tx[0]];
    rx[0] = (uint8_t)value;
    rx[1] = (uint8_t)(value >> 8u);
    return 0;
}

int main(void)
{
    max17205_test_context_t context;
    memset(&context, 0, sizeof(context));
    context.regs[MAX17205_REG_DEVICE_NAME] = 0x1725u;
    context.regs[MAX17205_REG_NPACK_CFG] = 0x0A02u;
    context.regs[MAX17205_REG_NRSENSE] = MAX17205_NRSENSE_10_MOHM;
    context.regs[MAX17205_REG_PACK_CFG] = 0x0A02u;
    context.regs[MAX17205_REG_STATUS] = 0x0002u;
    context.regs[MAX17205_REG_FSTAT] = 0u;
    context.regs[MAX17205_REG_BATT] = 5840u; /* 7.300 V */
    context.regs[MAX17205_REG_CURRENT] = (uint16_t)(int16_t)-800;
    context.regs[MAX17205_REG_REP_SOC] = 0x5780u; /* 87.5% */
    context.regs[MAX17205_REG_REP_CAP] = 2000u; /* 1000 mAh */
    context.regs[MAX17205_REG_FULL_CAP_REP] = 2400u; /* 1200 mAh */

    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = &context;
    hal.i2c_write = test_i2c_write;
    hal.i2c_write_read = test_i2c_write_read;

    max17205_t gauge;
    assert(max17205_init(&gauge, &hal) == NODE_OK);
    assert(gauge.address == MAX17205_I2C_ADDRESS);
    assert(gauge.device_name == 0x1725u);
    assert(gauge.npack_cfg == 0x0A02u);
    assert(gauge.nrsense == MAX17205_NRSENSE_10_MOHM);
    assert(max17205_configure_2s_direct(&gauge, &hal) == NODE_OK);
    assert(gauge.runtime_configured);
    assert(context.last_write_reg == MAX17205_REG_PACK_CFG);
    assert(context.last_write_value == MAX17205_PACK_CFG_2S_DIRECT);

    max17205_measurement_t measurement;
    assert(max17205_read(&gauge, &hal, &measurement) == NODE_OK);
    assert(measurement.pack_cfg == MAX17205_PACK_CFG_2S_DIRECT);
    assert(measurement.battery_mv == 7300);
    assert(measurement.battery_ma == -125);
    assert(measurement.soc_permille == 875);
    assert(measurement.rep_cap_mah == 1000);
    assert(measurement.full_cap_rep_mah == 1200);
    assert(measurement.data_ready);
    assert(measurement.soc_provisional);

    context.regs[MAX17205_REG_FSTAT] = MAX17205_FSTAT_DNR_MASK;
    assert(max17205_read(&gauge, &hal, &measurement) == NODE_OK);
    assert(!measurement.data_ready);

    context.regs[MAX17205_REG_NRSENSE] = 0x0200u;
    max17205_t bad_gauge;
    assert(max17205_init(&bad_gauge, &hal) == NODE_OK);
    assert(max17205_configure_2s_direct(&bad_gauge, &hal) == NODE_ERR_STATE);
    assert(!bad_gauge.runtime_configured);

    context.regs[MAX17205_REG_NRSENSE] = MAX17205_NRSENSE_10_MOHM;
    context.regs[MAX17205_REG_DEVICE_NAME] = 0x1724u;
    max17205_t wrong_device;
    assert(max17205_init(&wrong_device, &hal) == NODE_ERR_STATE);
    assert(!wrong_device.register_map_confirmed);
    return 0;
}
