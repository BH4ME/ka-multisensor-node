#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "bq25798.h"

typedef struct {
    uint8_t regs[0x49u];
    uint8_t writes[16u][3u];
    size_t write_count;
    bool charge_enable_levels[4u];
    size_t charge_enable_count;
    int fail_read_register;
    bool clamp_input_current;
    bool charge_enable_stuck;
} bq_test_context_t;

static void test_delay(void *context, uint32_t delay_ms)
{
    (void)context;
    (void)delay_ms;
}

static int test_i2c_write(void *context,
                          node_i2c_id_t bus,
                          uint8_t address,
                          const uint8_t *data,
                          size_t length)
{
    bq_test_context_t *test = context;
    assert(bus == NODE_I2C_1);
    assert(address == BQ25798_I2C_ADDRESS);
    assert(length == 2u || length == 3u);
    assert(test->write_count < 16u);
    memcpy(test->writes[test->write_count], data, length);
    test->regs[data[0]] = data[1];
    if (data[0] == BQ25798_REG_CHARGER_CONTROL_0) {
        assert(test->charge_enable_count != 0u && test->charge_enable_levels[0]);
        assert((data[1] & 0x20u) == 0u);
        if (test->charge_enable_stuck) {
            test->regs[data[0]] |= 0x20u;
        }
    }
    if (length == 3u) {
        test->regs[(uint8_t)(data[0] + 1u)] = data[2];
    }
    if (test->clamp_input_current &&
        data[0] == BQ25798_REG_INPUT_CURRENT_LIMIT &&
        length == 3u) {
        uint16_t requested = ((uint16_t)data[1] << 8u) | data[2];
        uint16_t effective = requested > 5u ? (uint16_t)(requested - 5u) : 0u;
        test->regs[data[0]] = (uint8_t)(effective >> 8u);
        test->regs[(uint8_t)(data[0] + 1u)] = (uint8_t)effective;
    }
    if (data[0] == BQ25798_REG_ADC_CONTROL) {
        if ((data[1] & BQ25798_ADC_ENABLE_MASK) != 0u) {
            test->regs[BQ25798_REG_CHARGER_STATUS_3] |=
                BQ25798_ADC_DONE_MASK;
        } else {
            test->regs[BQ25798_REG_CHARGER_STATUS_3] &=
                (uint8_t)~BQ25798_ADC_DONE_MASK;
        }
    }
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
    bq_test_context_t *test = context;
    assert(bus == NODE_I2C_1);
    assert(address == BQ25798_I2C_ADDRESS);
    assert(tx_length == 1u);
    assert(rx_length == 1u || rx_length == 2u);
    if (test->fail_read_register >= 0 &&
        tx[0] == (uint8_t)test->fail_read_register) {
        return -1;
    }
    rx[0] = test->regs[tx[0]];
    if (rx_length == 2u) {
        rx[1] = test->regs[(uint8_t)(tx[0] + 1u)];
    }
    return 0;
}

static bool test_gpio_write(void *context, node_signal_t signal, bool level)
{
    bq_test_context_t *test = context;
    assert(signal == NODE_SIGNAL_PMIC_CE);
    assert(test->charge_enable_count < 4u);
    test->charge_enable_levels[test->charge_enable_count++] = level;
    return level;
}

int main(void)
{
    bq_test_context_t context;
    memset(&context, 0, sizeof(context));
    context.fail_read_register = -1;
    context.regs[BQ25798_REG_PART_INFORMATION] =
        BQ25798_PART_NUMBER | 0x01u;
    context.regs[BQ25798_REG_CHARGER_CONTROL_0] = 0xA2u; /* PMIC POR. */
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = &context;
    hal.delay_ms = test_delay;
    hal.i2c_write = test_i2c_write;
    hal.i2c_write_read = test_i2c_write_read;
    hal.gpio_write = test_gpio_write;

    bq25798_t pmic;
    assert(bq25798_init(&pmic, &hal) == NODE_OK);
    assert(pmic.address == BQ25798_I2C_ADDRESS);
    assert(pmic.device_revision == 1u);
    assert(pmic.register_map_confirmed);

    bq25798_profile_t profile = {
        .charge_voltage_mv = 7300u,
        .charge_current_ma = 500u,
        .input_current_ma = 1500u,
        .cells = 2u,
        .chemistry = NODE_BATTERY_LIFEPO4
    };
    assert(bq25798_apply_lifepo4_2s(&pmic, &hal, &profile) == NODE_OK);
    assert(context.charge_enable_count == 1u);
    assert(context.charge_enable_levels[0] == true);
    assert(context.write_count == 9u);
    static const uint8_t expected_writes[9u][3u] = {
        {BQ25798_REG_CHARGER_CONTROL_0, 0x82u, 0x00u},
        {BQ25798_REG_RECHARGE_CONTROL, 0x63u, 0x00u},
        {BQ25798_REG_MIN_SYSTEM_VOLTAGE, 0x12u, 0x00u},
        {BQ25798_REG_CHARGE_VOLTAGE, 0x02u, 0xDAu},
        {BQ25798_REG_CHARGE_CURRENT, 0x00u, 0x32u},
        {BQ25798_REG_INPUT_CURRENT_LIMIT, 0x00u, 0x96u},
        {BQ25798_REG_TIMER_CONTROL, 0x3Du, 0x00u},
        {BQ25798_REG_CHARGER_CONTROL_0, 0x82u, 0x00u},
        {BQ25798_REG_CHARGER_CONTROL_1, 0x00u, 0x00u},
    };
    assert(memcmp(context.writes, expected_writes, sizeof(expected_writes)) == 0);
    assert(bq25798_set_charge_enabled(&hal, true) == NODE_ERR_NOT_CONFIGURED);
    assert(context.charge_enable_count == 1u);

    bq_test_context_t clamped_context = context;
    clamped_context.write_count = 0u;
    clamped_context.charge_enable_count = 0u;
    clamped_context.clamp_input_current = true;
    node_hal_t clamped_hal = hal;
    clamped_hal.ctx = &clamped_context;
    assert(bq25798_apply_lifepo4_2s(&pmic, &clamped_hal, &profile) == NODE_OK);
    assert(clamped_context.write_count == 9u);
    assert(clamped_context.charge_enable_count == 1u);

    bq_test_context_t failed_context = context;
    failed_context.write_count = 0u;
    failed_context.charge_enable_count = 0u;
    failed_context.fail_read_register = BQ25798_REG_CHARGE_VOLTAGE;
    node_hal_t failed_hal = hal;
    failed_hal.ctx = &failed_context;
    assert(bq25798_apply_lifepo4_2s(&pmic, &failed_hal, &profile) ==
           NODE_ERR_IO);
    assert(failed_context.charge_enable_count == 1u);
    assert(failed_context.charge_enable_levels[0] == true);
    assert((failed_context.regs[BQ25798_REG_CHARGER_CONTROL_0] & 0x20u) == 0u);

    failed_context.write_count = 0u;
    failed_context.charge_enable_count = 0u;
    failed_context.fail_read_register = -1;
    failed_context.charge_enable_stuck = true;
    assert(bq25798_apply_lifepo4_2s(&pmic, &failed_hal, &profile) == NODE_ERR_STATE);
    assert(failed_context.write_count == 1u);
    assert(failed_context.charge_enable_count == 1u);

    context.regs[BQ25798_REG_CHARGER_CONTROL_5] = 0x16u;
    context.regs[BQ25798_REG_VBAT_ADC] = 7300u >> 8u;
    context.regs[BQ25798_REG_VBAT_ADC + 1u] = 7300u & 0xFFu;
    context.regs[BQ25798_REG_IBAT_ADC] = 0xFFu;
    context.regs[BQ25798_REG_IBAT_ADC + 1u] = 0x88u;
    int32_t battery_mv = 0;
    int32_t battery_ma = 0;
    assert(bq25798_read_battery(&pmic, &hal, &battery_mv, &battery_ma) ==
           NODE_OK);
    assert(battery_mv == 7300);
    assert(battery_ma == -120);

    profile.cells = 1u;
    assert(bq25798_apply_lifepo4_2s(&pmic, &hal, &profile) ==
           NODE_ERR_INVALID);
    return 0;
}
