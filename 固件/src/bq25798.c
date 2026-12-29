#include "bq25798.h"

#include <string.h>

#define BQ25798_ADC_TIMEOUT_MS 500u
#define BQ25798_ADC_POLL_INTERVAL_MS 5u
#define BQ25798_EN_CHG_MASK (1u << 5u)

static uint16_t clamp_u16(uint32_t value, uint16_t minimum, uint16_t maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return (uint16_t)value;
}

static node_status_t write_register(node_hal_t *hal,
                                    uint8_t address,
                                    uint8_t reg,
                                    uint16_t value,
                                    uint8_t width)
{
    uint8_t buffer[3] = {
        reg,
        width == 1u ? (uint8_t)value : (uint8_t)(value >> 8u),
        (uint8_t)value
    };
    size_t length = width == 1u ? 2u : 3u;
    if (hal->i2c_write(hal->ctx, NODE_I2C_1, address, buffer, length) != 0) {
        return NODE_ERR_IO;
    }
    return NODE_OK;
}

static node_status_t read_register(node_hal_t *hal,
                                   uint8_t address,
                                   uint8_t reg,
                                   uint16_t *value,
                                   uint8_t width)
{
    uint8_t rx[2] = {0u, 0u};
    if (value == NULL) {
        return NODE_ERR_IO;
    }
    if (hal->i2c_write_read(hal->ctx, NODE_I2C_1, address, &reg, 1u, rx,
                            width) != 0) {
        return NODE_ERR_IO;
    }
    *value = rx[0];
    if (width == 2u) {
        *value = ((uint16_t)rx[0] << 8u) | rx[1];
    }
    return NODE_OK;
}

static node_status_t write_and_verify(node_hal_t *hal,
                                      uint8_t address,
                                      uint8_t reg,
                                      uint16_t value,
                                      uint16_t mask,
                                      uint8_t width)
{
    node_status_t status = write_register(hal, address, reg, value, width);
    if (status != NODE_OK) {
        return status;
    }

    uint16_t readback = 0u;
    status = read_register(hal, address, reg, &readback, width);
    if (status != NODE_OK) {
        return status;
    }
    return (readback & mask) == (value & mask) ? NODE_OK : NODE_ERR_STATE;
}

static node_status_t write_and_verify_input_current_limit(
    node_hal_t *hal,
    uint8_t address,
    uint16_t value)
{
    node_status_t status = write_register(
        hal, address, BQ25798_REG_INPUT_CURRENT_LIMIT, value, 2u);
    if (status != NODE_OK) {
        return status;
    }

    uint16_t readback = 0u;
    status = read_register(
        hal, address, BQ25798_REG_INPUT_CURRENT_LIMIT, &readback, 2u);
    if (status != NODE_OK) {
        return status;
    }

    /*
     * BQ25798 may clamp IINDPM below the host request through ILIM_HIZ.
     * A lower effective input limit is safe and expected on some boards;
     * accepting a higher readback would be unsafe and remains an error.
     */
    return (readback & 0x01FFu) <= (value & 0x01FFu)
               ? NODE_OK
               : NODE_ERR_STATE;
}

static node_status_t wait_for_adc(node_hal_t *hal, uint8_t address)
{
    if (hal == NULL || hal->delay_ms == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    for (uint32_t elapsed_ms = 0u;
         elapsed_ms <= BQ25798_ADC_TIMEOUT_MS;
         elapsed_ms += BQ25798_ADC_POLL_INTERVAL_MS) {
        uint16_t status = 0u;
        node_status_t result = read_register(
             hal, address, BQ25798_REG_CHARGER_STATUS_3, &status, 1u);
        if (result != NODE_OK) {
            return result;
        }
        if ((status & BQ25798_ADC_DONE_MASK) != 0u) {
            return NODE_OK;
        }
        if (elapsed_ms == BQ25798_ADC_TIMEOUT_MS) {
            break;
        }
        hal->delay_ms(hal->ctx, BQ25798_ADC_POLL_INTERVAL_MS);
    }
    return NODE_ERR_TIMEOUT;
}

static node_status_t stop_adc(node_hal_t *hal, uint8_t address)
{
    return write_register(hal, address, BQ25798_REG_ADC_CONTROL, 0u, 1u);
}

node_status_t bq25798_set_charge_enabled(node_hal_t *hal, bool enabled)
{
    if (hal == NULL) {
        return NODE_ERR_INVALID;
    }
    if (enabled || hal->gpio_write == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    /* The board binding maps logical CE high to the inactive PA10 level. */
    return hal->gpio_write(hal->ctx, NODE_SIGNAL_PMIC_CE, true)
               ? NODE_OK
               : NODE_ERR_IO;
}

void bq25798_profile_from_node_config(const node_config_t *config,
                                      bq25798_profile_t *profile)
{
    if (config == NULL || profile == NULL) {
        return;
    }
    profile->charge_voltage_mv = config->charge_voltage_mv;
    profile->charge_current_ma = config->charge_current_ma;
    profile->input_current_ma = config->input_current_ma;
    profile->cells = config->battery_cells;
    profile->chemistry = config->battery_chemistry;
}

node_status_t bq25798_init(bq25798_t *pmic, node_hal_t *hal)
{
    if (pmic == NULL || hal == NULL || hal->i2c_write == NULL) {
        return NODE_ERR_INVALID;
    }
    pmic->address = BQ25798_I2C_ADDRESS;
    pmic->device_revision = 0u;
    /*
     * U22 is BQ25798RQMR. When readback is available, confirm REG48 before
     * enabling the BQ25798 register map. A board port without readback may
     * still use the fixed schematic part assignment and verify on the bus
     * with its own probe routine.
     */
    if (hal->i2c_write_read == NULL) {
        pmic->register_map_confirmed = true;
        return NODE_OK;
    }

    uint8_t register_address = BQ25798_REG_PART_INFORMATION;
    uint8_t part_information = 0u;
    if (hal->i2c_write_read(hal->ctx, NODE_I2C_1, pmic->address,
                            &register_address, 1u, &part_information,
                            1u) != 0) {
        pmic->register_map_confirmed = false;
        return NODE_ERR_IO;
    }
    if ((part_information & BQ25798_PART_NUMBER_MASK) !=
        BQ25798_PART_NUMBER) {
        pmic->register_map_confirmed = false;
        return NODE_ERR_NOT_FOUND;
    }

    pmic->device_revision =
        (uint8_t)(part_information & BQ25798_DEVICE_REVISION_MASK);
    pmic->register_map_confirmed = true;
    return NODE_OK;
}

node_status_t bq25798_apply_lifepo4_2s(bq25798_t *pmic,
                                       node_hal_t *hal,
                                       const bq25798_profile_t *profile)
{
    if (pmic == NULL || hal == NULL || profile == NULL ||
        hal->i2c_write == NULL ||
        hal->i2c_write_read == NULL ||
        profile->cells != 2u ||
        profile->chemistry != NODE_BATTERY_LIFEPO4 ||
        profile->charge_voltage_mv < 7000u ||
        profile->charge_voltage_mv > 7400u ||
        profile->charge_current_ma < NODE_CONFIG_MIN_CHARGE_CURRENT_MA ||
        profile->charge_current_ma > NODE_CONFIG_MAX_CHARGE_CURRENT_MA ||
        profile->input_current_ma < NODE_CONFIG_MIN_INPUT_CURRENT_MA ||
        profile->input_current_ma > NODE_CONFIG_MAX_INPUT_CURRENT_MA) {
        return NODE_ERR_INVALID;
    }
    if (!pmic->register_map_confirmed) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    /*
     * Keep the charger disabled while the cell-count and LiFePO4 limits are
     * being programmed. This prevents a reset-default charging profile from
     * becoming active during a partial configuration or failed read-back.
     * Hold the hardware gate inactive and verify the PMIC enable bit is clear
     * before touching the battery profile.
     */
    node_status_t status = bq25798_set_charge_enabled(hal, false);
    if (status != NODE_OK) {
        return status;
    }
    uint16_t charge_control = 0u;
    status = read_register(hal, pmic->address, BQ25798_REG_CHARGER_CONTROL_0,
                           &charge_control, 1u);
    if (status != NODE_OK) {
        return status;
    }
    status = write_and_verify(hal, pmic->address, BQ25798_REG_CHARGER_CONTROL_0,
                              charge_control & ~BQ25798_EN_CHG_MASK,
                              BQ25798_EN_CHG_MASK, 1u);
    if (status != NODE_OK) {
        return status;
    }

    /*
     * REG0A CELL changes reset VSYSMIN, VREG and ICHG to the cell-count
     * defaults. Write it first, then program the dependent parameters.
     * BQ25798 multi-byte values are sent with the register's high byte first.
     */
    uint16_t recharge_control = (uint16_t)((1u << 6u) | (2u << 4u) | 3u);
    status = write_and_verify(
        hal, pmic->address, BQ25798_REG_RECHARGE_CONTROL, recharge_control,
        0x00FFu, 1u);
    if (status != NODE_OK) {
        return status;
    }

    uint16_t minimum_system_voltage =
        (uint16_t)((7000u - 2500u) / 250u);
    status = write_and_verify(
        hal, pmic->address, BQ25798_REG_MIN_SYSTEM_VOLTAGE,
        minimum_system_voltage, 0x003Fu, 1u);
    if (status != NODE_OK) {
        return status;
    }

    uint16_t charge_voltage =
        clamp_u16(profile->charge_voltage_mv / 10u, 300u, 1880u);
    status = write_and_verify(
        hal, pmic->address, BQ25798_REG_CHARGE_VOLTAGE, charge_voltage,
        0x07FFu, 2u);
    if (status != NODE_OK) {
        return status;
    }

    uint16_t charge_current =
        clamp_u16(profile->charge_current_ma / 10u, 5u, 500u);
    status = write_and_verify(
        hal, pmic->address, BQ25798_REG_CHARGE_CURRENT, charge_current,
        0x01FFu, 2u);
    if (status != NODE_OK) {
        return status;
    }

    uint16_t input_current =
        clamp_u16(profile->input_current_ma / 10u, 10u, 330u);
    status = write_and_verify_input_current_limit(
        hal, pmic->address, input_current);
    if (status != NODE_OK) {
        return status;
    }

    /* Keep the default 200 mV recharge threshold and enable the timers. */
    status = write_and_verify(
        hal, pmic->address, BQ25798_REG_TIMER_CONTROL, 0x3Du, 0xFFu, 1u);
    if (status != NODE_OK) {
        return status;
    }

    /* Set termination and keep charging, ICO, HIZ, and forced discharge off. */
    status = write_and_verify(
        hal, pmic->address, BQ25798_REG_CHARGER_CONTROL_0, 0x82u, 0xFEu, 1u);
    if (status != NODE_OK) {
        return status;
    }

    /*
     * Disable the I2C watchdog so a sleeping STM32 does not silently restore
     * the POR charging limits. VAC OVP remains at the safe 26 V default.
     */
    return write_and_verify(
        hal, pmic->address, BQ25798_REG_CHARGER_CONTROL_1, 0x00u, 0x3Fu, 1u);
}

node_status_t bq25798_read_battery(bq25798_t *pmic,
                                   node_hal_t *hal,
                                   int32_t *battery_mv,
                                   int32_t *battery_ma)
{
    if (pmic == NULL || hal == NULL || battery_mv == NULL ||
        battery_ma == NULL || hal->i2c_write == NULL ||
        hal->i2c_write_read == NULL || !pmic->register_map_confirmed) {
        return NODE_ERR_INVALID;
    }

    uint16_t charger_control_5 = 0u;
    node_status_t status = read_register(
        hal, pmic->address, BQ25798_REG_CHARGER_CONTROL_5,
        &charger_control_5, 1u);
    if (status != NODE_OK) {
        return status;
    }

    /*
     * EN_IBAT enables signed discharge-current reporting. Preserve the other
     * REG14 controls because this read path must not alter charger policy.
     */
    if ((charger_control_5 & BQ25798_EN_IBAT_DISCHARGE_MASK) == 0u) {
        uint16_t updated = charger_control_5 |
                           BQ25798_EN_IBAT_DISCHARGE_MASK;
        status = write_and_verify(
            hal, pmic->address, BQ25798_REG_CHARGER_CONTROL_5, updated,
            BQ25798_EN_IBAT_DISCHARGE_MASK, 1u);
        if (status != NODE_OK) {
            return status;
        }
    }

    bool adc_started = false;
    status = write_register(hal, pmic->address, BQ25798_REG_ADC_CONTROL,
                            BQ25798_ADC_ONE_SHOT_15BIT, 1u);
    if (status != NODE_OK) {
        return status;
    }
    adc_started = true;

    status = wait_for_adc(hal, pmic->address);
    if (status == NODE_OK) {
        uint16_t voltage = 0u;
        uint16_t current_bits = 0u;
        status = read_register(hal, pmic->address, BQ25798_REG_VBAT_ADC,
                               &voltage, 2u);
        if (status == NODE_OK) {
            status = read_register(hal, pmic->address, BQ25798_REG_IBAT_ADC,
                                   &current_bits, 2u);
        }
        if (status == NODE_OK) {
            *battery_mv = (int32_t)voltage;
            *battery_ma = (int32_t)(int16_t)current_bits;
        }
    }

    if (adc_started) {
        node_status_t stop_status = stop_adc(hal, pmic->address);
        if (status == NODE_OK && stop_status != NODE_OK) {
            status = stop_status;
        }
    }
    return status;
}
