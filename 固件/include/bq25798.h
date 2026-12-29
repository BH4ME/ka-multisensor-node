#ifndef BQ25798_H
#define BQ25798_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_config.h"
#include "node_types.h"

#define BQ25798_I2C_ADDRESS 0x6Bu

typedef struct {
    uint8_t address;
    uint8_t device_revision;
    bool register_map_confirmed;
} bq25798_t;

typedef struct {
    uint16_t charge_voltage_mv;
    uint16_t charge_current_ma;
    uint16_t input_current_ma;
    uint8_t cells;
    node_battery_chemistry_t chemistry;
} bq25798_profile_t;

void bq25798_profile_from_node_config(const node_config_t *config,
                                      bq25798_profile_t *profile);
node_status_t bq25798_init(bq25798_t *pmic, node_hal_t *hal);
/* Apply and verify the limits with both charge-enable controls inactive. */
node_status_t bq25798_apply_lifepo4_2s(bq25798_t *pmic,
                                       node_hal_t *hal,
                                       const bq25798_profile_t *profile);
/*
 * The v2.8 bring-up target accepts only requests to hold hardware CE inactive.
 */
node_status_t bq25798_set_charge_enabled(node_hal_t *hal, bool enabled);
/*
 * Read the BQ25798 ADC channels used by the telemetry path. The charger has
 * no fuel-gauge/coulomb-counter register, so this API intentionally reports
 * voltage and signed battery current only; SOC remains a board-level input.
 */
node_status_t bq25798_read_battery(bq25798_t *pmic,
                                   node_hal_t *hal,
                                   int32_t *battery_mv,
                                   int32_t *battery_ma);

#define BQ25798_REG_MIN_SYSTEM_VOLTAGE 0x00u
#define BQ25798_REG_CHARGE_VOLTAGE 0x01u
#define BQ25798_REG_CHARGE_CURRENT 0x03u
#define BQ25798_REG_INPUT_VOLTAGE_LIMIT 0x05u
#define BQ25798_REG_INPUT_CURRENT_LIMIT 0x06u
#define BQ25798_REG_RECHARGE_CONTROL 0x0Au
#define BQ25798_REG_TIMER_CONTROL 0x0Eu
#define BQ25798_REG_CHARGER_CONTROL_0 0x0Fu
#define BQ25798_REG_CHARGER_CONTROL_1 0x10u
#define BQ25798_REG_CHARGER_CONTROL_5 0x14u
#define BQ25798_REG_CHARGER_STATUS_3 0x1Eu
#define BQ25798_REG_ADC_CONTROL 0x2Eu
#define BQ25798_REG_IBAT_ADC 0x33u
#define BQ25798_REG_VBAT_ADC 0x3Bu
#define BQ25798_REG_PART_INFORMATION 0x48u
#define BQ25798_PART_NUMBER_MASK 0x38u
#define BQ25798_PART_NUMBER 0x18u
#define BQ25798_DEVICE_REVISION_MASK 0x07u
#define BQ25798_ADC_DONE_MASK (1u << 5u)
#define BQ25798_ADC_ENABLE_MASK (1u << 7u)
#define BQ25798_ADC_ONE_SHOT_15BIT 0xC0u
#define BQ25798_EN_IBAT_DISCHARGE_MASK (1u << 5u)

/*
 * Source compatibility for integrations that used the provisional BQ25792
 * symbol names before the populated PMIC was identified.
 */
typedef bq25798_t bq25792_t;
typedef bq25798_profile_t bq25792_profile_t;
#define BQ25792_I2C_ADDRESS BQ25798_I2C_ADDRESS
#define BQ25792_REG_MIN_SYSTEM_VOLTAGE BQ25798_REG_MIN_SYSTEM_VOLTAGE
#define BQ25792_REG_CHARGE_VOLTAGE BQ25798_REG_CHARGE_VOLTAGE
#define BQ25792_REG_CHARGE_CURRENT BQ25798_REG_CHARGE_CURRENT
#define BQ25792_REG_INPUT_VOLTAGE_LIMIT BQ25798_REG_INPUT_VOLTAGE_LIMIT
#define BQ25792_REG_INPUT_CURRENT_LIMIT BQ25798_REG_INPUT_CURRENT_LIMIT
#define BQ25792_REG_RECHARGE_CONTROL BQ25798_REG_RECHARGE_CONTROL
#define BQ25792_REG_TIMER_CONTROL BQ25798_REG_TIMER_CONTROL
#define BQ25792_REG_CHARGER_CONTROL_0 BQ25798_REG_CHARGER_CONTROL_0
#define BQ25792_REG_CHARGER_CONTROL_1 BQ25798_REG_CHARGER_CONTROL_1
#define BQ25792_REG_CHARGER_CONTROL_5 BQ25798_REG_CHARGER_CONTROL_5
#define BQ25792_REG_CHARGER_STATUS_3 BQ25798_REG_CHARGER_STATUS_3
#define BQ25792_REG_ADC_CONTROL BQ25798_REG_ADC_CONTROL
#define BQ25792_REG_IBAT_ADC BQ25798_REG_IBAT_ADC
#define BQ25792_REG_VBAT_ADC BQ25798_REG_VBAT_ADC
#define BQ25792_REG_PART_INFORMATION BQ25798_REG_PART_INFORMATION
#define BQ25792_PART_NUMBER_MASK BQ25798_PART_NUMBER_MASK
#define BQ25792_DEVICE_REVISION_MASK BQ25798_DEVICE_REVISION_MASK
#define BQ25792_ADC_DONE_MASK BQ25798_ADC_DONE_MASK
#define BQ25792_ADC_ENABLE_MASK BQ25798_ADC_ENABLE_MASK
#define BQ25792_ADC_ONE_SHOT_15BIT BQ25798_ADC_ONE_SHOT_15BIT
#define BQ25792_EN_IBAT_DISCHARGE_MASK BQ25798_EN_IBAT_DISCHARGE_MASK

#endif
