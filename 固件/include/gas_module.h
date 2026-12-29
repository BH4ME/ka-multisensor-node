#ifndef GAS_MODULE_H
#define GAS_MODULE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"
#include "power_manager.h"

#define HUASHENKE_MODBUS_BAUD 9600u
#define HUASHENKE_MODBUS_ADDRESS 0x01u
#define HUASHENKE_MODBUS_FUNCTION_READ_HOLDING 0x03u
#define HUASHENKE_MODBUS_REGISTER_START 0x0000u
#define HUASHENKE_MODBUS_REGISTER_COUNT 10u
#define HUASHENKE_MODBUS_REQUEST_BYTES 8u
#define HUASHENKE_MODBUS_RESPONSE_BYTES 25u
#define HUASHENKE_CHANNEL_COUNT 4u
#define HUASHENKE_CHANNEL_SETTLE_MS 1u
#define HUASHENKE_MIN_WARMUP_MS 0u
#define HUASHENKE_MIN_POWER_STABILIZATION_MS 500u
#define HUASHENKE_PROBE_TIMEOUT_MS 250u
#define HUASHENKE_DEFAULT_TIMEOUT_MS 1000u

typedef enum {
    HUASHENKE_UNIT_PPM = 0x0u,
    HUASHENKE_UNIT_PERCENT_LEL = 0x2u,
    HUASHENKE_UNIT_PERCENT_VOL = 0x4u,
    HUASHENKE_UNIT_MG_M3 = 0x6u,
    HUASHENKE_UNIT_PPB = 0x8u,
    HUASHENKE_UNIT_CELSIUS = 0xAu
} huashenke_unit_code_t;

/*
 * Register 0 stores the number of decimal places as a bit pattern, not as
 * the decimal value itself: 0b0000, 0b0100, 0b1000, or 0b1100.
 */
typedef enum {
    HUASHENKE_DECIMAL_CODE_0 = 0x0u,
    HUASHENKE_DECIMAL_CODE_1 = 0x4u,
    HUASHENKE_DECIMAL_CODE_2 = 0x8u,
    HUASHENKE_DECIMAL_CODE_3 = 0xCu
} huashenke_decimal_code_t;

typedef enum {
    HUASHENKE_STATUS_PREHEAT = 0x00u,
    HUASHENKE_STATUS_NORMAL = 0x01u,
    HUASHENKE_STATUS_DATA_ERROR = 0x02u,
    HUASHENKE_STATUS_SENSOR_FAULT = 0x03u,
    HUASHENKE_STATUS_PREWARNING = 0x04u,
    HUASHENKE_STATUS_LOW_ALARM = 0x05u,
    HUASHENKE_STATUS_HIGH_ALARM = 0x06u,
    HUASHENKE_STATUS_ACCESS_FAULT = 0x07u,
    HUASHENKE_STATUS_OVER_RANGE = 0x08u,
    HUASHENKE_STATUS_CALIBRATION_REQUIRED = 0x09u,
    HUASHENKE_STATUS_TIMEOUT = 0x0Au,
    HUASHENKE_STATUS_STEL_ALARM = 0x0Bu,
    HUASHENKE_STATUS_TWA_ALARM = 0x0Cu,
    HUASHENKE_STATUS_COMMUNICATION_FAULT = 0x0Fu
} huashenke_status_code_t;

enum {
    HUASHENKE_GAS_TYPE_CO = 5u,
    HUASHENKE_GAS_TYPE_NO2 = 60u,
    HUASHENKE_GAS_TYPE_SO2 = 72u,
    HUASHENKE_GAS_TYPE_EXTRA = 45u
};

typedef enum {
    NODE_GAS_PROTOCOL_UNCONFIRMED = 0,
    NODE_GAS_PROTOCOL_MODBUS_RTU,
    NODE_GAS_PROTOCOL_ASCII
} node_gas_protocol_t;

typedef struct {
    node_gas_id_t gas_id;
    node_gas_protocol_t protocol;
    uint8_t slave_address;
    uint16_t register_address;
    uint16_t register_count;
    int32_t scale_num;
    int32_t scale_den;
    uint32_t warmup_ms;
    uint32_t timeout_ms;
    uint8_t uart_channel;
    bool validated_from_manual;
} gas_module_config_t;

typedef struct {
    uint16_t format;
    uint8_t unit_code;
    uint8_t decimal_places;
    uint16_t concentration_raw;
    float concentration_ppm;
    float concentration;
    uint16_t low_alarm_raw;
    uint16_t high_alarm_raw;
    uint16_t full_scale_raw;
    uint8_t status;
    uint16_t realtime_ad;
    float temperature_c;
    uint8_t gas_type;
    float humidity_pct;
    bool valid;
    uint8_t gas_id;
} gas_module_reading_t;

void gas_module_config_set_unconfirmed(gas_module_config_t *config, node_gas_id_t gas_id);
void gas_module_config_set_huashenke_defaults(gas_module_config_t *config,
                                              node_gas_id_t gas_id);

/*
 * U15 is an active-high-inhibit 2-bit analog multiplexer. Selecting a
 * channel is a break-before-make transaction and leaves INH asserted.
 * The production node path uses the managed variants below. The raw variants
 * are intentionally named as such and are only for a caller that owns the
 * complete board-level power contract (for example an isolated driver test).
 */
node_status_t gas_module_select_channel_raw(node_hal_t *hal, uint8_t channel);
node_status_t gas_module_select_raw(node_hal_t *hal, node_gas_id_t gas_id);
node_status_t gas_module_release_raw(node_hal_t *hal);
node_status_t gas_module_deselect_raw(node_hal_t *hal);

/*
 * Managed variants require the address-bound Sensor 2 transaction handle.
 * Every U15 write is phase-checked by power_manager.
 */
node_status_t gas_module_select_channel_managed(node_hal_t *hal,
                                                power_manager_claim_t *claim,
                                                uint8_t channel);
node_status_t gas_module_release_managed(node_hal_t *hal,
                                         power_manager_claim_t *claim);
node_status_t gas_module_deselect_managed(node_hal_t *hal,
                                          power_manager_claim_t *claim);

node_status_t gas_module_poll_raw(node_hal_t *hal,
                                  const gas_module_config_t *config,
                                  gas_module_reading_t *reading);
node_status_t gas_module_poll_managed(node_hal_t *hal,
                                      power_manager_claim_t *claim,
                                      const gas_module_config_t *config,
                                      gas_module_reading_t *reading);

#endif
