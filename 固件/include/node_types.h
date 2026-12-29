#ifndef NODE_TYPES_H
#define NODE_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NODE_SYSTEM_VERSION_MAJOR 2
#define NODE_SYSTEM_VERSION_MINOR 8
#define NODE_SYSTEM_VERSION_PATCH 0

typedef enum {
    NODE_OK = 0,
    NODE_ERR_INVALID = -1,
    NODE_ERR_TIMEOUT = -2,
    NODE_ERR_IO = -3,
    NODE_ERR_CRC = -4,
    NODE_ERR_NOT_FOUND = -5,
    NODE_ERR_NOT_CONFIGURED = -6,
    NODE_ERR_FULL = -7,
    NODE_ERR_STATE = -8,
    NODE_ERR_UNSUPPORTED = -9
} node_status_t;

typedef enum {
    NODE_DOMAIN_SENSOR_1 = 0,
    NODE_DOMAIN_SENSOR_2 = 1,
    NODE_DOMAIN_SENSOR_3 = 2,
    NODE_DOMAIN_COUNT = 3
} node_power_domain_t;

typedef enum {
    NODE_MODULE_BMP585 = 0,
    NODE_MODULE_WS302,
    NODE_MODULE_SPS30,
    NODE_MODULE_SDP33,
    NODE_MODULE_CO,
    NODE_MODULE_NO2,
    NODE_MODULE_SO2,
    NODE_MODULE_EXTRA,
    NODE_MODULE_COUNT
} node_module_id_t;

typedef enum {
    NODE_GAS_CO = 0,
    NODE_GAS_NO2,
    NODE_GAS_SO2,
    NODE_GAS_EXTRA,
    NODE_GAS_COUNT
} node_gas_id_t;

typedef struct {
    bool valid;
    int32_t value;
} node_value_i32_t;

typedef struct {
    uint32_t sequence;
    bool time_valid;
    uint64_t epoch_s;
} node_time_t;

typedef struct {
    node_time_t time;
    uint32_t status_flags;
    uint32_t error_flags;
    node_value_i32_t temperature_centi_c;
    node_value_i32_t humidity_centi_pct;
    node_value_i32_t pressure_pa;
    node_value_i32_t wind_direction_centi_deg;
    node_value_i32_t wind_speed_mmps;
    node_value_i32_t battery_mv;
    node_value_i32_t battery_ma;
    node_value_i32_t battery_soc_permille;
    node_value_i32_t lorawan_rssi_dbm;
    node_value_i32_t pm1_0_ug_m3_milli;
    node_value_i32_t pm2_5_ug_m3_milli;
    node_value_i32_t pm4_0_ug_m3_milli;
    node_value_i32_t pm10_ug_m3_milli;
    node_value_i32_t sdp33_pressure_pa_milli;
    node_value_i32_t sdp33_temperature_centi_c;
    bool lorawan_joined;
    bool lorawan_uplink_ok;
    uint32_t present_modules_mask;
    node_value_i32_t gas_ppm[NODE_GAS_COUNT];
    /* MAX17205 RepCap and FullCapRep, in mAh, when FStat.DNR is clear. */
    node_value_i32_t battery_rep_cap_mah;
    node_value_i32_t battery_full_cap_rep_mah;
} node_telemetry_t;

/*
 * A compact diagnostic snapshot used by the debug UART and LoRaWAN control
 * plane. Values are encoded explicitly by protocol.c, so this type may keep
 * natural C alignment without becoming a wire-format dependency.
 */
typedef struct {
    uint8_t firmware_version_major;
    uint8_t firmware_version_minor;
    uint8_t firmware_version_patch;
    uint64_t device_id;
    uint32_t present_modules_mask;
    uint32_t status_flags;
    uint32_t error_flags;
    bool config_dirty;
    bool lorawan_joined;
    bool lorawan_uplink_ok;
    bool time_valid;
    uint32_t time_sequence;
    uint32_t tx_sequence;
    node_value_i32_t battery_mv;
    node_value_i32_t battery_ma;
    node_value_i32_t battery_soc_permille;
    node_value_i32_t battery_rep_cap_mah;
    node_value_i32_t battery_full_cap_rep_mah;
    uint64_t epoch_s;
    bool cycle_active;
    uint8_t power_domain_mask;
} node_status_snapshot_t;

enum {
    NODE_STATUS_PMIC_PRESENT = 1u << 0,
    NODE_STATUS_NOR_PRESENT = 1u << 1,
    NODE_STATUS_CONFIG_FROM_NOR = 1u << 2,
    NODE_STATUS_TIME_SYNCED = 1u << 3,
    NODE_STATUS_INTERNAL_LOG_READY = 1u << 4,
    NODE_STATUS_NOR_LOG_READY = 1u << 5,
    NODE_STATUS_BMP585_READY = 1u << 6,
    NODE_STATUS_SHT40_READY = 1u << 7,
    NODE_STATUS_FUEL_GAUGE_PRESENT = 1u << 8,
    NODE_STATUS_FUEL_GAUGE_SOC_PROVISIONAL = 1u << 9,
    NODE_STATUS_FUEL_GAUGE_DATA_READY = 1u << 10
};

enum {
    NODE_ERROR_THP_READ = 1u << 0,
    NODE_ERROR_WS302_READ = 1u << 1,
    NODE_ERROR_LORAWAN_JOIN = 1u << 2,
    NODE_ERROR_LORAWAN_UPLINK = 1u << 3,
    NODE_ERROR_INTERNAL_LOG_FULL = 1u << 4,
    NODE_ERROR_NOR_LOG = 1u << 5,
    NODE_ERROR_PMIC_CONFIG = 1u << 6,
    NODE_ERROR_SENSOR_READ = 1u << 7,
    NODE_ERROR_GAS_READ = 1u << 8,
    NODE_ERROR_POWER_CONTROL = 1u << 9,
    NODE_ERROR_DEBUG_IO = 1u << 10,
    NODE_ERROR_FUEL_GAUGE = 1u << 11,
    NODE_ERROR_SPS30_STOP = 1u << 12,
    NODE_ERROR_SDP33_STOP = 1u << 13,
    NODE_ERROR_RAIL_MONITOR = 1u << 14
};

#endif
