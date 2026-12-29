#ifndef NODE_APP_H
#define NODE_APP_H

#include <stdbool.h>

#include "hal_port.h"
#include "bmp585.h"
#include "bq25798.h"
#include "max17205.h"
#include "debug_service.h"
#include "node_config.h"
#include "node_types.h"
#include "internal_flash.h"
#include "mx25r6435.h"
#include "nor_flash.h"
#include "power_manager.h"
#include "sdp33.h"
#include "sps30.h"
#include "sht40.h"
#include "ws302_modbus.h"
#include "gas_module.h"
#include "node_lorawan_fragment.h"
#include "protocol.h"

typedef enum {
    NODE_FRAME_SOURCE_DEBUG = 0,
    NODE_FRAME_SOURCE_LORAWAN = 1
} node_frame_source_t;

typedef struct node_app {
    node_hal_t hal;
    node_config_t config;
    power_manager_t power;
    node_time_t time;
    /* Monotonic millisecond anchor used to advance a synchronized epoch. */
    uint32_t time_anchor_ms;
    node_telemetry_t telemetry;
    internal_flash_log_t internal_log;
    nor_flash_t nor;
    mx25r6435_t nor_chip;
    bq25798_t pmic;
    max17205_t fuel_gauge;
    bmp585_t bmp585;
    sht40_t sht40;
    sps30_t sps30;
    sdp33_t sdp33;
    ws302_config_t ws302_config;
    gas_module_config_t gas_modules[NODE_GAS_COUNT];
    uint32_t present_modules_mask;
    uint32_t status_flags;
    uint32_t error_flags;
    uint32_t next_cycle_ms;
    /* Set when a live interval edit must rebase after the active cycle. */
    bool report_schedule_rebase_pending;
    uint32_t cycle_started_ms;
    uint32_t thp_window_start_ms;
    uint32_t last_thp_sample_ms;
    int64_t thp_temperature_sum;
    int64_t thp_humidity_sum;
    int64_t thp_pressure_sum;
    uint16_t thp_humidity_samples;
    uint16_t thp_sample_count;
    uint16_t thp_expected_samples;
    uint32_t module_next_due_ms[NODE_MODULE_COUNT];
    uint8_t lorawan_joined;
    uint32_t tx_sequence;
    uint32_t tx_sequence_reservation_end;
    bool nor_ready;
    bool nor_chip_present;
    bool internal_log_ready;
    bool pmic_present;
    bool pmic_configured;
    bool fuel_gauge_present;
    bool fuel_gauge_configured;
    bool system_power_available;
    bool bmp585_ready;
    bool sht40_ready;
    bool pending_report;
    bool lorawan_security_ready;
    bool lorawan_transaction_active;
    node_lorawan_reassembler_t lorawan_reassembler;
    bool initialized;
    bool thp_window_active;
    bool cycle_active;
    bool config_dirty;
    /*
     * An unverified power or isolation state keeps the application awake
     * until a supervised reinitialization.
     */
    bool low_power_fault_latched;
    /*
     * Optional sensors are serviced one at a time. Keeping the active job in
     * the application state lets the main loop sleep during warm-up instead
     * of busy-waiting with a sensor domain powered.
     */
    node_module_id_t optional_module;
    node_module_id_t optional_cursor;
    node_gas_id_t optional_gas_id;
    uint32_t optional_read_due_ms;
    uint32_t optional_power_off_due_ms;
    bool optional_measurement_done;
    bool optional_phase_active;
    sps30_measurement_t optional_sps30_measurement;
    sdp33_measurement_t optional_sdp33_measurement;
    gas_module_reading_t optional_gas_reading;
    /*
     * Persistent handle for the currently active Sensor 2 transaction.
     * Sensor 2 may remain powered across the optional warm-up/read window.
     */
    power_manager_claim_t gas_claim;
    node_debug_service_t debug_service;
} node_app_t;

node_status_t node_app_init(node_app_t *app, const node_hal_t *hal, const node_config_t *config);
void node_app_tick(node_app_t *app);
void node_app_sleep_until_next_event(node_app_t *app);
node_status_t node_app_set_time(node_app_t *app, uint64_t epoch_s);
node_status_t node_app_apply_config(node_app_t *app, const node_config_t *config);
node_status_t node_app_save_config(node_app_t *app);
node_status_t node_app_handle_frame(node_app_t *app,
                                    const uint8_t *encoded,
                                    size_t encoded_length,
                                    uint8_t *response,
                                    size_t response_capacity,
                                    size_t *response_length);
node_status_t node_app_handle_frame_from_source(
    node_app_t *app,
    node_frame_source_t source,
    const uint8_t *encoded,
    size_t encoded_length,
    uint8_t *response,
    size_t response_capacity,
    size_t *response_length);
node_status_t node_app_build_hello(node_app_t *app,
                                   uint8_t *response,
                                   size_t response_capacity,
                                   size_t *response_length);
node_status_t node_app_build_status(node_app_t *app,
                                    uint8_t *response,
                                    size_t response_capacity,
                                    size_t *response_length);
node_status_t node_app_build_status_for_request(node_app_t *app,
                                                uint32_t request_sequence,
                                                uint8_t *response,
                                                size_t response_capacity,
                                                size_t *response_length);

#endif
