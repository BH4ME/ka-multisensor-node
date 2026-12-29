#include "node_app.h"

#include <string.h>

#include "node_chirpstack_telemetry.h"
#include "protocol.h"

#define NODE_INTERNAL_LOG_TYPE_TELEMETRY 1u
#define NODE_INTERNAL_FLASH_PAGE_BYTES 2048u
#define NODE_INTERNAL_FLASH_BASE_DEFAULT 0x0801C000u
#define NODE_INTERNAL_FLASH_CAPACITY_DEFAULT (16u * 1024u)
#define NODE_TX_SEQUENCE_RESERVATION_SIZE 64u
#define NODE_WS302_ZERO_RETRY_LIMIT 3u
#define NODE_WS302_RETRY_DELAY_MS 50u
#define NODE_SENSOR_STOP_ATTEMPTS 3u
#define NODE_SENSOR_STOP_RETRY_DELAY_MS 1u

static uint32_t now_ms(const node_app_t *app)
{
    return app->hal.millis != NULL ? app->hal.millis(app->hal.ctx) : 0u;
}

static void *lorawan_context(const node_app_t *app)
{
    if (app == NULL) {
        return NULL;
    }
    return app->hal.lorawan_ctx != NULL ? app->hal.lorawan_ctx : app->hal.ctx;
}

static int lorawan_join_transaction(node_app_t *app, uint32_t timeout_ms)
{
    if (app == NULL || app->hal.lorawan_join == NULL) {
        return -1;
    }
    app->lorawan_transaction_active = true;
    int result = app->hal.lorawan_join(lorawan_context(app), timeout_ms);
    app->lorawan_transaction_active = false;
    return result;
}

static int lorawan_send_transaction(node_app_t *app,
                                    const uint8_t *data,
                                    size_t length,
                                    bool confirmed,
                                    uint32_t ack_timeout_ms)
{
    if (app == NULL || app->hal.lorawan_send == NULL) {
        return -1;
    }
    app->lorawan_transaction_active = true;
    int result = app->hal.lorawan_send(
        lorawan_context(app), data, length, confirmed, ack_timeout_ms);
    app->lorawan_transaction_active = false;
    return result;
}

static int lorawan_send_port_transaction(node_app_t *app,
                                         uint8_t port,
                                         const uint8_t *data,
                                         size_t length,
                                         bool confirmed,
                                         uint32_t ack_timeout_ms)
{
    if (app == NULL || app->hal.lorawan_send_port == NULL) {
        return -1;
    }
    app->lorawan_transaction_active = true;
    int result = app->hal.lorawan_send_port(
        lorawan_context(app), port, data, length, confirmed, ack_timeout_ms);
    app->lorawan_transaction_active = false;
    return result;
}

static uint32_t lorawan_frame_message_id(const uint8_t *encoded,
                                         size_t length)
{
    if (encoded == NULL || length < NODE_FRAME_HEADER_BYTES) {
        return 0u;
    }
    return (uint32_t)encoded[14] |
           ((uint32_t)encoded[15] << 8u) |
           ((uint32_t)encoded[16] << 16u) |
           ((uint32_t)encoded[17] << 24u);
}

static int lorawan_send_encoded_frame(node_app_t *app,
                                      const uint8_t *encoded,
                                      size_t length,
                                      bool confirmed,
                                      uint32_t ack_timeout_ms)
{
    if (app == NULL || encoded == NULL || length == 0u) {
        return -1;
    }

    size_t fragment_count = node_lorawan_fragment_count(length);
    if (fragment_count == 0u) {
        return -1;
    }
    uint32_t message_id = lorawan_frame_message_id(encoded, length);
    uint8_t fragment[NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES];
    for (size_t index = 0u; index < fragment_count; ++index) {
        size_t fragment_length = 0u;
        /*
         * A confirmed LoRaWAN uplink requests an ACK for one complete
         * application message, not for every transport fragment.  Confirm
         * only the final fragment so the receiver can acknowledge the
         * completed message while the preceding fragments remain low-cost
         * unconfirmed traffic.
         */
        bool fragment_confirmed = confirmed && index + 1u == fragment_count;
        if (node_lorawan_fragment_encode(
                message_id, index, encoded, length, fragment,
                sizeof(fragment), &fragment_length) != NODE_OK ||
            lorawan_send_transaction(app, fragment, fragment_length,
                                     fragment_confirmed, ack_timeout_ms) < 0) {
            return -1;
        }
    }
    return 0;
}

static int lorawan_rssi_transaction(node_app_t *app, int32_t *rssi_dbm)
{
    if (app == NULL || app->hal.lorawan_get_rssi == NULL) {
        return -1;
    }
    app->lorawan_transaction_active = true;
    int result = app->hal.lorawan_get_rssi(lorawan_context(app), rssi_dbm);
    app->lorawan_transaction_active = false;
    return result;
}

static void advance_synced_time(node_app_t *app, uint32_t current_ms)
{
    if (app == NULL || !app->time.time_valid) {
        return;
    }

    /*
     * Use unsigned subtraction so the 32-bit HAL tick wrap remains safe.
     * Keep sub-second remainder in the anchor instead of rounding every
     * update, otherwise repeated wake-ups would slowly drift the epoch.
     */
    uint32_t elapsed_ms = current_ms - app->time_anchor_ms;
    uint32_t elapsed_s = elapsed_ms / 1000u;
    if (elapsed_s == 0u) {
        return;
    }
    app->time.epoch_s += elapsed_s;
    app->time_anchor_ms += elapsed_s * 1000u;
}

static void debug_text(node_app_t *app, const char *text)
{
    if (app->hal.debug_write != NULL && text != NULL) {
        app->hal.debug_write(app->hal.ctx, (const uint8_t *)text, strlen(text));
    }
}

static void apply_diagnostic_boot_overrides(node_app_t *app)
{
    if (app != NULL) {
#if defined(NODE_DIAGNOSTIC_SKIP_BOOT_PROBE) || \
    defined(NODE_DIAGNOSTIC_ONLY_MODULE)
        app->config.probe_on_boot = false;
#endif
#if defined(NODE_DIAGNOSTIC_SKIP_BOOT_PROBE) && \
    !defined(NODE_DIAGNOSTIC_ONLY_MODULE)
        app->config.modules[NODE_MODULE_WS302].enabled = false;
#endif
#if defined(NODE_DIAGNOSTIC_ONLY_MODULE)
        for (size_t index = 0u; index < NODE_MODULE_COUNT; ++index) {
            app->config.modules[index].enabled =
                index == (size_t)NODE_DIAGNOSTIC_ONLY_MODULE;
        }
#endif
    }
#if !defined(NODE_DIAGNOSTIC_SKIP_BOOT_PROBE) && \
    !defined(NODE_DIAGNOSTIC_ONLY_MODULE)
    (void)app;
#endif
}

static void latch_low_power_fault(node_app_t *app)
{
    if (app == NULL) {
        return;
    }
    app->error_flags |= NODE_ERROR_POWER_CONTROL;
    app->low_power_fault_latched = true;
}

static node_status_t release_power_domain(node_app_t *app,
                                          node_power_domain_t domain)
{
    if (app == NULL) {
        return NODE_ERR_INVALID;
    }
    node_status_t status = power_manager_disable(&app->power, domain);
    if (status != NODE_OK) {
        latch_low_power_fault(app);
    }
    return status;
}

static bool low_power_control_is_healthy(const node_app_t *app)
{
    return app != NULL && !app->low_power_fault_latched &&
           !power_manager_has_fault(&app->power);
}

static bool module_enabled(const node_app_t *app, node_module_id_t module)
{
    if (app == NULL || module >= NODE_MODULE_COUNT ||
        !app->config.modules[module].enabled) {
        return false;
    }

    /*
     * BMP585 and WS302 are the required environmental paths. Optional
     * modules are eligible only when boot probing was requested and found
     * the corresponding physical device. With probing disabled, retain the
     * existing explicit-configuration behavior used by board bring-up.
     */
    if (!app->config.probe_on_boot ||
        module == NODE_MODULE_BMP585 ||
        module == NODE_MODULE_WS302) {
        return true;
    }
    return (app->present_modules_mask & (1u << module)) != 0u;
}

static bool module_due(const node_app_t *app, node_module_id_t module, uint32_t current_ms)
{
    if (!module_enabled(app, module)) {
        return false;
    }
    return (int32_t)(current_ms - app->module_next_due_ms[module]) >= 0;
}

static void schedule_module(node_app_t *app,
                            node_module_id_t module,
                            uint32_t current_ms)
{
    uint32_t interval_ms = app->config.modules[module].interval_s * 1000u;
    /*
     * A module's cadence is anchored to the current report cycle, not to the
     * time at which a slow sensor happens to finish. For idle WS302 sampling,
     * preserve the previous due deadline so the configured interval means
     * start-to-start time rather than interval-plus-sensor-on time.
     */
    uint32_t next_due_ms;
    if (app->cycle_active) {
        next_due_ms = app->cycle_started_ms;
    } else if (module == NODE_MODULE_WS302 &&
               app->module_next_due_ms[module] != 0u) {
        next_due_ms = app->module_next_due_ms[module];
    } else {
        next_due_ms = current_ms;
    }
    do {
        next_due_ms += interval_ms;
    } while ((int32_t)(current_ms - next_due_ms) >= 0);
    app->module_next_due_ms[module] = next_due_ms;
}

static bool module_schedule_changed(const node_config_t *old_config,
                                    const node_config_t *new_config,
                                    node_module_id_t module)
{
    const node_module_schedule_t *old_schedule =
        &old_config->modules[module];
    const node_module_schedule_t *new_schedule =
        &new_config->modules[module];
    if (old_schedule->enabled != new_schedule->enabled ||
        old_schedule->interval_s != new_schedule->interval_s ||
        old_schedule->warmup_ms != new_schedule->warmup_ms ||
        old_schedule->active_ms != new_schedule->active_ms ||
        old_schedule->uart_channel != new_schedule->uart_channel) {
        return true;
    }
    return module == NODE_MODULE_WS302 &&
           old_config->ws302_interval_s != new_config->ws302_interval_s;
}

static bool battery_profile_changed(const node_config_t *old_config,
                                    const node_config_t *new_config)
{
    return old_config->battery_cells != new_config->battery_cells ||
           old_config->battery_chemistry != new_config->battery_chemistry ||
           old_config->charge_voltage_mv != new_config->charge_voltage_mv ||
           old_config->charge_current_ma != new_config->charge_current_ma ||
           old_config->input_current_ma != new_config->input_current_ma;
}

static void clear_cycle_measurements(node_app_t *app)
{
    node_telemetry_t previous = app->telemetry;
    memset(&app->telemetry, 0, sizeof(app->telemetry));
    /*
     * Optional sensors run on independent, much slower schedules. A report
     * cycle that does not power a module must not turn its last valid value
     * into an apparent missing reading. Keep only last-known-good
     * measurements; per-cycle status, time, and error metadata are refreshed
     * below and runtime battery values remain unavailable.
     */
    if (previous.temperature_centi_c.valid) {
        app->telemetry.temperature_centi_c = previous.temperature_centi_c;
    }
    if (previous.humidity_centi_pct.valid) {
        app->telemetry.humidity_centi_pct = previous.humidity_centi_pct;
    }
    if (previous.pressure_pa.valid) {
        app->telemetry.pressure_pa = previous.pressure_pa;
    }
    if (previous.wind_direction_centi_deg.valid) {
        app->telemetry.wind_direction_centi_deg =
            previous.wind_direction_centi_deg;
    }
    if (previous.wind_speed_mmps.valid) {
        app->telemetry.wind_speed_mmps = previous.wind_speed_mmps;
    }
    if (previous.lorawan_rssi_dbm.valid) {
        app->telemetry.lorawan_rssi_dbm = previous.lorawan_rssi_dbm;
    }
    if (previous.pm1_0_ug_m3_milli.valid) {
        app->telemetry.pm1_0_ug_m3_milli = previous.pm1_0_ug_m3_milli;
    }
    if (previous.pm2_5_ug_m3_milli.valid) {
        app->telemetry.pm2_5_ug_m3_milli = previous.pm2_5_ug_m3_milli;
    }
    if (previous.pm4_0_ug_m3_milli.valid) {
        app->telemetry.pm4_0_ug_m3_milli = previous.pm4_0_ug_m3_milli;
    }
    if (previous.pm10_ug_m3_milli.valid) {
        app->telemetry.pm10_ug_m3_milli = previous.pm10_ug_m3_milli;
    }
    if (previous.sdp33_pressure_pa_milli.valid) {
        app->telemetry.sdp33_pressure_pa_milli =
            previous.sdp33_pressure_pa_milli;
    }
    if (previous.sdp33_temperature_centi_c.valid) {
        app->telemetry.sdp33_temperature_centi_c =
            previous.sdp33_temperature_centi_c;
    }
    for (size_t index = 0u; index < NODE_GAS_COUNT; ++index) {
        if (previous.gas_ppm[index].valid) {
            app->telemetry.gas_ppm[index] = previous.gas_ppm[index];
        }
    }
    app->telemetry.time = app->time;
    app->telemetry.status_flags = app->status_flags;
    app->telemetry.error_flags = app->error_flags;
    app->telemetry.present_modules_mask = app->present_modules_mask;
    app->thp_temperature_sum = 0;
    app->thp_humidity_sum = 0;
    app->thp_pressure_sum = 0;
    app->thp_humidity_samples = 0u;
    app->thp_sample_count = 0u;
    app->thp_expected_samples = 0u;
}

static bool read_humidity_sample(node_app_t *app, int32_t *humidity_centi_pct)
{
    if (app == NULL || humidity_centi_pct == NULL) {
        return false;
    }

    /*
     * SHT40 is an optional external attachment, not a schematic power
     * domain. Once it has answered during boot, keep its readings separate
     * from the board callback so a failed SHT40 transaction cannot silently
     * turn into a value from an unrelated source.
     */
    if (app->sht40_ready) {
        sht40_sample_t sample;
        if (sht40_read(&app->sht40, &sample) == NODE_OK && sample.valid) {
            *humidity_centi_pct = sample.humidity_centi_pct;
            return true;
        }
        return false;
    }

    if (app->hal.read_humidity != NULL) {
        int32_t humidity = -1;
        if (app->hal.read_humidity(app->hal.ctx, &humidity) == 0 &&
            humidity >= 0) {
            *humidity_centi_pct = humidity;
            return true;
        }
    }
    return false;
}

static void read_environment_sample(node_app_t *app)
{
    /*
     * A board-level combined callback is authoritative when present. This
     * lets a product use one external sensor for all three channels without
     * accidentally ignoring its humidity value just because BMP585 is also
     * detected on the bus.
     */
    if (app->hal.read_environment != NULL) {
        int32_t temperature = 0;
        int32_t humidity = 0;
        int32_t pressure = 0;
        if (app->hal.read_environment(app->hal.ctx, &temperature, &humidity,
                                       &pressure) != 0) {
            app->error_flags |= NODE_ERROR_THP_READ;
            return;
        }

        app->thp_temperature_sum += temperature;
        app->thp_pressure_sum += pressure;
        ++app->thp_sample_count;
        if (humidity >= 0) {
            app->thp_humidity_sum += humidity;
            ++app->thp_humidity_samples;
        }
        return;
    }

    if (app->bmp585_ready) {
        bmp585_sample_t sample;
        if (bmp585_read(&app->bmp585, &sample) != NODE_OK || !sample.valid) {
            app->error_flags |= NODE_ERROR_THP_READ;
            return;
        }
        app->thp_temperature_sum += sample.temperature_centi_c;
        app->thp_pressure_sum += sample.pressure_pa;
        ++app->thp_sample_count;

        int32_t humidity = -1;
        if (read_humidity_sample(app, &humidity)) {
            app->thp_humidity_sum += humidity;
            ++app->thp_humidity_samples;
        }
        return;
    }

    app->error_flags |= NODE_ERROR_THP_READ;
}

static void finalize_environment(node_app_t *app)
{
#if defined(NODE_DIAGNOSTIC_SKIP_THP_WINDOW)
    (void)app;
    return;
#else
    if (app->thp_sample_count == 0u ||
        (app->thp_expected_samples > 0u &&
         app->thp_sample_count < app->thp_expected_samples)) {
        app->error_flags |= NODE_ERROR_THP_READ;
        return;
    }
    const int64_t count = app->thp_sample_count;
    app->telemetry.temperature_centi_c =
        (node_value_i32_t){true, (int32_t)(app->thp_temperature_sum / count)};
    app->telemetry.pressure_pa =
        (node_value_i32_t){true, (int32_t)(app->thp_pressure_sum / count)};
    if (app->thp_humidity_samples > 0u) {
        app->telemetry.humidity_centi_pct =
            (node_value_i32_t){
                true,
                (int32_t)(app->thp_humidity_sum / app->thp_humidity_samples)
            };
    } else if (app->sht40_ready) {
        /* A detected SHT40 must produce at least one valid humidity sample. */
        app->error_flags |= NODE_ERROR_THP_READ;
        return;
    }
    app->error_flags &= ~NODE_ERROR_THP_READ;
#endif
}

static bool load_power_is_good(node_app_t *app, node_power_domain_t domain)
{
    if (power_manager_load_ready(&app->power, domain)) {
        return true;
    }
    app->error_flags |= NODE_ERROR_POWER_CONTROL;
    return false;
}

/* 只在采样前触发一次。失败时调用方沿原有掉电路径隔离总线。 */
static bool verify_loaded_rail(node_app_t *app, node_power_domain_t domain)
{
    bool ok = power_manager_measure_load(&app->power, domain);
    if (!ok || !app->power.meter.fresh) {
        app->error_flags |= NODE_ERROR_RAIL_MONITOR;
    }
    if (!ok) {
        app->error_flags |= NODE_ERROR_POWER_CONTROL;
    }
    return ok;
}

static bool read_ws302(node_app_t *app, uint32_t current_ms)
{
    if (!module_due(app, NODE_MODULE_WS302, current_ms)) {
        return true;
    }
    /*
     * The first idle read has no prior deadline because the runtime starts
     * with zeroed schedule state. Capture its due time before the blocking
     * warm-up/read/power-down transaction so the next interval is measured
     * from this read's start.
     */
    if (!app->cycle_active &&
        app->module_next_due_ms[NODE_MODULE_WS302] == 0u) {
        app->module_next_due_ms[NODE_MODULE_WS302] = current_ms;
    }
    app->telemetry.wind_direction_centi_deg.valid = false;
    app->telemetry.wind_speed_mmps.valid = false;
    node_status_t power_status = power_manager_prepare_sensor_1(&app->power);
    if (power_status != NODE_OK) {
        if (power_status == NODE_ERR_TIMEOUT) {
            app->error_flags |= NODE_ERROR_POWER_CONTROL;
        }
        app->error_flags |= NODE_ERROR_WS302_READ;
        node_status_t release_status =
            release_power_domain(app, NODE_DOMAIN_SENSOR_1);
        schedule_module(app, NODE_MODULE_WS302, current_ms);
        return release_status == NODE_OK &&
               low_power_control_is_healthy(app);
    }

    const node_module_schedule_t *schedule =
        &app->config.modules[NODE_MODULE_WS302];
    uint32_t warmup_ms = schedule->warmup_ms;
    if (warmup_ms > 0u) {
        if (app->hal.delay_ms == NULL) {
            app->error_flags |= NODE_ERROR_WS302_READ;
            node_status_t release_status =
                release_power_domain(app, NODE_DOMAIN_SENSOR_1);
            schedule_module(app, NODE_MODULE_WS302, current_ms);
            return release_status == NODE_OK &&
                   low_power_control_is_healthy(app);
        }
        app->hal.delay_ms(app->hal.ctx, warmup_ms);
    }

    /*
     * A powered-up WS302 can return a CRC-valid relative-wind frame with zero
     * data while its measurement state is settling. The upper computer keeps
     * the rail powered and polls again, so mirror that behavior within the
     * configured active window. A final zero remains a valid calm-wind result.
     */
    uint32_t active_start_ms = now_ms(app);
    ws302_reading_t reading;
    bool read_ok = false;
    for (uint32_t attempt = 0u;
         attempt < NODE_WS302_ZERO_RETRY_LIMIT;
         ++attempt) {
        if (!load_power_is_good(app, NODE_DOMAIN_SENSOR_1) ||
            (attempt == 0u && !verify_loaded_rail(app, NODE_DOMAIN_SENSOR_1))) {
            read_ok = false;
            break;
        }
        ws302_reading_t candidate;
        node_status_t status =
            ws302_read(&app->hal, &app->ws302_config, &candidate);
        if (!load_power_is_good(app, NODE_DOMAIN_SENSOR_1)) {
            read_ok = false;
            break;
        }
        if (status != NODE_OK) {
            break;
        }
        reading = candidate;
        read_ok = true;
        bool startup_zero = candidate.relative_valid &&
                            candidate.direction_deg == 0u &&
                            candidate.relative_speed_mps == 0.0f;
        uint32_t elapsed_ms = now_ms(app) - active_start_ms;
        if (!startup_zero || app->hal.millis == NULL ||
            app->hal.delay_ms == NULL || elapsed_ms >= schedule->active_ms ||
            schedule->active_ms - elapsed_ms <= NODE_WS302_RETRY_DELAY_MS) {
            break;
        }
        app->hal.delay_ms(app->hal.ctx, NODE_WS302_RETRY_DELAY_MS);
    }
    if (read_ok && schedule->active_ms > 0u) {
        uint32_t elapsed_ms = app->hal.millis != NULL
                                  ? now_ms(app) - active_start_ms
                                  : 0u;
        if (elapsed_ms < schedule->active_ms) {
            uint32_t remaining_ms = schedule->active_ms - elapsed_ms;
            if (app->hal.delay_ms == NULL) {
                app->error_flags |= NODE_ERROR_WS302_READ;
                read_ok = false;
            } else {
                app->hal.delay_ms(app->hal.ctx, remaining_ms);
            }
        }
    }
    read_ok = load_power_is_good(app, NODE_DOMAIN_SENSOR_1) && read_ok;
    node_status_t release_status =
        release_power_domain(app, NODE_DOMAIN_SENSOR_1);
    /* Start the next interval after the complete power-down transaction. */
    uint32_t completed_ms = app->hal.millis != NULL ? now_ms(app) : current_ms;
    schedule_module(app, NODE_MODULE_WS302, completed_ms);
    if (release_status != NODE_OK) {
        app->error_flags |= NODE_ERROR_WS302_READ;
        return false;
    }
    if (!read_ok) {
        app->error_flags |= NODE_ERROR_WS302_READ;
        return true;
    }

    /*
     * A later valid frame proves the WS302 path recovered. Keep the status
     * bit representative of the current sensor state instead of retaining a
     * transient read failure forever until the next reset.
     */
    app->error_flags &= ~NODE_ERROR_WS302_READ;

    /* A valid response is runtime presence evidence even when boot probing
     * was disabled for an isolated diagnostic image. */
    app->present_modules_mask |= 1u << NODE_MODULE_WS302;

    if (reading.relative_valid) {
        app->telemetry.wind_direction_centi_deg =
            (node_value_i32_t){true, (int32_t)reading.direction_deg * 100};
        app->telemetry.wind_speed_mmps =
            (node_value_i32_t){true, (int32_t)(reading.relative_speed_mps * 1000.0f)};
    }
    return true;
}

static bool optional_module_is_gas(node_module_id_t module)
{
    return module >= NODE_MODULE_CO && module <= NODE_MODULE_EXTRA;
}

static node_gas_id_t gas_id_from_huashenke_type(uint8_t gas_type)
{
    switch (gas_type) {
    case HUASHENKE_GAS_TYPE_CO:
        return NODE_GAS_CO;
    case HUASHENKE_GAS_TYPE_NO2:
        return NODE_GAS_NO2;
    case HUASHENKE_GAS_TYPE_SO2:
        return NODE_GAS_SO2;
    default:
        return NODE_GAS_EXTRA;
    }
}

static void optional_job_reset(node_app_t *app)
{
    app->optional_module = NODE_MODULE_BMP585;
    app->optional_gas_id = NODE_GAS_CO;
    app->optional_read_due_ms = 0u;
    app->optional_power_off_due_ms = 0u;
    app->optional_measurement_done = false;
    memset(&app->optional_sps30_measurement, 0,
           sizeof(app->optional_sps30_measurement));
    memset(&app->optional_sdp33_measurement, 0,
           sizeof(app->optional_sdp33_measurement));
    memset(&app->optional_gas_reading, 0,
           sizeof(app->optional_gas_reading));
}

static void mark_optional_module_error(node_app_t *app,
                                       node_module_id_t module)
{
    if (optional_module_is_gas(module)) {
        app->error_flags |= NODE_ERROR_GAS_READ;
    } else {
        app->error_flags |= NODE_ERROR_SENSOR_READ;
    }
}

static void store_optional_measurement(node_app_t *app)
{
    switch (app->optional_module) {
    case NODE_MODULE_SPS30:
        app->telemetry.pm1_0_ug_m3_milli =
            (node_value_i32_t){
                true,
                (int32_t)(app->optional_sps30_measurement.pm1_0_ug_m3 * 1000.0f)
            };
        app->telemetry.pm2_5_ug_m3_milli =
            (node_value_i32_t){
                true,
                (int32_t)(app->optional_sps30_measurement.pm2_5_ug_m3 * 1000.0f)
            };
        app->telemetry.pm4_0_ug_m3_milli =
            (node_value_i32_t){
                true,
                (int32_t)(app->optional_sps30_measurement.pm4_0_ug_m3 * 1000.0f)
            };
        app->telemetry.pm10_ug_m3_milli =
            (node_value_i32_t){
                true,
                (int32_t)(app->optional_sps30_measurement.pm10_ug_m3 * 1000.0f)
            };
        break;
    case NODE_MODULE_SDP33:
        app->telemetry.sdp33_pressure_pa_milli =
            (node_value_i32_t){
                true,
                (int32_t)(app->optional_sdp33_measurement.differential_pressure_pa *
                          1000.0f)
            };
        app->telemetry.sdp33_temperature_centi_c =
            (node_value_i32_t){
                true,
                (int32_t)(app->optional_sdp33_measurement.temperature_c * 100.0f)
            };
        break;
    case NODE_MODULE_CO:
    case NODE_MODULE_NO2:
    case NODE_MODULE_SO2:
    case NODE_MODULE_EXTRA:
        app->telemetry.gas_ppm[app->optional_gas_id] =
            (node_value_i32_t){
                true,
                (int32_t)(app->optional_gas_reading.concentration_ppm * 1000.0f)
            };
        break;
    default:
        break;
    }
}

static node_status_t abort_gas_sensor_2_start(node_app_t *app,
                                              node_status_t failure_status);

static node_status_t prepare_gas_sensor_2(node_app_t *app,
                                          uint8_t uart_channel)
{
    if (app == NULL || app->hal.gpio_write == NULL ||
        app->hal.gpio_read == NULL ||
        uart_channel >= HUASHENKE_CHANNEL_COUNT ||
        power_manager_is_active(&app->power, NODE_DOMAIN_SENSOR_2)) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    node_status_t claim_status =
        power_manager_acquire(&app->power, NODE_DOMAIN_SENSOR_2,
                              &app->gas_claim);
    if (claim_status != NODE_OK) {
        return claim_status;
    }

    /*
     * Gas-specific power-up sequence:
     *   1. keep U15 inhibited and set A/B;
     *   2. assert PB12 with the I2C branch still isolated;
     *   3. qualify TP5 Power-Good before releasing U15 inhibit.
     */
    if (gas_module_select_channel_managed(&app->hal, &app->gas_claim,
                                          uart_channel) != NODE_OK) {
        latch_low_power_fault(app);
        return abort_gas_sensor_2_start(app, NODE_ERR_IO);
    }
    if (power_manager_write_claimed_signal(
            &app->power, &app->gas_claim, NODE_SIGNAL_SENSOR_2_EN,
            true) != NODE_OK) {
        latch_low_power_fault(app);
        return abort_gas_sensor_2_start(app, NODE_ERR_IO);
    }
    node_status_t power_good_status =
        power_manager_confirm_claim_power_good(&app->power,
                                               &app->gas_claim);
    if (power_good_status != NODE_OK) {
        /*
         * power_manager_disable() repeats the reverse-current-safe shutdown
         * barrier and leaves inhibit asserted for the next attempt.
         */
        return abort_gas_sensor_2_start(app, power_good_status);
    }

    if (gas_module_release_managed(&app->hal, &app->gas_claim) != NODE_OK) {
        latch_low_power_fault(app);
        return abort_gas_sensor_2_start(app, NODE_ERR_IO);
    }
    return power_manager_mark_enabled(&app->power, &app->gas_claim);
}

static node_status_t abort_gas_sensor_2_start(node_app_t *app,
                                              node_status_t failure_status)
{
    if (app == NULL) {
        return NODE_ERR_INVALID;
    }

    /*
     * A failed channel-control operation may leave U15 in an unknown state.
     * Re-inhibit it before asking the power manager to remove the rail. Both
     * results are safety-critical: either failure keeps the application in
     * its latched low-power fault state.
     */
    if (app->gas_claim.active) {
        if (gas_module_deselect_managed(&app->hal, &app->gas_claim) !=
            NODE_OK) {
            latch_low_power_fault(app);
        }
    }
    node_status_t release_status = NODE_OK;
    if (app->gas_claim.active &&
        app->gas_claim.phase == POWER_MANAGER_CLAIM_RESERVED) {
        release_status =
            power_manager_release_claim(&app->power, &app->gas_claim);
        if (release_status != NODE_OK) {
            latch_low_power_fault(app);
        }
    } else {
        release_status =
            release_power_domain(app, NODE_DOMAIN_SENSOR_2);
    }
    return release_status != NODE_OK ? release_status : failure_status;
}

static node_status_t wait_for_huashenke_power_stabilization(node_app_t *app)
{
    if (app == NULL || app->hal.delay_ms == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    app->hal.delay_ms(app->hal.ctx, HUASHENKE_MIN_POWER_STABILIZATION_MS);
    return NODE_OK;
}

static node_status_t start_optional_job(node_app_t *app,
                                        node_module_id_t module,
                                        uint32_t current_ms)
{
    const node_module_schedule_t *schedule = &app->config.modules[module];
    node_power_domain_t domain = NODE_DOMAIN_SENSOR_2;
    if (module == NODE_MODULE_SDP33) {
        domain = NODE_DOMAIN_SENSOR_3;
    }

    bool is_gas = optional_module_is_gas(module);
    node_status_t status;
    if (is_gas) {
        status = prepare_gas_sensor_2(app, schedule->uart_channel);
    } else if (domain == NODE_DOMAIN_SENSOR_3) {
        status = power_manager_prepare_sensor_3(&app->power);
    } else {
        status = power_manager_prepare_sensor_2(&app->power);
    }

    if (app->power.rejected_mask & (1u << domain)) {
        app->error_flags |= NODE_ERROR_RAIL_MONITOR;
    }
    if (status == NODE_ERR_TIMEOUT) {
        app->error_flags |= NODE_ERROR_POWER_CONTROL;
    }

    /* Wait for the rail before starting the driver or setting up gas polling. */
    if (status == NODE_OK && !load_power_is_good(app, domain)) {
        status = NODE_ERR_TIMEOUT;
    }
    if (status == NODE_OK) {
        if (module == NODE_MODULE_SPS30) {
            status = sps30_init(&app->sps30, &app->hal);
            if (status == NODE_OK) {
                status = sps30_start(&app->sps30);
            }
        } else if (module == NODE_MODULE_SDP33) {
            status = sdp33_init(&app->sdp33, &app->hal);
            if (status == NODE_OK) {
                status = sdp33_start(&app->sdp33);
            }
        } else {
            app->optional_gas_id = (node_gas_id_t)(module - NODE_MODULE_CO);
            gas_module_config_t *gas = &app->gas_modules[app->optional_gas_id];
            gas->warmup_ms = schedule->warmup_ms;
            gas->timeout_ms = schedule->active_ms;
            gas->uart_channel = schedule->uart_channel;
        }
    }

    if (power_manager_is_enabled(&app->power, domain) &&
        !load_power_is_good(app, domain)) {
        status = NODE_ERR_TIMEOUT;
    }
    if (status != NODE_OK) {
        /* Isolate and release the rail even if startup only partly completed. */
        node_status_t release_status = release_power_domain(app, domain);
        if (release_status != NODE_OK ||
            !low_power_control_is_healthy(app)) {
            app->optional_phase_active = false;
        }
        mark_optional_module_error(app, module);
        schedule_module(app, module, current_ms);
        return status;
    }

    app->optional_module = module;
    /* Start warm-up after power-good and driver setup have finished. */
    uint32_t ready_ms = app->hal.millis != NULL ? now_ms(app) : current_ms;
    uint32_t warmup_ms = schedule->warmup_ms;
    if (is_gas && warmup_ms < HUASHENKE_MIN_POWER_STABILIZATION_MS) {
        /* Sensor 2 and U15 needed at least 500 ms to settle on the bench. */
        warmup_ms = HUASHENKE_MIN_POWER_STABILIZATION_MS;
    }
    app->optional_read_due_ms = ready_ms + warmup_ms;
    /* Keep the rail on for active_ms after warm-up, even after a quick read. */
    app->optional_power_off_due_ms =
        app->optional_read_due_ms + schedule->active_ms;
    app->optional_measurement_done = false;
    return NODE_OK;
}

static bool stop_optional_driver(node_app_t *app)
{
    if (app == NULL) {
        return false;
    }
    bool sps30 = app->optional_module == NODE_MODULE_SPS30;
    if ((sps30 && app->sps30.measuring) ||
        (app->optional_module == NODE_MODULE_SDP33 && app->sdp33.measuring)) {
        for (unsigned attempt = 0u; attempt < NODE_SENSOR_STOP_ATTEMPTS; ++attempt) {
            if (attempt > 0u && app->hal.delay_ms != NULL) {
                app->hal.delay_ms(app->hal.ctx, NODE_SENSOR_STOP_RETRY_DELAY_MS);
            }
            node_status_t status = sps30 ? sps30_stop(&app->sps30)
                                         : sdp33_stop(&app->sdp33);
            if (status == NODE_OK) {
                return true;
            }
        }
        /* A failed I2C command still permits independent hardware isolation. */
        mark_optional_module_error(app, app->optional_module);
        app->error_flags |= sps30 ? NODE_ERROR_SPS30_STOP : NODE_ERROR_SDP33_STOP;
        return true;
    }
    if (optional_module_is_gas(app->optional_module) &&
        gas_module_deselect_managed(&app->hal, &app->gas_claim) != NODE_OK) {
        latch_low_power_fault(app);
        return false;
    }
    return true;
}

static bool finish_optional_job(node_app_t *app, uint32_t current_ms)
{
    node_power_domain_t domain = app->optional_module == NODE_MODULE_SDP33
                                     ? NODE_DOMAIN_SENSOR_3
                                     : NODE_DOMAIN_SENSOR_2;
    if (release_power_domain(app, domain) != NODE_OK) {
        /*
         * Keep the active job intact. No following sensor may be powered
         * while this domain has not been proven isolated.
         */
        return false;
    }
    if (app->optional_module == NODE_MODULE_SPS30) {
        app->sps30.measuring = false;
    } else if (app->optional_module == NODE_MODULE_SDP33) {
        app->sdp33.measuring = false;
    }
    uint32_t completed_ms = app->hal.millis != NULL ? now_ms(app) : current_ms;
    schedule_module(app, app->optional_module, completed_ms);
    optional_job_reset(app);
    return true;
}

static void drop_optional_sample(node_app_t *app, uint32_t current_ms)
{
    mark_optional_module_error(app, app->optional_module);
    switch (app->optional_module) {
    case NODE_MODULE_SPS30:
        app->telemetry.pm1_0_ug_m3_milli.valid = false;
        app->telemetry.pm2_5_ug_m3_milli.valid = false;
        app->telemetry.pm4_0_ug_m3_milli.valid = false;
        app->telemetry.pm10_ug_m3_milli.valid = false;
        break;
    case NODE_MODULE_SDP33:
        app->telemetry.sdp33_pressure_pa_milli.valid = false;
        app->telemetry.sdp33_temperature_centi_c.valid = false;
        break;
    default:
        app->telemetry.gas_ppm[app->optional_gas_id].valid = false;
        break;
    }
    /* Skip bus stop commands after brownout. The manager isolates before off. */
    (void)finish_optional_job(app, current_ms);
}

static void service_optional_job(node_app_t *app, uint32_t current_ms)
{
    if (app->low_power_fault_latched) {
        return;
    }
    if (app->optional_module == NODE_MODULE_BMP585) {
        return;
    }
    node_power_domain_t domain = app->optional_module == NODE_MODULE_SDP33
                                     ? NODE_DOMAIN_SENSOR_3
                                     : NODE_DOMAIN_SENSOR_2;
    if (!load_power_is_good(app, domain)) {
        drop_optional_sample(app, current_ms);
        return;
    }

    if (!app->optional_measurement_done &&
        (int32_t)(current_ms - app->optional_read_due_ms) >= 0) {
        if (!verify_loaded_rail(app, domain)) {
            drop_optional_sample(app, current_ms);
            return;
        }
        node_status_t status = NODE_OK;
        if (app->optional_module == NODE_MODULE_SPS30) {
            status = sps30_read(&app->sps30, &app->optional_sps30_measurement);
        } else if (app->optional_module == NODE_MODULE_SDP33) {
            status = sdp33_read(&app->sdp33, &app->optional_sdp33_measurement);
        } else {
            status = gas_module_poll_managed(
                &app->hal, &app->gas_claim,
                &app->gas_modules[app->optional_gas_id],
                &app->optional_gas_reading);
        }
        /* 探头工作时可能拉低电源。读完再触发新转换，复核后才入库。 */
        if (!verify_loaded_rail(app, domain)) {
            drop_optional_sample(app, current_ms);
            return;
        }
        if (status == NODE_OK) {
            /* Keep STATUS/TELEMETRY useful when explicit runtime scheduling
             * is used without the one-time boot discovery pass. */
            app->present_modules_mask |= 1u << app->optional_module;
            store_optional_measurement(app);
            app->optional_measurement_done = true;
        } else {
            mark_optional_module_error(app, app->optional_module);
            /*
             * A failed transaction cannot produce a useful second sample.
             * Shut down immediately on error so a fault never turns the
             * configured active window into needless battery drain.
             */
            app->optional_measurement_done = true;
            app->optional_power_off_due_ms = current_ms;
            if (!stop_optional_driver(app)) {
                return;
            }
            if (!finish_optional_job(app, current_ms)) {
                return;
            }
            return;
        }
    }

    if (app->optional_measurement_done &&
        (int32_t)(current_ms - app->optional_power_off_due_ms) >= 0) {
        /* 采样与关电跨越了保持窗口时，发停止命令前先查电源。 */
        if (app->optional_power_off_due_ms != app->optional_read_due_ms &&
            !verify_loaded_rail(app, domain)) {
            drop_optional_sample(app, current_ms);
            return;
        }
        /*
         * Stop continuous I2C sensors immediately before the rail is
         * isolated. Gas-module polling already deselects U15 after its
         * transaction, so the common power-down path completes the barrier.
         */
        if (!stop_optional_driver(app)) {
            return;
        }
        if (!finish_optional_job(app, current_ms)) {
            return;
        }
    }
}

static bool begin_next_optional_job(node_app_t *app, uint32_t current_ms)
{
    if (app->low_power_fault_latched) {
        return false;
    }
    while (app->optional_module == NODE_MODULE_BMP585 &&
           app->optional_cursor < NODE_MODULE_COUNT) {
        node_module_id_t module = app->optional_cursor++;
        if (!module_enabled(app, module) ||
            !module_due(app, module, current_ms) ||
            module == NODE_MODULE_BMP585 ||
            module == NODE_MODULE_WS302) {
            continue;
        }
        if (optional_module_is_gas(module)) {
            node_gas_id_t gas_id = (node_gas_id_t)(module - NODE_MODULE_CO);
            gas_module_config_t *gas = &app->gas_modules[gas_id];
            if (!gas->validated_from_manual ||
                gas->protocol == NODE_GAS_PROTOCOL_UNCONFIRMED) {
                /* Never power Sensor 2 for an unverified gas protocol. */
                mark_optional_module_error(app, module);
                schedule_module(app, module, current_ms);
                continue;
            }
        }
        if (start_optional_job(app, module, current_ms) == NODE_OK) {
            return true;
        }
        if (!low_power_control_is_healthy(app)) {
            app->optional_phase_active = false;
            return false;
        }
    }
    return false;
}

static void begin_optional_phase(node_app_t *app, uint32_t current_ms)
{
    finalize_environment(app);
    /*
     * WS302 is read once per report cycle after the 10-second environmental
     * window. This keeps Sensor 1 isolated while the window is running and
     * leaves all optional domains for the serialized phase below.
     */
    if (!read_ws302(app, current_ms)) {
        /*
         * Do not start another sensor domain while Sensor 1 could not be
         * proven isolated. The power manager fault path will keep the node
         * awake for service instead of allowing an unsafe continuation.
         */
        app->optional_phase_active = false;
        return;
    }
    current_ms = now_ms(app);
    app->optional_phase_active = true;
    app->optional_cursor = NODE_MODULE_SPS30;
    optional_job_reset(app);
    (void)begin_next_optional_job(app, current_ms);
}

static void update_status_telemetry(node_app_t *app)
{
    app->telemetry.status_flags = app->status_flags;
    app->telemetry.error_flags = app->error_flags;
    app->telemetry.present_modules_mask = app->present_modules_mask;
    app->telemetry.time = app->time;
}

static uint32_t recover_unsynced_sequence(const node_app_t *app)
{
    uint32_t sequence = 0u;
    if (app == NULL) {
        return sequence;
    }

    /*
     * Internal-record sequence and NOR-record sequence are separate physical
     * counters, but both are monotonic evidence of how many unsynchronized
     * reports have already been persisted. Taking the larger next value keeps
     * timestamp_or_sequence unique after a reboot, including after an
     * internal-to-NOR migration reset.
     */
    if (app->internal_log_ready &&
        app->internal_log.next_sequence > sequence) {
        sequence = app->internal_log.next_sequence;
    }
    if (app->nor_ready && app->nor.next_log_sequence > sequence) {
        sequence = app->nor.next_log_sequence;
    }
    return sequence;
}

static uint32_t config_identity_tag(const node_config_t *config)
{
    /*
     * The tag separates replay state when a device is reprovisioned with a
     * different identity or AppKey. It is not an authenticator; frame
     * authentication is still provided by the AppKey HMAC.
     */
    if (config == NULL) {
        return 0u;
    }
    uint32_t hash = 2166136261u;
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        hash ^= config->device_id[index];
        hash *= 16777619u;
    }
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        hash ^= config->app_key[index];
        hash *= 16777619u;
    }
    hash ^= config->app_key_valid ? 1u : 0u;
    hash *= 16777619u;
    return hash == 0u ? 1u : hash;
}

static bool config_identity_changed(const node_config_t *before,
                                    const node_config_t *after)
{
    return before != NULL && after != NULL &&
           config_identity_tag(before) != config_identity_tag(after);
}

static node_status_t initialize_lorawan_security(node_app_t *app)
{
    if (app == NULL) {
        return NODE_ERR_INVALID;
    }

    app->tx_sequence = 0u;
    app->tx_sequence_reservation_end = 0u;
    app->lorawan_security_ready = !app->config.app_key_valid;
    if (!app->config.app_key_valid) {
        return NODE_OK;
    }
    if (!app->nor_ready) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    bool identity_matches = false;
    node_status_t identity_status = nor_flash_validate_downlink_identity(
        &app->nor, config_identity_tag(&app->config), &identity_matches);
    if (identity_status != NODE_OK) {
        return identity_status;
    }
    if (!identity_matches) {
        /*
         * Configuration and replay state were committed in different NOR
         * partitions. A reset during that transition must fail closed rather
         * than run with a mismatched identity domain.
         */
        return NODE_ERR_STATE;
    }

    uint32_t first_sequence = 0u;
    node_status_t status = nor_flash_reserve_tx_sequences(
        &app->nor, NODE_TX_SEQUENCE_RESERVATION_SIZE, &first_sequence);
    if (status != NODE_OK ||
        first_sequence > UINT32_MAX - NODE_TX_SEQUENCE_RESERVATION_SIZE) {
        return status == NODE_OK ? NODE_ERR_FULL : status;
    }
    app->tx_sequence = first_sequence - 1u;
    app->tx_sequence_reservation_end =
        first_sequence + NODE_TX_SEQUENCE_RESERVATION_SIZE;
    app->lorawan_security_ready = true;
    return NODE_OK;
}

static node_status_t allocate_tx_sequence(node_app_t *app,
                                          uint32_t *sequence)
{
    if (app == NULL || sequence == NULL) {
        return NODE_ERR_INVALID;
    }

    if (app->config.app_key_valid && app->lorawan_security_ready) {
        if (app->tx_sequence_reservation_end == 0u ||
            app->tx_sequence == app->tx_sequence_reservation_end - 1u) {
            uint32_t first_sequence = 0u;
            node_status_t status = nor_flash_reserve_tx_sequences(
                &app->nor, NODE_TX_SEQUENCE_RESERVATION_SIZE,
                &first_sequence);
            if (status != NODE_OK ||
                first_sequence > UINT32_MAX -
                                   NODE_TX_SEQUENCE_RESERVATION_SIZE) {
                app->lorawan_security_ready = false;
                return status == NODE_OK ? NODE_ERR_FULL : status;
            }
            app->tx_sequence = first_sequence - 1u;
            app->tx_sequence_reservation_end =
                first_sequence + NODE_TX_SEQUENCE_RESERVATION_SIZE;
        }
    } else if (app->config.app_key_valid &&
               app->tx_sequence == UINT32_MAX) {
        /*
         * A host/debug-only AppKey session without NOR remains usable for
         * provisioning, but it must never wrap a volatile nonce counter.
         */
        return NODE_ERR_FULL;
    }

    ++app->tx_sequence;
    *sequence = app->tx_sequence;
    return NODE_OK;
}

static node_status_t append_telemetry_log(node_app_t *app)
{
    uint8_t payload[NODE_PAYLOAD_TELEMETRY_BYTES];
    size_t payload_length = 0u;
    if (node_payload_encode_telemetry(&app->telemetry, payload, sizeof(payload),
                                      &payload_length) != NODE_OK) {
        return NODE_ERR_INVALID;
    }
    uint32_t timestamp_or_sequence = app->time.time_valid
                                         ? (uint32_t)app->time.epoch_s
                                         : app->time.sequence;
    if (app->internal_log_ready) {
        node_status_t status = internal_flash_log_append(
            &app->internal_log, NODE_INTERNAL_LOG_TYPE_TELEMETRY,
            timestamp_or_sequence, payload, (uint16_t)payload_length);
        if (status == NODE_OK) {
            if (internal_flash_log_full(&app->internal_log) && app->nor_ready) {
                status = internal_flash_log_flush_to_nor(&app->internal_log, &app->nor);
            }
            if (status == NODE_OK) {
                return NODE_OK;
            }
        }
        /*
         * A full or partially failed internal slot is a migration trigger.
         * Move the complete valid prefix first, then retry the current sample
         * in the low-write store. This preserves samples that were already
         * committed before the failure instead of silently skipping them.
         */
        if (app->nor_ready) {
            node_status_t migration_status =
                internal_flash_log_flush_to_nor(&app->internal_log, &app->nor);
            if (migration_status == NODE_OK) {
                status = internal_flash_log_append(
                    &app->internal_log, NODE_INTERNAL_LOG_TYPE_TELEMETRY,
                    timestamp_or_sequence, payload, (uint16_t)payload_length);
                if (status == NODE_OK) {
                    return NODE_OK;
                }
            }
        }
        app->error_flags |= NODE_ERROR_INTERNAL_LOG_FULL;
    }
    if (app->nor_ready) {
        node_status_t status = nor_flash_append(
            &app->nor, NODE_INTERNAL_LOG_TYPE_TELEMETRY,
            timestamp_or_sequence, payload, (uint16_t)payload_length);
        if (status == NODE_OK) {
            return NODE_OK;
        }
        app->error_flags |= NODE_ERROR_NOR_LOG;
        return status;
    }
    return NODE_ERR_FULL;
}

static node_status_t send_telemetry(node_app_t *app)
{
#if defined(NODE_DIAGNOSTIC_DISABLE_LORAWAN)
    (void)app;
    return NODE_ERR_NOT_CONFIGURED;
#else
    /*
     * USB CDC is the local telemetry/control path while LoRaWAN credentials
     * are absent. Do not start a blocking RAK3172 join attempt in that mode:
     * it would hold the scheduler in a completed sensor cycle and make the
     * fresh USB TELEMETRY frame unavailable for tens of seconds.
     */
    if (app == NULL || !app->config.app_key_valid) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    if (app->hal.lorawan_join == NULL || app->hal.lorawan_send == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    if (app->config.app_key_valid && !app->lorawan_security_ready) {
        app->error_flags |= NODE_ERROR_NOR_LOG;
        return NODE_ERR_STATE;
    }

    if (app->lorawan_joined == 0u) {
        if (lorawan_join_transaction(
                app, app->config.lorawan_join_timeout_s * 1000u) != 0) {
            app->error_flags |= NODE_ERROR_LORAWAN_JOIN;
            app->telemetry.lorawan_joined = false;
            return NODE_ERR_IO;
        }
        app->lorawan_joined = 1u;
    }
    app->telemetry.lorawan_joined = true;

    if (app->hal.lorawan_get_rssi != NULL) {
        int32_t rssi = 0;
        if (lorawan_rssi_transaction(app, &rssi) == 0) {
            app->telemetry.lorawan_rssi_dbm = (node_value_i32_t){true, rssi};
        }
    }

    uint8_t payload[NODE_PAYLOAD_TELEMETRY_BYTES];
    size_t payload_length = 0u;
    if (node_payload_encode_telemetry(&app->telemetry, payload, sizeof(payload),
                                      &payload_length) != NODE_OK) {
        return NODE_ERR_INVALID;
    }
    uint32_t tx_sequence = 0u;
    if (allocate_tx_sequence(app, &tx_sequence) != NODE_OK) {
        app->error_flags |= NODE_ERROR_NOR_LOG;
        return NODE_ERR_STATE;
    }
    node_frame_t frame = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_TELEMETRY,
        .flags = app->config.app_key_valid ? NODE_FRAME_FLAG_ENCRYPTED : 0u,
        .device_id = 0u,
        .sequence = tx_sequence,
        .payload_length = (uint16_t)payload_length
    };
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        frame.device_id |= (uint64_t)app->config.device_id[index] << (index * 8u);
    }
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    if (node_frame_encode(&frame, payload,
                          app->config.app_key_valid ? app->config.app_key : NULL,
                          app->config.app_key_valid ? NODE_APP_KEY_BYTES : 0u,
                          encoded, sizeof(encoded), &encoded_length) != NODE_OK) {
        return NODE_ERR_INVALID;
    }
    uint32_t ack_timeout_ms = app->config.lorawan_ack_timeout_s * 1000u;
    if (lorawan_send_encoded_frame(app, encoded, encoded_length, true,
                                   ack_timeout_ms) < 0) {
        app->error_flags |= NODE_ERROR_LORAWAN_UPLINK;
        app->telemetry.lorawan_uplink_ok = false;
        return NODE_ERR_IO;
    }
    /* A completed FPort=2 report proves the current LoRaWAN uplink path is
     * healthy; do not carry a transient failure bit into the next summary. */
    app->error_flags &= ~NODE_ERROR_LORAWAN_UPLINK;
    app->telemetry.lorawan_uplink_ok = true;
    return NODE_OK;
#endif
}

static node_status_t send_chirpstack_telemetry(node_app_t *app)
{
#if defined(NODE_DIAGNOSTIC_DISABLE_LORAWAN)
    (void)app;
    return NODE_ERR_NOT_CONFIGURED;
#else
    if (app == NULL || !app->config.app_key_valid ||
        app->lorawan_joined == 0u || app->hal.lorawan_send_port == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    uint8_t payload[NODE_CHIRPSTACK_TELEMETRY_BYTES];
    size_t payload_length = 0u;
    if (node_chirpstack_telemetry_encode(
            &app->telemetry, payload, sizeof(payload), &payload_length) !=
        NODE_OK) {
        return NODE_ERR_INVALID;
    }
    /* Unconfirmed uplinks still need enough time for the local RAK TX_DONE
     * event; the shorter AT command timeout can expire after RF transmission. */
    uint32_t send_timeout_ms = app->config.lorawan_ack_timeout_s * 1000u;
    return lorawan_send_port_transaction(
               app, NODE_CHIRPSTACK_TELEMETRY_PORT, payload, payload_length,
               false, send_timeout_ms) == 0
               ? NODE_OK
               : NODE_ERR_IO;
#endif
}

static uint64_t configured_device_id(const node_app_t *app);

static node_status_t write_debug_bytes(node_app_t *app,
                                       const uint8_t *data,
                                       size_t length)
{
    if (app == NULL || (length > 0u && data == NULL)) {
        return NODE_ERR_INVALID;
    }
    if (length == 0u) {
        return NODE_OK;
    }
    if (app->hal.debug_write == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    size_t offset = 0u;
    while (offset < length) {
        int written = app->hal.debug_write(app->hal.ctx, &data[offset],
                                           length - offset);
        if (written <= 0 ||
            (size_t)written > length - offset) {
            return NODE_ERR_IO;
        }
        offset += (size_t)written;
    }
    return NODE_OK;
}

static node_status_t send_debug_telemetry(node_app_t *app)
{
    if (app == NULL || app->hal.debug_write == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    uint8_t payload[NODE_PAYLOAD_TELEMETRY_BYTES];
    size_t payload_length = 0u;
    if (node_payload_encode_telemetry(&app->telemetry, payload,
                                      sizeof(payload), &payload_length) !=
        NODE_OK) {
        return NODE_ERR_INVALID;
    }

    /*
     * Use a separate frame sequence for the debug mirror. This keeps the
     * encrypted UART stream nonce-unique even though the payload mirrors the
     * LoRaWAN report, while still sharing the same reserved NOR sequence
     * block and avoiding another sensor or power-domain activation.
     */
    uint32_t sequence = 0u;
    node_status_t status = allocate_tx_sequence(app, &sequence);
    if (status != NODE_OK) {
        return status;
    }

    node_frame_t frame = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_TELEMETRY,
        .flags = app->config.app_key_valid ? NODE_FRAME_FLAG_ENCRYPTED : 0u,
        .device_id = configured_device_id(app),
        .sequence = sequence,
        .payload_length = (uint16_t)payload_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    status = node_frame_encode(
        &frame, payload,
        app->config.app_key_valid ? app->config.app_key : NULL,
        app->config.app_key_valid ? NODE_APP_KEY_BYTES : 0u,
        encoded, sizeof(encoded), &encoded_length);
    if (status != NODE_OK) {
        return status;
    }
    return write_debug_bytes(app, encoded, encoded_length);
}

static void service_idle_ws302(node_app_t *app, uint32_t current_ms)
{
    if (app == NULL || app->cycle_active ||
        !module_due(app, NODE_MODULE_WS302, current_ms)) {
        return;
    }

    /*
     * WS302 has its own cadence. When the report cycle is idle, sample it
     * independently so a short module interval does not wait for the much
     * slower whole-node report interval. The regular report path still owns
     * WS302 whenever a complete sensor cycle is active.
     */
    if (!read_ws302(app, current_ms)) {
        return;
    }
    update_status_telemetry(app);
    if (send_debug_telemetry(app) != NODE_OK) {
        app->error_flags |= NODE_ERROR_DEBUG_IO;
    }
}

static void complete_cycle(node_app_t *app, uint32_t current_ms)
{
    if (app->low_power_fault_latched) {
        return;
    }
    update_status_telemetry(app);
    node_status_t lorawan_status = send_telemetry(app);
    if (lorawan_status == NODE_OK) {
        /* send_telemetry() may clear a transient uplink error after a
         * successful FPort=2 transaction. Refresh the public snapshot before
         * encoding the FPort=3 summary so ChirpStack sees current flags. */
        update_status_telemetry(app);
        node_status_t chirpstack_status = send_chirpstack_telemetry(app);
        if (chirpstack_status == NODE_ERR_IO) {
            app->error_flags |= NODE_ERROR_LORAWAN_UPLINK;
            app->telemetry.lorawan_uplink_ok = false;
        }
    }
    /*
     * LoRaWAN join, RSSI and uplink status are only final after the send
     * attempt. Persist the completed cycle after those fields are updated.
     */
    update_status_telemetry(app);
    if (send_debug_telemetry(app) != NODE_OK) {
        app->error_flags |= NODE_ERROR_DEBUG_IO;
    }
    /*
     * A failed debug mirror is part of this cycle's observable result. Refresh
     * the telemetry snapshot before appending it to internal Flash/NOR.
     */
    update_status_telemetry(app);
    (void)append_telemetry_log(app);
    /*
     * Join, uplink, and NOR/Flash operations are allowed to be slow. Base
     * the cadence catch-up calculation on their completion time so a long
     * transaction cannot immediately trigger another cycle.
     */
    if (app->hal.millis != NULL) {
        current_ms = now_ms(app);
    }
    app->pending_report = false;
    app->cycle_active = false;
    app->optional_phase_active = false;
    optional_job_reset(app);
    /*
     * Keep the report cadence anchored to the existing deadline. If a slow
     * join, sensor warm-up, or flash transaction missed one or more periods,
     * skip those stale cycles instead of accumulating timing drift.
     */
    uint32_t period_ms = app->config.report_interval_s * 1000u;
    if (app->report_schedule_rebase_pending) {
        /* A live edit during acquisition starts its new cadence here. */
        app->next_cycle_ms = current_ms + period_ms;
        app->report_schedule_rebase_pending = false;
    } else {
        do {
            app->next_cycle_ms += period_ms;
        } while ((int32_t)(current_ms - app->next_cycle_ms) >= 0);
    }
}

static void service_optional_phase(node_app_t *app, uint32_t current_ms)
{
    if (!app->optional_phase_active || app->low_power_fault_latched) {
        return;
    }
    if (app->optional_module != NODE_MODULE_BMP585) {
        service_optional_job(app, current_ms);
        if (app->optional_module != NODE_MODULE_BMP585) {
            return;
        }
        if (app->hal.millis != NULL) {
            current_ms = now_ms(app);
        }
    }
    if (!begin_next_optional_job(app, current_ms)) {
        if (!low_power_control_is_healthy(app)) {
            app->error_flags |= NODE_ERROR_POWER_CONTROL;
            return;
        }
        complete_cycle(app, current_ms);
    }
}

static void start_cycle(node_app_t *app, uint32_t current_ms)
{
    clear_cycle_measurements(app);
    ++app->time.sequence;
    app->telemetry.time = app->time;
    app->cycle_started_ms = current_ms;
    app->thp_window_start_ms = current_ms;
    app->last_thp_sample_ms = current_ms -
                              app->config.thp_sample_period_ms;
#if defined(NODE_DIAGNOSTIC_SKIP_THP_WINDOW)
    app->thp_expected_samples = 0u;
    app->thp_window_active = false;
#else
    uint64_t window_ms = (uint64_t)app->config.thp_window_s * 1000u;
    uint64_t sample_period_ms = app->config.thp_sample_period_ms;
    uint64_t expected_samples =
        (window_ms + sample_period_ms - 1u) / sample_period_ms;
    app->thp_expected_samples =
        expected_samples > UINT16_MAX ? UINT16_MAX
                                      : (uint16_t)expected_samples;
    app->thp_window_active = true;
#endif
    app->cycle_active = true;
    app->pending_report = true;
    app->optional_phase_active = false;
    optional_job_reset(app);
#if defined(NODE_DIAGNOSTIC_SKIP_THP_WINDOW)
    begin_optional_phase(app, current_ms);
#endif
}

static void process_downlink(node_app_t *app)
{
#if defined(NODE_DIAGNOSTIC_DISABLE_LORAWAN)
    /* Isolated sensor diagnostics must not poll an unrelated RAK UART. */
    (void)app;
    return;
#else
    /*
     * A RAK3172 downlink is only meaningful after the node has been
     * provisioned with an AppKey.  Keep the local USB CDC path independent
     * while the radio is unprovisioned, especially during first bring-up or
     * when the gateway band does not match the fitted module.
     */
    if (app == NULL ||
        (app->hal.lorawan_ctx != NULL && !app->config.app_key_valid) ||
        app->lorawan_joined == 0u ||
        app->hal.lorawan_receive == NULL) {
        return;
    }
    uint8_t transport[NODE_LORAWAN_TRANSPORT_MAX_BYTES];
    size_t length = 0u;
    if (app->hal.lorawan_receive(lorawan_context(app), transport,
                                  sizeof(transport), &length) != 0 ||
        length == 0u) {
        return;
    }

    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    bool complete = false;
    node_status_t reassembly_status = node_lorawan_reassembler_accept(
        &app->lorawan_reassembler, transport, length, now_ms(app), encoded,
        sizeof(encoded), &encoded_length, &complete);
    if (reassembly_status != NODE_OK || !complete) {
        return;
    }

    /*
     * A downlink command is handled through the same response-producing
     * interface used by the debug UART.  This keeps ACK/NACK framing,
     * encryption, and CONFIG's old-identity response rule in one place.
     */
    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    node_status_t status = node_app_handle_frame_from_source(
        app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length, response,
        sizeof(response), &response_length);
    if (response_length == 0u || app->hal.lorawan_send == NULL) {
        return;
    }
    uint32_t response_timeout_ms =
        app->config.lorawan_ack_timeout_s * 1000u;
    if (lorawan_send_encoded_frame(app, response, response_length, false,
                                   response_timeout_ms) < 0) {
        app->error_flags |= NODE_ERROR_LORAWAN_UPLINK;
    }
    (void)status;
#endif
}

static uint64_t configured_device_id(const node_app_t *app)
{
    uint64_t device_id = 0u;
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        device_id |= (uint64_t)app->config.device_id[index] << (index * 8u);
    }
    return device_id;
}

static void probe_i2c_device(node_app_t *app,
                             node_module_id_t module,
                             node_i2c_id_t bus,
                             uint8_t address)
{
    if (app->hal.i2c_probe != NULL &&
        app->hal.i2c_probe(app->hal.ctx, bus, address) == 0) {
        app->present_modules_mask |= 1u << module;
    }
}

static bool probe_ws302_device(node_app_t *app)
{
    if (app == NULL || app->hal.uart_configure == NULL ||
        (app->hal.rs485_transfer == NULL && app->hal.uart_transfer == NULL) ||
        power_manager_prepare_sensor_1(&app->power) != NODE_OK) {
        return false;
    }

    ws302_config_t config = app->ws302_config;
    config.timeout_ms = 450u;
    const node_module_schedule_t *schedule =
        &app->config.modules[NODE_MODULE_WS302];
    if (schedule->warmup_ms > 0u) {
        if (app->hal.delay_ms == NULL) {
            (void)release_power_domain(app, NODE_DOMAIN_SENSOR_1);
            return false;
        }
        /*
         * Boot discovery must observe the same rail-to-query contract as a
         * scheduled WS302 read. Power-Good proves the regulator state, not
         * that the wind sensor and RS485 path have finished starting.
         */
        app->hal.delay_ms(app->hal.ctx, schedule->warmup_ms);
    }
    ws302_reading_t reading;
    bool present = verify_loaded_rail(app, NODE_DOMAIN_SENSOR_1) &&
                   ws302_read(&app->hal, &config, &reading) == NODE_OK;
    present = load_power_is_good(app, NODE_DOMAIN_SENSOR_1) && present;
    node_status_t release_status =
        release_power_domain(app, NODE_DOMAIN_SENSOR_1);
    if (release_status != NODE_OK) {
        return false;
    }
    return present;
}

static void probe_sensor_2_devices(node_app_t *app)
{
    if (app == NULL ||
        power_manager_prepare_sensor_2(&app->power) != NODE_OK) {
        return;
    }

    if (load_power_is_good(app, NODE_DOMAIN_SENSOR_2) &&
        sps30_probe(&app->hal) == NODE_OK &&
        verify_loaded_rail(app, NODE_DOMAIN_SENSOR_2)) {
        app->present_modules_mask |= 1u << NODE_MODULE_SPS30;
    }

    /*
     * The four gas modules share one powered rail and one UART through U15.
     * Probe each physical channel while it is selected, then leave the whole
     * domain off. The probe decodes with the permissive spare profile only
     * long enough to learn the module-reported gas type; the presence bit is
     * then assigned to the logical gas type rather than to the physical
     * channel number.
     */
    if (app->hal.gpio_write != NULL) {
        /*
         * Each gas channel gets its own complete managed transaction. This
         * keeps the claim lifetime equal to the physical U15 selection and
         * confirms PG low (not a full discharge) before the next
         * channel or domain is touched.
         */
        node_status_t release_status =
            release_power_domain(app, NODE_DOMAIN_SENSOR_2);
        if (release_status != NODE_OK) {
            return;
        }
        bool gas_detected[NODE_GAS_COUNT] = {false};
        uint8_t detected_channel[NODE_GAS_COUNT] = {0u};
        for (uint8_t channel = 0u;
             channel < HUASHENKE_CHANNEL_COUNT;
             ++channel) {
            gas_module_config_t config;
            gas_module_config_set_huashenke_defaults(&config,
                                                     NODE_GAS_EXTRA);
            config.uart_channel = channel;
            config.timeout_ms = HUASHENKE_PROBE_TIMEOUT_MS;

            node_status_t start_status = prepare_gas_sensor_2(app, channel);
            if (start_status != NODE_OK) {
                if ((app->power.rejected_mask & (1u << NODE_DOMAIN_SENSOR_2)) &&
                    !power_manager_has_fault(&app->power)) {
                    app->error_flags |= NODE_ERROR_RAIL_MONITOR;
                    return;
                }
                latch_low_power_fault(app);
                return;
            }

            /* Boot probing is synchronous, so it cannot use the scheduler's
             * timestamp-based warm-up. Keep the same accepted rail-to-query
             * interval as normal Huashenke sampling. */
            if (wait_for_huashenke_power_stabilization(app) != NODE_OK) {
                release_status =
                    release_power_domain(app, NODE_DOMAIN_SENSOR_2);
                if (release_status != NODE_OK) {
                    latch_low_power_fault(app);
                }
                return;
            }

            gas_module_reading_t reading;
            node_status_t probe_status = NODE_ERR_IO;
            if (!verify_loaded_rail(app, NODE_DOMAIN_SENSOR_2)) {
                (void)release_power_domain(app, NODE_DOMAIN_SENSOR_2);
                return;
            }
            if (load_power_is_good(app, NODE_DOMAIN_SENSOR_2)) {
                probe_status = gas_module_poll_managed(
                    &app->hal, &app->gas_claim, &config, &reading);
            }
            if (!verify_loaded_rail(app, NODE_DOMAIN_SENSOR_2)) {
                if (release_power_domain(app, NODE_DOMAIN_SENSOR_2) != NODE_OK) {
                    break;
                }
                continue;
            }
            /*
             * NODE_ERR_STATE can mean the frame, CRC, format, and channel
             * were valid but the module reported preheat/alarm state. It is
             * still a physically present module. A managed-driver failure
             * remains a power-control fault and stops further probing.
             */
            if (probe_status == NODE_OK ||
                probe_status == NODE_ERR_STATE) {
                node_gas_id_t gas_id =
                    gas_id_from_huashenke_type(reading.gas_type);
                node_module_id_t module =
                    (node_module_id_t)(NODE_MODULE_CO + gas_id);
                if (!gas_detected[gas_id] ||
                    channel == app->config.modules[module].uart_channel) {
                    gas_detected[gas_id] = true;
                    detected_channel[gas_id] = channel;
                }
            }
            if (gas_module_deselect_managed(&app->hal, &app->gas_claim) !=
                NODE_OK) {
                latch_low_power_fault(app);
                break;
            }
            release_status =
                release_power_domain(app, NODE_DOMAIN_SENSOR_2);
            if (release_status != NODE_OK) {
                break;
            }
        }
        if (low_power_control_is_healthy(app)) {
            for (node_gas_id_t gas_id = NODE_GAS_CO;
                 gas_id < NODE_GAS_COUNT;
                 ++gas_id) {
                if (!gas_detected[gas_id]) {
                    continue;
                }
                node_module_id_t module =
                    (node_module_id_t)(NODE_MODULE_CO + gas_id);
                app->config.modules[module].uart_channel =
                    detected_channel[gas_id];
                app->gas_modules[gas_id].uart_channel =
                    detected_channel[gas_id];
                app->present_modules_mask |= 1u << module;
            }
        }
    }
}

static void probe_sensor_3_device(node_app_t *app)
{
    if (app == NULL ||
        power_manager_prepare_sensor_3(&app->power) != NODE_OK) {
        return;
    }
    if (load_power_is_good(app, NODE_DOMAIN_SENSOR_3) &&
        sdp33_probe(&app->hal) == NODE_OK &&
        verify_loaded_rail(app, NODE_DOMAIN_SENSOR_3)) {
        app->present_modules_mask |= 1u << NODE_MODULE_SDP33;
    }
    node_status_t release_status =
        release_power_domain(app, NODE_DOMAIN_SENSOR_3);
    if (release_status != NODE_OK) {
        return;
    }
}

static void probe_devices(node_app_t *app)
{
    if (!app->config.probe_on_boot) {
        app->status_flags |= app->nor_ready ? NODE_STATUS_NOR_PRESENT : 0u;
        app->status_flags |= app->internal_log_ready
                                 ? NODE_STATUS_INTERNAL_LOG_READY
                                 : 0u;
        return;
    }

    if (!app->bmp585_ready) {
        probe_i2c_device(app, NODE_MODULE_BMP585, NODE_I2C_1,
                         BMP585_I2C_ADDRESS_SECONDARY);
        if ((app->present_modules_mask & (1u << NODE_MODULE_BMP585)) == 0u) {
            probe_i2c_device(app, NODE_MODULE_BMP585, NODE_I2C_1,
                             BMP585_I2C_ADDRESS_PRIMARY);
        }
    }

    if (probe_ws302_device(app)) {
        app->present_modules_mask |= 1u << NODE_MODULE_WS302;
    }
    if (!low_power_control_is_healthy(app)) {
        return;
    }
    probe_sensor_2_devices(app);
    if (!low_power_control_is_healthy(app)) {
        return;
    }
    probe_sensor_3_device(app);
    if (app->power.rejected_mask || app->power.low_voltage_mask) {
        app->error_flags |= NODE_ERROR_RAIL_MONITOR;
    }
    if (!low_power_control_is_healthy(app)) {
        return;
    }
    app->status_flags |= app->nor_ready ? NODE_STATUS_NOR_PRESENT : 0u;
    app->status_flags |= app->internal_log_ready ? NODE_STATUS_INTERNAL_LOG_READY : 0u;
}

static node_status_t build_frame(const node_app_t *app,
                                 uint8_t message_type,
                                 const uint8_t *payload,
                                 size_t payload_length,
                                 uint32_t sequence,
                                 uint8_t *response,
                                 size_t response_capacity,
                                 size_t *response_length)
{
    if (response == NULL || response_length == NULL ||
        payload_length > NODE_MAX_PAYLOAD_BYTES) {
        return NODE_ERR_INVALID;
    }
    node_frame_t frame = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = message_type,
        .flags = app->config.app_key_valid ? NODE_FRAME_FLAG_ENCRYPTED : 0u,
        .device_id = configured_device_id(app),
        .sequence = sequence,
        .payload_length = (uint16_t)payload_length
    };
    return node_frame_encode(&frame, payload,
                             app->config.app_key_valid ? app->config.app_key : NULL,
                             app->config.app_key_valid ? NODE_APP_KEY_BYTES : 0u,
                             response, response_capacity, response_length);
}

static node_status_t build_frame_with_config(const node_config_t *config,
                                             uint8_t message_type,
                                             const uint8_t *payload,
                                             size_t payload_length,
                                             uint64_t device_id,
                                             uint32_t sequence,
                                             uint8_t *response,
                                             size_t response_capacity,
                                             size_t *response_length)
{
    if (config == NULL || response == NULL || response_length == NULL ||
        payload_length > NODE_MAX_PAYLOAD_BYTES) {
        return NODE_ERR_INVALID;
    }
    node_frame_t frame = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = message_type,
        .flags = config->app_key_valid ? NODE_FRAME_FLAG_ENCRYPTED : 0u,
        .device_id = device_id,
        .sequence = sequence,
        .payload_length = (uint16_t)payload_length
    };
    return node_frame_encode(&frame, payload,
                             config->app_key_valid ? config->app_key : NULL,
                             config->app_key_valid ? NODE_APP_KEY_BYTES : 0u,
                             response, response_capacity, response_length);
}

static void apply_runtime_config(node_app_t *app, uint32_t current_ms)
{
    app->ws302_config.address = WS302_MODBUS_ADDRESS;
    app->ws302_config.register_start = 0u;
    app->ws302_config.register_count = WS302_MODBUS_REGISTER_COUNT;
    app->ws302_config.timeout_ms =
        app->config.modules[NODE_MODULE_WS302].active_ms > 0u
            ? app->config.modules[NODE_MODULE_WS302].active_ms
            : 450u;

    for (node_gas_id_t gas_id = NODE_GAS_CO;
         gas_id < NODE_GAS_COUNT;
         ++gas_id) {
        app->gas_modules[gas_id].gas_id = gas_id;
        app->gas_modules[gas_id].warmup_ms =
            app->config.modules[NODE_MODULE_CO + gas_id].warmup_ms;
        app->gas_modules[gas_id].timeout_ms =
            app->config.modules[NODE_MODULE_CO + gas_id].active_ms;
        app->gas_modules[gas_id].uart_channel =
            app->config.modules[NODE_MODULE_CO + gas_id].uart_channel;
    }

    (void)current_ms;
}

node_status_t node_app_build_hello(node_app_t *app,
                                   uint8_t *response,
                                   size_t response_capacity,
                                   size_t *response_length)
{
    if (app == NULL || !app->initialized) {
        return NODE_ERR_STATE;
    }
    uint32_t sequence = 0u;
    node_status_t status = allocate_tx_sequence(app, &sequence);
    if (status != NODE_OK) {
        return status;
    }
    return build_frame(app, NODE_MSG_HELLO, NULL, 0u, sequence, response,
                       response_capacity, response_length);
}

static uint8_t active_power_domain_mask(const node_app_t *app)
{
    uint8_t mask = 0u;
    for (node_power_domain_t domain = NODE_DOMAIN_SENSOR_1;
         domain < NODE_DOMAIN_COUNT;
         ++domain) {
        if (power_manager_is_active(&app->power, domain)) {
            mask |= (uint8_t)(1u << domain);
        }
    }
    return mask;
}

static node_status_t build_status_response(node_app_t *app,
                                           uint32_t request_sequence,
                                           bool independent_sequence,
                                           uint8_t *response,
                                           size_t response_capacity,
                                           size_t *response_length);

node_status_t node_app_build_status(node_app_t *app,
                                    uint8_t *response,
                                    size_t response_capacity,
                                    size_t *response_length)
{
    return node_app_build_status_for_request(app, 0u, response,
                                             response_capacity,
                                             response_length);
}

node_status_t node_app_build_status_for_request(node_app_t *app,
                                                 uint32_t request_sequence,
                                                 uint8_t *response,
                                                 size_t response_capacity,
                                                 size_t *response_length)
{
    return build_status_response(app, request_sequence, false, response,
                                 response_capacity, response_length);
}

static node_status_t build_status_response(node_app_t *app,
                                           uint32_t request_sequence,
                                           bool independent_sequence,
                                           uint8_t *response,
                                           size_t response_capacity,
                                           size_t *response_length)
{
    if (app == NULL || !app->initialized) {
        return NODE_ERR_STATE;
    }

    node_status_snapshot_t snapshot = {
        .firmware_version_major = NODE_SYSTEM_VERSION_MAJOR,
        .firmware_version_minor = NODE_SYSTEM_VERSION_MINOR,
        .firmware_version_patch = NODE_SYSTEM_VERSION_PATCH,
        .device_id = configured_device_id(app),
        .present_modules_mask = app->present_modules_mask,
        .status_flags = app->status_flags,
        .error_flags = app->error_flags,
        .config_dirty = app->config_dirty,
        .lorawan_joined = app->lorawan_joined != 0u,
        .lorawan_uplink_ok = app->telemetry.lorawan_uplink_ok,
        .time_valid = app->time.time_valid,
        .time_sequence = app->time.sequence,
        .tx_sequence = app->tx_sequence,
        .battery_mv = (node_value_i32_t){false, 0},
        .battery_ma = (node_value_i32_t){false, 0},
        .battery_soc_permille = (node_value_i32_t){false, 0},
        .battery_rep_cap_mah = (node_value_i32_t){false, 0},
        .battery_full_cap_rep_mah = (node_value_i32_t){false, 0},
        .epoch_s = app->time.epoch_s,
        .cycle_active = app->cycle_active,
        .power_domain_mask = active_power_domain_mask(app)
    };
    uint8_t payload[NODE_PAYLOAD_STATUS_BYTES];
    size_t payload_length = 0u;
    node_status_t status = node_payload_encode_status(
        &snapshot, payload, sizeof(payload), &payload_length);
    if (status != NODE_OK) {
        return status;
    }
    uint32_t response_sequence = request_sequence;
    if (independent_sequence || request_sequence == 0u) {
        node_status_t sequence_status =
            allocate_tx_sequence(app, &response_sequence);
        if (sequence_status != NODE_OK) {
            return sequence_status;
        }
    }
    return build_frame(app, NODE_MSG_STATUS, payload, payload_length,
                       response_sequence, response, response_capacity,
                       response_length);
}

node_status_t node_app_init(node_app_t *app,
                            const node_hal_t *hal,
                            const node_config_t *config)
{
    if (app == NULL || hal == NULL) {
        return NODE_ERR_INVALID;
    }
    memset(app, 0, sizeof(*app));
    app->hal = *hal;
    app->system_power_available =
        app->hal.system_power_present == NULL ||
        app->hal.system_power_present(app->hal.ctx);
    uint32_t boot_start_ms = now_ms(app);
    if (config != NULL && node_config_validate(config)) {
        app->config = *config;
    } else {
        node_config_set_defaults(&app->config);
    }
    power_manager_init(&app->power, &app->hal);
    if (!app->power.meter.asleep) {
        app->error_flags |= NODE_ERROR_RAIL_MONITOR;
    }
    power_manager_all_off(&app->power);
    if (power_manager_has_fault(&app->power)) {
        app->error_flags |= NODE_ERROR_POWER_CONTROL;
        return NODE_ERR_IO;
    }
    debug_service_init(&app->debug_service);
    app->time.time_valid = false;
    app->time.sequence = 0u;
    app->time_anchor_ms = boot_start_ms;
    ws302_config_set_defaults(&app->ws302_config);
    for (node_gas_id_t gas_id = NODE_GAS_CO; gas_id < NODE_GAS_COUNT; ++gas_id) {
        gas_module_config_set_huashenke_defaults(&app->gas_modules[gas_id],
                                                 gas_id);
    }

    if (app->hal.internal_flash_capacity == 0u) {
        app->hal.internal_flash_base = NODE_INTERNAL_FLASH_BASE_DEFAULT;
        app->hal.internal_flash_page_size = NODE_INTERNAL_FLASH_PAGE_BYTES;
        app->hal.internal_flash_capacity = NODE_INTERNAL_FLASH_CAPACITY_DEFAULT;
    }
    if (internal_flash_log_init(&app->internal_log, &app->hal,
                                app->hal.internal_flash_base,
                                app->hal.internal_flash_page_size,
                                app->hal.internal_flash_capacity) == NODE_OK) {
        app->internal_log_ready = true;
    }

    bool pmic_bus_present = false;
    if (app->system_power_available && app->hal.i2c_probe != NULL) {
        pmic_bus_present =
            app->hal.i2c_probe(app->hal.ctx, NODE_I2C_1,
                               BQ25798_I2C_ADDRESS) == 0;
    }
    if (pmic_bus_present) {
        app->pmic_present = true;
        app->status_flags |= NODE_STATUS_PMIC_PRESENT;
        node_status_t pmic_status = bq25798_init(&app->pmic, &app->hal);
        if (pmic_status != NODE_OK) {
            app->error_flags |= NODE_ERROR_PMIC_CONFIG;
            power_manager_all_off(&app->power);
            return pmic_status;
        }
    }
    /* Probe the external chip before enabling the logical NOR layout. */
    (void)mx25r6435_init(&app->nor_chip, &app->hal);
    if (app->hal.spi_transfer != NULL && mx25r6435_probe(&app->nor_chip) == NODE_OK) {
        app->nor_chip_present = true;
        app->status_flags |= NODE_STATUS_NOR_PRESENT;
    }
    bool persisted_config_fault = false;
    if (app->nor_chip_present &&
        app->hal.spi_transfer != NULL &&
        nor_flash_init(&app->nor, &app->hal) == NODE_OK &&
        nor_flash_probe(&app->nor) == NODE_OK) {
        app->nor_ready = true;
        app->status_flags |= NODE_STATUS_NOR_LOG_READY;
        bool loaded = false;
        node_config_t stored_config;
        node_status_t load_status =
            nor_flash_load_config(&app->nor, &stored_config, &loaded);
        if (load_status == NODE_OK && loaded) {
            app->config = stored_config;
            app->status_flags |= NODE_STATUS_CONFIG_FROM_NOR;
        } else if (load_status != NODE_ERR_NOT_FOUND) {
            /*
             * An unreadable configuration is different from an erased
             * configuration. Falling back silently could pair an old RAM
             * identity with newer replay metadata.
             */
            persisted_config_fault = true;
            app->error_flags |= NODE_ERROR_NOR_LOG;
        }
    }
    bool fuel_gauge_bus_present = false;
    if (app->system_power_available && app->hal.i2c_probe != NULL) {
        fuel_gauge_bus_present =
            app->hal.i2c_probe(app->hal.ctx, NODE_I2C_1,
                               MAX17205_I2C_ADDRESS) == 0;
    }
    if (fuel_gauge_bus_present) {
        app->fuel_gauge_present = true;
        app->status_flags |= NODE_STATUS_FUEL_GAUGE_PRESENT;
        node_status_t gauge_status = max17205_init(
            &app->fuel_gauge, &app->hal);
        if (gauge_status == NODE_OK) {
            gauge_status = max17205_configure_2s_direct(
                &app->fuel_gauge, &app->hal);
        }
        app->fuel_gauge_configured = gauge_status == NODE_OK;
        if (!app->fuel_gauge_configured) {
            app->error_flags |= NODE_ERROR_FUEL_GAUGE;
        } else if (!app->fuel_gauge.soc_calibrated) {
            app->status_flags |= NODE_STATUS_FUEL_GAUGE_SOC_PROVISIONAL;
        }
    }
    apply_diagnostic_boot_overrides(app);
    node_status_t security_status =
        persisted_config_fault && app->config.app_key_valid
            ? NODE_ERR_STATE
            : initialize_lorawan_security(app);
    if (security_status != NODE_OK) {
        /*
         * Keep debug provisioning available, but never allow an authenticated
         * LoRaWAN session to transmit or mutate state without persistent
         * sequence storage.
         */
        app->error_flags |= NODE_ERROR_NOR_LOG;
    }
    app->time.sequence = recover_unsynced_sequence(app);
    /*
     * Apply the battery profile only after the optional NOR configuration has
     * been loaded. This keeps the configured 2S LiFePO4 limits authoritative
     * across a reboot.
     */
    if (app->pmic_present) {
        bq25798_profile_t profile;
        bq25798_profile_from_node_config(&app->config, &profile);
        app->pmic_configured =
            bq25798_apply_lifepo4_2s(&app->pmic, &app->hal, &profile) == NODE_OK;
        if (!app->pmic_configured) {
            app->error_flags |= NODE_ERROR_PMIC_CONFIG;
            /*
             * A detected charger with an unverified profile must not enter
             * normal sensor operation. Leave switched domains off and let
             * the board-level boot supervisor report the failure.
             */
            power_manager_all_off(&app->power);
            return NODE_ERR_STATE;
        }
    }
    if (bmp585_init(&app->bmp585, &app->hal) == NODE_OK) {
        app->bmp585_ready = true;
        app->present_modules_mask |= 1u << NODE_MODULE_BMP585;
        app->status_flags |= NODE_STATUS_BMP585_READY;
    }
    /*
     * SHT40 is not part of the authoritative schematic. Treat it as an
     * optional, always-on I2C1 attachment and require a real address ACK
     * before exposing its humidity channel.
     */
    if (app->system_power_available && app->hal.i2c_probe != NULL &&
        sht40_init(&app->sht40, &app->hal) == NODE_OK) {
        app->sht40_ready = true;
        app->status_flags |= NODE_STATUS_SHT40_READY;
    }
    app->config_dirty = false;
    if (app->system_power_available) {
        probe_devices(app);
    }
    if (power_manager_has_fault(&app->power)) {
        latch_low_power_fault(app);
    }
    uint32_t current_ms = now_ms(app);
    apply_runtime_config(app, current_ms);
    /*
     * Keep the first report on the same cadence as every later report. The
     * cadence is anchored to boot, not to the end of one-time peripheral
     * discovery; otherwise a slow RS485 scan silently shifts every later
     * report. If discovery itself crosses a deadline, skip stale periods.
     */
    app->next_cycle_ms =
        boot_start_ms + app->config.report_interval_s * 1000u;
    uint32_t period_ms = app->config.report_interval_s * 1000u;
    while ((int32_t)(current_ms - app->next_cycle_ms) >= 0) {
        app->next_cycle_ms += period_ms;
    }
    app->initialized = true;
    debug_text(app, "sensor node initialized\r\n");
    return NODE_OK;
}

/* Take at most one sample per tick. Return true when the window ends. */
static bool service_environment_window(node_app_t *app, uint32_t current_ms)
{
    uint32_t window_ms = app->config.thp_window_s * 1000u;
    int32_t elapsed_ms = (int32_t)(current_ms - app->thp_window_start_ms);
    /* At 1 s intervals, a 10 s window samples seconds 0 through 9. */
    if (elapsed_ms >= (int32_t)window_ms) {
        return true;
    }

    uint32_t sample_period_ms = app->config.thp_sample_period_ms;
    if ((int32_t)(current_ms - app->last_thp_sample_ms) <
        (int32_t)sample_period_ms) {
        return false;
    }
    read_environment_sample(app);

    /* Keep the sample cadence and skip stale slots after a late wake-up. */
    app->last_thp_sample_ms += sample_period_ms;
    if ((int32_t)(current_ms - app->last_thp_sample_ms) >=
        (int32_t)sample_period_ms) {
        app->last_thp_sample_ms = current_ms;
    }
    return false;
}

void node_app_tick(node_app_t *app)
{
    if (app == NULL || !app->initialized) {
        return;
    }
    if (app->low_power_fault_latched ||
        power_manager_has_fault(&app->power)) {
        /*
         * Do not consume new commands or emit a response while a sensor
         * driver or rail may still be powered. Recovery requires reinit.
         */
        latch_low_power_fault(app);
        return;
    }
    uint32_t current_ms = now_ms(app);
    advance_synced_time(app, current_ms);
    (void)debug_service_poll(&app->debug_service, app);
    /* USB/status service remains available while SYS_PMIC is absent. */
    if (!app->system_power_available) {
        return;
    }
    process_downlink(app);
    if (!app->cycle_active &&
        (int32_t)(current_ms - app->next_cycle_ms) >= 0) {
        start_cycle(app, current_ms);
    }
    if (!app->cycle_active) {
        service_idle_ws302(app, current_ms);
        return;
    }
    if (app->thp_window_active) {
        if (!service_environment_window(app, current_ms)) {
            return;
        }
        app->thp_window_active = false;
        begin_optional_phase(app, current_ms);
        /* Power-good waits and WS302 reads can advance the clock. */
        current_ms = now_ms(app);
    }
    if (app->cycle_active) {
        service_optional_phase(app, current_ms);
    }
}

void node_app_sleep_until_next_event(node_app_t *app)
{
    if (app == NULL || !app->initialized || app->hal.enter_stop == NULL) {
        return;
    }
    if (app->low_power_fault_latched ||
        power_manager_has_fault(&app->power)) {
        /*
         * A failed isolation or rail control must not enter STOP2 with an
         * unknown powered domain. Keep the node observable and retry at a
         * bounded cadence until the board supervisor intervenes.
         */
        app->error_flags |= NODE_ERROR_POWER_CONTROL;
        if (app->hal.delay_ms != NULL) {
            app->hal.delay_ms(app->hal.ctx, 100u);
        }
        return;
    }
    uint32_t current_ms = now_ms(app);
    uint32_t wake_ms = app->next_cycle_ms;
    /*
     * WS302 has an independent idle cadence. Include its deadline in the
     * STOP2 wake-up calculation; otherwise the main loop would sleep until
     * the whole-node report deadline and defeat a shorter WS302 interval.
     */
    if (!app->cycle_active && module_enabled(app, NODE_MODULE_WS302)) {
        uint32_t ws302_wake_ms =
            app->module_next_due_ms[NODE_MODULE_WS302];
        if ((int32_t)(ws302_wake_ms - current_ms) > 0 &&
            (int32_t)(wake_ms - current_ms) > 0 &&
            (int32_t)(ws302_wake_ms - wake_ms) < 0) {
            wake_ms = ws302_wake_ms;
        }
    }
    if (app->cycle_active && app->thp_window_active) {
        wake_ms = app->last_thp_sample_ms + app->config.thp_sample_period_ms;
        uint32_t end_ms = app->thp_window_start_ms + app->config.thp_window_s * 1000u;
        if ((int32_t)(end_ms - wake_ms) < 0) {
            wake_ms = end_ms;
        }
    } else if (app->cycle_active && app->optional_phase_active) {
        if (app->optional_module != NODE_MODULE_BMP585) {
            wake_ms = app->optional_measurement_done
                          ? app->optional_power_off_due_ms
                          : app->optional_read_due_ms;
        } else {
            /* Starting the next due module is a short, non-blocking step. */
            wake_ms = current_ms + 1u;
        }
    }
    uint32_t sleep_ms = (int32_t)(wake_ms - current_ms) > 0
                            ? wake_ms - current_ms
                            : 1u;
    if (app->power.meter.identified && !app->power.meter.asleep) {
        /* 单次测量后停机回读失败，仅补试一次，不阻塞休眠调度。 */
        if (ina3221_standby(&app->power.meter, &app->hal) != NODE_OK) {
            app->error_flags |= NODE_ERROR_RAIL_MONITOR;
        }
    }
    app->hal.enter_stop(app->hal.ctx, sleep_ms);
    /* 总线恢复以后重新确认 U61，覆盖掉电复位后默认连续转换的情况。 */
    if (ina3221_standby(&app->power.meter, &app->hal) != NODE_OK) {
        app->error_flags |= NODE_ERROR_RAIL_MONITOR;
    }
}

node_status_t node_app_set_time(node_app_t *app, uint64_t epoch_s)
{
    if (app == NULL || !app->initialized || epoch_s == 0u) {
        return NODE_ERR_INVALID;
    }
    app->time.epoch_s = epoch_s;
    app->time.time_valid = true;
    app->time_anchor_ms = now_ms(app);
    app->status_flags |= NODE_STATUS_TIME_SYNCED;
    return NODE_OK;
}

node_status_t node_app_apply_config(node_app_t *app, const node_config_t *config)
{
    if (app == NULL || config == NULL || !node_config_validate(config)) {
        return NODE_ERR_INVALID;
    }
    node_config_t previous_config = app->config;
    if (app->pmic_present && (!app->pmic_configured ||
        battery_profile_changed(&previous_config, config))) {
        bq25798_profile_t profile;
        bq25798_profile_from_node_config(config, &profile);
        node_status_t pmic_status =
            bq25798_apply_lifepo4_2s(&app->pmic, &app->hal, &profile);
        if (pmic_status != NODE_OK) {
            app->pmic_configured = false;
            app->error_flags |= NODE_ERROR_PMIC_CONFIG;
            return pmic_status;
        }
        app->pmic_configured = true;
    }
    app->config = *config;
    if (!app->config.app_key_valid) {
        app->lorawan_security_ready = true;
        app->tx_sequence_reservation_end = 0u;
    } else if (!previous_config.app_key_valid ||
               !app->lorawan_security_ready) {
        node_status_t security_status = initialize_lorawan_security(app);
        if (security_status != NODE_OK) {
            if (app->nor_ready) {
                app->config = previous_config;
                app->error_flags |= NODE_ERROR_NOR_LOG;
                return security_status;
            }
            /*
             * Keep the debug provisioning path usable before an optional NOR
             * chip is populated. LoRaWAN remains blocked until persistence is
             * available, so this fallback cannot create a production nonce.
             */
            app->lorawan_security_ready = false;
            app->error_flags |= NODE_ERROR_NOR_LOG;
        }
    }
    uint32_t current_ms = now_ms(app);
    apply_runtime_config(app, current_ms);
    for (node_module_id_t module = 0u;
         module < NODE_MODULE_COUNT;
         ++module) {
        if (module_schedule_changed(&previous_config, &app->config, module)) {
            app->module_next_due_ms[module] = current_ms;
        }
    }
    if (previous_config.report_interval_s != app->config.report_interval_s) {
        if (app->cycle_active) {
            /* Complete the current acquisition, then start a fresh cadence. */
            app->report_schedule_rebase_pending = true;
        } else {
            app->next_cycle_ms = current_ms +
                                 app->config.report_interval_s * 1000u;
            app->report_schedule_rebase_pending = false;
        }
    }
    /*
     * Configuration changes stay in RAM until the caller explicitly requests
     * persistence. This avoids erasing a 16 KiB NOR configuration partition
     * for every slider or module toggle from the host application.
     */
    app->config_dirty = true;
    return NODE_OK;
}

node_status_t node_app_save_config(node_app_t *app)
{
    if (app == NULL || !app->initialized) {
        return NODE_ERR_STATE;
    }
    if (!app->config_dirty) {
        return NODE_OK;
    }
    if (!app->nor_ready) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    node_status_t status = nor_flash_save_config(&app->nor, &app->config);
    if (status == NODE_OK) {
        app->config_dirty = false;
    }
    return status;
}

static node_status_t make_ack(node_app_t *app,
                              uint8_t original_message,
                              uint32_t request_sequence,
                              node_status_t status,
                              uint8_t *response,
                              size_t response_capacity,
                              size_t *response_length)
{
    node_ack_t ack = {
        .original_message_type = original_message,
        .success = status == NODE_OK,
        .error_code = (uint8_t)(status == NODE_OK ? 0 : -status),
        .reserved = 0u,
        .request_sequence = request_sequence
    };
    uint8_t payload[NODE_PAYLOAD_ACK_BYTES];
    size_t payload_length = 0u;
    if (node_payload_encode_ack(&ack, payload, sizeof(payload),
                                &payload_length) != NODE_OK) {
        return NODE_ERR_STATE;
    }
    uint32_t response_sequence = 0u;
    node_status_t sequence_status =
        allocate_tx_sequence(app, &response_sequence);
    if (sequence_status != NODE_OK) {
        return sequence_status;
    }
    return build_frame(app, status == NODE_OK ? NODE_MSG_ACK : NODE_MSG_NACK,
                       payload, payload_length, response_sequence,
                       response, response_capacity, response_length);
}

static node_status_t make_ack_with_config(const node_config_t *config,
                                          uint64_t device_id,
                                          uint32_t response_sequence,
                                          uint8_t original_message,
                                          uint32_t request_sequence,
                                          node_status_t status,
                                          uint8_t *response,
                                          size_t response_capacity,
                                          size_t *response_length)
{
    node_ack_t ack = {
        .original_message_type = original_message,
        .success = status == NODE_OK,
        .error_code = (uint8_t)(status == NODE_OK ? 0 : -status),
        .reserved = 0u,
        .request_sequence = request_sequence
    };
    uint8_t payload[NODE_PAYLOAD_ACK_BYTES];
    size_t payload_length = 0u;
    if (node_payload_encode_ack(&ack, payload, sizeof(payload),
                                &payload_length) != NODE_OK) {
        return NODE_ERR_STATE;
    }
    return build_frame_with_config(
        config, status == NODE_OK ? NODE_MSG_ACK : NODE_MSG_NACK,
        payload, payload_length, device_id, response_sequence, response,
        response_capacity, response_length);
}

static node_status_t build_log_page_response(
    node_app_t *app,
    const node_log_read_request_t *request,
    uint32_t request_sequence,
    uint8_t *response,
    size_t response_capacity,
    size_t *response_length)
{
    if (app == NULL || request == NULL || response == NULL ||
        response_length == NULL) {
        return NODE_ERR_INVALID;
    }

    node_log_page_t page;
    memset(&page, 0, sizeof(page));
    page.source = request->source;

    if (request->source == NODE_LOG_SOURCE_INTERNAL_FLASH) {
        if (!app->internal_log_ready || !app->internal_log.ready) {
            return NODE_ERR_NOT_CONFIGURED;
        }

        const internal_flash_log_t *log = &app->internal_log;
        if (log->next_address < log->base_address ||
            log->next_address > log->base_address + log->record_capacity ||
            (log->next_address - log->base_address) %
                    INTERNAL_FLASH_RECORD_BYTES != 0u) {
            return NODE_ERR_STATE;
        }

        uint32_t record_count =
            (log->next_address - log->base_address) /
            INTERNAL_FLASH_RECORD_BYTES;
        if (request->cursor >= record_count) {
            page.end_of_log = true;
            page.next_cursor = request->cursor;
        } else {
            uint32_t address =
                log->base_address +
                request->cursor * INTERNAL_FLASH_RECORD_BYTES;
            internal_flash_record_header_t header;
            node_status_t status = internal_flash_log_read(
                log, address, &header, page.payload,
                NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES);
            if (status != NODE_OK) {
                return status;
            }
            page.next_cursor = request->cursor + 1u;
            page.sequence = header.sequence;
            page.timestamp_or_sequence = header.timestamp_or_sequence;
            page.type = header.type;
            page.length = header.length;
        }
    } else if (request->source == NODE_LOG_SOURCE_NOR) {
        if (!app->nor_ready || !app->nor.ready) {
            return NODE_ERR_NOT_CONFIGURED;
        }
        /*
         * The NOR log is a two-partition ring. Keep the wire cursor logical:
         * the storage helper orders the older partition before the active one
         * and skips erased or damaged physical slots.
         */
        uint8_t record_payload[NOR_FLASH_PAGE_BYTES];
        nor_record_header_t header;
        uint32_t next_cursor = request->cursor;
        bool end_of_log = true;
        node_status_t status = nor_flash_read_log_cursor(
            &app->nor, request->cursor, &header, record_payload,
            sizeof(record_payload), &next_cursor, &end_of_log);
        if (status != NODE_OK) {
            return status;
        }
        page.end_of_log = end_of_log;
        page.next_cursor = next_cursor;
        if (!end_of_log) {
            if (header.length > NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES) {
                return NODE_ERR_UNSUPPORTED;
            }
            page.sequence = header.sequence;
            page.timestamp_or_sequence = header.timestamp_or_sequence;
            page.type = header.type;
            page.length = header.length;
            memcpy(page.payload, record_payload, page.length);
        }
    } else {
        return NODE_ERR_INVALID;
    }

    uint8_t payload[NODE_MAX_PAYLOAD_BYTES];
    size_t payload_length = 0u;
    node_status_t status = node_payload_encode_log_page(
        &page, payload, sizeof(payload), &payload_length);
    if (status != NODE_OK) {
        return status;
    }
    return build_frame(app, NODE_MSG_LOG_PAGE, payload, payload_length,
                       request_sequence, response, response_capacity,
                       response_length);
}

static bool command_changes_state(const node_command_t *command)
{
    return command != NULL &&
           command->command != NODE_CMD_NOOP &&
           command->command != NODE_CMD_REQUEST_STATUS;
}

static node_status_t validate_downlink_payload(const node_frame_t *frame,
                                               const uint8_t *payload,
                                               node_command_t *command,
                                               node_log_read_request_t *log_request)
{
    if (frame == NULL || (frame->payload_length > 0u && payload == NULL)) {
        return NODE_ERR_INVALID;
    }

    switch (frame->message_type) {
    case NODE_MSG_GET_CONFIG:
    case NODE_MSG_POWER_SNAPSHOT:
    case NODE_MSG_STATUS:
        return frame->payload_length == 0u ? NODE_OK : NODE_ERR_INVALID;
    case NODE_MSG_CONFIG: {
        node_config_t decoded;
        return node_payload_decode_config(payload, frame->payload_length,
                                          &decoded);
    }
    case NODE_MSG_SET_TIME: {
        uint64_t epoch_s = 0u;
        uint32_t sequence = 0u;
        return node_payload_decode_time(payload, frame->payload_length,
                                        &epoch_s, &sequence);
    }
    case NODE_MSG_COMMAND:
        if (command == NULL) {
            return NODE_ERR_INVALID;
        }
        return node_payload_decode_command(payload, frame->payload_length,
                                            command);
    case NODE_MSG_LOG_READ_REQUEST:
        if (log_request == NULL) {
            return NODE_ERR_INVALID;
        }
        return node_payload_decode_log_read_request(
            payload, frame->payload_length, log_request);
    default:
        return NODE_ERR_UNSUPPORTED;
    }
}

node_status_t node_app_handle_frame(node_app_t *app,
                                    const uint8_t *encoded,
                                    size_t encoded_length,
                                    uint8_t *response,
                                    size_t response_capacity,
                                    size_t *response_length)
{
    return node_app_handle_frame_from_source(
        app, NODE_FRAME_SOURCE_DEBUG, encoded, encoded_length, response,
        response_capacity, response_length);
}

node_status_t node_app_handle_frame_from_source(
    node_app_t *app,
    node_frame_source_t source,
    const uint8_t *encoded,
    size_t encoded_length,
    uint8_t *response,
    size_t response_capacity,
    size_t *response_length)
{
    if (app == NULL || encoded == NULL || !app->initialized) {
        return NODE_ERR_INVALID;
    }
    node_frame_t frame;
    uint8_t payload[NODE_MAX_PAYLOAD_BYTES];
    node_status_t status = node_frame_decode(
        encoded, encoded_length,
        app->config.app_key_valid ? app->config.app_key : NULL,
        app->config.app_key_valid ? NODE_APP_KEY_BYTES : 0u,
        &frame, payload, sizeof(payload));
    if (status != NODE_OK) {
        return status;
    }
    if (frame.device_id != 0u) {
        uint64_t expected_id = 0u;
        for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
            expected_id |= (uint64_t)app->config.device_id[index] << (index * 8u);
        }
        if (expected_id != 0u && frame.device_id != expected_id) {
            return NODE_ERR_INVALID;
        }
    }
    if (response_length != NULL) {
        *response_length = 0u;
    }

    node_command_t decoded_command;
    memset(&decoded_command, 0, sizeof(decoded_command));
    node_log_read_request_t decoded_log_request;
    memset(&decoded_log_request, 0, sizeof(decoded_log_request));
    status = validate_downlink_payload(&frame, payload, &decoded_command,
                                       &decoded_log_request);
    if (status != NODE_OK) {
        return status;
    }

    bool state_changing =
        frame.message_type == NODE_MSG_CONFIG ||
        frame.message_type == NODE_MSG_SET_TIME ||
        (frame.message_type == NODE_MSG_COMMAND &&
         command_changes_state(&decoded_command));
    if (source == NODE_FRAME_SOURCE_DEBUG &&
        app->lorawan_transaction_active && state_changing) {
        if (response == NULL) {
            return NODE_ERR_STATE;
        }
        return make_ack(app, frame.message_type, frame.sequence,
                        NODE_ERR_STATE, response, response_capacity,
                        response_length);
    }

    bool replay_snapshot_valid = false;
    uint16_t replay_flags_before = 0u;
    uint32_t replay_identity_before = 0u;
    uint32_t replay_sequence_before = 0u;
    if (source == NODE_FRAME_SOURCE_LORAWAN) {
        if (!app->config.app_key_valid) {
            /*
             * A plaintext LoRaWAN frame is never allowed to change state.
             * The debug UART remains the controlled first-provisioning path.
             */
            if (state_changing) {
                return NODE_ERR_NOT_CONFIGURED;
            }
        } else if (state_changing) {
            if (!app->lorawan_security_ready) {
                return NODE_ERR_STATE;
            }
            if (app->nor.security_state_valid) {
                replay_snapshot_valid = true;
                replay_flags_before = app->nor.security_flags;
                replay_identity_before =
                    app->nor.security_downlink_identity_tag;
                replay_sequence_before =
                    app->nor.security_last_downlink_sequence;
            }
            status = nor_flash_accept_downlink_sequence(
                &app->nor, config_identity_tag(&app->config),
                frame.sequence);
            if (status != NODE_OK) {
                return status;
            }
        }
    } else if (source != NODE_FRAME_SOURCE_DEBUG) {
        return NODE_ERR_INVALID;
    }

    switch (frame.message_type) {
    case NODE_MSG_POWER_SNAPSHOT: {
        if (source != NODE_FRAME_SOURCE_DEBUG) {
            return NODE_ERR_UNSUPPORTED;
        }
        uint8_t data[NODE_PAYLOAD_POWER_BYTES];
        power_manager_snapshot(&app->power, data);
        return build_frame(app, NODE_MSG_POWER_SNAPSHOT, data, sizeof(data),
                           frame.sequence, response, response_capacity, response_length);
    }
    case NODE_MSG_GET_CONFIG: {
        uint8_t config_payload[NODE_PAYLOAD_CONFIG_BYTES];
        size_t config_length = 0u;
        status = node_payload_encode_config(&app->config, config_payload,
                                             sizeof(config_payload), &config_length);
        if (status == NODE_OK && response != NULL) {
            uint32_t response_sequence = frame.sequence;
            if (source == NODE_FRAME_SOURCE_LORAWAN &&
                app->config.app_key_valid) {
                status = allocate_tx_sequence(app, &response_sequence);
            }
            if (status != NODE_OK) {
                return status;
            }
            status = build_frame(app, NODE_MSG_CONFIG, config_payload, config_length,
                                 response_sequence, response,
                                 response_capacity, response_length);
        }
        return status;
    }
    case NODE_MSG_CONFIG: {
        node_config_t previous_config = app->config;
        bool previous_config_dirty = app->config_dirty;
        uint64_t previous_device_id = configured_device_id(app);
        node_config_t config;
        status = node_payload_decode_config(payload, frame.payload_length,
                                             &config);
        if (status == NODE_OK) {
            bool identity_change =
                source == NODE_FRAME_SOURCE_LORAWAN &&
                config_identity_changed(&previous_config, &config);
            status = node_app_apply_config(app, &config);
            /*
             * Commit a secure identity transition in the safe order:
             * 1) apply and validate the new runtime configuration;
             * 2) persist the new replay identity and request sequence;
             * 3) persist the configuration A/B record.
             *
             * A reset between steps 2 and 3 is detected at boot as an
             * identity mismatch and fails closed. A failed step rolls both
             * records back when possible. Ordinary debug-UART edits keep the
             * explicit SAVE_CONFIG flow and never enter this path.
            */
            if (identity_change) {
                if (status == NODE_OK) {
                    if (!app->nor_ready || !replay_snapshot_valid) {
                        status = NODE_ERR_STATE;
                    } else {
                        status = nor_flash_set_downlink_identity(
                            &app->nor, config_identity_tag(&config),
                            frame.sequence);
                    }
                }
                if (status == NODE_OK) {
                    status = node_app_save_config(app);
                }
                if (status != NODE_OK) {
                    node_status_t security_restore_status = NODE_OK;
                    if (replay_snapshot_valid) {
                        security_restore_status =
                            nor_flash_restore_downlink_state(
                                &app->nor, replay_flags_before,
                                replay_identity_before,
                                replay_sequence_before);
                    } else {
                        security_restore_status = NODE_ERR_STATE;
                    }
                    node_status_t config_restore_status =
                        node_app_apply_config(app, &previous_config);
                    app->config_dirty = previous_config_dirty;
                    if (security_restore_status != NODE_OK ||
                        config_restore_status != NODE_OK) {
                        /*
                         * A cross-partition rollback failure leaves the
                         * persisted state ambiguous. Stop normal operation
                         * and require service rather than running with an
                         * unverified identity or PMIC configuration.
                         */
                        app->config = previous_config;
                        apply_runtime_config(app, now_ms(app));
                        app->error_flags |= NODE_ERROR_NOR_LOG;
                        app->lorawan_security_ready = false;
                        app->nor.security_state_fault = true;
                        if (config_restore_status != NODE_OK) {
                            app->pmic_configured = false;
                            app->error_flags |= NODE_ERROR_PMIC_CONFIG;
                            power_manager_all_off(&app->power);
                        }
                    }
                }
            }
        }
        if (response != NULL) {
            /*
             * A CONFIG request is encrypted with the old key. The response
             * must therefore remain decodable with the old key and old ID;
             * the new session parameters take effect after the ACK is sent.
             */
            uint32_t response_sequence = 0u;
            node_status_t sequence_status =
                allocate_tx_sequence(app, &response_sequence);
            if (sequence_status != NODE_OK) {
                return sequence_status;
            }
            return make_ack_with_config(
                &previous_config, previous_device_id, response_sequence,
                frame.message_type, frame.sequence, status, response,
                response_capacity, response_length);
        }
        return status;
    }
    case NODE_MSG_STATUS:
        if (frame.payload_length != 0u || response == NULL) {
            return NODE_ERR_INVALID;
        }
        return build_status_response(
            app, frame.sequence,
            source == NODE_FRAME_SOURCE_LORAWAN && app->config.app_key_valid,
            response, response_capacity, response_length);
    case NODE_MSG_SET_TIME: {
        uint64_t epoch_s = 0u;
        uint32_t sequence = 0u;
        status = node_payload_decode_time(payload, frame.payload_length, &epoch_s, &sequence);
        (void)sequence;
        if (status == NODE_OK) {
            status = node_app_set_time(app, epoch_s);
        }
        if (response != NULL) {
            return make_ack(app, frame.message_type, frame.sequence, status,
                            response, response_capacity, response_length);
        }
        return status;
    }
    case NODE_MSG_COMMAND: {
        node_command_t command = decoded_command;
        status = NODE_OK;
        if (status == NODE_OK) {
            switch (command.command) {
            case NODE_CMD_SET_MODULE:
                if (command.module >= NODE_MODULE_COUNT) {
                    status = NODE_ERR_INVALID;
                } else {
                    node_config_t updated_config = app->config;
                    updated_config.modules[command.module].enabled = command.enabled;
                    updated_config.modules[command.module].interval_s = command.interval_s;
                    updated_config.modules[command.module].warmup_ms = command.warmup_ms;
                    updated_config.modules[command.module].active_ms = command.active_ms;
                    if (command.module == NODE_MODULE_WS302) {
                        updated_config.ws302_interval_s = command.interval_s;
                    }
                    status = node_app_apply_config(app, &updated_config);
                }
                break;
            case NODE_CMD_SAVE_CONFIG:
                status = node_app_save_config(app);
                break;
            case NODE_CMD_FACTORY_DEFAULTS:
                {
                    node_config_t defaults;
                    node_config_set_defaults(&defaults);
                    status = node_app_apply_config(app, &defaults);
                }
                break;
            case NODE_CMD_SET_TIME:
                status = node_app_set_time(app, command.start_epoch_s);
                break;
            case NODE_CMD_FORCE_SAMPLE: {
                uint32_t current_ms = now_ms(app);
                app->next_cycle_ms = current_ms;
                for (node_module_id_t module = 0u;
                     module < NODE_MODULE_COUNT;
                     ++module) {
                    if (module_enabled(app, module)) {
                        app->module_next_due_ms[module] = current_ms;
                    }
                }
                status = NODE_OK;
                break;
            }
            case NODE_CMD_REQUEST_STATUS:
            case NODE_CMD_NOOP:
                status = NODE_OK;
                break;
            default:
                status = NODE_ERR_UNSUPPORTED;
                break;
            }
        }
        if (response != NULL) {
            if (status == NODE_OK && command.command == NODE_CMD_REQUEST_STATUS) {
                return build_status_response(
                    app, frame.sequence,
                    source == NODE_FRAME_SOURCE_LORAWAN &&
                        app->config.app_key_valid,
                    response, response_capacity, response_length);
            }
            return make_ack(app, frame.message_type, frame.sequence, status,
                            response, response_capacity, response_length);
        }
        return status;
    }
    case NODE_MSG_LOG_READ_REQUEST:
        status = build_log_page_response(
            app, &decoded_log_request, frame.sequence, response,
            response_capacity, response_length);
        if (status == NODE_OK || response == NULL) {
            return status;
        }
        return make_ack(app, frame.message_type, frame.sequence, status,
                        response, response_capacity, response_length);
    default:
        return NODE_ERR_UNSUPPORTED;
    }
}
