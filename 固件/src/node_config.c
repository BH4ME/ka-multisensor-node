#include "node_config.h"

#include <string.h>

static void set_module(node_module_schedule_t *module,
                       bool enabled,
                       uint32_t interval_s,
                       uint32_t warmup_ms,
                       uint32_t active_ms,
                       uint8_t uart_channel)
{
    module->enabled = enabled;
    module->interval_s = interval_s;
    module->warmup_ms = warmup_ms;
    module->active_ms = active_ms;
    module->uart_channel = uart_channel;
}

void node_config_set_defaults(node_config_t *config)
{
    if (config == NULL) {
        return;
    }

    memset(config, 0, sizeof(*config));
    config->format_version = NODE_CONFIG_FORMAT_VERSION;
    config->report_interval_s = 60u;
    config->thp_window_s = 10u;
    config->thp_sample_period_ms = 1000u;
    config->ws302_interval_s = 60u;
    config->lorawan_join_timeout_s = 30u;
    config->lorawan_ack_timeout_s = 15u;
    config->probe_on_boot = true;
    config->battery_cells = 2u;
    config->battery_chemistry = NODE_BATTERY_LIFEPO4;
    config->charge_voltage_mv = 7300u;
    config->charge_current_ma = 500u;
    config->input_current_ma = 1500u;

    set_module(&config->modules[NODE_MODULE_BMP585], true, 60u, 0u, 10000u, 0u);
    set_module(&config->modules[NODE_MODULE_WS302], true, 60u, 500u, 500u, 0u);
    set_module(&config->modules[NODE_MODULE_SPS30], true, 300u, 3000u, 1000u, 0u);
    set_module(&config->modules[NODE_MODULE_SDP33], true, 60u, 100u, 500u, 0u);
    set_module(&config->modules[NODE_MODULE_CO], false, 300u, 0u, 1000u, 0u);
    set_module(&config->modules[NODE_MODULE_NO2], true, 300u, 500u, 1000u, 1u);
    set_module(&config->modules[NODE_MODULE_SO2], true, 300u, 500u, 1000u, 2u);
    set_module(&config->modules[NODE_MODULE_EXTRA], false, 300u, 0u, 1000u, 3u);
}

static bool valid_module(const node_module_schedule_t *module)
{
    if (module == NULL || module->interval_s == 0u ||
        module->interval_s > NODE_CONFIG_MAX_INTERVAL_S ||
        module->warmup_ms > 300000u) {
        return false;
    }
    return module->active_ms > 0u && module->active_ms <= 300000u &&
           module->uart_channel < 4u;
}

bool node_config_validate(const node_config_t *config)
{
    if (config == NULL ||
        config->format_version != NODE_CONFIG_FORMAT_VERSION ||
        config->report_interval_s == 0u ||
        config->report_interval_s > NODE_CONFIG_MAX_INTERVAL_S ||
        config->thp_window_s == 0u ||
        config->thp_window_s > NODE_CONFIG_MAX_THP_WINDOW_S ||
        config->thp_sample_period_ms == 0u ||
        config->thp_sample_period_ms > NODE_CONFIG_MAX_SAMPLE_PERIOD_MS ||
        config->ws302_interval_s == 0u ||
        config->ws302_interval_s > NODE_CONFIG_MAX_INTERVAL_S ||
        config->lorawan_join_timeout_s == 0u ||
        config->lorawan_join_timeout_s >
            NODE_CONFIG_MAX_LORAWAN_JOIN_TIMEOUT_S ||
        config->lorawan_ack_timeout_s == 0u ||
        config->lorawan_ack_timeout_s >
            NODE_CONFIG_MAX_LORAWAN_ACK_TIMEOUT_S ||
        config->battery_cells != 2u ||
        config->battery_chemistry != NODE_BATTERY_LIFEPO4 ||
        config->charge_voltage_mv < 7000u ||
        config->charge_voltage_mv > 7400u ||
        config->charge_current_ma < NODE_CONFIG_MIN_CHARGE_CURRENT_MA ||
        config->charge_current_ma > NODE_CONFIG_MAX_CHARGE_CURRENT_MA ||
        config->input_current_ma < NODE_CONFIG_MIN_INPUT_CURRENT_MA ||
        config->input_current_ma > NODE_CONFIG_MAX_INPUT_CURRENT_MA) {
        return false;
    }

    if (config->modules[NODE_MODULE_WS302].interval_s !=
        config->ws302_interval_s) {
        return false;
    }

    for (size_t index = 0u; index < NODE_MODULE_COUNT; ++index) {
        if (!valid_module(&config->modules[index])) {
            return false;
        }
    }
    return true;
}
