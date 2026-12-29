#ifndef NODE_CONFIG_H
#define NODE_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "node_types.h"

#define NODE_CONFIG_FORMAT_VERSION 1u
#define NODE_DEVICE_ID_BYTES 8u
#define NODE_APP_KEY_BYTES 32u
/*
 * Keep all second-to-millisecond conversions inside uint32_t. These limits
 * also prevent a remote configuration from turning into a high-frequency
 * wake-up loop through unsigned arithmetic overflow.
 */
#define NODE_CONFIG_MAX_INTERVAL_S 604800u
#define NODE_CONFIG_MAX_THP_WINDOW_S 3600u
#define NODE_CONFIG_MAX_SAMPLE_PERIOD_MS 3600000u
#define NODE_CONFIG_MAX_LORAWAN_JOIN_TIMEOUT_S 300u
#define NODE_CONFIG_MAX_LORAWAN_ACK_TIMEOUT_S 60u
#define NODE_CONFIG_MIN_CHARGE_CURRENT_MA 50u
#define NODE_CONFIG_MAX_CHARGE_CURRENT_MA 5000u
#define NODE_CONFIG_MIN_INPUT_CURRENT_MA 100u
#define NODE_CONFIG_MAX_INPUT_CURRENT_MA 3300u

typedef enum {
    NODE_BATTERY_LIFEPO4 = 1
} node_battery_chemistry_t;

typedef struct {
    bool enabled;
    uint32_t interval_s;
    uint32_t warmup_ms;
    uint32_t active_ms;
    uint8_t uart_channel;
} node_module_schedule_t;

typedef struct {
    uint16_t format_version;
    uint32_t report_interval_s;
    uint32_t thp_window_s;
    uint32_t thp_sample_period_ms;
    uint32_t ws302_interval_s;
    uint32_t lorawan_join_timeout_s;
    uint32_t lorawan_ack_timeout_s;
    bool probe_on_boot;
    uint8_t device_id[NODE_DEVICE_ID_BYTES];
    uint8_t app_key[NODE_APP_KEY_BYTES];
    bool app_key_valid;
    uint8_t battery_cells;
    node_battery_chemistry_t battery_chemistry;
    uint16_t charge_voltage_mv;
    uint16_t charge_current_ma;
    uint16_t input_current_ma;
    node_module_schedule_t modules[NODE_MODULE_COUNT];
} node_config_t;

void node_config_set_defaults(node_config_t *config);
bool node_config_validate(const node_config_t *config);

#endif
