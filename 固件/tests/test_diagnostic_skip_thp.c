#include <assert.h>
#include <stdio.h>

#include "board_port.h"
#include "node_app.h"
#include "node_config.h"
#include "node_types.h"
#include "power_manager.h"

int main(void)
{
    node_hal_t hal;
    board_port_stub_init(&hal);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    app.next_cycle_ms = 0u;
    node_app_tick(&app);

    assert(!app.thp_window_active);
    assert(!app.cycle_active);
    assert((app.error_flags & NODE_ERROR_WS302_READ) != 0u);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));

    puts("sensor_node_skip_thp_tests: PASS");
    return 0;
}
