#include "board_port.h"
#include "node_app.h"

int main(void)
{
    node_hal_t hal;
    board_port_stub_init(&hal);

    node_config_t config;
    node_config_set_defaults(&config);

    node_app_t app;
    if (node_app_init(&app, &hal, &config) != NODE_OK) {
        return 1;
    }
    for (;;) {
        node_app_tick(&app);
        node_app_sleep_until_next_event(&app);
    }
}
