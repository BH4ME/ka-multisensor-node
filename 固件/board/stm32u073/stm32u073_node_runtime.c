#include "stm32u073_node_runtime.h"

#include <string.h>

static void stm32u073_runtime_cooperative_service(void *ctx)
{
    stm32u073_node_runtime_t *runtime =
        (stm32u073_node_runtime_t *)ctx;
    if (runtime == NULL || !runtime->app.initialized) {
        return;
    }
    /* Read-only requests may be answered during a long RAK transaction. */
    (void)debug_service_poll(&runtime->app.debug_service, &runtime->app);
}

node_status_t stm32u073_node_runtime_init(
    stm32u073_node_runtime_t *runtime,
    const node_config_t *config)
{
    if (runtime == NULL) {
        return NODE_ERR_INVALID;
    }

    memset(runtime, 0, sizeof(*runtime));
    stm32u073_board_bind_generated_handles(&runtime->board);

    node_status_t status =
        stm32u073_board_init(&runtime->hal, &runtime->board);
    if (status != NODE_OK) {
        return status;
    }

    status = node_app_init(&runtime->app, &runtime->hal, config);
    if (status != NODE_OK) {
        /*
         * node_app_init() has already established the safest state it can.
         * Keep the HAL and board objects available to a generated-project
         * fault handler, which may report validation or power errors.
         */
        return status;
    }
    stm32u073_board_set_cooperative_service(
        &runtime->board, stm32u073_runtime_cooperative_service, runtime);
    return NODE_OK;
}

node_status_t stm32u073_node_runtime_step(
    stm32u073_node_runtime_t *runtime)
{
    if (runtime == NULL || !runtime->app.initialized) {
        return NODE_ERR_STATE;
    }

    node_app_tick(&runtime->app);
    node_app_sleep_until_next_event(&runtime->app);
    if (stm32u073_board_stop_faulted(&runtime->board) ||
        runtime->app.low_power_fault_latched ||
        power_manager_has_fault(&runtime->app.power)) {
        return NODE_ERR_IO;
    }
    return NODE_OK;
}

node_status_t stm32u073_node_runtime_poll(
    stm32u073_node_runtime_t *runtime)
{
    if (runtime == NULL || !runtime->app.initialized) {
        return NODE_ERR_STATE;
    }

    node_app_tick(&runtime->app);
    if (stm32u073_board_stop_faulted(&runtime->board) ||
        runtime->app.low_power_fault_latched ||
        power_manager_has_fault(&runtime->app.power)) {
        return NODE_ERR_IO;
    }
    return NODE_OK;
}

node_status_t stm32u073_node_runtime_run(
    stm32u073_node_runtime_t *runtime)
{
    if (runtime == NULL || !runtime->app.initialized) {
        return NODE_ERR_STATE;
    }

    for (;;) {
        /*
         * Keep the application loop deliberately small: scheduling, power
         * sequencing and transport ownership stay in their modules.
         */
        node_status_t status = stm32u073_node_runtime_step(runtime);
        if (status != NODE_OK) {
            return status;
        }
    }
}
