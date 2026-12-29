#ifndef STM32U073_NODE_RUNTIME_H
#define STM32U073_NODE_RUNTIME_H

/*
 * Small application-owned wrapper for a CubeMX-generated STM32U073 project.
 *
 * The generated main.c should keep clock/peripheral initialization in the
 * CubeMX-owned section and call stm32u073_node_runtime_init() once. Keeping
 * the node object here prevents the main loop from becoming a second board
 * driver or configuration manager.
 */

#include "node_app.h"
#include "stm32u073_board.h"

typedef struct {
    stm32u073_board_t board;
    node_hal_t hal;
    node_app_t app;
} stm32u073_node_runtime_t;

/*
 * stm32u073_board_bind_generated_handles() is supplied by the copied
 * stm32u073_board_bindings.c template after the CubeMX handles and callbacks
 * have been filled in.
 */
node_status_t stm32u073_node_runtime_init(
    stm32u073_node_runtime_t *runtime,
    const node_config_t *config);

node_status_t stm32u073_node_runtime_step(
    stm32u073_node_runtime_t *runtime);

/*
 * Run the application scheduler without entering STOP2. A generated project can
 * use this while a debug transport is enumerating or actively connected.
 */
node_status_t stm32u073_node_runtime_poll(
    stm32u073_node_runtime_t *runtime);

/*
 * This function does not return during normal operation. A failed
 * initialization is returned to the caller so generated main.c can expose a
 * board-specific fault indication instead of silently looping.
 */
node_status_t stm32u073_node_runtime_run(
    stm32u073_node_runtime_t *runtime);

#endif
