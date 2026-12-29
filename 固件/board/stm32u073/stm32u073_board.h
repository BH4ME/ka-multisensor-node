#ifndef STM32U073_BOARD_H
#define STM32U073_BOARD_H

/*
 * STM32U073 CubeMX/HAL board-port template.
 *
 * This directory is intentionally outside the current CMake target. Copy
 * the files into the generated CubeMX project, fill the pin/handle table,
 * then call stm32u073_board_init() before node_app_init().
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_port.h"
#include "rak3172_lorawan.h"

#include "stm32u0xx_hal.h"

#define STM32U073_DEBUG_RX_CAPACITY 256u
#define STM32U073_RAK_RX_CAPACITY 2048u
#define STM32U073_MAX_SAFE_PINS_PER_DOMAIN 8u

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    bool valid;
    bool active_high;
    /*
     * safe_pins are switched to analog/high-Z during domain shutdown.
     * These fields describe the CubeMX GPIO configuration to restore before
     * the rail is enabled again. Missing restore data blocks power-on.
     */
    bool restore_valid;
    uint32_t restore_mode;
    uint32_t restore_pull;
    uint32_t restore_speed;
    uint32_t restore_alternate;
} stm32u073_pin_t;

typedef int (*stm32u073_mem_program_fn)(void *ctx, uint32_t address,
                                             const uint8_t *data, size_t length);
typedef int (*stm32u073_mem_read_fn)(void *ctx, uint32_t address,
                                         uint8_t *data, size_t length);
typedef int (*stm32u073_mem_erase_fn)(void *ctx, uint32_t address);
typedef int (*stm32u073_lorawan_join_fn)(void *ctx, uint32_t timeout_ms);
typedef int (*stm32u073_lorawan_send_fn)(void *ctx, const uint8_t *data,
                                             size_t length, bool confirmed,
                                             uint32_t ack_timeout_ms);
typedef int (*stm32u073_lorawan_send_port_fn)(void *ctx, uint8_t port,
                                                  const uint8_t *data,
                                                  size_t length,
                                                  bool confirmed,
                                                  uint32_t ack_timeout_ms);
typedef int (*stm32u073_lorawan_receive_fn)(void *ctx, uint8_t *data,
                                                 size_t capacity, size_t *length);
typedef int (*stm32u073_lorawan_rssi_fn)(void *ctx, int32_t *rssi_dbm);
typedef int (*stm32u073_environment_fn)(void *ctx, int32_t *temperature_centi_c,
                                             int32_t *humidity_centi_pct,
                                             int32_t *pressure_pa);
typedef int (*stm32u073_humidity_fn)(void *ctx, int32_t *humidity_centi_pct);
typedef int (*stm32u073_battery_fn)(void *ctx, int32_t *battery_mv,
                                          int32_t *battery_ma, int32_t *soc_permille);
typedef bool (*stm32u073_system_power_present_fn)(void *ctx);
/*
 * Return false when a peripheral/DMA driver could not be stopped. The power
 * manager must keep the rail enabled when this barrier is not confirmed.
 */
typedef bool (*stm32u073_domain_driver_disable_fn)(void *ctx,
                                                   node_power_domain_t domain);
typedef int (*stm32u073_stop_wakeup_fn)(void *ctx, uint32_t sleep_ms);
typedef bool (*stm32u073_stop_resume_fn)(void *ctx);
typedef uint8_t (*stm32u073_stop_wake_sources_fn)(void *ctx);
typedef uint32_t (*stm32u073_millis_fn)(void *ctx);
typedef void (*stm32u073_cooperative_service_fn)(void *ctx);

enum {
    STM32U073_STOP_WAKE_LPTIM = 1u << 0,
    STM32U073_STOP_WAKE_USB = 1u << 1,
};

enum {
    STM32U073_BOARD_MISSING_CONTROL_PINS = 1u << 0,
    STM32U073_BOARD_MISSING_SAFE_PINS = 1u << 1,
    STM32U073_BOARD_MISSING_PERIPHERAL_HANDLES = 1u << 2,
    STM32U073_BOARD_MISSING_STORAGE = 1u << 3,
    STM32U073_BOARD_MISSING_LORAWAN = 1u << 4,
    STM32U073_BOARD_MISSING_SENSOR_CALLBACK = 1u << 5,
    STM32U073_BOARD_MISSING_STOP_TIMEBASE = 1u << 6,
    STM32U073_BOARD_PIN_OWNERSHIP_CONFLICT = 1u << 7,
    /*
     * The RAK3172 adapter and custom LoRaWAN callbacks are mutually
     * exclusive backends. Setting both would make one backend overwrite the
     * other during board initialization.
     */
    STM32U073_BOARD_LORAWAN_BACKEND_CONFLICT = 1u << 8,
    /*
     * The selected RAK3172 UART is missing or its serial format cannot be
     * represented by the STM32U073 HAL adapter.
     */
    STM32U073_BOARD_INVALID_RAK3172_UART_CONFIG = 1u << 9,
    STM32U073_BOARD_MISSING_DRIVER_DISABLE = 1u << 10
};

typedef struct {
    /* CubeMX-generated peripheral handles. Leave NULL for an unused bus. */
    I2C_HandleTypeDef *i2c[NODE_I2C_COUNT];
    SPI_HandleTypeDef *spi[NODE_SPI_COUNT];
    UART_HandleTypeDef *uart[NODE_UART_COUNT];
    UART_HandleTypeDef *debug_uart;
    GPIO_TypeDef *nor_cs_port;
    uint16_t nor_cs_pin;
    bool nor_cs_valid;

    /* Map every logical signal in hal_port.h to a real CubeMX GPIO. */
    stm32u073_pin_t signal[NODE_SIGNAL_COUNT];
    /*
     * MCU-connected pins on a switched sensor domain belong here. This
     * includes direct sideband inputs such as SDP33_IRQ; do not list
     * enable or bus-isolation controls.
     */
    stm32u073_pin_t safe_pins[NODE_DOMAIN_COUNT][STM32U073_MAX_SAFE_PINS_PER_DOMAIN];
    uint8_t safe_pin_count[NODE_DOMAIN_COUNT];
    /*
     * An empty safe-pin list is accepted only when the domain is physically
     * isolated from all MCU-owned signal pins by the board hardware.
     */
    bool domain_fully_isolated[NODE_DOMAIN_COUNT];
    bool domain_restore_failed[NODE_DOMAIN_COUNT];
    bool wind_uart_connected;

    uint32_t hal_timeout_ms;
    void *callback_ctx;
    stm32u073_domain_driver_disable_fn disable_domain_drivers;
    /*
     * This source must remain monotonic across STOP2. HAL_GetTick() normally
     * stops while SysTick is suspended, so a real board should provide an
     * RTC/LPTIM-backed implementation here.
     */
    stm32u073_millis_fn millis_source;
    /*
     * arm_stop_wakeup must configure a real RTC/LPTIM wake source. The
     * resume callback runs after the clock tree is restored from STOP2.
     */
    stm32u073_stop_wakeup_fn arm_stop_wakeup;
    /* Wake-source reads run with IRQs masked and must not wait for SysTick. */
    stm32u073_stop_wake_sources_fn read_stop_wake_sources;
    stm32u073_stop_resume_fn finish_stop_wakeup;
    stm32u073_stop_resume_fn resume_after_stop;
    uint8_t last_stop_wake_sources;

    /* Application-owned implementations for board-specific peripherals. */
    stm32u073_mem_program_fn internal_flash_program;
    stm32u073_mem_read_fn internal_flash_read;
    stm32u073_mem_erase_fn internal_flash_erase_page;
    stm32u073_mem_program_fn nor_program;
    stm32u073_mem_read_fn nor_read;
    stm32u073_mem_erase_fn nor_erase_sector;
    stm32u073_lorawan_join_fn lorawan_join;
    stm32u073_lorawan_send_fn lorawan_send;
    stm32u073_lorawan_send_port_fn lorawan_send_port;
    stm32u073_lorawan_receive_fn lorawan_receive;
    stm32u073_lorawan_rssi_fn lorawan_get_rssi;
    /*
     * When enabled, the built-in RAK3172 adapter owns the four LoRaWAN
     * callbacks. The general peripheral_ctx remains available to all other
     * board callbacks.
     */
    bool rak3172_adapter_enabled;
    rak3172_lorawan_config_t rak3172_config;
    rak3172_lorawan_t rak3172_adapter;
    stm32u073_environment_fn read_environment;
    stm32u073_humidity_fn read_humidity;
    stm32u073_battery_fn read_battery;
    stm32u073_system_power_present_fn system_power_present;
    void *peripheral_ctx;

    uint32_t internal_flash_base;
    uint32_t internal_flash_page_size;
    uint32_t internal_flash_capacity;
    uint32_t system_core_clock_hz;
    uint32_t validation_errors;
    /*
     * Once STOP2 setup or peripheral restoration fails, stay on the
     * deterministic delay path until a supervisor reinitializes the board.
     */
    bool stop_fault_latched;

    /* USART2 IRQ producer / RAK3172 transaction consumer ring. */
    volatile uint16_t rak_rx_head;
    volatile uint16_t rak_rx_tail;
    volatile bool rak_rx_overflow;
    volatile bool rak_rx_armed;
    volatile bool rak_rx_error;
    uint8_t rak_rx_irq_byte;
    uint8_t rak_rx[STM32U073_RAK_RX_CAPACITY];
    uint32_t rak_rx_awake_until_ms;

    /* Filled by the debug UART IRQ/callback and drained by node_app_tick(). */
    volatile uint16_t debug_rx_head;
    volatile uint16_t debug_rx_tail;
    uint8_t debug_rx[STM32U073_DEBUG_RX_CAPACITY];
    stm32u073_cooperative_service_fn cooperative_service;
    void *cooperative_service_ctx;
} stm32u073_board_t;

node_status_t stm32u073_board_validate(stm32u073_board_t *board);
node_status_t stm32u073_board_init(node_hal_t *hal, stm32u073_board_t *board);
/*
 * Bind CubeMX-generated handles and the schematic GPIO map. The example
 * implementation is copied into the generated project and then extended with
 * storage, LoRaWAN, sensor, and STOP2 callbacks.
 */
void stm32u073_board_bind_generated_handles(stm32u073_board_t *board);
void stm32u073_board_enable_rak3172(
    stm32u073_board_t *board,
    const rak3172_lorawan_config_t *config);
void stm32u073_board_set_cooperative_service(
    stm32u073_board_t *board,
    stm32u073_cooperative_service_fn service_fn,
    void *service_context);
void stm32u073_board_configure_control_pins(stm32u073_board_t *board);
void stm32u073_board_enter_stop(void *ctx, uint32_t sleep_ms);
bool stm32u073_board_prepare_power_down(void *ctx,
                                        node_power_domain_t domain);
bool stm32u073_board_stop_faulted(const stm32u073_board_t *board);

/* Call from HAL_UART_RxCpltCallback or an equivalent CubeMX IRQ path. */
void stm32u073_debug_rx_push(stm32u073_board_t *board, uint8_t byte);

/* USART2 callbacks used by the continuously armed RAK3172 receive path. */
bool stm32u073_rak_rx_start(stm32u073_board_t *board);
void stm32u073_rak_rx_complete(stm32u073_board_t *board);
void stm32u073_rak_rx_error(stm32u073_board_t *board);

#endif
