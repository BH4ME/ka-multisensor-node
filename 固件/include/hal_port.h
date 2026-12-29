#ifndef HAL_PORT_H
#define HAL_PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "node_types.h"

typedef enum {
    /* 保留原有编号。PB12、PB13、PB14 分别控制第 2、3、1 路电源。 */
    NODE_SIGNAL_SENSOR_2_EN = 0,
    NODE_SIGNAL_SENSOR_3_EN,
    NODE_SIGNAL_SENSOR_1_EN,
    NODE_SIGNAL_SPST_4_INH,
    NODE_SIGNAL_SPST_A,
    NODE_SIGNAL_SPST_B,
    NODE_SIGNAL_RS485_DE,
    NODE_SIGNAL_RS485_RE,
    /* 编号 8 已停用。U9 由 TP9_OK 直接控制，没有独立的 MCU 开关。 */
    NODE_SIGNAL_SENSOR_2_BUS_ISO = 9,
    NODE_SIGNAL_SENSOR_3_BUS_ISO,
    NODE_SIGNAL_SENSOR_1_PG,
    NODE_SIGNAL_SENSOR_2_PG,
    NODE_SIGNAL_PMIC_CE,
    NODE_SIGNAL_PMIC_INT,
    NODE_SIGNAL_BMP585_INT,
    NODE_SIGNAL_SDP33_IRQ,
    NODE_SIGNAL_SENSOR_3_PG,
    NODE_SIGNAL_COUNT
} node_signal_t;

typedef enum {
    NODE_UART_RAK3172 = 0,
    NODE_UART_WS302,
    NODE_UART_SENSOR_2,
    NODE_UART_DEBUG,
    NODE_UART_COUNT
} node_uart_id_t;

typedef enum {
    NODE_UART_PARITY_NONE = 0,
    NODE_UART_PARITY_EVEN,
    NODE_UART_PARITY_ODD
} node_uart_parity_t;

typedef struct {
    uint32_t baud;
    uint8_t data_bits;
    uint8_t stop_bits;
    node_uart_parity_t parity;
} node_uart_config_t;

typedef enum {
    NODE_I2C_1 = 0,
    NODE_I2C_2,
    NODE_I2C_COUNT
} node_i2c_id_t;

typedef enum {
    NODE_SPI_1 = 0,
    NODE_SPI_COUNT
} node_spi_id_t;

typedef struct {
    void *ctx;
    uint32_t (*millis)(void *ctx);
    void (*delay_ms)(void *ctx, uint32_t delay_ms);
    bool (*gpio_write)(void *ctx, node_signal_t signal, bool level);
    bool (*gpio_read)(void *ctx, node_signal_t signal);
    int (*i2c_probe)(void *ctx, node_i2c_id_t bus, uint8_t address);
    int (*i2c_write)(void *ctx, node_i2c_id_t bus, uint8_t address, const uint8_t *data, size_t length);
    int (*i2c_read)(void *ctx, node_i2c_id_t bus, uint8_t address, uint8_t *data, size_t length);
    int (*i2c_write_read)(void *ctx, node_i2c_id_t bus, uint8_t address, const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_length);
    int (*spi_transfer)(void *ctx, node_spi_id_t bus, const uint8_t *tx, uint8_t *rx, size_t length);
    int (*uart_configure)(void *ctx,
                          node_uart_id_t port,
                          const node_uart_config_t *config);
    int (*uart_transfer)(void *ctx, node_uart_id_t port, const uint8_t *tx, size_t tx_length, uint8_t *rx, size_t rx_capacity, size_t *rx_length, uint32_t timeout_ms);
    /*
     * Optional half-duplex RS485 transaction. The board implementation owns
     * DE/RE timing and must leave the transceiver in receive-safe state on
     * both success and failure.
     */
    int (*rs485_transfer)(void *ctx,
                         node_uart_id_t port,
                         const uint8_t *tx,
                         size_t tx_length,
                         uint8_t *rx,
                         size_t rx_capacity,
                         size_t *rx_length,
                         uint32_t timeout_ms);
    int (*debug_write)(void *ctx, const uint8_t *data, size_t length);
    int (*debug_read)(void *ctx, uint8_t *data, size_t capacity, size_t *length);
    int (*flash_program)(void *ctx, uint32_t address, const uint8_t *data, size_t length);
    int (*flash_read)(void *ctx, uint32_t address, uint8_t *data, size_t length);
    int (*flash_erase_page)(void *ctx, uint32_t address);
    int (*nor_program)(void *ctx, uint32_t address, const uint8_t *data, size_t length);
    int (*nor_read)(void *ctx, uint32_t address, uint8_t *data, size_t length);
    int (*nor_erase_sector)(void *ctx, uint32_t address);
    int (*lorawan_join)(void *ctx, uint32_t timeout_ms);
    int (*lorawan_send)(void *ctx,
                        const uint8_t *data,
                        size_t length,
                        bool confirmed,
                        uint32_t ack_timeout_ms);
    int (*lorawan_receive)(void *ctx, uint8_t *data, size_t capacity, size_t *length);
    int (*lorawan_get_rssi)(void *ctx, int32_t *rssi_dbm);
    int (*read_environment)(void *ctx,
                            int32_t *temperature_centi_c,
                            int32_t *humidity_centi_pct,
                            int32_t *pressure_pa);
    int (*read_humidity)(void *ctx, int32_t *humidity_centi_pct);
    int (*read_battery)(void *ctx,
                        int32_t *battery_mv,
                        int32_t *battery_ma,
                        int32_t *soc_permille);
    uint32_t internal_flash_base;
    uint32_t internal_flash_page_size;
    uint32_t internal_flash_capacity;
    void (*enter_stop)(void *ctx, uint32_t sleep_ms);
    /*
     * Required board hook after bus isolation and before switching off EN.
     * The board port must make domain-connected pins high-Z/analog, disable
     * active drivers, and leave RS485 DE/RE safe as applicable. Returning
     * false prevents the power manager from removing the sensor rail.
     */
    bool (*prepare_power_down)(void *ctx, node_power_domain_t domain);
    /*
     * ABI-preserving extension: keep this field at the end of node_hal_t.
     * When NULL, the application falls back to ctx for backward
     * compatibility. This lets a board keep its normal peripheral context
     * while attaching a dedicated protocol adapter such as RAK3172.
    */
    void *lorawan_ctx;
    /*
     * Optional system-input gate. A board that can distinguish USB/MCU power
     * from battery or DC-IN power should return false until SYS_PMIC exists.
     * NULL preserves the legacy assumption that system power is available.
     */
    bool (*system_power_present)(void *ctx);
    /*
     * Optional port-selecting uplink. The legacy lorawan_send callback keeps
     * using the adapter's configured default port; this extension is used by
     * the compact ChirpStack summary on a dedicated application port.
     */
    int (*lorawan_send_port)(void *ctx,
                             uint8_t port,
                             const uint8_t *data,
                             size_t length,
                             bool confirmed,
                             uint32_t ack_timeout_ms);
    /* PB2 连续有效后才允许将风速串口从高阻切为复用模式。 */
    bool (*connect_wind_uart)(void *ctx);
} node_hal_t;

#endif
