/*
 * Standalone ABI layout test for node_hal_t.
 *
 * Registers in CTest to protect the public struct prefix.
 */

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_port.h"

/*
 * Layout of node_hal_t before the dedicated system-power callback was added.
 * Keep this local compatibility snapshot in sync with the published prefix;
 * the static assertions below fail if an existing member moves.
 */
typedef struct {
    void *ctx;
    uint32_t (*millis)(void *ctx);
    void (*delay_ms)(void *ctx, uint32_t delay_ms);
    bool (*gpio_write)(void *ctx, node_signal_t signal, bool level);
    bool (*gpio_read)(void *ctx, node_signal_t signal);
    int (*i2c_probe)(void *ctx, node_i2c_id_t bus, uint8_t address);
    int (*i2c_write)(void *ctx,
                     node_i2c_id_t bus,
                     uint8_t address,
                     const uint8_t *data,
                     size_t length);
    int (*i2c_read)(void *ctx,
                    node_i2c_id_t bus,
                    uint8_t address,
                    uint8_t *data,
                    size_t length);
    int (*i2c_write_read)(void *ctx,
                          node_i2c_id_t bus,
                          uint8_t address,
                          const uint8_t *tx,
                          size_t tx_length,
                          uint8_t *rx,
                          size_t rx_length);
    int (*spi_transfer)(void *ctx,
                        node_spi_id_t bus,
                        const uint8_t *tx,
                        uint8_t *rx,
                        size_t length);
    int (*uart_configure)(void *ctx,
                          node_uart_id_t port,
                          const node_uart_config_t *config);
    int (*uart_transfer)(void *ctx,
                         node_uart_id_t port,
                         const uint8_t *tx,
                         size_t tx_length,
                         uint8_t *rx,
                         size_t rx_capacity,
                         size_t *rx_length,
                         uint32_t timeout_ms);
    int (*rs485_transfer)(void *ctx,
                          node_uart_id_t port,
                          const uint8_t *tx,
                          size_t tx_length,
                          uint8_t *rx,
                          size_t rx_capacity,
                          size_t *rx_length,
                          uint32_t timeout_ms);
    int (*debug_write)(void *ctx, const uint8_t *data, size_t length);
    int (*debug_read)(void *ctx,
                      uint8_t *data,
                      size_t capacity,
                      size_t *length);
    int (*flash_program)(void *ctx,
                         uint32_t address,
                         const uint8_t *data,
                         size_t length);
    int (*flash_read)(void *ctx,
                      uint32_t address,
                      uint8_t *data,
                      size_t length);
    int (*flash_erase_page)(void *ctx, uint32_t address);
    int (*nor_program)(void *ctx,
                       uint32_t address,
                       const uint8_t *data,
                       size_t length);
    int (*nor_read)(void *ctx,
                    uint32_t address,
                    uint8_t *data,
                    size_t length);
    int (*nor_erase_sector)(void *ctx, uint32_t address);
    int (*lorawan_join)(void *ctx, uint32_t timeout_ms);
    int (*lorawan_send)(void *ctx,
                        const uint8_t *data,
                        size_t length,
                        bool confirmed,
                        uint32_t ack_timeout_ms);
    int (*lorawan_receive)(void *ctx,
                           uint8_t *data,
                           size_t capacity,
                           size_t *length);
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
    bool (*prepare_power_down)(void *ctx, node_power_domain_t domain);
    void *lorawan_ctx;
} legacy_node_hal_t;

#define ASSERT_PREFIX_LAYOUT(member)                                         \
    _Static_assert(offsetof(node_hal_t, member) ==                          \
                       offsetof(legacy_node_hal_t, member),                 \
                   "node_hal_t prefix member moved: " #member)

ASSERT_PREFIX_LAYOUT(ctx);
ASSERT_PREFIX_LAYOUT(millis);
ASSERT_PREFIX_LAYOUT(delay_ms);
ASSERT_PREFIX_LAYOUT(gpio_write);
ASSERT_PREFIX_LAYOUT(gpio_read);
ASSERT_PREFIX_LAYOUT(i2c_probe);
ASSERT_PREFIX_LAYOUT(i2c_write);
ASSERT_PREFIX_LAYOUT(i2c_read);
ASSERT_PREFIX_LAYOUT(i2c_write_read);
ASSERT_PREFIX_LAYOUT(spi_transfer);
ASSERT_PREFIX_LAYOUT(uart_configure);
ASSERT_PREFIX_LAYOUT(uart_transfer);
ASSERT_PREFIX_LAYOUT(rs485_transfer);
ASSERT_PREFIX_LAYOUT(debug_write);
ASSERT_PREFIX_LAYOUT(debug_read);
ASSERT_PREFIX_LAYOUT(flash_program);
ASSERT_PREFIX_LAYOUT(flash_read);
ASSERT_PREFIX_LAYOUT(flash_erase_page);
ASSERT_PREFIX_LAYOUT(nor_program);
ASSERT_PREFIX_LAYOUT(nor_read);
ASSERT_PREFIX_LAYOUT(nor_erase_sector);
ASSERT_PREFIX_LAYOUT(lorawan_join);
ASSERT_PREFIX_LAYOUT(lorawan_send);
ASSERT_PREFIX_LAYOUT(lorawan_receive);
ASSERT_PREFIX_LAYOUT(lorawan_get_rssi);
ASSERT_PREFIX_LAYOUT(read_environment);
ASSERT_PREFIX_LAYOUT(read_humidity);
ASSERT_PREFIX_LAYOUT(read_battery);
ASSERT_PREFIX_LAYOUT(internal_flash_base);
ASSERT_PREFIX_LAYOUT(internal_flash_page_size);
ASSERT_PREFIX_LAYOUT(internal_flash_capacity);
ASSERT_PREFIX_LAYOUT(enter_stop);
ASSERT_PREFIX_LAYOUT(prepare_power_down);
ASSERT_PREFIX_LAYOUT(lorawan_ctx);

_Static_assert(offsetof(node_hal_t, system_power_present) ==
                   sizeof(legacy_node_hal_t),
               "system_power_present must be appended after the legacy node_hal_t prefix");
_Static_assert(sizeof(node_hal_t) ==
                   sizeof(legacy_node_hal_t) + 2u * sizeof(bool (*)(void *)) +
                       sizeof(int (*)(void *, uint8_t, const uint8_t *, size_t,
                                      bool, uint32_t)),
               "node_hal_t extensions must remain appended after the legacy prefix");

int main(void)
{
    node_hal_t hal = {0};
    int adapter_context = 0;

    hal.lorawan_ctx = &adapter_context;
    assert(hal.lorawan_ctx == &adapter_context);
    assert(offsetof(node_hal_t, system_power_present) >=
           sizeof(legacy_node_hal_t));
    assert(offsetof(node_hal_t, lorawan_send_port) >
           offsetof(node_hal_t, system_power_present));
    assert(offsetof(node_hal_t, connect_wind_uart) >
           offsetof(node_hal_t, lorawan_send_port));
    return 0;
}
