#include "hal_port.h"

#include <string.h>

#include "bq25798.h"

typedef struct {
    uint32_t now_ms;
    bool gpio_level[NODE_SIGNAL_COUNT];
} board_stub_context_t;

static board_stub_context_t stub_context;

static uint32_t stub_millis(void *ctx)
{
    const board_stub_context_t *stub = (const board_stub_context_t *)ctx;
    return stub == NULL ? 0u : stub->now_ms;
}

static void stub_delay(void *ctx, uint32_t delay_ms)
{
    board_stub_context_t *stub = (board_stub_context_t *)ctx;
    if (stub != NULL) {
        stub->now_ms += delay_ms;
    }
}

static bool stub_gpio_write(void *ctx, node_signal_t signal, bool level)
{
    board_stub_context_t *stub = (board_stub_context_t *)ctx;
    if (stub == NULL || signal >= NODE_SIGNAL_COUNT) {
        return false;
    }
    stub->gpio_level[signal] = level;
    return true;
}

static bool stub_gpio_read(void *ctx, node_signal_t signal)
{
    const board_stub_context_t *stub = (const board_stub_context_t *)ctx;
    if (signal == NODE_SIGNAL_SENSOR_1_PG) {
        return stub != NULL && stub->gpio_level[NODE_SIGNAL_SENSOR_1_EN];
    }
    if (signal == NODE_SIGNAL_SENSOR_2_PG) {
        return stub != NULL && stub->gpio_level[NODE_SIGNAL_SENSOR_2_EN];
    }
    if (signal == NODE_SIGNAL_SENSOR_3_PG) {
        return stub != NULL && stub->gpio_level[NODE_SIGNAL_SENSOR_3_EN];
    }
    return stub != NULL && signal < NODE_SIGNAL_COUNT
               ? stub->gpio_level[signal]
               : false;
}

static bool stub_prepare_power_down(void *ctx, node_power_domain_t domain)
{
    /*
     * No MCU pin-mux exists in the portable stub. A real board port must
     * switch domain-connected pins to high-Z/analog and disable drivers here.
     */
    (void)ctx;
    (void)domain;
    return true;
}

static int stub_i2c_probe(void *ctx, node_i2c_id_t bus, uint8_t address)
{
    (void)ctx;
    (void)bus;
    (void)address;
    return -1;
}

static int stub_i2c_write(void *ctx, node_i2c_id_t bus, uint8_t address,
                          const uint8_t *data, size_t length)
{
    (void)ctx;
    (void)bus;
    (void)address;
    (void)data;
    (void)length;
    return 0;
}

static int stub_i2c_read(void *ctx, node_i2c_id_t bus, uint8_t address,
                         uint8_t *data, size_t length)
{
    (void)ctx;
    (void)bus;
    (void)address;
    memset(data, 0, length);
    return 0;
}

static int stub_i2c_write_read(void *ctx, node_i2c_id_t bus, uint8_t address,
                               const uint8_t *tx, size_t tx_length,
                               uint8_t *rx, size_t rx_length)
{
    (void)ctx;
    (void)bus;
    memset(rx, 0, rx_length);
    if (address == BQ25798_I2C_ADDRESS &&
        tx_length == 1u &&
        tx[0] == BQ25798_REG_PART_INFORMATION &&
        rx_length >= 1u) {
        rx[0] = BQ25798_PART_NUMBER | 0x01u;
    }
    return 0;
}

static int stub_spi_transfer(void *ctx, node_spi_id_t bus, const uint8_t *tx,
                             uint8_t *rx, size_t length)
{
    (void)ctx;
    (void)bus;
    (void)tx;
    memset(rx, 0, length);
    if (length > 3u) {
        rx[1] = 0xC2u;
        rx[2] = 0x28u;
        rx[3] = 0x17u;
    }
    return 0;
}

static int stub_uart_configure(void *ctx,
                               node_uart_id_t port,
                               const node_uart_config_t *config)
{
    (void)ctx;
    (void)port;
    (void)config;
    return 0;
}

static int stub_uart_transfer(void *ctx, node_uart_id_t port, const uint8_t *tx,
                              size_t tx_length, uint8_t *rx, size_t rx_capacity,
                              size_t *rx_length, uint32_t timeout_ms)
{
    (void)ctx;
    (void)port;
    (void)tx;
    (void)tx_length;
    (void)rx;
    (void)rx_capacity;
    (void)timeout_ms;
    if (rx_length != NULL) {
        *rx_length = 0u;
    }
    return -1;
}

static int stub_debug_write(void *ctx, const uint8_t *data, size_t length)
{
    (void)ctx;
    (void)data;
    return (int)length;
}

static int stub_debug_read(void *ctx, uint8_t *data, size_t capacity, size_t *length)
{
    (void)ctx;
    (void)data;
    (void)capacity;
    if (length != NULL) {
        *length = 0u;
    }
    return 0;
}

static int stub_flash_program(void *ctx, uint32_t address, const uint8_t *data, size_t length)
{
    (void)ctx;
    (void)address;
    (void)data;
    (void)length;
    return 0;
}

static int stub_flash_read(void *ctx, uint32_t address, uint8_t *data, size_t length)
{
    (void)ctx;
    (void)address;
    memset(data, 0xFF, length);
    return 0;
}

static int stub_flash_erase_page(void *ctx, uint32_t address)
{
    (void)ctx;
    (void)address;
    return 0;
}

static int stub_lorawan_join(void *ctx, uint32_t timeout_ms)
{
    (void)ctx;
    (void)timeout_ms;
    return 0;
}

static int stub_lorawan_send(void *ctx,
                             const uint8_t *data,
                             size_t length,
                             bool confirmed,
                             uint32_t ack_timeout_ms)
{
    (void)ctx;
    (void)data;
    (void)confirmed;
    (void)ack_timeout_ms;
    return (int)length;
}

static int stub_lorawan_receive(void *ctx, uint8_t *data, size_t capacity, size_t *length)
{
    (void)ctx;
    (void)data;
    (void)capacity;
    if (length != NULL) {
        *length = 0u;
    }
    return 0;
}

static int stub_lorawan_get_rssi(void *ctx, int32_t *rssi_dbm)
{
    (void)ctx;
    if (rssi_dbm != NULL) {
        *rssi_dbm = -120;
    }
    return 0;
}

static int stub_read_environment(void *ctx, int32_t *temperature_centi_c,
                                 int32_t *humidity_centi_pct, int32_t *pressure_pa)
{
    (void)ctx;
    if (temperature_centi_c != NULL) {
        *temperature_centi_c = 2500;
    }
    if (humidity_centi_pct != NULL) {
        *humidity_centi_pct = -1;
    }
    if (pressure_pa != NULL) {
        *pressure_pa = 101325;
    }
    return 0;
}

static int stub_read_humidity(void *ctx, int32_t *humidity_centi_pct)
{
    (void)ctx;
    if (humidity_centi_pct != NULL) {
        *humidity_centi_pct = -1;
    }
    return -1;
}

static void stub_enter_stop(void *ctx, uint32_t sleep_ms)
{
    board_stub_context_t *stub = (board_stub_context_t *)ctx;
    if (stub != NULL) {
        stub->now_ms += sleep_ms;
    }
}

void board_port_stub_init(node_hal_t *hal)
{
    if (hal == NULL) {
        return;
    }

    memset(&stub_context, 0, sizeof(stub_context));
    stub_context.gpio_level[NODE_SIGNAL_SPST_4_INH] = true;
    stub_context.gpio_level[NODE_SIGNAL_SENSOR_2_BUS_ISO] = true;
    stub_context.gpio_level[NODE_SIGNAL_SENSOR_3_BUS_ISO] = true;
    /* BQ25798 CE is active low; keep charging disabled at boot. */
    stub_context.gpio_level[NODE_SIGNAL_PMIC_CE] = true;

    memset(hal, 0, sizeof(*hal));
    hal->ctx = &stub_context;
    hal->millis = stub_millis;
    hal->delay_ms = stub_delay;
    hal->gpio_write = stub_gpio_write;
    hal->gpio_read = stub_gpio_read;
    hal->prepare_power_down = stub_prepare_power_down;
    hal->i2c_probe = stub_i2c_probe;
    hal->i2c_write = stub_i2c_write;
    hal->i2c_read = stub_i2c_read;
    hal->i2c_write_read = stub_i2c_write_read;
    hal->spi_transfer = stub_spi_transfer;
    hal->uart_configure = stub_uart_configure;
    hal->uart_transfer = stub_uart_transfer;
    hal->rs485_transfer = stub_uart_transfer;
    hal->debug_write = stub_debug_write;
    hal->debug_read = stub_debug_read;
    hal->flash_program = stub_flash_program;
    hal->flash_read = stub_flash_read;
    hal->flash_erase_page = stub_flash_erase_page;
    hal->lorawan_join = stub_lorawan_join;
    hal->lorawan_send = stub_lorawan_send;
    hal->lorawan_receive = stub_lorawan_receive;
    hal->lorawan_get_rssi = stub_lorawan_get_rssi;
    hal->read_environment = stub_read_environment;
    hal->read_humidity = stub_read_humidity;
    hal->internal_flash_base = 0x0801C000u;
    hal->internal_flash_page_size = 2048u;
    hal->internal_flash_capacity = 16u * 1024u;
    hal->enter_stop = stub_enter_stop;
}
