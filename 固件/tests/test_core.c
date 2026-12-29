#include <assert.h>
#include "mock_ina3221.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "board_port.h"
#include "bmp585.h"
#include "internal_flash.h"
#include "mx25r6435.h"
#include "node_app.h"
#include "node_chirpstack_telemetry.h"
#include "node_config.h"
#include "nor_flash.h"
#include "node_lorawan_fragment.h"
#include "power_manager.h"
#include "protocol.h"
#include "sht40.h"

typedef struct {
    uint32_t now_ms;
    bool gpio_level[NODE_SIGNAL_COUNT];
    bool power_good;
    bool floating_power_good;
    bool system_power_available;
    bool rail_on[NODE_DOMAIN_COUNT];
    bool bmp585_present;
    uint8_t bmp585_address;
    uint8_t bmp585_regs[256];
    size_t bmp585_forced_count;
    bool sht40_present;
    uint8_t sht40_response[6];
    uint8_t sht40_last_command;
    size_t sht40_write_count;
    size_t sht40_read_count;
    bool sps30_present;
    bool sdp33_present;
    size_t sensor_i2c_write_count;
    size_t sensor_i2c_read_count;
    size_t environment_read_count;
    int32_t environment_temperature_centi_c;
    int32_t environment_humidity_centi_pct;
    int32_t environment_pressure_pa;
    size_t ws302_transfer_count;
    size_t ws302_zero_response_count;
    size_t uart_configure_count;
    node_uart_id_t last_uart_port;
    node_uart_config_t last_uart_config;
    size_t gas_transfer_count;
    uint8_t gas_response_type;
    bool gas_channel_filter_enabled;
    bool gas_channel_present[HUASHENKE_CHANNEL_COUNT];
    uint8_t gas_response_type_by_channel[HUASHENKE_CHANNEL_COUNT];
    uint32_t ws302_transfer_ms;
    uint32_t last_sensor_1_power_on_ms;
    uint32_t last_sensor_1_power_off_ms;
    uint32_t last_sensor_2_power_on_ms;
    uint32_t last_sensor_3_power_on_ms;
    uint32_t gas_power_on_before_transfer[HUASHENKE_CHANNEL_COUNT];
    uint32_t gas_transfer_ms[HUASHENKE_CHANNEL_COUNT];
    uint8_t gas_transfer_channel[HUASHENKE_CHANNEL_COUNT];
    bool gas_transfer_fail;
    node_signal_t writes[64];
    bool write_levels[64];
    size_t write_count;
    uint8_t debug_rx[512];
    size_t debug_rx_length;
    size_t debug_rx_offset;
    size_t debug_rx_chunk_limit;
    uint8_t debug_tx[1024];
    size_t debug_tx_length;
    bool debug_write_fail;
    uint8_t lorawan_rx[256];
    size_t lorawan_rx_length;
    size_t lorawan_rx_offset;
    uint8_t lorawan_tx[256];
    size_t lorawan_tx_length;
    uint8_t lorawan_tx_fragments[NODE_LORAWAN_FRAGMENT_MAX_COUNT]
                                 [NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES];
    size_t lorawan_tx_fragment_lengths[NODE_LORAWAN_FRAGMENT_MAX_COUNT];
    bool lorawan_tx_fragment_confirmed[NODE_LORAWAN_FRAGMENT_MAX_COUNT];
    size_t lorawan_tx_fragment_count;
    size_t lorawan_send_count;
    uint8_t lorawan_port_tx[64];
    size_t lorawan_port_tx_length;
    uint8_t lorawan_port;
    size_t lorawan_port_send_count;
    bool last_lorawan_port_confirmed;
    uint32_t last_lorawan_port_ack_timeout_ms;
    bool last_lorawan_confirmed;
    uint32_t last_lorawan_ack_timeout_ms;
    size_t enter_stop_count;
    uint32_t last_sleep_ms;
    size_t delay_count;
    unsigned sps30_stop_nacks_remaining;
    unsigned sdp33_stop_nacks_remaining;
    unsigned sps30_stop_attempts;
    unsigned sdp33_stop_attempts;
    bool power_down_prepared[NODE_DOMAIN_COUNT];
    bool power_down_high_z[NODE_DOMAIN_COUNT];
    size_t power_down_prepare_order[NODE_DOMAIN_COUNT];
    size_t power_down_prepare_count;
    size_t power_down_prepare_call_count;
    size_t power_down_prepare_fail_call;
    bool power_down_prepare_fail;
    bool gpio_write_fail;
    node_signal_t gpio_write_fail_signal;
    void *nor_context;
} test_hal_context_t;

typedef struct {
    uint32_t magic;
    test_hal_context_t *base;
    size_t join_count;
    size_t send_count;
    size_t receive_count;
} lorawan_proxy_context_t;

#define LORAWAN_PROXY_MAGIC 0x4C575052u

typedef struct {
    uint32_t now_ms;
    uint8_t *memory;
    uint8_t status_register;
    uint8_t busy_status_reads;
    uint8_t jedec_id[MX25R6435_JEDEC_ID_BYTES];
    uint8_t commands[128];
    size_t command_count;
    size_t transfer_count;
    mx25r6435_event_t events[128];
    size_t event_count;
    size_t legacy_callback_count;
    bool fail_next_transfer;
    bool corrupt_next_program;
    size_t program_count;
    size_t erase_count;
    uint32_t erased_addresses[256];
    size_t fail_erase_count;
} nor_test_context_t;

typedef struct {
    uint8_t memory[4096];
    size_t erase_count;
    size_t program_count;
    size_t fail_erase_count;
    nor_test_context_t *nor;
} internal_test_context_t;

static uint8_t nor_test_memory[MX25R6435_TOTAL_BYTES];
#define INTERNAL_TEST_MEMORY_BYTES 4096u

static uint32_t nor_test_millis(void *context)
{
    return ((nor_test_context_t *)context)->now_ms;
}

static void nor_test_delay(void *context, uint32_t delay_ms)
{
    ((nor_test_context_t *)context)->now_ms += delay_ms;
}

static void nor_test_record_command(nor_test_context_t *test, uint8_t command)
{
    if (test->command_count < sizeof(test->commands)) {
        test->commands[test->command_count++] = command;
    }
}

static void nor_test_event_callback(void *context,
                                    mx25r6435_event_t event,
                                    node_status_t status,
                                    uint8_t status_register)
{
    nor_test_context_t *test = context;
    (void)status;
    (void)status_register;
    if (test->event_count < sizeof(test->events) / sizeof(test->events[0])) {
        test->events[test->event_count++] = event;
    }
}

static int nor_test_legacy_read(void *context,
                                uint32_t address,
                                uint8_t *data,
                                size_t length)
{
    nor_test_context_t *test = context;
    (void)address;
    (void)data;
    (void)length;
    ++test->legacy_callback_count;
    return -1;
}

static int nor_test_legacy_program(void *context,
                                   uint32_t address,
                                   const uint8_t *data,
                                   size_t length)
{
    return nor_test_legacy_read(context, address, (uint8_t *)data, length);
}

static int nor_test_legacy_erase(void *context, uint32_t address)
{
    return nor_test_legacy_read(context, address, NULL, 0u);
}

static int nor_test_spi_transfer(void *context,
                                 node_spi_id_t bus,
                                 const uint8_t *tx,
                                 uint8_t *rx,
                                 size_t length)
{
    nor_test_context_t *test = context;
    if (bus != NODE_SPI_1 || tx == NULL || rx == NULL || length == 0u ||
        test->fail_next_transfer) {
        test->fail_next_transfer = false;
        return -1;
    }
    ++test->transfer_count;
    memset(rx, 0, length);
    nor_test_record_command(test, tx[0]);
    switch (tx[0]) {
    case 0x9Fu:
        if (length >= 4u) {
            memcpy(&rx[1], test->jedec_id, sizeof(test->jedec_id));
        }
        break;
    case 0x05u:
        if (length >= 2u) {
            rx[1] = test->status_register;
            if (test->busy_status_reads != 0u) {
                --test->busy_status_reads;
                if (test->busy_status_reads == 0u) {
                    test->status_register &= (uint8_t)~1u;
                }
            } else {
                test->status_register &= (uint8_t)~1u;
            }
        }
        break;
    case 0x06u:
        test->status_register |= 1u << 1;
        break;
    case 0x02u:
        if (length >= 4u) {
            uint32_t address = ((uint32_t)tx[1] << 16u) |
                               ((uint32_t)tx[2] << 8u) | tx[3];
            size_t data_length = length - 4u;
            if (address < MX25R6435_TOTAL_BYTES &&
                data_length <= MX25R6435_TOTAL_BYTES - address) {
                memcpy(&test->memory[address], &tx[4], data_length);
                if (test->corrupt_next_program && data_length > 0u) {
                    size_t corrupt_offset =
                        data_length > sizeof(nor_record_header_t)
                            ? sizeof(nor_record_header_t)
                            : 0u;
                    test->memory[address + corrupt_offset] ^= 0x01u;
                    test->corrupt_next_program = false;
                }
                ++test->program_count;
            }
        }
        test->status_register &= (uint8_t)~(1u << 1);
        test->status_register |= 1u;
        test->busy_status_reads = 1u;
        break;
    case 0x20u:
        if (length >= 4u) {
            uint32_t address = ((uint32_t)tx[1] << 16u) |
                               ((uint32_t)tx[2] << 8u) | tx[3];
            ++test->erase_count;
            if (test->fail_erase_count != 0u) {
                --test->fail_erase_count;
                return -1;
            }
            if (test->erase_count <=
                sizeof(test->erased_addresses) /
                    sizeof(test->erased_addresses[0])) {
                test->erased_addresses[test->erase_count - 1u] = address;
            }
            if (address < MX25R6435_TOTAL_BYTES) {
                size_t erase_length = MX25R6435_SECTOR_BYTES;
                if (erase_length > MX25R6435_TOTAL_BYTES - address) {
                    erase_length = MX25R6435_TOTAL_BYTES - address;
                }
                memset(&test->memory[address], 0xFF, erase_length);
            }
        }
        test->status_register &= (uint8_t)~(1u << 1);
        test->status_register |= 1u;
        test->busy_status_reads = 1u;
        break;
    case 0x03u:
        if (length >= 4u) {
            uint32_t address = ((uint32_t)tx[1] << 16u) |
                               ((uint32_t)tx[2] << 8u) | tx[3];
            size_t data_length = length - 4u;
            if (address < MX25R6435_TOTAL_BYTES &&
                data_length <= MX25R6435_TOTAL_BYTES - address) {
                memcpy(&rx[4], &test->memory[address], data_length);
            }
        }
        break;
    case 0xABu:
    case 0xB9u:
        break;
    default:
        return -1;
    }
    return 0;
}

static void nor_test_init(nor_test_context_t *test)
{
    memset(test, 0, sizeof(*test));
    test->memory = nor_test_memory;
    memset(test->memory, 0xFF, MX25R6435_TOTAL_BYTES);
    test->jedec_id[0] = 0xC2u;
    test->jedec_id[1] = 0x28u;
    test->jedec_id[2] = 0x17u;
}

static uint32_t internal_test_millis(void *context)
{
    internal_test_context_t *test = context;
    return test->nor->now_ms;
}

static void internal_test_delay(void *context, uint32_t delay_ms)
{
    internal_test_context_t *test = context;
    test->nor->now_ms += delay_ms;
}

static int internal_test_program(void *context, uint32_t address,
                                 const uint8_t *data, size_t length)
{
    internal_test_context_t *test = context;
    if (data == NULL || address >= INTERNAL_TEST_MEMORY_BYTES ||
        length > INTERNAL_TEST_MEMORY_BYTES - address) {
        return -1;
    }
    memcpy(&test->memory[address], data, length);
    ++test->program_count;
    return 0;
}

static int internal_test_read(void *context, uint32_t address,
                              uint8_t *data, size_t length)
{
    internal_test_context_t *test = context;
    if (data == NULL || address >= INTERNAL_TEST_MEMORY_BYTES ||
        length > INTERNAL_TEST_MEMORY_BYTES - address) {
        return -1;
    }
    memcpy(data, &test->memory[address], length);
    return 0;
}

static int internal_test_erase(void *context, uint32_t address)
{
    internal_test_context_t *test = context;
    if (address >= INTERNAL_TEST_MEMORY_BYTES ||
        256u > INTERNAL_TEST_MEMORY_BYTES - address) {
        return -1;
    }
    ++test->erase_count;
    if (test->fail_erase_count != 0u) {
        --test->fail_erase_count;
        return -1;
    }
    memset(&test->memory[address], 0xFF, 256u);
    return 0;
}

static node_hal_t make_nor_test_hal(nor_test_context_t *test);

static bool nor_test_gpio_write(void *context,
                                node_signal_t signal,
                                bool level)
{
    (void)context;
    (void)signal;
    (void)level;
    return true;
}

static bool nor_test_gpio_read(void *context, node_signal_t signal)
{
    (void)context;
    /*
     * The NOR-focused fixture has no powered sensor rails. Report both
     * Power-Good inputs low so the power manager can prove its boot-time
     * all-off invariant without weakening the production contract.
     */
    if (signal == NODE_SIGNAL_SENSOR_1_PG ||
        signal == NODE_SIGNAL_SENSOR_2_PG) {
        return false;
    }
    return false;
}

static bool nor_test_prepare_power_down(void *context,
                                        node_power_domain_t domain)
{
    (void)context;
    (void)domain;
    return true;
}

static node_hal_t make_internal_test_hal(internal_test_context_t *test,
                                         nor_test_context_t *nor)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    test->nor = nor;
    hal.ctx = test;
    hal.millis = internal_test_millis;
    hal.delay_ms = internal_test_delay;
    hal.spi_transfer = nor_test_spi_transfer;
    hal.flash_program = internal_test_program;
    hal.flash_read = internal_test_read;
    hal.flash_erase_page = internal_test_erase;
    return hal;
}

static node_hal_t make_nor_test_hal(nor_test_context_t *test)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = test;
    hal.millis = nor_test_millis;
    hal.delay_ms = nor_test_delay;
    hal.gpio_write = nor_test_gpio_write;
    hal.gpio_read = nor_test_gpio_read;
    hal.prepare_power_down = nor_test_prepare_power_down;
    hal.spi_transfer = nor_test_spi_transfer;
    return hal;
}

static size_t nor_test_find_command(const nor_test_context_t *test,
                                    size_t start,
                                    uint8_t command)
{
    for (size_t index = start; index < test->command_count; ++index) {
        if (test->commands[index] == command) {
            return index;
        }
    }
    return SIZE_MAX;
}

static void test_mx25r6435_transaction_lifecycle(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);
    mx25r6435_t flash;
    assert(mx25r6435_init(&flash, &hal) == NODE_OK);
    assert(mx25r6435_set_event_callback(&flash, nor_test_event_callback,
                                        &context) == NODE_OK);
    assert(mx25r6435_probe(&flash) == NODE_OK);
    assert(mx25r6435_get_state(&flash) == MX25R6435_STATE_DEEP_POWER_DOWN);
    assert(context.event_count >= 2u);
    assert(context.events[0] == MX25R6435_EVENT_WAKE);
    assert(context.events[context.event_count - 1u] ==
           MX25R6435_EVENT_POWER_DOWN);

    size_t wake = nor_test_find_command(&context, 0u, 0xABu);
    size_t read_status = nor_test_find_command(&context, wake + 1u, 0x05u);
    size_t read_id = nor_test_find_command(&context, read_status + 1u, 0x9Fu);
    size_t power_down = nor_test_find_command(&context, read_id + 1u, 0xB9u);
    assert(wake != SIZE_MAX);
    assert(read_status != SIZE_MAX);
    assert(read_id != SIZE_MAX);
    assert(power_down != SIZE_MAX);
    assert(wake < read_status);
    assert(read_status < read_id);
    assert(read_id < power_down);

    context.command_count = 0u;
    uint8_t write_data[3] = {1u, 2u, 3u};
    assert(mx25r6435_program(&flash, 0x100u, write_data,
                             sizeof(write_data)) == NODE_OK);
    assert(mx25r6435_get_state(&flash) == MX25R6435_STATE_DEEP_POWER_DOWN);
    size_t program_wake = nor_test_find_command(&context, 0u, 0xABu);
    size_t write_enable = nor_test_find_command(&context, program_wake + 1u,
                                                0x06u);
    size_t page_program = nor_test_find_command(&context, write_enable + 1u,
                                                0x02u);
    size_t program_power_down = nor_test_find_command(&context, page_program + 1u,
                                                      0xB9u);
    assert(program_wake != SIZE_MAX);
    assert(write_enable != SIZE_MAX);
    assert(page_program != SIZE_MAX);
    assert(program_power_down != SIZE_MAX);
    assert(program_wake < write_enable);
    assert(write_enable < page_program);
    assert(page_program < program_power_down);
    assert(memcmp(&context.memory[0x100u], write_data, sizeof(write_data)) == 0);

    context.command_count = 0u;
    assert(mx25r6435_erase_sector(&flash, 0u) == NODE_OK);
    size_t erase_wake = nor_test_find_command(&context, 0u, 0xABu);
    size_t erase_enable = nor_test_find_command(&context, erase_wake + 1u,
                                                0x06u);
    size_t erase_command = nor_test_find_command(&context, erase_enable + 1u,
                                                 0x20u);
    size_t erase_power_down = nor_test_find_command(&context, erase_command + 1u,
                                                    0xB9u);
    assert(erase_wake != SIZE_MAX);
    assert(erase_enable != SIZE_MAX);
    assert(erase_command != SIZE_MAX);
    assert(erase_power_down != SIZE_MAX);
    assert(erase_wake < erase_enable);
    assert(erase_enable < erase_command);
    assert(erase_command < erase_power_down);

    context.command_count = 0u;
    context.event_count = 0u;
    context.fail_next_transfer = true;
    uint8_t read_data = 0u;
    assert(mx25r6435_read(&flash, 0u, &read_data, sizeof(read_data)) ==
           NODE_ERR_IO);
    assert(mx25r6435_get_state(&flash) ==
           MX25R6435_STATE_DEEP_POWER_DOWN);
    assert(context.command_count >= 1u);
    assert(context.commands[context.command_count - 1u] == 0xB9u);
    assert(context.events[context.event_count - 1u] ==
           MX25R6435_EVENT_POWER_DOWN);
}

static void test_nor_flash_uses_mx25r6435_backend(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);
    hal.nor_read = nor_test_legacy_read;
    hal.nor_program = nor_test_legacy_program;
    hal.nor_erase_sector = nor_test_legacy_erase;

    nor_flash_t flash;
    assert(nor_flash_init(&flash, &hal) == NODE_OK);

    uint8_t data[4] = {0u};
    assert(nor_flash_read(&flash, 0u, data, sizeof(data)) == NODE_OK);
    uint8_t payload[3] = {4u, 5u, 6u};
    assert(nor_flash_append(&flash, 1u, 7u, payload,
                            (uint16_t)sizeof(payload)) == NODE_OK);
    assert(flash.next_log_address ==
           flash.partitions[NOR_PART_LOG_A].start +
               flash.partitions[NOR_PART_LOG_A].record_size);
    assert(context.legacy_callback_count == 0u);
    assert(mx25r6435_get_state(&flash.device) ==
           MX25R6435_STATE_DEEP_POWER_DOWN);
}

static void test_flash_persistence_and_migration(void)
{
    nor_test_context_t nor_context;
    nor_test_init(&nor_context);
    node_hal_t nor_hal = make_nor_test_hal(&nor_context);
    nor_flash_t nor;
    assert(nor_flash_init(&nor, &nor_hal) == NODE_OK);
    assert(nor_flash_probe(&nor) == NODE_OK);

    internal_test_context_t internal_context;
    memset(&internal_context, 0, sizeof(internal_context));
    memset(internal_context.memory, 0xFF, sizeof(internal_context.memory));
    node_hal_t internal_hal = make_internal_test_hal(&internal_context,
                                                     &nor_context);
    internal_flash_log_t log;
    assert(internal_flash_log_init(&log, &internal_hal, 0u, 256u,
                                   sizeof(internal_context.memory)) == NODE_OK);

    uint8_t first_payload[] = {1u, 2u, 3u};
    uint8_t second_payload[] = {4u, 5u, 6u, 7u};
    assert(internal_flash_log_append(&log, 10u, 1700000000u,
                                     first_payload,
                                     sizeof(first_payload)) == NODE_OK);
    assert(internal_flash_log_append(&log, 11u, 1700000060u,
                                     second_payload,
                                     sizeof(second_payload)) == NODE_OK);
    uint32_t first_program_count = nor_context.program_count;
    assert(internal_flash_log_flush_to_nor(&log, &nor) == NODE_OK);
    assert(nor_context.program_count > first_program_count);
    size_t migrated_program_count = nor_context.program_count;
    assert(log.next_address == log.base_address);

    internal_test_context_t reboot_context;
    memset(&reboot_context, 0, sizeof(reboot_context));
    memset(reboot_context.memory, 0xFF, sizeof(reboot_context.memory));
    node_hal_t reboot_hal = make_internal_test_hal(&reboot_context,
                                                   &nor_context);
    internal_flash_log_t rebooted;
    assert(internal_flash_log_init(&rebooted, &reboot_hal, 0u, 256u,
                                   sizeof(reboot_context.memory)) == NODE_OK);
    assert(internal_flash_log_append(&rebooted, 10u, 1700000000u,
                                     first_payload,
                                     sizeof(first_payload)) == NODE_OK);
    assert(internal_flash_log_append(&rebooted, 11u, 1700000060u,
                                     second_payload,
                                     sizeof(second_payload)) == NODE_OK);
    uint32_t reboot_program_count_before =
        (uint32_t)nor_context.program_count;
    assert(internal_flash_log_flush_to_nor(&rebooted, &nor) == NODE_OK);
    assert(nor_context.program_count == reboot_program_count_before);
    (void)migrated_program_count;

    internal_test_context_t retry_context;
    memset(&retry_context, 0, sizeof(retry_context));
    memset(retry_context.memory, 0xFF, sizeof(retry_context.memory));
    node_hal_t retry_hal = make_internal_test_hal(&retry_context,
                                                  &nor_context);
    internal_flash_log_t retry_log;
    assert(internal_flash_log_init(&retry_log, &retry_hal, 0u, 256u,
                                   sizeof(retry_context.memory)) == NODE_OK);
    assert(internal_flash_log_append(&retry_log, 20u, 1700000200u,
                                     first_payload,
                                     sizeof(first_payload)) == NODE_OK);
    nor_context.program_count = 0u;
    retry_context.fail_erase_count = 1u;
    assert(internal_flash_log_flush_to_nor(&retry_log, &nor) == NODE_ERR_IO);
    assert(retry_log.clear_pending);
    size_t programs_after_failed_clear = nor_context.program_count;
    assert(internal_flash_log_flush_to_nor(&retry_log, &nor) == NODE_OK);
    assert(nor_context.program_count == programs_after_failed_clear);
    assert(!retry_log.clear_pending);
}

static void test_flash_migration_recovers_after_reset_before_clear(void)
{
    nor_test_context_t nor_context;
    nor_test_init(&nor_context);
    node_hal_t nor_hal = make_nor_test_hal(&nor_context);
    nor_flash_t nor;
    assert(nor_flash_init(&nor, &nor_hal) == NODE_OK);
    assert(nor_flash_probe(&nor) == NODE_OK);

    internal_test_context_t internal_context;
    memset(&internal_context, 0, sizeof(internal_context));
    memset(internal_context.memory, 0xFF, sizeof(internal_context.memory));
    node_hal_t internal_hal = make_internal_test_hal(&internal_context,
                                                     &nor_context);
    internal_flash_log_t log;
    assert(internal_flash_log_init(&log, &internal_hal, 0u, 256u,
                                   sizeof(internal_context.memory)) == NODE_OK);
    uint8_t payload[] = {0x10u, 0x20u, 0x30u};
    assert(internal_flash_log_append(&log, 7u, 1700000300u, payload,
                                     sizeof(payload)) == NODE_OK);

    /* NOR programming has completed, but the MCU resets before erase starts. */
    internal_context.fail_erase_count = 1u;
    assert(internal_flash_log_flush_to_nor(&log, &nor) == NODE_ERR_IO);
    assert(log.clear_pending);

    uint8_t later_normal_payload = 0x42u;
    assert(nor_flash_append(&nor, 8u, 1700000301u, &later_normal_payload,
                            sizeof(later_normal_payload)) == NODE_OK);

    internal_test_context_t reboot_context;
    memset(&reboot_context, 0, sizeof(reboot_context));
    memcpy(reboot_context.memory, internal_context.memory,
           sizeof(reboot_context.memory));
    node_hal_t reboot_internal_hal = make_internal_test_hal(&reboot_context,
                                                            &nor_context);
    internal_flash_log_t reboot_log;
    assert(internal_flash_log_init(&reboot_log, &reboot_internal_hal, 0u, 256u,
                                   sizeof(reboot_context.memory)) == NODE_OK);

    nor_flash_t reboot_nor;
    assert(nor_flash_init(&reboot_nor, &nor_hal) == NODE_OK);
    assert(nor_flash_probe(&reboot_nor) == NODE_OK);
    size_t programs_before_retry = nor_context.program_count;
    reboot_context.fail_erase_count = 0u;
    assert(internal_flash_log_flush_to_nor(&reboot_log, &reboot_nor) == NODE_OK);
    assert(nor_context.program_count == programs_before_retry);
    assert(reboot_log.next_address == reboot_log.base_address);
    assert(!reboot_log.clear_pending);
}

static void test_flash_migration_does_not_rescan_history_per_record(void)
{
    nor_test_context_t nor_context;
    nor_test_init(&nor_context);
    node_hal_t nor_hal = make_nor_test_hal(&nor_context);
    nor_flash_t nor;
    assert(nor_flash_init(&nor, &nor_hal) == NODE_OK);
    assert(nor_flash_probe(&nor) == NODE_OK);

    uint8_t history_payload = 0x5Au;
    for (uint32_t index = 0u; index < 64u; ++index) {
        assert(nor_flash_append(&nor, 1u, index, &history_payload,
                                sizeof(history_payload)) == NODE_OK);
    }

    internal_test_context_t internal_context;
    memset(&internal_context, 0, sizeof(internal_context));
    memset(internal_context.memory, 0xFF, sizeof(internal_context.memory));
    node_hal_t internal_hal = make_internal_test_hal(&internal_context,
                                                     &nor_context);
    internal_flash_log_t log;
    assert(internal_flash_log_init(&log, &internal_hal, 0u, 256u, 768u) ==
           NODE_OK);
    for (uint32_t index = 0u; index < 3u; ++index) {
        uint8_t payload = (uint8_t)(0xA0u + index);
        assert(internal_flash_log_append(&log, 2u, 100u + index, &payload,
                                         sizeof(payload)) == NODE_OK);
    }

    uint32_t start_ms = nor_context.now_ms;
    size_t start_transfers = nor_context.transfer_count;
    assert(internal_flash_log_flush_to_nor(&log, &nor) == NODE_OK);

    /* Lookup work must remain bounded by the batch, not NOR history depth. */
    assert(nor_context.now_ms - start_ms <= 16u);
    assert(nor_context.transfer_count - start_transfers <= 80u);
}

static void test_nor_migration_requires_valid_payload(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);
    nor_flash_t flash;
    assert(nor_flash_init(&flash, &hal) == NODE_OK);
    assert(nor_flash_probe(&flash) == NODE_OK);

    uint8_t payload[] = {0x44u, 0x55u};
    assert(nor_flash_append_from_internal(&flash, 9u, 12u, 1700000400u,
                                          payload, sizeof(payload)) == NODE_OK);
    context.memory[flash.partitions[NOR_PART_LOG_A].start +
                   sizeof(nor_record_header_t)] ^= 0x01u;

    nor_record_header_t record;
    bool found = true;
    assert(nor_flash_find_latest_internal_record(&flash, &record, &found) ==
           NODE_OK);
    assert(!found);
}

static void test_nor_log_cursor_skips_invalid_slots_across_ab(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);
    nor_flash_t flash;
    assert(nor_flash_init(&flash, &hal) == NODE_OK);
    assert(nor_flash_probe(&flash) == NODE_OK);

    uint8_t first = 0x10u;
    uint8_t damaged = 0x11u;
    uint8_t third = 0x12u;
    assert(nor_flash_append(&flash, 1u, 100u, &first, sizeof(first)) ==
           NODE_OK);
    assert(nor_flash_append(&flash, 2u, 101u, &damaged, sizeof(damaged)) ==
           NODE_OK);
    assert(nor_flash_append(&flash, 3u, 102u, &third, sizeof(third)) ==
           NODE_OK);

    const uint32_t record_size =
        flash.partitions[NOR_PART_LOG_A].record_size;
    context.memory[flash.partitions[NOR_PART_LOG_A].start + record_size +
                   sizeof(nor_record_header_t)] ^= 0x01u;

    /* Leave an erased hole and a partially written slot in partition B. */
    flash.active_log_partition = NOR_PART_LOG_B;
    flash.next_log_address = flash.partitions[NOR_PART_LOG_B].start +
                             record_size;
    flash.next_log_sequence = 3u;
    uint8_t fourth = 0x13u;
    assert(nor_flash_append(&flash, 4u, 103u, &fourth, sizeof(fourth)) ==
           NODE_OK);
    context.memory[flash.partitions[NOR_PART_LOG_B].start +
                   2u * record_size] = 0u;
    flash.next_log_address = flash.partitions[NOR_PART_LOG_B].start +
                             3u * record_size;
    flash.next_log_sequence = 4u;
    uint8_t fifth = 0x14u;
    assert(nor_flash_append(&flash, 5u, 104u, &fifth, sizeof(fifth)) ==
           NODE_OK);

    nor_record_header_t header;
    uint8_t payload[4] = {0u};
    uint32_t next_cursor = UINT32_MAX;
    bool end_of_log = false;
    assert(nor_flash_read_log_cursor(&flash, 0u, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_OK);
    assert(!end_of_log);
    assert(next_cursor == 1u);
    assert(header.sequence == 0u);
    assert(payload[0] == first);

    assert(nor_flash_read_log_cursor(&flash, 1u, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_OK);
    assert(!end_of_log);
    assert(next_cursor == 2u);
    assert(header.sequence == 2u);
    assert(payload[0] == third);

    assert(nor_flash_read_log_cursor(&flash, 2u, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_OK);
    assert(!end_of_log);
    assert(next_cursor == 3u);
    assert(header.sequence == 3u);
    assert(payload[0] == fourth);

    assert(nor_flash_read_log_cursor(&flash, 3u, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_OK);
    assert(!end_of_log);
    assert(next_cursor == 4u);
    assert(header.sequence == 4u);
    assert(payload[0] == fifth);

    assert(nor_flash_read_log_cursor(&flash, 4u, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_OK);
    assert(end_of_log);
    assert(next_cursor == 4u);
    assert(header.magic == 0u);

    assert(nor_flash_read_log_cursor(&flash, UINT32_MAX, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_OK);
    assert(end_of_log);
    assert(next_cursor == UINT32_MAX);

    flash.active_log_partition = NOR_PART_METADATA;
    assert(nor_flash_read_log_cursor(&flash, 0u, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_ERR_STATE);
}

static void test_nor_log_cursor_empty_and_payload_bounds(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);
    nor_flash_t flash;
    assert(nor_flash_init(&flash, &hal) == NODE_OK);
    assert(nor_flash_probe(&flash) == NODE_OK);

    nor_record_header_t header;
    memset(&header, 0xA5, sizeof(header));
    uint8_t payload[1] = {0u};
    uint32_t next_cursor = UINT32_MAX;
    bool end_of_log = false;
    size_t transfer_count_after_probe = context.transfer_count;
    assert(nor_flash_read_log_cursor(&flash, 0u, &header, payload, 0u,
                                     &next_cursor, &end_of_log) == NODE_OK);
    assert(end_of_log);
    assert(next_cursor == 0u);
    assert(header.magic == 0u);
    assert(context.transfer_count == transfer_count_after_probe);

    uint8_t record[2] = {0x21u, 0x22u};
    assert(nor_flash_append(&flash, 9u, 200u, record, sizeof(record)) ==
           NODE_OK);
    assert(nor_flash_read_log_cursor(&flash, 0u, &header, payload,
                                     sizeof(payload), &next_cursor,
                                     &end_of_log) == NODE_ERR_INVALID);
}

static void test_nor_config_low_write_policy(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);
    nor_flash_t flash;
    node_config_t config;
    bool loaded = false;
    node_config_set_defaults(&config);
    assert(nor_flash_init(&flash, &hal) == NODE_OK);
    assert(nor_flash_probe(&flash) == NODE_OK);
    assert(nor_flash_load_config(&flash, &config, &loaded) ==
           NODE_ERR_NOT_FOUND);
    size_t erase_count_before = context.erase_count;
    assert(nor_flash_save_config(&flash, &config) == NODE_OK);
    size_t erase_count_after_first_save = context.erase_count;
    assert(erase_count_after_first_save > erase_count_before);
    assert(nor_flash_save_config(&flash, &config) == NODE_OK);
    assert(context.erase_count == erase_count_after_first_save);

    node_config_t changed = config;
    changed.report_interval_s += 1u;
    assert(nor_flash_save_config(&flash, &changed) == NODE_OK);
    assert(context.erase_count > erase_count_after_first_save);
}

static void test_nor_append_verifies_programmed_record(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);
    nor_flash_t flash;
    assert(nor_flash_init(&flash, &hal) == NODE_OK);
    assert(nor_flash_probe(&flash) == NODE_OK);

    const nor_partition_t *partition =
        nor_flash_get_partition(&flash, NOR_PART_LOG_A);
    assert(partition != NULL);
    uint8_t payload = 0xA5u;
    context.corrupt_next_program = true;

    assert(nor_flash_append(&flash, 21u, 1234u, &payload, sizeof(payload)) ==
           NODE_ERR_CRC);
    assert(flash.next_log_address ==
           partition->start + partition->record_size);
    assert(flash.next_log_sequence == 1u);

    context.corrupt_next_program = false;
    assert(nor_flash_append(&flash, 22u, 1235u, &payload, sizeof(payload)) ==
           NODE_OK);
    assert(flash.next_log_address ==
           partition->start + 2u * partition->record_size);
    assert(flash.next_log_sequence == 2u);

    nor_flash_t rebooted;
    assert(nor_flash_init(&rebooted, &hal) == NODE_OK);
    assert(nor_flash_probe(&rebooted) == NODE_OK);
    assert(rebooted.active_log_partition == NOR_PART_LOG_A);
    assert(rebooted.next_log_address ==
           partition->start + 2u * partition->record_size);
    assert(rebooted.next_log_sequence == 2u);

    nor_test_context_t failed_context;
    nor_test_init(&failed_context);
    node_hal_t failed_hal = make_nor_test_hal(&failed_context);
    nor_flash_t failed_flash;
    assert(nor_flash_init(&failed_flash, &failed_hal) == NODE_OK);
    const nor_partition_t *failed_partition =
        nor_flash_get_partition(&failed_flash, NOR_PART_LOG_A);
    assert(failed_partition != NULL);
    failed_context.fail_next_transfer = true;
    assert(nor_flash_append(&failed_flash, 23u, 1236u, &payload,
                            sizeof(payload)) == NODE_ERR_IO);
    assert(failed_flash.next_log_address == failed_partition->start);
    assert(failed_flash.next_log_sequence == 0u);
    assert(!failed_flash.log_append_blocked);
    assert(nor_flash_append(&failed_flash, 24u, 1237u, &payload,
                            sizeof(payload)) == NODE_OK);

    nor_flash_t failed_reboot;
    assert(nor_flash_init(&failed_reboot, &failed_hal) == NODE_OK);
    assert(nor_flash_probe(&failed_reboot) == NODE_OK);
    assert(failed_reboot.next_log_address ==
           failed_partition->start + failed_partition->record_size);
    assert(failed_reboot.next_log_sequence == 1u);
}

static void test_internal_sequence_wrap(void)
{
    internal_test_context_t internal_context;
    memset(&internal_context, 0, sizeof(internal_context));
    memset(internal_context.memory, 0xFF, sizeof(internal_context.memory));
    nor_test_context_t nor_context;
    nor_test_init(&nor_context);
    node_hal_t hal = make_internal_test_hal(&internal_context,
                                            &nor_context);
    internal_flash_record_header_t first = {
        .magic = INTERNAL_FLASH_RECORD_MAGIC,
        .type = 1u,
        .length = 1u,
        .sequence = UINT32_MAX,
        .timestamp_or_sequence = 9u,
        .crc = node_crc16((const uint8_t[]){0xAAu}, 1u),
        .reserved = 0xFFFFu
    };
    uint8_t raw[INTERNAL_FLASH_RECORD_BYTES];
    memset(raw, 0xFF, sizeof(raw));
    memcpy(raw, &first, sizeof(first));
    raw[sizeof(first)] = 0xAAu;
    assert(internal_test_program(&internal_context, 0u, raw,
                                 sizeof(raw)) == 0);

    internal_flash_log_t log;
    assert(internal_flash_log_init(&log, &hal, 0u, 256u,
                                   sizeof(internal_context.memory)) == NODE_OK);
    assert(log.next_sequence == 0u);
    uint8_t payload = 0xBBu;
    assert(internal_flash_log_append(&log, 2u, 10u, &payload, 1u) == NODE_OK);
    assert(log.next_sequence == 1u);
}

static uint32_t test_millis(void *context)
{
    return ((test_hal_context_t *)context)->now_ms;
}

static void test_delay(void *context, uint32_t delay_ms)
{
    test_hal_context_t *test = context;
    test->now_ms += delay_ms;
    ++test->delay_count;
}

static void test_enter_stop(void *context, uint32_t sleep_ms)
{
    test_hal_context_t *test = context;
    ++test->enter_stop_count;
    test->last_sleep_ms = sleep_ms;
}

static bool test_gpio_write(void *context, node_signal_t signal, bool level)
{
    test_hal_context_t *test = context;
    if (level && signal == NODE_SIGNAL_SENSOR_2_EN) {
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
    } else if (level && signal == NODE_SIGNAL_SENSOR_3_EN) {
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
    } else if (level && signal == NODE_SIGNAL_SENSOR_1_EN) {
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
    }
    if (!level && signal == NODE_SIGNAL_SENSOR_2_EN) {
        assert(test->power_down_prepared[NODE_DOMAIN_SENSOR_2]);
        assert(test->power_down_high_z[NODE_DOMAIN_SENSOR_2]);
    } else if (!level && signal == NODE_SIGNAL_SENSOR_3_EN) {
        assert(test->power_down_prepared[NODE_DOMAIN_SENSOR_3]);
        assert(test->power_down_high_z[NODE_DOMAIN_SENSOR_3]);
    } else if (!level && signal == NODE_SIGNAL_SENSOR_1_EN) {
        assert(test->power_down_prepared[NODE_DOMAIN_SENSOR_1]);
        assert(test->power_down_high_z[NODE_DOMAIN_SENSOR_1]);
    }
    if (test->write_count < sizeof(test->writes) / sizeof(test->writes[0])) {
        test->writes[test->write_count] = signal;
        test->write_levels[test->write_count] = level;
        ++test->write_count;
    }
    if (test->gpio_write_fail && signal == test->gpio_write_fail_signal) {
        return false;
    }
    if (signal < NODE_SIGNAL_COUNT) {
        test->gpio_level[signal] = level;
    }
    if (level && signal == NODE_SIGNAL_SENSOR_2_EN) {
        test->power_down_high_z[NODE_DOMAIN_SENSOR_2] = false;
        test->rail_on[NODE_DOMAIN_SENSOR_2] = true;
        test->last_sensor_2_power_on_ms = test->now_ms;
    } else if (level && signal == NODE_SIGNAL_SENSOR_3_EN) {
        test->power_down_high_z[NODE_DOMAIN_SENSOR_3] = false;
        test->rail_on[NODE_DOMAIN_SENSOR_3] = true;
        test->last_sensor_3_power_on_ms = test->now_ms;
    } else if (level && signal == NODE_SIGNAL_SENSOR_1_EN) {
        test->power_down_high_z[NODE_DOMAIN_SENSOR_1] = false;
        test->rail_on[NODE_DOMAIN_SENSOR_1] = true;
        test->last_sensor_1_power_on_ms = test->now_ms;
    } else if (!level && signal == NODE_SIGNAL_SENSOR_2_EN) {
        test->rail_on[NODE_DOMAIN_SENSOR_2] = false;
    } else if (!level && signal == NODE_SIGNAL_SENSOR_3_EN) {
        test->rail_on[NODE_DOMAIN_SENSOR_3] = false;
    } else if (!level && signal == NODE_SIGNAL_SENSOR_1_EN) {
        test->rail_on[NODE_DOMAIN_SENSOR_1] = false;
        test->last_sensor_1_power_off_ms = test->now_ms;
    }
    return true;
}

static bool test_gpio_read(void *context, node_signal_t signal)
{
    test_hal_context_t *test = context;
    if (signal == NODE_SIGNAL_SENSOR_1_PG ||
        signal == NODE_SIGNAL_SENSOR_2_PG ||
        signal == NODE_SIGNAL_SENSOR_3_PG) {
        node_power_domain_t domain =
            signal == NODE_SIGNAL_SENSOR_1_PG
                ? NODE_DOMAIN_SENSOR_1
                : signal == NODE_SIGNAL_SENSOR_2_PG
                      ? NODE_DOMAIN_SENSOR_2
                      : NODE_DOMAIN_SENSOR_3;
        return test->floating_power_good ||
               (test->rail_on[domain] && test->power_good);
    }
    return test->gpio_level[signal];
}

static bool test_system_power_present(void *context)
{
    return ((test_hal_context_t *)context)->system_power_available;
}

static bool test_prepare_power_down(void *context,
                                    node_power_domain_t domain)
{
    test_hal_context_t *test = context;
    assert(domain < NODE_DOMAIN_COUNT);
    size_t call_number = ++test->power_down_prepare_call_count;
    bool fail_this_call =
        test->power_down_prepare_fail ||
        (test->power_down_prepare_fail_call != 0u &&
         call_number == test->power_down_prepare_fail_call);
    test->power_down_prepared[domain] = true;
    if (!fail_this_call) {
        test->power_down_high_z[domain] = true;
    }
    if (test->power_down_prepare_count <
        sizeof(test->power_down_prepare_order) /
            sizeof(test->power_down_prepare_order[0])) {
        test->power_down_prepare_order[test->power_down_prepare_count++] =
            domain;
    }
    return !fail_this_call;
}

static int test_i2c_probe(void *context, node_i2c_id_t bus, uint8_t address)
{
    test_hal_context_t *test = context;
    if (test->bmp585_present && bus == NODE_I2C_1 &&
        address == test->bmp585_address) {
        return 0;
    }
    if (test->sht40_present && bus == NODE_I2C_1 &&
        address == SHT40_I2C_ADDRESS) {
        return 0;
    }
    if (test->sps30_present && bus == NODE_I2C_2 &&
        address == SPS30_I2C_ADDRESS) {
        assert(test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
        if ((uint32_t)(test->now_ms - test->last_sensor_2_power_on_ms) <
            SPS30_POWER_ON_SETTLE_MS) {
            return -1;
        }
        return 0;
    }
    if (test->sdp33_present && bus == NODE_I2C_2 &&
        address == SDP33_I2C_ADDRESS) {
        assert(test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
        if ((uint32_t)(test->now_ms - test->last_sensor_3_power_on_ms) <
            SDP33_POWER_ON_SETTLE_MS) {
            return -1;
        }
        return 0;
    }
    return -1;
}

static int test_i2c_write(void *context, node_i2c_id_t bus, uint8_t address,
                          const uint8_t *data, size_t length)
{
    test_hal_context_t *test = context;
    if (bus == NODE_I2C_1 && address == 0x40) {
        return mock_ina_write(context, bus, address, data, length);
    }
    if (data == NULL || length == 0u) {
        return -1;
    }

    if (test->bmp585_present && bus == NODE_I2C_1 &&
        address == test->bmp585_address) {
        uint8_t reg = data[0];
        for (size_t index = 1u; index < length; ++index) {
            test->bmp585_regs[(uint8_t)(reg + index - 1u)] = data[index];
        }
        if (reg == BMP5_REG_ODR_CONFIG && length > 1u &&
            (data[1] & BMP5_POWERMODE_MSK) == BMP5_POWERMODE_FORCED) {
            ++test->bmp585_forced_count;
        }
        return 0;
    }
    if (test->sht40_present && bus == NODE_I2C_1 &&
        address == SHT40_I2C_ADDRESS && length == 1u) {
        test->sht40_last_command = data[0];
        ++test->sht40_write_count;
        return 0;
    }
    if ((test->sps30_present && bus == NODE_I2C_2 &&
         address == SPS30_I2C_ADDRESS) ||
        (test->sdp33_present && bus == NODE_I2C_2 &&
         address == SDP33_I2C_ADDRESS)) {
        bool is_stop_command =
            (address == SPS30_I2C_ADDRESS && length == 2u &&
             data[0] == 0x01u && data[1] == 0x04u) ||
            (address == SDP33_I2C_ADDRESS && length == 2u &&
             data[0] == 0x3Fu && data[1] == 0xF9u);
        if (is_stop_command) {
            unsigned *attempts = address == SPS30_I2C_ADDRESS
                                     ? &test->sps30_stop_attempts
                                     : &test->sdp33_stop_attempts;
            unsigned *nacks_remaining = address == SPS30_I2C_ADDRESS
                                            ? &test->sps30_stop_nacks_remaining
                                            : &test->sdp33_stop_nacks_remaining;
            node_signal_t isolate = address == SPS30_I2C_ADDRESS
                                        ? NODE_SIGNAL_SENSOR_2_BUS_ISO
                                        : NODE_SIGNAL_SENSOR_3_BUS_ISO;
            assert(!test->gpio_level[isolate]);
            ++*attempts;
            if (*nacks_remaining > 0u) {
                --*nacks_remaining;
                return -1;
            }
        }
        if (address == SPS30_I2C_ADDRESS) {
            assert(test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
            assert(!test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
            assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
        } else {
            assert(test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
            assert(!test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
            assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
        }
        ++test->sensor_i2c_write_count;
        return 0;
    }
    return -1;
}

static uint8_t test_crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0xFFu;
    for (size_t index = 0u; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x80u) != 0u
                      ? (uint8_t)((crc << 1u) ^ 0x31u)
                      : (uint8_t)(crc << 1u);
        }
    }
    return crc;
}

static void set_sdp33_response(uint8_t *response, size_t length);

static int test_i2c_read(void *context, node_i2c_id_t bus, uint8_t address,
                         uint8_t *data, size_t length)
{
    test_hal_context_t *test = context;
    if (test == NULL || data == NULL) {
        return -1;
    }

    if (test->sdp33_present && bus == NODE_I2C_2 &&
        address == SDP33_I2C_ADDRESS && length == 9u) {
        assert(test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
        assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
        ++test->sensor_i2c_read_count;
        set_sdp33_response(data, length);
        return 0;
    }

    if (!test->sht40_present || bus != NODE_I2C_1 ||
        address != SHT40_I2C_ADDRESS || length != 6u) {
        return -1;
    }
    memcpy(data, test->sht40_response, length);
    ++test->sht40_read_count;
    return 0;
}

static void set_sht40_response(test_hal_context_t *test,
                               uint16_t temperature_raw,
                               uint16_t humidity_raw)
{
    assert(test != NULL);
    test->sht40_response[0] = (uint8_t)(temperature_raw >> 8u);
    test->sht40_response[1] = (uint8_t)temperature_raw;
    test->sht40_response[2] = test_crc8(test->sht40_response, 2u);
    test->sht40_response[3] = (uint8_t)(humidity_raw >> 8u);
    test->sht40_response[4] = (uint8_t)humidity_raw;
    test->sht40_response[5] = test_crc8(&test->sht40_response[3], 2u);
}

static uint16_t test_modbus_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    for (size_t index = 0u; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 1u) != 0u
                      ? (uint16_t)((crc >> 1u) ^ 0xA001u)
                      : (uint16_t)(crc >> 1u);
        }
    }
    return crc;
}

static void set_sdp33_response(uint8_t *response, size_t length)
{
    assert(response != NULL);
    assert(length >= 9u);
    memset(response, 0, length);
    response[0] = 0x17u;
    response[1] = 0x70u; /* 6000 / 60 = 100 Pa */
    response[2] = test_crc8(response, 2u);
    response[3] = 0x13u;
    response[4] = 0x88u; /* 5000 / 200 = 25 C */
    response[5] = test_crc8(&response[3], 2u);
    response[6] = 0x00u;
    response[7] = 0x3Cu; /* SDP33 pressure scale factor */
    response[8] = test_crc8(&response[6], 2u);
}

static int test_i2c_write_read(void *context, node_i2c_id_t bus,
                               uint8_t address, const uint8_t *tx,
                               size_t tx_length, uint8_t *rx, size_t rx_length)
{
    test_hal_context_t *test = context;
    if (bus == NODE_I2C_1 && address == 0x40) {
        return mock_ina_read(context, bus, address, tx, tx_length, rx, rx_length);
    }
    if (tx == NULL || rx == NULL) {
        return -1;
    }

    if (test->bmp585_present && bus == NODE_I2C_1 &&
        address == test->bmp585_address && tx_length == 1u) {
        memcpy(rx, &test->bmp585_regs[tx[0]], rx_length);
        return 0;
    }
    return -1;
}

static int test_read_environment(void *context,
                                 int32_t *temperature_centi_c,
                                 int32_t *humidity_centi_pct,
                                 int32_t *pressure_pa)
{
    test_hal_context_t *test = context;
    ++test->environment_read_count;
    if (temperature_centi_c != NULL) {
        *temperature_centi_c = test->environment_temperature_centi_c;
    }
    if (humidity_centi_pct != NULL) {
        *humidity_centi_pct = test->environment_humidity_centi_pct;
    }
    if (pressure_pa != NULL) {
        *pressure_pa = test->environment_pressure_pa;
    }
    assert(!test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
    assert(!test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
    assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
    return 0;
}

static int test_rs485_transfer(void *context, node_uart_id_t port,
                               const uint8_t *tx, size_t tx_length,
                               uint8_t *rx, size_t rx_capacity,
                               size_t *rx_length, uint32_t timeout_ms)
{
    test_hal_context_t *test = context;
    (void)timeout_ms;
    const size_t response_length = 5u + WS302_MODBUS_REGISTER_COUNT * 2u;
    if (port != NODE_UART_WS302 || tx == NULL || tx_length != 8u ||
        rx == NULL || rx_length == NULL || rx_capacity < response_length) {
        return -1;
    }
    assert(test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
    assert(!test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
    assert(!test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);

    memset(rx, 0, response_length);
    rx[0] = WS302_MODBUS_ADDRESS;
    rx[1] = 0x03u;
    rx[2] = (uint8_t)(WS302_MODBUS_REGISTER_COUNT * 2u);
    rx[3u + 0u] = 0x00u;
    rx[3u + 1u] = 0x02u; /* relative direction valid */
    uint16_t direction = test->ws302_transfer_count <
                                 test->ws302_zero_response_count
                             ? 0u
                             : 123u;
    rx[3u + 2u] = (uint8_t)(direction >> 8u);
    rx[3u + 3u] = (uint8_t)direction;
    uint16_t crc = test_modbus_crc16(rx, response_length - 2u);
    rx[response_length - 2u] = (uint8_t)crc;
    rx[response_length - 1u] = (uint8_t)(crc >> 8u);
    *rx_length = response_length;
    test->ws302_transfer_ms = test->now_ms;
    ++test->ws302_transfer_count;
    return 0;
}

static int test_uart_transfer(void *context, node_uart_id_t port,
                              const uint8_t *tx, size_t tx_length,
                              uint8_t *rx, size_t rx_capacity,
                              size_t *rx_length, uint32_t timeout_ms)
{
    test_hal_context_t *test = context;
    (void)timeout_ms;
    const size_t response_length = 5u + HUASHENKE_MODBUS_REGISTER_COUNT * 2u;
    if (port != NODE_UART_SENSOR_2 || tx == NULL || tx_length != 8u ||
        rx == NULL || rx_length == NULL || rx_capacity < response_length) {
        return -1;
    }
    if (test->gas_transfer_fail) {
        return -1;
    }
    assert(test->gpio_level[NODE_SIGNAL_SENSOR_2_EN]);
    assert(!test->gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
    assert(!test->gpio_level[NODE_SIGNAL_SENSOR_1_EN]);
    assert(!test->gpio_level[NODE_SIGNAL_SPST_4_INH]);

    uint8_t selected_channel =
        (uint8_t)((test->gpio_level[NODE_SIGNAL_SPST_A] ? 2u : 0u) |
                  (test->gpio_level[NODE_SIGNAL_SPST_B] ? 1u : 0u));
    if (test->gas_channel_filter_enabled &&
        !test->gas_channel_present[selected_channel]) {
        return -1;
    }

    uint16_t registers[HUASHENKE_MODBUS_REGISTER_COUNT] = {0};
    /*
     * Register 0 uses the manual's packed format: unit 0 (ppm) and decimal
     * code 0x8 (two decimal places). Keep the status and gas type in their
     * actual register positions so the integration test exercises decoding,
     * not just frame length and CRC validation.
     */
    registers[0] = 0x0800u;
    registers[1] = 12u;
    registers[5] = HUASHENKE_STATUS_NORMAL;
    uint8_t gas_type = test->gas_response_type_by_channel[selected_channel] != 0u
                           ? test->gas_response_type_by_channel[selected_channel]
                           : test->gas_response_type != 0u
                                 ? test->gas_response_type
                                 : HUASHENKE_GAS_TYPE_CO;
    registers[8] = (uint16_t)(gas_type << 8u);
    memset(rx, 0, response_length);
    rx[0] = HUASHENKE_MODBUS_ADDRESS;
    rx[1] = HUASHENKE_MODBUS_FUNCTION_READ_HOLDING;
    rx[2] = HUASHENKE_MODBUS_REGISTER_COUNT * 2u;
    for (size_t index = 0u; index < HUASHENKE_MODBUS_REGISTER_COUNT; ++index) {
        rx[3u + index * 2u] = (uint8_t)(registers[index] >> 8u);
        rx[4u + index * 2u] = (uint8_t)registers[index];
    }
    uint16_t crc = test_modbus_crc16(rx, response_length - 2u);
    rx[response_length - 2u] = (uint8_t)crc;
    rx[response_length - 1u] = (uint8_t)(crc >> 8u);
    *rx_length = response_length;
    size_t transfer_index = test->gas_transfer_count;
    if (transfer_index < HUASHENKE_CHANNEL_COUNT) {
        test->gas_power_on_before_transfer[transfer_index] =
            test->last_sensor_2_power_on_ms;
        test->gas_transfer_ms[transfer_index] = test->now_ms;
        test->gas_transfer_channel[transfer_index] = selected_channel;
    }
    ++test->gas_transfer_count;
    return 0;
}

static int test_uart_configure(void *context,
                               node_uart_id_t port,
                               const node_uart_config_t *config)
{
    test_hal_context_t *test = context;
    if (config == NULL ||
        (port != NODE_UART_WS302 && port != NODE_UART_SENSOR_2)) {
        return -1;
    }
    test->last_uart_port = port;
    test->last_uart_config = *config;
    ++test->uart_configure_count;
    return 0;
}

static int test_debug_write(void *context, const uint8_t *data, size_t length)
{
    test_hal_context_t *test = context;
    if (test->debug_write_fail) {
        return -1;
    }
    if (data == NULL || length > sizeof(test->debug_tx) - test->debug_tx_length) {
        return -1;
    }
    memcpy(&test->debug_tx[test->debug_tx_length], data, length);
    test->debug_tx_length += length;
    return (int)length;
}

static int test_debug_read(void *context, uint8_t *data, size_t capacity,
                           size_t *length)
{
    test_hal_context_t *test = context;
    if (data == NULL || length == NULL) {
        return -1;
    }
    *length = 0u;
    if (test->debug_rx_offset >= test->debug_rx_length || capacity == 0u) {
        return 0;
    }

    size_t available = test->debug_rx_length - test->debug_rx_offset;
    size_t chunk = available < capacity ? available : capacity;
    if (test->debug_rx_chunk_limit != 0u &&
        chunk > test->debug_rx_chunk_limit) {
        chunk = test->debug_rx_chunk_limit;
    }
    memcpy(data, &test->debug_rx[test->debug_rx_offset], chunk);
    test->debug_rx_offset += chunk;
    *length = chunk;
    return 0;
}

static void queue_debug_bytes(test_hal_context_t *test,
                              const uint8_t *data,
                              size_t length)
{
    assert(data != NULL);
    assert(length <= sizeof(test->debug_rx) - test->debug_rx_length);
    memcpy(&test->debug_rx[test->debug_rx_length], data, length);
    test->debug_rx_length += length;
}

static int test_lorawan_join(void *context, uint32_t timeout_ms)
{
    (void)context;
    (void)timeout_ms;
    return 0;
}

static int test_lorawan_send(void *context,
                             const uint8_t *data,
                             size_t length,
                             bool confirmed,
                             uint32_t ack_timeout_ms)
{
    test_hal_context_t *test = context;
    if (data == NULL || length > sizeof(test->lorawan_tx)) {
        return -1;
    }
    memcpy(test->lorawan_tx, data, length);
    test->lorawan_tx_length = length;
    if (test->lorawan_tx_fragment_count <
        NODE_LORAWAN_FRAGMENT_MAX_COUNT) {
        size_t fragment_index = test->lorawan_tx_fragment_count++;
        assert(length <= NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES);
        memcpy(test->lorawan_tx_fragments[fragment_index], data, length);
        test->lorawan_tx_fragment_lengths[fragment_index] = length;
        test->lorawan_tx_fragment_confirmed[fragment_index] = confirmed;
    }
    test->last_lorawan_confirmed = confirmed;
    test->last_lorawan_ack_timeout_ms = ack_timeout_ms;
    ++test->lorawan_send_count;
    return (int)length;
}

static int test_lorawan_receive(void *context,
                                uint8_t *data,
                                size_t capacity,
                                size_t *length)
{
    test_hal_context_t *test = context;
    if (data == NULL || length == NULL) {
        return -1;
    }
    *length = 0u;
    if (test->lorawan_rx_offset >= test->lorawan_rx_length ||
        capacity == 0u) {
        return 0;
    }

    size_t available = test->lorawan_rx_length - test->lorawan_rx_offset;
    size_t count = available < capacity ? available : capacity;
    memcpy(data, &test->lorawan_rx[test->lorawan_rx_offset], count);
    test->lorawan_rx_offset += count;
    *length = count;
    return 0;
}

static int test_lorawan_send_port(void *context,
                                  uint8_t port,
                                  const uint8_t *data,
                                  size_t length,
                                  bool confirmed,
    uint32_t ack_timeout_ms)
{
    test_hal_context_t *test = context;
    if (test == NULL || data == NULL || length > sizeof(test->lorawan_port_tx)) {
        return -1;
    }
    memcpy(test->lorawan_port_tx, data, length);
    test->lorawan_port_tx_length = length;
    test->lorawan_port = port;
    test->last_lorawan_port_confirmed = confirmed;
    test->last_lorawan_port_ack_timeout_ms = ack_timeout_ms;
    ++test->lorawan_port_send_count;
    /* HAL LoRaWAN send callbacks use zero for success, matching the board
     * adapter and the legacy send callback contract. */
    return 0;
}

static lorawan_proxy_context_t *lorawan_proxy(void *context)
{
    lorawan_proxy_context_t *proxy = context;
    if (proxy == NULL || proxy->magic != LORAWAN_PROXY_MAGIC ||
        proxy->base == NULL) {
        return NULL;
    }
    return proxy;
}

static int proxy_lorawan_join(void *context, uint32_t timeout_ms)
{
    lorawan_proxy_context_t *proxy = lorawan_proxy(context);
    if (proxy == NULL) {
        return -1;
    }
    ++proxy->join_count;
    return test_lorawan_join(proxy->base, timeout_ms);
}

static int proxy_lorawan_send(void *context,
                              const uint8_t *data,
                              size_t length,
                              bool confirmed,
                              uint32_t ack_timeout_ms)
{
    lorawan_proxy_context_t *proxy = lorawan_proxy(context);
    if (proxy == NULL) {
        return -1;
    }
    ++proxy->send_count;
    return test_lorawan_send(proxy->base, data, length, confirmed,
                             ack_timeout_ms);
}

static int proxy_lorawan_receive(void *context,
                                 uint8_t *data,
                                 size_t capacity,
                                 size_t *length)
{
    lorawan_proxy_context_t *proxy = lorawan_proxy(context);
    if (proxy == NULL) {
        return -1;
    }
    ++proxy->receive_count;
    return test_lorawan_receive(proxy->base, data, capacity, length);
}

static void queue_lorawan_bytes(test_hal_context_t *test,
                                const uint8_t *data,
                                size_t length)
{
    assert(data != NULL);
    assert(length <= sizeof(test->lorawan_rx) - test->lorawan_rx_length);
    memcpy(&test->lorawan_rx[test->lorawan_rx_length], data, length);
    test->lorawan_rx_length += length;
}

static void reset_writes(test_hal_context_t *test)
{
    test->write_count = 0u;
    memset(test->writes, 0, sizeof(test->writes));
    memset(test->write_levels, 0, sizeof(test->write_levels));
    memset(test->power_down_prepared, 0,
           sizeof(test->power_down_prepared));
    memset(test->power_down_high_z, 0, sizeof(test->power_down_high_z));
    memset(test->power_down_prepare_order, 0,
           sizeof(test->power_down_prepare_order));
    test->power_down_prepare_count = 0u;
}

static bool has_write(const test_hal_context_t *test,
                      node_signal_t signal,
                      bool level)
{
    for (size_t index = 0u; index < test->write_count; ++index) {
        if (test->writes[index] == signal &&
            test->write_levels[index] == level) {
            return true;
        }
    }
    return false;
}

static size_t first_write(const test_hal_context_t *test,
                          node_signal_t signal,
                          bool level)
{
    for (size_t index = 0u; index < test->write_count; ++index) {
        if (test->writes[index] == signal &&
            test->write_levels[index] == level) {
            return index;
        }
    }
    return SIZE_MAX;
}

static node_hal_t make_test_hal(test_hal_context_t *test)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = test;
    hal.millis = test_millis;
    hal.delay_ms = test_delay;
    hal.enter_stop = test_enter_stop;
    hal.gpio_write = test_gpio_write;
    hal.gpio_read = test_gpio_read;
    hal.prepare_power_down = test_prepare_power_down;
    hal.i2c_probe = test_i2c_probe;
    hal.i2c_write = test_i2c_write;
    hal.i2c_read = test_i2c_read;
    hal.i2c_write_read = test_i2c_write_read;
    hal.uart_configure = test_uart_configure;
    hal.uart_transfer = test_uart_transfer;
    hal.rs485_transfer = test_rs485_transfer;
    hal.debug_write = test_debug_write;
    hal.debug_read = test_debug_read;
    hal.lorawan_join = test_lorawan_join;
    hal.lorawan_send = test_lorawan_send;
    hal.lorawan_receive = test_lorawan_receive;
    hal.read_environment = test_read_environment;
    return hal;
}

static void disable_all_switched_modules(node_config_t *config)
{
    assert(config != NULL);
    for (node_module_id_t module = NODE_MODULE_WS302;
         module < NODE_MODULE_COUNT;
         ++module) {
        config->modules[module].enabled = false;
    }
}

static int test_spi_transfer(void *context,
                             node_spi_id_t bus,
                             const uint8_t *tx,
                             uint8_t *rx,
                             size_t length)
{
    test_hal_context_t *test = context;
    if (test == NULL || test->nor_context == NULL) {
        return -1;
    }
    return nor_test_spi_transfer(test->nor_context, bus, tx, rx, length);
}

static node_hal_t make_secure_test_hal(test_hal_context_t *test,
                                       nor_test_context_t *nor)
{
    node_hal_t hal = make_test_hal(test);
    test->nor_context = nor;
    hal.spi_transfer = test_spi_transfer;
    return hal;
}

static void set_bmp585_raw_sample(test_hal_context_t *test,
                                   int32_t temperature_centi_c,
                                   uint32_t pressure_pa)
{
    int32_t temperature_raw =
        (int32_t)(((int64_t)temperature_centi_c * 65536) / 100);
    uint32_t pressure_raw = pressure_pa * 64u;
    test->bmp585_regs[BMP5_REG_TEMP_DATA_XLSB] =
        (uint8_t)temperature_raw;
    test->bmp585_regs[BMP5_REG_TEMP_DATA_LSB] =
        (uint8_t)(temperature_raw >> 8u);
    test->bmp585_regs[BMP5_REG_TEMP_DATA_MSB] =
        (uint8_t)(temperature_raw >> 16u);
    test->bmp585_regs[BMP5_REG_PRESS_DATA_XLSB] =
        (uint8_t)pressure_raw;
    test->bmp585_regs[BMP5_REG_PRESS_DATA_LSB] =
        (uint8_t)(pressure_raw >> 8u);
    test->bmp585_regs[BMP5_REG_PRESS_DATA_MSB] =
        (uint8_t)(pressure_raw >> 16u);
}

static void prepare_bmp585(test_hal_context_t *test)
{
    test->bmp585_present = true;
    test->bmp585_address = BMP585_I2C_ADDRESS_SECONDARY;
    test->bmp585_regs[BMP5_REG_CHIP_ID] = BMP5_CHIP_ID_PRIM;
    test->bmp585_regs[BMP5_REG_STATUS] = BMP5_INT_NVM_RDY;
    set_bmp585_raw_sample(test, 2000, 100000u);
}

static void test_protocol_round_trip(void)
{
    node_config_t config;
    node_config_t decoded_config;
    node_config_set_defaults(&config);
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        config.device_id[index] = (uint8_t)(index + 1u);
    }
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config.app_key[index] = (uint8_t)(0xA0u + index);
    }
    config.app_key_valid = true;

    uint8_t config_payload[NODE_PAYLOAD_CONFIG_BYTES];
    size_t config_length = 0u;
    assert(node_payload_encode_config(&config, config_payload,
                                      sizeof(config_payload),
                                      &config_length) == NODE_OK);
    assert(config_length == NODE_PAYLOAD_CONFIG_BYTES);
    assert(node_payload_decode_config(config_payload, config_length,
                                      &decoded_config) == NODE_OK);
    assert(memcmp(&config, &decoded_config, sizeof(config)) == 0);

    const uint8_t key[] = "test-key-for-protocol";
    const uint8_t payload[] = {0x10u, 0x20u, 0x30u, 0x40u, 0x50u};
    node_frame_t frame = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_COMMAND,
        .flags = NODE_FRAME_FLAG_ENCRYPTED,
        .device_id = 0x1122334455667788ULL,
        .sequence = 42u,
        .payload_length = sizeof(payload)
    };
    uint8_t encoded[64];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&frame, payload, key, sizeof(key) - 1u,
                             encoded, sizeof(encoded),
                             &encoded_length) == NODE_OK);
    assert(encoded_length == node_frame_encoded_size_for_flags(
                                 sizeof(payload), NODE_FRAME_FLAG_ENCRYPTED));

    node_frame_t decoded_frame;
    uint8_t decoded_payload[sizeof(payload)];
    assert(node_frame_decode(encoded, encoded_length, key, sizeof(key) - 1u,
                             &decoded_frame, decoded_payload,
                             sizeof(decoded_payload)) == NODE_OK);
    assert(decoded_frame.device_id == frame.device_id);
    assert(decoded_frame.sequence == frame.sequence);
    assert(decoded_frame.message_type == frame.message_type);
    assert(memcmp(decoded_payload, payload, sizeof(payload)) == 0);

    encoded[encoded_length - 1u] ^= 0x01u;
    assert(node_frame_decode(encoded, encoded_length, key, sizeof(key) - 1u,
                             &decoded_frame, decoded_payload,
                             sizeof(decoded_payload)) == NODE_ERR_CRC);

    assert(node_frame_encode(&frame, payload, key, sizeof(key) - 1u,
                             encoded, sizeof(encoded),
                             &encoded_length) == NODE_OK);
    encoded[encoded_length - NODE_FRAME_CRC_BYTES - 1u] ^= 0x01u;
    uint16_t retagged_crc = node_crc16(
        &encoded[2], encoded_length - NODE_FRAME_CRC_BYTES - 2u);
    encoded[encoded_length - 2u] = (uint8_t)retagged_crc;
    encoded[encoded_length - 1u] = (uint8_t)(retagged_crc >> 8u);
    assert(node_frame_decode(encoded, encoded_length, key, sizeof(key) - 1u,
                             &decoded_frame, decoded_payload,
                             sizeof(decoded_payload)) == NODE_ERR_CRC);

    node_ack_t ack = {
        .original_message_type = NODE_MSG_COMMAND,
        .success = true,
        .error_code = 0u,
        .reserved = 0u,
        .request_sequence = 0xA1B2C3D4u
    };
    uint8_t ack_payload[NODE_PAYLOAD_ACK_BYTES];
    size_t ack_length = 0u;
    node_ack_t decoded_ack;
    assert(node_payload_encode_ack(&ack, ack_payload, sizeof(ack_payload),
                                   &ack_length) == NODE_OK);
    assert(ack_length == NODE_PAYLOAD_ACK_BYTES);
    assert(node_payload_decode_ack(ack_payload, ack_length, &decoded_ack) ==
           NODE_OK);
    assert(memcmp(&ack, &decoded_ack, sizeof(ack)) == 0);
}

static void test_ack_decoder_rejects_inconsistent_error_codes(void)
{
    uint8_t payload[NODE_PAYLOAD_ACK_BYTES] = {
        NODE_MSG_COMMAND, 0u, 7u, 0u, 0u, 0u, 0u, 0u
    };
    node_ack_t ack;
    assert(node_payload_decode_ack(payload, sizeof(payload), &ack) ==
           NODE_ERR_INVALID);

    payload[1] = 1u;
    payload[2] = 0u;
    assert(node_payload_decode_ack(payload, sizeof(payload), &ack) ==
           NODE_ERR_INVALID);
}

static void test_telemetry_round_trip(void)
{
    node_telemetry_t telemetry;
    node_telemetry_t decoded;
    memset(&telemetry, 0, sizeof(telemetry));
    telemetry.time.sequence = 7u;
    telemetry.time.time_valid = true;
    telemetry.time.epoch_s = 1770000000ULL;
    telemetry.status_flags = NODE_STATUS_PMIC_PRESENT;
    telemetry.error_flags = NODE_ERROR_THP_READ;
    telemetry.status_flags |= NODE_STATUS_FUEL_GAUGE_DATA_READY;
    telemetry.temperature_centi_c = (node_value_i32_t){true, 2534};
    telemetry.humidity_centi_pct = (node_value_i32_t){true, 6543};
    telemetry.pressure_pa = (node_value_i32_t){true, 101325};
    telemetry.wind_direction_centi_deg = (node_value_i32_t){true, 12345};
    telemetry.wind_speed_mmps = (node_value_i32_t){true, 2350};
    telemetry.battery_soc_permille = (node_value_i32_t){true, 875};
    telemetry.battery_rep_cap_mah = (node_value_i32_t){true, 1200};
    telemetry.battery_full_cap_rep_mah = (node_value_i32_t){true, 1500};
    telemetry.gas_ppm[NODE_GAS_CO] = (node_value_i32_t){true, 1200};
    telemetry.lorawan_joined = true;
    telemetry.lorawan_uplink_ok = true;
    telemetry.present_modules_mask = 0xA5u;

    uint8_t payload[NODE_PAYLOAD_TELEMETRY_BYTES];
    size_t length = 0u;
    assert(node_payload_encode_telemetry(&telemetry, payload, sizeof(payload),
                                         &length) == NODE_OK);
    assert(length == NODE_PAYLOAD_TELEMETRY_BYTES);
    assert(node_payload_decode_telemetry(payload, length, &decoded) == NODE_OK);
    assert(decoded.status_flags ==
           (telemetry.status_flags &
            ~(NODE_STATUS_FUEL_GAUGE_PRESENT |
              NODE_STATUS_FUEL_GAUGE_SOC_PROVISIONAL |
              NODE_STATUS_FUEL_GAUGE_DATA_READY)));
    assert(decoded.error_flags == telemetry.error_flags);
    assert(!decoded.battery_mv.valid);
    assert(!decoded.battery_ma.valid);
    assert(!decoded.battery_soc_permille.valid);
    assert(!decoded.battery_rep_cap_mah.valid);
    assert(!decoded.battery_full_cap_rep_mah.valid);
    assert(decoded.temperature_centi_c.value ==
           telemetry.temperature_centi_c.value);
    assert(decoded.gas_ppm[NODE_GAS_CO].value ==
           telemetry.gas_ppm[NODE_GAS_CO].value);
    assert(decoded.lorawan_joined == telemetry.lorawan_joined);
    assert(decoded.lorawan_uplink_ok == telemetry.lorawan_uplink_ok);
    assert(decoded.present_modules_mask == telemetry.present_modules_mask);
}

static void test_status_round_trip(void)
{
    node_status_snapshot_t status;
    node_status_snapshot_t decoded;
    memset(&status, 0, sizeof(status));
    status.firmware_version_major = NODE_SYSTEM_VERSION_MAJOR;
    status.firmware_version_minor = NODE_SYSTEM_VERSION_MINOR;
    status.firmware_version_patch = NODE_SYSTEM_VERSION_PATCH;
    status.device_id = 0x1122334455667788ULL;
    status.present_modules_mask = 0xA5u;
    status.status_flags = NODE_STATUS_PMIC_PRESENT | NODE_STATUS_TIME_SYNCED;
    status.error_flags = NODE_ERROR_WS302_READ;
    status.config_dirty = true;
    status.lorawan_joined = true;
    status.lorawan_uplink_ok = false;
    status.time_valid = true;
    status.time_sequence = 17u;
    status.tx_sequence = 23u;
    status.battery_mv = (node_value_i32_t){true, 6550};
    status.battery_ma = (node_value_i32_t){true, -120};
    status.battery_soc_permille = (node_value_i32_t){true, 812};
    status.battery_rep_cap_mah = (node_value_i32_t){true, 1200};
    status.battery_full_cap_rep_mah = (node_value_i32_t){true, 1500};
    status.epoch_s = 1770000000ULL;
    status.cycle_active = true;
    status.power_domain_mask = 0x03u;

    uint8_t payload[NODE_PAYLOAD_STATUS_BYTES];
    size_t length = 0u;
    assert(node_payload_encode_status(&status, payload, sizeof(payload),
                                      &length) == NODE_OK);
    assert(length == NODE_PAYLOAD_STATUS_BYTES);
    assert(node_payload_decode_status(payload, length, &decoded) == NODE_OK);
    assert(decoded.status_flags == status.status_flags);
    assert(decoded.error_flags == status.error_flags);
    assert(!decoded.battery_mv.valid);
    assert(!decoded.battery_ma.valid);
    assert(!decoded.battery_soc_permille.valid);
    assert(!decoded.battery_rep_cap_mah.valid);
    assert(!decoded.battery_full_cap_rep_mah.valid);
    assert(decoded.device_id == status.device_id);
    assert(decoded.time_sequence == status.time_sequence);
    assert(decoded.tx_sequence == status.tx_sequence);
    assert(decoded.epoch_s == status.epoch_s);
    assert(decoded.cycle_active == status.cycle_active);
    assert(decoded.power_domain_mask == status.power_domain_mask);
}

static void assert_command_round_trip(const node_command_t *expected)
{
    uint8_t payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t length = 0u;
    node_command_t decoded;

    assert(node_payload_encode_command(expected, payload, sizeof(payload),
                                       &length) == NODE_OK);
    assert(length == NODE_PAYLOAD_COMMAND_BYTES);
    assert(node_payload_decode_command(payload, length, &decoded) == NODE_OK);
    assert(memcmp(expected, &decoded, sizeof(*expected)) == 0);
}

static void assert_command_rejected(const node_command_t *command)
{
    uint8_t payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t length = 0u;

    assert(node_payload_encode_command(command, payload, sizeof(payload),
                                       &length) == NODE_ERR_INVALID);
}

static void test_command_semantic_validation(void)
{
    const node_module_id_t reserved_module = (node_module_id_t)0xFFu;

    /*
     * These commands do not target a module. A naturally zero-initialized
     * command is valid, and the reserved module byte is ignored.
     */
    const node_command_id_t no_argument_commands[] = {
        NODE_CMD_NOOP,
        NODE_CMD_REQUEST_STATUS,
        NODE_CMD_SAVE_CONFIG,
        NODE_CMD_FACTORY_DEFAULTS,
        NODE_CMD_FORCE_SAMPLE
    };
    for (size_t index = 0u;
         index < sizeof(no_argument_commands) / sizeof(no_argument_commands[0]);
         ++index) {
        node_command_t command = {
            .command = no_argument_commands[index],
            .module = reserved_module
        };
        assert_command_round_trip(&command);
    }

    node_command_t set_module = {
        .command = NODE_CMD_SET_MODULE,
        .module = NODE_MODULE_SDP33,
        .enabled = true,
        .interval_s = 60u,
        .warmup_ms = 100u,
        .active_ms = 500u
    };
    assert_command_round_trip(&set_module);

    node_command_t set_time = {
        .command = NODE_CMD_SET_TIME,
        .module = reserved_module,
        .start_epoch_s = 1770000000ULL
    };
    assert_command_round_trip(&set_time);

    node_command_t invalid = {
        .command = NODE_CMD_NOOP
    };
    invalid.interval_s = 1u;
    assert_command_rejected(&invalid);

    invalid = (node_command_t){
        .command = NODE_CMD_REQUEST_STATUS,
        .active_ms = 1u
    };
    assert_command_rejected(&invalid);

    invalid = (node_command_t){
        .command = NODE_CMD_SAVE_CONFIG,
        .enabled = true
    };
    assert_command_rejected(&invalid);

    invalid = (node_command_t){
        .command = NODE_CMD_FACTORY_DEFAULTS,
        .duration_ms = 1u
    };
    assert_command_rejected(&invalid);

    invalid = (node_command_t){
        .command = NODE_CMD_FORCE_SAMPLE,
        .start_epoch_s = 1u
    };
    assert_command_rejected(&invalid);

    invalid = (node_command_t){
        .command = NODE_CMD_SET_TIME
    };
    assert_command_rejected(&invalid);

    invalid = set_module;
    invalid.module = NODE_MODULE_COUNT;
    assert_command_rejected(&invalid);

    invalid = set_module;
    invalid.interval_s = 0u;
    assert_command_rejected(&invalid);

    invalid = set_module;
    invalid.warmup_ms = 300001u;
    assert_command_rejected(&invalid);

    invalid = set_module;
    invalid.active_ms = 0u;
    assert_command_rejected(&invalid);

    invalid = set_module;
    invalid.active_ms = 300001u;
    assert_command_rejected(&invalid);

    invalid = (node_command_t){
        .command = (node_command_id_t)0xFFu
    };
    assert_command_rejected(&invalid);

    /*
     * Verify the decoder rejects malformed command and module values on the
     * wire, while still accepting an ignored module byte for NOOP.
     */
    uint8_t payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t length = 0u;
    assert(node_payload_encode_command(&set_module, payload, sizeof(payload),
                                       &length) == NODE_OK);
    payload[0] = 0xFFu;
    node_command_t decoded;
    assert(node_payload_decode_command(payload, length, &decoded) ==
           NODE_ERR_INVALID);

    assert(node_payload_encode_command(&set_module, payload, sizeof(payload),
                                       &length) == NODE_OK);
    payload[1] = (uint8_t)NODE_MODULE_COUNT;
    assert(node_payload_decode_command(payload, length, &decoded) ==
           NODE_ERR_INVALID);

    node_command_t noop = {
        .command = NODE_CMD_NOOP,
        .module = NODE_MODULE_BMP585
    };
    assert(node_payload_encode_command(&noop, payload, sizeof(payload),
                                       &length) == NODE_OK);
    payload[1] = 0xFFu;
    assert(node_payload_decode_command(payload, length, &decoded) == NODE_OK);
    assert(decoded.module == reserved_module);

    assert(node_payload_encode_command(&noop, payload, sizeof(payload),
                                       &length) == NODE_OK);
    payload[2] = 2u;
    assert(node_payload_decode_command(payload, length, &decoded) ==
           NODE_ERR_INVALID);
}

static void test_power_sequence(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    node_hal_t hal = make_test_hal(&context);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(!power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_3));
    assert(context.gpio_level[NODE_SIGNAL_SENSOR_2_EN] == false);
    assert(context.gpio_level[NODE_SIGNAL_SENSOR_3_EN] == false);
    assert(context.gpio_level[NODE_SIGNAL_SENSOR_1_EN] == false);
    assert(context.gpio_level[NODE_SIGNAL_SPST_4_INH] == true);
    assert(context.power_down_prepared[NODE_DOMAIN_SENSOR_1]);
    assert(context.power_down_prepared[NODE_DOMAIN_SENSOR_2]);
    assert(context.power_down_prepared[NODE_DOMAIN_SENSOR_3]);

    reset_writes(&context);
    assert(power_manager_prepare_sensor_2(&manager) == NODE_OK);
    assert(power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_2));
    size_t inhibit_on = first_write(&context, NODE_SIGNAL_SPST_4_INH, true);
    size_t power_on = first_write(&context, NODE_SIGNAL_SENSOR_2_EN, true);
    assert(inhibit_on < power_on);
    assert(first_write(&context, NODE_SIGNAL_SENSOR_2_BUS_ISO, true) < power_on);
    size_t bus_connected = first_write(&context, NODE_SIGNAL_SENSOR_2_BUS_ISO, false);
    assert(bus_connected != SIZE_MAX && power_on < bus_connected);
    assert(first_write(&context, NODE_SIGNAL_SPST_4_INH, false) ==
           SIZE_MAX);

    reset_writes(&context);
    power_manager_release_sensor_2(&manager);
    assert(context.power_down_prepared[NODE_DOMAIN_SENSOR_2]);
    size_t inhibit_again = first_write(&context, NODE_SIGNAL_SPST_4_INH, true);
    size_t power_off = first_write(&context, NODE_SIGNAL_SENSOR_2_EN, false);
    assert(inhibit_again < power_off);
    assert(first_write(&context, NODE_SIGNAL_SENSOR_2_BUS_ISO, true) < power_off);
    assert(!power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_2));

    reset_writes(&context);
    assert(power_manager_prepare_sensor_1(&manager) == NODE_OK);
    assert(has_write(&context, NODE_SIGNAL_SENSOR_1_EN, true));
    assert(first_write(&context, NODE_SIGNAL_RS485_DE, false) <
           first_write(&context, NODE_SIGNAL_SENSOR_1_EN, true));
    assert(!has_write(&context, NODE_SIGNAL_RS485_DE, true));
    power_manager_release_sensor_1(&manager);
    assert(context.power_down_prepared[NODE_DOMAIN_SENSOR_1]);
    assert(!power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_1));

    reset_writes(&context);
    assert(power_manager_prepare_sensor_3(&manager) == NODE_OK);
    assert(has_write(&context, NODE_SIGNAL_SENSOR_3_EN, true));
    assert(has_write(&context, NODE_SIGNAL_SENSOR_3_BUS_ISO, false));
    power_manager_release_sensor_3(&manager);
    assert(context.power_down_prepared[NODE_DOMAIN_SENSOR_3]);
    assert(!power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_3));
}

static void test_boot_all_off_ignores_floating_power_good(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.floating_power_good = true;
    node_hal_t hal = make_test_hal(&context);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(!power_manager_has_fault(&manager));
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
}

static void test_power_manager_reports_gpio_failure(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.gpio_write_fail = true;
    context.gpio_write_fail_signal = NODE_SIGNAL_SENSOR_3_EN;
    node_hal_t hal = make_test_hal(&context);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(power_manager_has_fault(&manager));
    assert(power_manager_prepare_sensor_3(&manager) == NODE_ERR_IO);
    /*
     * A failed rail-control write is conservatively treated as still
     * powered/unknown so the scheduler cannot enter STOP2 or reuse the bus.
     */
    assert(power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_3));
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_3]);
}

static void test_power_manager_requires_settle_barrier_for_sensor_3(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    node_hal_t hal = make_test_hal(&context);
    hal.delay_ms = NULL;

    power_manager_t manager;
    power_manager_init(&manager, &hal);

    assert(power_manager_prepare_sensor_3(&manager) == NODE_ERR_NOT_CONFIGURED);
    assert(!power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_3));
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_3_EN, true));
}

static void test_power_manager_keeps_rail_on_after_isolation_failure(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    node_hal_t hal = make_test_hal(&context);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(!power_manager_has_fault(&manager));
    assert(power_manager_prepare_sensor_3(&manager) == NODE_OK);
    reset_writes(&context);

    context.gpio_write_fail = true;
    context.gpio_write_fail_signal = NODE_SIGNAL_SENSOR_3_BUS_ISO;
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_3) == NODE_ERR_IO);
    assert(power_manager_has_fault(&manager));
    assert(power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_3));
    assert(first_write(&context, NODE_SIGNAL_SENSOR_3_BUS_ISO, true) !=
           SIZE_MAX);
    assert(first_write(&context, NODE_SIGNAL_SENSOR_3_EN, false) == SIZE_MAX);
}

static void test_power_manager_aborts_u15_sequence_after_inhibit_failure(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    node_hal_t hal = make_test_hal(&context);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(power_manager_prepare_sensor_2(&manager) == NODE_OK);
    reset_writes(&context);

    context.gpio_write_fail = true;
    context.gpio_write_fail_signal = NODE_SIGNAL_SPST_4_INH;
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2) ==
           NODE_ERR_IO);
    assert(power_manager_has_fault(&manager));
    assert(power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_2));
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_2]);
    assert(first_write(&context, NODE_SIGNAL_SPST_A, false) == SIZE_MAX);
    assert(first_write(&context, NODE_SIGNAL_SPST_B, false) == SIZE_MAX);
    assert(first_write(&context, NODE_SIGNAL_SENSOR_2_EN, false) == SIZE_MAX);
}

static void test_power_manager_does_not_cut_power_after_prepare_failure(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    node_hal_t hal = make_test_hal(&context);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(power_manager_prepare_sensor_3(&manager) == NODE_OK);
    reset_writes(&context);

    context.power_down_prepare_fail = true;
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_3) ==
           NODE_ERR_IO);
    assert(power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_3));
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_3]);
    assert(first_write(&context, NODE_SIGNAL_SENSOR_3_EN, false) == SIZE_MAX);
}

static void test_power_manager_preserves_unknown_state_after_poweroff_failure(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    node_hal_t hal = make_test_hal(&context);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(power_manager_prepare_sensor_3(&manager) == NODE_OK);

    context.gpio_write_fail = true;
    context.gpio_write_fail_signal = NODE_SIGNAL_SENSOR_3_EN;
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_3) ==
           NODE_ERR_IO);
    assert(power_manager_has_fault(&manager));
    assert(power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_3));
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_3]);
}

static void test_boot_state_and_probe(void)
{
    node_hal_t hal;
    board_port_stub_init(&hal);

    node_config_t config;
    node_config_set_defaults(&config);
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.initialized);
    assert(app.internal_log_ready);
    assert(app.nor_chip_present);
    assert(app.nor_ready);
    assert((app.status_flags & NODE_STATUS_NOR_PRESENT) != 0u);
    assert((app.status_flags & NODE_STATUS_NOR_LOG_READY) != 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_WS302)) == 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_SPS30)) == 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_SDP33)) == 0u);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
}

static void test_requested_default_profile_is_enabled(void)
{
    node_config_t config;
    node_config_set_defaults(&config);

    assert(config.modules[NODE_MODULE_WS302].enabled);
    assert(config.modules[NODE_MODULE_WS302].interval_s == 60u);
    assert(config.modules[NODE_MODULE_WS302].warmup_ms == 500u);
    assert(config.modules[NODE_MODULE_WS302].active_ms == 500u);

    assert(config.modules[NODE_MODULE_SPS30].enabled);
    assert(config.modules[NODE_MODULE_SPS30].interval_s == 300u);
    assert(config.modules[NODE_MODULE_SPS30].warmup_ms == 3000u);
    assert(config.modules[NODE_MODULE_SPS30].active_ms == 1000u);

    assert(config.modules[NODE_MODULE_SDP33].enabled);
    assert(config.modules[NODE_MODULE_SDP33].interval_s == 60u);
    assert(config.modules[NODE_MODULE_SDP33].warmup_ms == 100u);
    assert(config.modules[NODE_MODULE_SDP33].active_ms == 500u);

    assert(config.modules[NODE_MODULE_NO2].enabled);
    assert(config.modules[NODE_MODULE_NO2].interval_s == 300u);
    assert(config.modules[NODE_MODULE_NO2].warmup_ms == 500u);
    assert(config.modules[NODE_MODULE_NO2].active_ms == 1000u);

    assert(config.modules[NODE_MODULE_SO2].enabled);
    assert(config.modules[NODE_MODULE_SO2].interval_s == 300u);
    assert(config.modules[NODE_MODULE_SO2].warmup_ms == 500u);
    assert(config.modules[NODE_MODULE_SO2].active_ms == 1000u);

    assert(!config.modules[NODE_MODULE_EXTRA].enabled);
}

static void test_no_system_power_keeps_usb_service_state_safe(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.system_power_available = false;
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);
    hal.system_power_present = test_system_power_present;

    node_config_t config;
    node_config_set_defaults(&config);
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.initialized);
    assert(!app.system_power_available);
    assert(!app.pmic_present);
    assert(context.ws302_transfer_count == 0u);
    assert(context.gas_transfer_count == 0u);
    assert(context.sensor_i2c_write_count == 0u);

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    assert(!app.cycle_active);
    assert(context.ws302_transfer_count == 0u);
    assert(context.gas_transfer_count == 0u);
}

static void test_boot_probe_discovers_devices_and_turns_domains_off(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.sps30_present = true;
    context.sdp33_present = true;
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    uint32_t expected_modules =
        (1u << NODE_MODULE_BMP585) |
        (1u << NODE_MODULE_WS302) |
        (1u << NODE_MODULE_SPS30) |
        (1u << NODE_MODULE_SDP33) |
        (1u << NODE_MODULE_CO);
    assert((app.present_modules_mask & expected_modules) == expected_modules);
    assert((app.present_modules_mask & (1u << NODE_MODULE_NO2)) == 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_SO2)) == 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_EXTRA)) == 0u);
    assert(context.ws302_transfer_count == 1u);
    assert(context.ws302_transfer_ms >=
           context.last_sensor_1_power_on_ms +
               config.modules[NODE_MODULE_WS302].warmup_ms);
    assert(context.gas_transfer_count == HUASHENKE_CHANNEL_COUNT);
    for (size_t index = 0u; index < HUASHENKE_CHANNEL_COUNT; ++index) {
        assert(context.gas_transfer_channel[index] == (uint8_t)index);
        assert(context.gas_transfer_ms[index] >=
               context.gas_power_on_before_transfer[index] +
                   HUASHENKE_MIN_POWER_STABILIZATION_MS);
    }
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
}

static void test_boot_probe_maps_detected_gas_type_to_logical_module(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.gas_channel_filter_enabled = true;
    context.gas_channel_present[3] = true;
    context.gas_response_type_by_channel[3] = HUASHENKE_GAS_TYPE_CO;
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_CO].enabled = true;
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    assert((app.present_modules_mask & (1u << NODE_MODULE_CO)) != 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_NO2)) == 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_SO2)) == 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_EXTRA)) == 0u);
    assert(app.config.modules[NODE_MODULE_CO].uart_channel == 3u);
    assert(app.gas_modules[NODE_GAS_CO].uart_channel == 3u);

    context.gas_transfer_count = 0u;
    reset_writes(&context);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    context.now_ms = app.optional_read_due_ms;
    node_app_tick(&app);

    assert(context.gas_transfer_count == 1u);
    assert(context.gas_transfer_channel[0] == 3u);
    assert(app.telemetry.gas_ppm[NODE_GAS_CO].valid);
    assert(!app.telemetry.gas_ppm[NODE_GAS_EXTRA].valid);
}

static void run_boot_probe_shutdown_failure_case(
    size_t fail_call,
    node_power_domain_t failed_domain,
    node_power_domain_t skipped_domain)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.sps30_present = true;
    context.sdp33_present = true;
    context.power_down_prepare_fail_call = fail_call;
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    /*
     * The application remains initialized so the board supervisor can expose
     * the latched fault, but no low-power operation may continue.
     */
    assert(app.initialized);
    assert(app.low_power_fault_latched);
    assert((app.error_flags & NODE_ERROR_POWER_CONTROL) != 0u);
    assert(context.power_down_prepare_call_count == fail_call);
    assert(power_manager_is_enabled(&app.power, failed_domain));
    if (skipped_domain < NODE_DOMAIN_COUNT) {
        assert(!power_manager_is_enabled(&app.power, skipped_domain));
    }

    context.enter_stop_count = 0u;
    node_app_sleep_until_next_event(&app);
    assert(context.enter_stop_count == 0u);
}

static void test_boot_probe_shutdown_failures_latch_and_stop_following_domains(void)
{
    /*
     * Boot all-off consumes calls 1..3. WS302 shutdown is call 4, the
     * Sensor 2/SPS30 shutdown is call 5, the four gas-channel shutdowns are
     * calls 6..9, and Sensor 3 shutdown is call 10.
     */
    run_boot_probe_shutdown_failure_case(
        4u, NODE_DOMAIN_SENSOR_1, NODE_DOMAIN_SENSOR_2);
    run_boot_probe_shutdown_failure_case(
        5u, NODE_DOMAIN_SENSOR_2, NODE_DOMAIN_SENSOR_3);
    run_boot_probe_shutdown_failure_case(
        10u, NODE_DOMAIN_SENSOR_3, NODE_DOMAIN_COUNT);
}

static void test_bmp585_driver_forced_sample(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);

    bmp585_t sensor;
    assert(bmp585_init(&sensor, &hal) == NODE_OK);
    assert(sensor.initialized);
    assert(sensor.present);
    assert(sensor.address == BMP585_I2C_ADDRESS_SECONDARY);

    bmp585_sample_t sample;
    assert(bmp585_read(&sensor, &sample) == NODE_OK);
    assert(sample.valid);
    assert(sample.temperature_centi_c == 2000);
    assert(sample.pressure_pa == 100000);
    assert(context.bmp585_forced_count > 0u);
}

static void test_app_uses_bmp585_for_environment_window(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);
    /* Exercise the dedicated BMP585 + humidity path explicitly. */
    hal.read_environment = NULL;

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 2u;
    config.modules[NODE_MODULE_WS302].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.bmp585_ready);
    assert((app.status_flags & NODE_STATUS_BMP585_READY) != 0u);
    assert((app.present_modules_mask & (1u << NODE_MODULE_BMP585)) != 0u);

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(app.telemetry.temperature_centi_c.valid);
    assert(app.telemetry.temperature_centi_c.value == 2000);
    assert(app.telemetry.pressure_pa.valid);
    assert(app.telemetry.pressure_pa.value == 100000);
    assert(!app.telemetry.humidity_centi_pct.valid);
    /* BMP585-only is a valid board configuration when no SHT40 is detected. */
    assert((app.telemetry.error_flags & NODE_ERROR_THP_READ) == 0u);
}

static void test_app_uses_optional_sht40_for_humidity(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.sht40_present = true;
    set_sht40_response(&context, 0x6666u, 0x8000u);
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);
    hal.read_environment = NULL;

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.sht40_ready);
    assert((app.status_flags & NODE_STATUS_SHT40_READY) != 0u);

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(context.sht40_last_command == SHT40_MEASURE_HIGH_PRECISION);
    assert(context.sht40_write_count == 1u);
    assert(context.sht40_read_count == 1u);
    assert(app.telemetry.temperature_centi_c.valid);
    assert(app.telemetry.pressure_pa.valid);
    assert(app.telemetry.humidity_centi_pct.valid);
    assert(app.telemetry.humidity_centi_pct.value >= 5649);
    assert(app.telemetry.humidity_centi_pct.value <= 5651);
    assert((app.telemetry.error_flags & NODE_ERROR_THP_READ) == 0u);
}

static void test_detected_sht40_read_failure_is_reported(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.sht40_present = true;
    set_sht40_response(&context, 0x6666u, 0x8000u);
    context.sht40_response[5] ^= 0x01u;
    prepare_bmp585(&context);
    node_hal_t hal = make_test_hal(&context);
    hal.read_environment = NULL;

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.sht40_ready);

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(app.telemetry.temperature_centi_c.valid);
    assert(app.telemetry.pressure_pa.valid);
    assert(!app.telemetry.humidity_centi_pct.valid);
    assert((app.telemetry.error_flags & NODE_ERROR_THP_READ) != 0u);
}

static void test_environment_success_clears_previous_read_error(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.environment_temperature_centi_c = 2345;
    context.environment_humidity_centi_pct = 5678;
    context.environment_pressure_pa = 100987;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    app.error_flags |= NODE_ERROR_THP_READ;

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(app.telemetry.temperature_centi_c.valid);
    assert(app.telemetry.humidity_centi_pct.valid);
    assert(app.telemetry.pressure_pa.valid);
    assert((app.error_flags & NODE_ERROR_THP_READ) == 0u);
}

static void test_app_runs_a_60_second_serialized_cycle(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    context.power_good = true;
    context.environment_temperature_centi_c = 2534;
    context.environment_humidity_centi_pct = 6543;
    context.environment_pressure_pa = 101325;
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.modules[NODE_MODULE_WS302].enabled = true;
    config.modules[NODE_MODULE_BMP585].enabled = true;
    config.app_key_valid = true;
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config.app_key[index] = (uint8_t)(0x40u + index);
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    size_t boot_ws302_reads = context.ws302_transfer_count;
    uint32_t first_cycle_ms = app.next_cycle_ms;
    assert(first_cycle_ms == config.report_interval_s * 1000u);

    /*
     * The first wake starts the window and takes its first sample. WS302
     * must remain untouched until the complete 10-second window has elapsed.
     */
    context.now_ms = first_cycle_ms;
    node_app_tick(&app);
    assert(context.environment_read_count == 1u);
    assert(app.thp_window_active);
    assert(app.thp_sample_count == 1u);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(context.ws302_transfer_count == boot_ws302_reads);
    for (uint32_t second = 1u; second < config.thp_window_s; ++second) {
        context.now_ms += 1000u;
        node_app_tick(&app);
        assert(app.thp_window_active);
        assert(app.thp_sample_count == second + 1u);
        assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
        assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
        assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    }
    assert(context.environment_read_count == config.thp_window_s);
    assert(context.ws302_transfer_count == boot_ws302_reads);

    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(context.environment_read_count == config.thp_window_s);
    assert(!app.thp_window_active);
    assert(context.ws302_transfer_count == boot_ws302_reads + 1u);
    assert(context.last_uart_port == NODE_UART_WS302);
    assert(context.last_uart_config.baud == WS302_MODBUS_BAUD);
    assert(context.last_uart_config.data_bits == WS302_MODBUS_DATA_BITS);
    assert(context.last_uart_config.stop_bits == WS302_MODBUS_STOP_BITS);
    assert(context.last_uart_config.parity == NODE_UART_PARITY_EVEN);
    assert(context.now_ms >= first_cycle_ms + config.thp_window_s * 1000u +
                                  config.modules[NODE_MODULE_WS302].warmup_ms);
    assert(app.telemetry.temperature_centi_c.valid);
    assert(app.telemetry.humidity_centi_pct.valid);
    assert(app.telemetry.pressure_pa.valid);
    assert(app.telemetry.wind_direction_centi_deg.valid);
    assert(app.telemetry.wind_direction_centi_deg.value == 12300);
    assert(!app.cycle_active);
    assert(context.lorawan_send_count == 6u);
    assert(context.lorawan_tx_fragment_count == 6u);
    for (size_t index = 0u; index < context.lorawan_tx_fragment_count;
         ++index) {
        assert(context.lorawan_tx_fragment_confirmed[index] ==
               (index + 1u == context.lorawan_tx_fragment_count));
    }
    assert(context.last_lorawan_confirmed);
    assert(context.last_lorawan_ack_timeout_ms ==
           config.lorawan_ack_timeout_s * 1000u);

    node_lorawan_reassembler_t reassembler;
    node_lorawan_reassembler_reset(&reassembler);
    uint8_t reconstructed[NODE_DEBUG_FRAME_BYTES];
    size_t reconstructed_length = 0u;
    bool complete = false;
    for (size_t index = 0u; index < context.lorawan_tx_fragment_count;
         ++index) {
        assert(context.lorawan_tx_fragment_lengths[index] <=
               NODE_LORAWAN_FRAGMENT_MAX_PAYLOAD_BYTES);
        node_status_t fragment_status = node_lorawan_reassembler_accept(
            &reassembler, context.lorawan_tx_fragments[index],
            context.lorawan_tx_fragment_lengths[index],
            100u + (uint32_t)index, reconstructed, sizeof(reconstructed),
            &reconstructed_length, &complete);
        if (index + 1u == context.lorawan_tx_fragment_count) {
            assert(fragment_status == NODE_OK);
            assert(complete);
        } else {
            assert(fragment_status == NODE_ERR_NOT_FOUND);
            assert(!complete);
        }
    }

    node_frame_t telemetry_frame;
    uint8_t telemetry_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(reconstructed, reconstructed_length,
                             config.app_key, NODE_APP_KEY_BYTES,
                             &telemetry_frame, telemetry_payload,
                             sizeof(telemetry_payload)) == NODE_OK);
    assert(telemetry_frame.message_type == NODE_MSG_TELEMETRY);
    assert((telemetry_frame.flags & NODE_FRAME_FLAG_ENCRYPTED) != 0u);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(app.next_cycle_ms == first_cycle_ms +
                                  config.report_interval_s * 1000u);

    /*
     * The second cycle is still anchored to the original 60-second cadence;
     * finishing the first sensor sequence must not move it to "60 seconds
     * after the last read".
     */
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    assert(context.environment_read_count == config.thp_window_s + 1u);
    assert(context.ws302_transfer_count == boot_ws302_reads + 1u);
    for (uint32_t second = 1u; second < config.thp_window_s; ++second) {
        context.now_ms += 1000u;
        node_app_tick(&app);
    }
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(context.environment_read_count == config.thp_window_s * 2u);
    assert(context.ws302_transfer_count == boot_ws302_reads + 2u);
}

static void test_ws302_interval_runs_independently_when_report_is_idle(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    config.report_interval_s = 60u;
    config.thp_window_s = 1u;
    disable_all_switched_modules(&config);
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].enabled = true;
    config.modules[NODE_MODULE_WS302].interval_s = 2u;
    config.modules[NODE_MODULE_WS302].warmup_ms = 100u;
    config.modules[NODE_MODULE_WS302].active_ms = 100u;
    config.ws302_interval_s = 2u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.debug_tx_length = 0u;

    /* The 60-second report is still idle, but WS302 is due at its own 2 s. */
    const uint32_t first_ws302_due_ms = 2000u;
    context.now_ms = 2000u;
    node_app_tick(&app);
    assert(context.ws302_transfer_count == 1u);
    assert(!app.cycle_active);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(context.debug_tx_length > 0u);

    node_frame_t frame;
    uint8_t payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(context.debug_tx, context.debug_tx_length,
                             NULL, 0u, &frame, payload,
                             sizeof(payload)) == NODE_OK);
    assert(frame.message_type == NODE_MSG_TELEMETRY);
    node_telemetry_t telemetry;
    assert(node_payload_decode_telemetry(payload, frame.payload_length,
                                         &telemetry) == NODE_OK);
    assert(telemetry.wind_direction_centi_deg.valid);
    assert(telemetry.wind_speed_mmps.valid);

    uint32_t completed_ws302_ms = context.now_ms;
    assert(completed_ws302_ms >= 2200u);
    uint32_t next_ws302_due = app.module_next_due_ms[NODE_MODULE_WS302];
    app.next_cycle_ms = 60000u;
    context.enter_stop_count = 0u;
    node_app_sleep_until_next_event(&app);
    assert(context.enter_stop_count == 1u);
    assert(next_ws302_due == first_ws302_due_ms + 2000u);
    assert(next_ws302_due > completed_ws302_ms);
    assert(context.last_sleep_ms == next_ws302_due - completed_ws302_ms);

    context.now_ms = next_ws302_due - 1u;
    node_app_tick(&app);
    assert(context.ws302_transfer_count == 1u);
    context.now_ms = next_ws302_due;
    /* An earlier complete cycle must not become the idle cadence anchor. */
    app.cycle_started_ms = 1000u;
    node_app_tick(&app);
    assert(context.ws302_transfer_count == 2u);
    uint32_t second_completed_ws302_ms = context.now_ms;
    assert(app.module_next_due_ms[NODE_MODULE_WS302] ==
           next_ws302_due + 2000u);
    assert(app.module_next_due_ms[NODE_MODULE_WS302] >
           second_completed_ws302_ms);
}

static void test_ws302_success_clears_previous_read_error(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    config.report_interval_s = 60u;
    config.thp_window_s = 1u;
    disable_all_switched_modules(&config);
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].enabled = true;
    config.modules[NODE_MODULE_WS302].interval_s = 2u;
    config.modules[NODE_MODULE_WS302].warmup_ms = 100u;
    config.modules[NODE_MODULE_WS302].active_ms = 100u;
    config.ws302_interval_s = 2u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    app.error_flags |= NODE_ERROR_WS302_READ;

    context.now_ms = 2000u;
    node_app_tick(&app);

    assert(context.ws302_transfer_count == 1u);
    assert((app.error_flags & NODE_ERROR_WS302_READ) == 0u);
    assert(app.telemetry.wind_direction_centi_deg.valid);
    assert(app.telemetry.wind_speed_mmps.valid);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
}

static void test_ws302_retries_a_legal_startup_zero(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].warmup_ms = 100u;
    config.modules[NODE_MODULE_WS302].active_ms = 500u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.ws302_zero_response_count = 1u;

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(context.ws302_transfer_count == 2u);
    assert(app.telemetry.wind_direction_centi_deg.valid);
    assert(app.telemetry.wind_direction_centi_deg.value == 12300);
    assert(app.telemetry.wind_speed_mmps.valid);
    assert(app.telemetry.wind_speed_mmps.value == 0);
    assert((app.error_flags & NODE_ERROR_WS302_READ) == 0u);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
}

static void test_ws302_accepts_bounded_final_zero(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].warmup_ms = 100u;
    config.modules[NODE_MODULE_WS302].active_ms = 500u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.ws302_zero_response_count = 10u;

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(context.ws302_transfer_count == 3u);
    assert(app.telemetry.wind_direction_centi_deg.valid);
    assert(app.telemetry.wind_direction_centi_deg.value == 0);
    assert(app.telemetry.wind_speed_mmps.valid);
    assert(app.telemetry.wind_speed_mmps.value == 0);
    assert((app.error_flags & NODE_ERROR_WS302_READ) == 0u);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
}

static void test_ws302_honors_minimum_active_window(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    config.thp_window_s = 1u;
    disable_all_switched_modules(&config);
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].enabled = true;
    config.modules[NODE_MODULE_WS302].warmup_ms = 100u;
    config.modules[NODE_MODULE_WS302].active_ms = 500u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(context.ws302_transfer_count == 1u);
    assert(context.last_sensor_1_power_on_ms <= context.ws302_transfer_ms);
    assert(context.last_sensor_1_power_off_ms >=
           context.ws302_transfer_ms +
               config.modules[NODE_MODULE_WS302].active_ms);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!app.cycle_active);
}

static void test_app_uses_dedicated_lorawan_context(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    context.power_good = true;
    context.environment_temperature_centi_c = 2400;
    context.environment_humidity_centi_pct = 5200;
    context.environment_pressure_pa = 100900;

    lorawan_proxy_context_t proxy = {
        .magic = LORAWAN_PROXY_MAGIC,
        .base = &context,
    };
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);
    hal.lorawan_ctx = &proxy;
    hal.lorawan_join = proxy_lorawan_join;
    hal.lorawan_send = proxy_lorawan_send;
    hal.lorawan_receive = proxy_lorawan_receive;

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.app_key_valid = true;
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config.app_key[index] = (uint8_t)(0x20u + index);
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(proxy.join_count == 1u);
    assert(proxy.send_count == 6u);
    assert(proxy.receive_count == 0u);
    assert(context.lorawan_send_count == 6u);
    assert(app.telemetry.lorawan_joined);
    assert(app.telemetry.lorawan_uplink_ok);
    assert(context.lorawan_tx_length > 0u);

    node_app_tick(&app);
    assert(proxy.receive_count >= 1u);
}

static void test_cycle_sends_chirpstack_summary_on_port_three(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    context.power_good = true;
    context.environment_temperature_centi_c = 2378;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 101177;

    node_hal_t hal = make_secure_test_hal(&context, &nor_context);
    hal.lorawan_send_port = test_lorawan_send_port;

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    config.thp_window_s = 1u;
    disable_all_switched_modules(&config);
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.app_key_valid = true;
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config.app_key[index] = (uint8_t)(0x40u + index);
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    app.error_flags |= NODE_ERROR_LORAWAN_UPLINK;
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(context.lorawan_send_count == 6u);
    assert(context.lorawan_port_send_count == 1u);
    assert(context.lorawan_port == NODE_CHIRPSTACK_TELEMETRY_PORT);
    assert(context.lorawan_port_tx_length ==
           NODE_CHIRPSTACK_TELEMETRY_BYTES);
    assert(context.lorawan_port_tx[0] == NODE_CHIRPSTACK_TELEMETRY_MAGIC);
    assert(context.lorawan_port_tx[1] == NODE_CHIRPSTACK_TELEMETRY_VERSION);
    assert(!context.last_lorawan_port_confirmed);
    assert(context.last_lorawan_port_ack_timeout_ms ==
           config.lorawan_ack_timeout_s * 1000u);
    assert((app.error_flags & NODE_ERROR_LORAWAN_UPLINK) == 0u);
    assert(context.lorawan_port_tx[12] == 0u);
    assert(context.lorawan_port_tx[13] == 0u);
    assert(context.lorawan_port_tx[14] == 0u);
    assert(context.lorawan_port_tx[15] == 0u);
}

static void test_configured_lorawan_waits_for_join_before_downlink_poll(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    context.power_good = true;

    lorawan_proxy_context_t proxy = {
        .magic = LORAWAN_PROXY_MAGIC,
        .base = &context,
    };
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);
    hal.lorawan_ctx = &proxy;
    hal.lorawan_join = proxy_lorawan_join;
    hal.lorawan_send = proxy_lorawan_send;
    hal.lorawan_receive = proxy_lorawan_receive;

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.app_key_valid = true;
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config.app_key[index] = (uint8_t)(0x50u + index);
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(!app.lorawan_joined);

    context.now_ms = app.next_cycle_ms - 1u;
    node_app_tick(&app);

    assert(proxy.receive_count == 0u);
    assert(proxy.join_count == 0u);
    assert(proxy.send_count == 0u);
}

static void test_unconfigured_lorawan_does_not_block_usb_telemetry(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.environment_temperature_centi_c = 2400;
    context.environment_humidity_centi_pct = 5200;
    context.environment_pressure_pa = 100900;

    lorawan_proxy_context_t proxy = {
        .magic = LORAWAN_PROXY_MAGIC,
        .base = &context,
    };
    node_hal_t hal = make_test_hal(&context);
    hal.lorawan_ctx = &proxy;
    hal.lorawan_join = proxy_lorawan_join;
    hal.lorawan_send = proxy_lorawan_send;
    hal.lorawan_receive = proxy_lorawan_receive;

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].enabled = false;
    /* The default configuration intentionally has no LoRaWAN AppKey. */
    assert(!config.app_key_valid);

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.debug_tx_length = 0u;

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(proxy.join_count == 0u);
    assert(proxy.send_count == 0u);
    assert(proxy.receive_count == 0u);
    assert((app.error_flags & NODE_ERROR_LORAWAN_JOIN) == 0u);
    assert((app.error_flags & NODE_ERROR_LORAWAN_UPLINK) == 0u);
    assert(context.debug_tx_length > 0u);
    assert(!app.cycle_active);
}

static void test_ws302_power_down_failure_blocks_cycle_progress(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = true;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    reset_writes(&context);

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.power_down_prepare_fail = true;
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert((app.error_flags & NODE_ERROR_WS302_READ) != 0u);
    assert((app.error_flags & NODE_ERROR_POWER_CONTROL) != 0u);
    assert(app.low_power_fault_latched);
    assert(app.cycle_active);
    assert(!app.optional_phase_active);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(context.lorawan_send_count == 0u);
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_1_EN, false));
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_3_EN, true));
}

static void test_cycle_mirrors_telemetry_to_debug_uart(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.environment_temperature_centi_c = 2345;
    context.environment_humidity_centi_pct = 5678;
    context.environment_pressure_pa = 100987;
    node_hal_t hal = make_test_hal(&context);
    hal.lorawan_join = NULL;
    hal.lorawan_send = NULL;

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.debug_tx_length = 0u;

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(!app.cycle_active);
    assert(context.debug_tx_length > 0u);
    node_frame_t frame;
    uint8_t payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(context.debug_tx, context.debug_tx_length,
                             NULL, 0u, &frame, payload,
                             sizeof(payload)) == NODE_OK);
    assert(frame.message_type == NODE_MSG_TELEMETRY);
    node_telemetry_t telemetry;
    assert(node_payload_decode_telemetry(payload, frame.payload_length,
                                         &telemetry) == NODE_OK);
    assert(telemetry.temperature_centi_c.valid);
    assert(telemetry.temperature_centi_c.value == 2345);
    assert(telemetry.humidity_centi_pct.valid);
    assert(telemetry.humidity_centi_pct.value == 5678);
    assert(telemetry.pressure_pa.valid);
    assert(telemetry.pressure_pa.value == 100987);
}

static void test_cycle_preserves_last_valid_optional_measurements(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.environment_temperature_centi_c = 2345;
    context.environment_humidity_centi_pct = 5678;
    context.environment_pressure_pa = 100987;
    node_hal_t hal = make_test_hal(&context);
    hal.lorawan_join = NULL;
    hal.lorawan_send = NULL;

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_BMP585].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    app.telemetry.pm1_0_ug_m3_milli = (node_value_i32_t){true, 1200};
    app.telemetry.gas_ppm[NODE_GAS_CO] = (node_value_i32_t){true, 900};

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(!app.cycle_active);
    assert(app.telemetry.pm1_0_ug_m3_milli.valid);
    assert(app.telemetry.pm1_0_ug_m3_milli.value == 1200);
    assert(app.telemetry.gas_ppm[NODE_GAS_CO].valid);
    assert(app.telemetry.gas_ppm[NODE_GAS_CO].value == 900);
}

static void test_debug_telemetry_failure_is_reported_in_cycle(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.environment_temperature_centi_c = 2100;
    context.environment_humidity_centi_pct = 4000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);
    hal.lorawan_join = NULL;
    hal.lorawan_send = NULL;

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_BMP585].enabled = false;
    config.modules[NODE_MODULE_WS302].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.debug_write_fail = true;

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert((app.error_flags & NODE_ERROR_DEBUG_IO) != 0u);
    assert((app.telemetry.error_flags & NODE_ERROR_DEBUG_IO) != 0u);
}

static void test_optional_sdp33_honors_active_window(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.sdp33_present = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_SDP33].enabled = true;
    config.modules[NODE_MODULE_SDP33].warmup_ms = 100u;
    config.modules[NODE_MODULE_SDP33].active_ms = 5000u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    reset_writes(&context);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(context.sensor_i2c_write_count > 0u);
    assert(context.gpio_level[NODE_SIGNAL_SPST_4_INH]);

    context.now_ms = app.optional_read_due_ms;
    node_app_tick(&app);
    assert(context.sensor_i2c_read_count == 1u);
    assert(app.telemetry.sdp33_pressure_pa_milli.valid);
    assert(app.telemetry.sdp33_temperature_centi_c.valid);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(app.optional_measurement_done);
    assert(context.now_ms < app.optional_power_off_due_ms);

    context.now_ms = app.optional_power_off_due_ms;
    node_app_tick(&app);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(has_write(&context, NODE_SIGNAL_SENSOR_3_EN, true));
    assert(has_write(&context, NODE_SIGNAL_SENSOR_3_EN, false));
    assert(!app.cycle_active);
}

static void test_missing_optional_modules_are_not_retried(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.gas_transfer_fail = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.thp_window_s = 1u;
    /* Keep this regression focused on optional-module scheduling. */
    config.modules[NODE_MODULE_WS302].enabled = false;
    for (node_module_id_t module = NODE_MODULE_SPS30;
         module < NODE_MODULE_COUNT;
         ++module) {
        config.modules[module].enabled = true;
        config.modules[module].warmup_ms = 0u;
        config.modules[module].active_ms = 1000u;
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    uint32_t optional_mask =
        (1u << NODE_MODULE_SPS30) |
        (1u << NODE_MODULE_SDP33) |
        (1u << NODE_MODULE_CO) |
        (1u << NODE_MODULE_NO2) |
        (1u << NODE_MODULE_SO2) |
        (1u << NODE_MODULE_EXTRA);
    assert((app.present_modules_mask & optional_mask) == 0u);

    /* Reach the gas runtime path if the presence gate is absent. */
    for (node_gas_id_t gas_id = NODE_GAS_CO;
         gas_id < NODE_GAS_COUNT;
         ++gas_id) {
        app.gas_modules[gas_id].validated_from_manual = true;
        app.gas_modules[gas_id].protocol = NODE_GAS_PROTOCOL_MODBUS_RTU;
    }

    size_t boot_i2c_writes = context.sensor_i2c_write_count;
    size_t boot_i2c_reads = context.sensor_i2c_read_count;
    size_t boot_gas_transfers = context.gas_transfer_count;
    reset_writes(&context);

    for (size_t cycle = 0u; cycle < 2u; ++cycle) {
        context.now_ms = app.next_cycle_ms;
        node_app_tick(&app);
        context.now_ms += 1000u;
        node_app_tick(&app);

        assert(!app.cycle_active);
        assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
        assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
        assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    }

    assert(context.sensor_i2c_write_count == boot_i2c_writes);
    assert(context.sensor_i2c_read_count == boot_i2c_reads);
    assert(context.gas_transfer_count == boot_gas_transfers);
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_2_EN, true));
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_3_EN, true));
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_1_EN, true));
}

static void test_gas_domain_selects_u15_before_power_and_honors_active_window(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_CO].enabled = true;
    config.modules[NODE_MODULE_CO].warmup_ms = 750u;
    config.modules[NODE_MODULE_CO].active_ms = 5000u;
    config.modules[NODE_MODULE_CO].uart_channel = 3u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    size_t boot_gas_reads = context.gas_transfer_count;
    reset_writes(&context);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));

    size_t inhibit_on = first_write(&context, NODE_SIGNAL_SPST_4_INH, true);
    size_t channel_a = first_write(&context, NODE_SIGNAL_SPST_A, false);
    size_t channel_b = first_write(&context, NODE_SIGNAL_SPST_B, false);
    size_t power_on = first_write(&context, NODE_SIGNAL_SENSOR_2_EN, true);
    size_t inhibit_release = first_write(&context, NODE_SIGNAL_SPST_4_INH,
                                         false);
    assert(inhibit_on < channel_a);
    assert(inhibit_on < channel_b);
    assert(channel_a < power_on);
    assert(channel_b < power_on);
    assert(has_write(&context, NODE_SIGNAL_SPST_A, true));
    assert(has_write(&context, NODE_SIGNAL_SPST_B, true));
    assert(power_on < inhibit_release);
    assert(app.optional_read_due_ms == context.now_ms + 750u);

    context.now_ms = app.optional_read_due_ms;
    node_app_tick(&app);
    assert(context.gas_transfer_count == boot_gas_reads + 1u);
    assert(app.telemetry.gas_ppm[NODE_GAS_CO].valid);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(app.optional_measurement_done);
    assert(context.now_ms < app.optional_power_off_due_ms);

    context.now_ms = app.optional_power_off_due_ms;
    node_app_tick(&app);
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(has_write(&context, NODE_SIGNAL_SENSOR_2_EN, false));
    assert(has_write(&context, NODE_SIGNAL_SPST_4_INH, true));
    assert(!app.cycle_active);
}

static void test_gas_waits_500_ms_after_power_up_before_first_request(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_CO].enabled = true;
    config.modules[NODE_MODULE_CO].warmup_ms = 0u;
    config.modules[NODE_MODULE_CO].active_ms = 1000u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    size_t boot_gas_reads = context.gas_transfer_count;

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);

    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(app.optional_read_due_ms == context.now_ms + 500u);

    context.now_ms = app.optional_read_due_ms - 1u;
    node_app_tick(&app);
    assert(context.gas_transfer_count == boot_gas_reads);

    context.now_ms = app.optional_read_due_ms;
    node_app_tick(&app);
    assert(context.gas_transfer_count == boot_gas_reads + 1u);
    assert(app.telemetry.gas_ppm[NODE_GAS_CO].valid);
}

static void test_each_gas_id_uses_its_channel_and_telemetry_slot(void)
{
    static const uint8_t gas_types[] = {
        HUASHENKE_GAS_TYPE_CO,
        HUASHENKE_GAS_TYPE_NO2,
        HUASHENKE_GAS_TYPE_SO2,
        HUASHENKE_GAS_TYPE_EXTRA
    };
    static const bool expected_a[] = {false, false, true, true};
    static const bool expected_b[] = {false, true, false, true};

    for (node_gas_id_t gas_id = NODE_GAS_CO;
         gas_id < NODE_GAS_COUNT;
         ++gas_id) {
        test_hal_context_t context;
        memset(&context, 0, sizeof(context));
        context.power_good = true;
        context.gas_response_type = gas_types[gas_id];
        context.environment_temperature_centi_c = 2000;
        context.environment_humidity_centi_pct = 5000;
        context.environment_pressure_pa = 100000;
        node_hal_t hal = make_test_hal(&context);

        node_config_t config;
        node_config_set_defaults(&config);
        config.probe_on_boot = false;
        disable_all_switched_modules(&config);
        config.thp_window_s = 1u;
        config.modules[NODE_MODULE_WS302].enabled = false;
        config.modules[NODE_MODULE_CO + gas_id].enabled = true;
        config.modules[NODE_MODULE_CO + gas_id].warmup_ms = 0u;
        config.modules[NODE_MODULE_CO + gas_id].active_ms = 1000u;
        config.modules[NODE_MODULE_CO + gas_id].uart_channel = (uint8_t)gas_id;

        node_app_t app;
        assert(node_app_init(&app, &hal, &config) == NODE_OK);
        reset_writes(&context);
        context.now_ms = app.next_cycle_ms;
        node_app_tick(&app);
        context.now_ms += 1000u;
        node_app_tick(&app);
        assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
        assert(app.optional_gas_id == gas_id);

        assert(has_write(&context, NODE_SIGNAL_SPST_A, expected_a[gas_id]));
        assert(has_write(&context, NODE_SIGNAL_SPST_B, expected_b[gas_id]));
        assert(app.optional_read_due_ms ==
               context.now_ms + HUASHENKE_MIN_POWER_STABILIZATION_MS);

        context.now_ms = app.optional_read_due_ms;
        node_app_tick(&app);
        assert(context.gas_transfer_count == 1u);
        assert(app.telemetry.gas_ppm[gas_id].valid);
        assert(app.telemetry.gas_ppm[gas_id].value == 120);
        for (node_gas_id_t other = NODE_GAS_CO;
             other < NODE_GAS_COUNT;
             ++other) {
            if (other != gas_id) {
                assert(!app.telemetry.gas_ppm[other].valid);
            }
        }

        context.now_ms = app.optional_power_off_due_ms;
        node_app_tick(&app);
        assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
        assert(!app.cycle_active);
    }
}

static void test_gas_read_failure_releases_sensor_domain(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_CO].enabled = true;
    config.modules[NODE_MODULE_CO].warmup_ms = 0u;
    config.modules[NODE_MODULE_CO].active_ms = 5000u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    size_t boot_gas_reads = context.gas_transfer_count;
    context.gas_transfer_fail = true;
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(context.gas_transfer_count == boot_gas_reads);

    context.now_ms = app.optional_read_due_ms;
    node_app_tick(&app);

    assert(context.gas_transfer_count == boot_gas_reads);
    assert((app.error_flags & NODE_ERROR_GAS_READ) != 0u);
    assert(has_write(&context, NODE_SIGNAL_SENSOR_2_EN, true));
    assert(has_write(&context, NODE_SIGNAL_SENSOR_2_EN, false));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(!power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(!app.cycle_active);
}

static void test_optional_power_down_failure_blocks_next_job_and_uplink(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.sdp33_present = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_SDP33].enabled = true;
    config.modules[NODE_MODULE_SDP33].warmup_ms = 0u;
    config.modules[NODE_MODULE_SDP33].active_ms = 1000u;
    config.modules[NODE_MODULE_CO].enabled = true;
    config.modules[NODE_MODULE_CO].active_ms = 1000u;
    config.modules[NODE_MODULE_CO].uart_channel = 0u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    reset_writes(&context);

    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(app.optional_module == NODE_MODULE_SDP33);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));

    context.now_ms = app.optional_read_due_ms;
    node_app_tick(&app);
    assert(app.optional_measurement_done);
    assert(app.sdp33.measuring);

    context.power_down_prepare_fail = true;
    context.now_ms = app.optional_power_off_due_ms;
    node_app_tick(&app);

    assert((app.error_flags & NODE_ERROR_POWER_CONTROL) != 0u);
    assert(app.cycle_active);
    assert(app.optional_phase_active);
    assert(app.optional_module == NODE_MODULE_SDP33);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(!app.sdp33.measuring);
    assert(context.gas_transfer_count == 0u);
    assert(context.lorawan_send_count == 0u);
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_2_EN, true));
    assert(!has_write(&context, NODE_SIGNAL_SENSOR_3_EN, false));
}

static void test_sdp33_ina_rejects_fresh_sag(void)
{
    for (unsigned shot = 2; shot <= 3; ++shot) {
        test_hal_context_t context = {.power_good = true, .sdp33_present = true};
        node_hal_t hal = make_test_hal(&context);
        node_config_t config;
        node_config_set_defaults(&config);
        config.probe_on_boot = false;
        disable_all_switched_modules(&config);
        config.thp_window_s = 1;
        config.modules[NODE_MODULE_SDP33].enabled = true;
        config.modules[NODE_MODULE_SDP33].warmup_ms = 0;
        config.modules[NODE_MODULE_SDP33].active_ms = 1000;
        node_app_t app;
        assert(node_app_init(&app, &hal, &config) == NODE_OK);
        context.now_ms = app.next_cycle_ms;
        node_app_tick(&app);
        mock_starts = 0;
        mock_sag_at = shot;
        context.now_ms += 1000u;
        node_app_tick(&app);
        assert(mock_starts == shot);
        assert(context.sensor_i2c_read_count == shot - 2u);
        assert(context.power_good && !context.gpio_level[NODE_SIGNAL_SENSOR_3_EN]);
        assert(!app.telemetry.sdp33_pressure_pa_milli.valid);
        assert((app.error_flags & NODE_ERROR_RAIL_MONITOR) != 0);
        assert(!app.low_power_fault_latched);
        assert(app.power.last_load[2].bus_mv == 3096);
        assert((app.power.rejected_mask & 4u) != 0);
        mock_sag_at = 0;
    }
}

static void test_sdp33_brownout_discards_sample_and_isolates(void)
{
    test_hal_context_t context = {0};
    context.power_good = true;
    context.sdp33_present = true;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_SDP33].enabled = true;
    config.modules[NODE_MODULE_SDP33].warmup_ms = 0u;
    config.modules[NODE_MODULE_SDP33].active_ms = 1000u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(app.optional_measurement_done);
    assert(app.telemetry.sdp33_pressure_pa_milli.valid);

    reset_writes(&context);
    context.power_good = false;
    node_app_tick(&app);

    assert(!app.telemetry.sdp33_pressure_pa_milli.valid);
    assert(!app.telemetry.sdp33_temperature_centi_c.valid);
    assert((app.error_flags & NODE_ERROR_POWER_CONTROL) != 0u);
    assert((app.error_flags & NODE_ERROR_SENSOR_READ) != 0u);
    assert(context.sdp33_stop_attempts == 0u);
    size_t isolate = first_write(&context, NODE_SIGNAL_SENSOR_3_BUS_ISO, true);
    size_t power_off = first_write(&context, NODE_SIGNAL_SENSOR_3_EN, false);
    assert(isolate < power_off && power_off != SIZE_MAX);
    assert(!power_manager_is_active(&app.power, NODE_DOMAIN_SENSOR_3));
    assert(!app.low_power_fault_latched);
}

static void test_sdp33_stop_retry_and_shutdown(unsigned nacks,
                                               bool isolation_fails)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.sdp33_present = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_SDP33].enabled = true;
    config.modules[NODE_MODULE_SDP33].warmup_ms = 0u;
    config.modules[NODE_MODULE_SDP33].active_ms = 1000u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(app.optional_module == NODE_MODULE_SDP33);
    assert(app.optional_measurement_done);
    assert(app.sdp33.measuring);

    reset_writes(&context);
    context.sdp33_stop_nacks_remaining = nacks;
    context.gpio_write_fail = isolation_fails;
    context.gpio_write_fail_signal = NODE_SIGNAL_SENSOR_3_BUS_ISO;
    context.now_ms = app.optional_power_off_due_ms;
    node_app_tick(&app);
    assert(context.sdp33_stop_attempts == (nacks == 1u ? 2u : 3u));
    assert(((app.error_flags & NODE_ERROR_SENSOR_READ) != 0u) == (nacks >= 3u));
    assert(((app.error_flags & NODE_ERROR_SDP33_STOP) != 0u) == (nacks >= 3u));
    assert((app.error_flags & NODE_ERROR_SPS30_STOP) == 0u);
    size_t isolate = first_write(&context, NODE_SIGNAL_SENSOR_3_BUS_ISO, true);
    assert(isolate != SIZE_MAX);
    size_t power_off = first_write(&context, NODE_SIGNAL_SENSOR_3_EN, false);
    if (isolation_fails) {
        assert(power_off == SIZE_MAX);
        assert(app.sdp33.measuring);
        assert(app.optional_module == NODE_MODULE_SDP33);
        assert(power_manager_is_active(&app.power, NODE_DOMAIN_SENSOR_3));
        assert((app.error_flags & NODE_ERROR_POWER_CONTROL) != 0u);
        assert(app.low_power_fault_latched);
        context.enter_stop_count = 0u;
        node_app_sleep_until_next_event(&app);
        assert(context.enter_stop_count == 0u);

        uint8_t response[NODE_DEBUG_FRAME_BYTES];
        size_t length = 0u;
        assert(node_app_build_status(&app, response, sizeof(response), &length) == NODE_OK);
        assert(length != 0u);
    } else {
        assert(power_off != SIZE_MAX && isolate < power_off);
        assert(!app.sdp33.measuring);
        assert(!context.rail_on[NODE_DOMAIN_SENSOR_3]);
        assert(!power_manager_is_active(&app.power, NODE_DOMAIN_SENSOR_3));
        assert((app.error_flags & NODE_ERROR_POWER_CONTROL) == 0u);
        assert(!app.low_power_fault_latched);
    }
}

static void test_sps30_stop_failure_releases_rail_and_continues(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    context.sps30_present = true;
    context.sdp33_present = true;
    context.environment_temperature_centi_c = 2000;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.thp_window_s = 1u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    config.modules[NODE_MODULE_SPS30].enabled = true;
    /*
     * Leave the job in its warm-up state for this tick. The test HAL does not
     * need to model a successful SPS30 measurement to exercise STOP failure.
     */
    config.modules[NODE_MODULE_SPS30].warmup_ms = 100u;
    config.modules[NODE_MODULE_SPS30].active_ms = 1000u;
    config.modules[NODE_MODULE_SDP33].enabled = true;
    config.modules[NODE_MODULE_SDP33].active_ms = 1000u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(app.optional_module == NODE_MODULE_SPS30);
    assert(power_manager_is_enabled(&app.power, NODE_DOMAIN_SENSOR_2));
    assert(app.sps30.measuring);

    reset_writes(&context);
    context.sps30_stop_nacks_remaining = 10u;
    context.now_ms = app.optional_read_due_ms;
    node_app_tick(&app);
    assert(context.sps30_stop_attempts == 3u);
    size_t isolate = first_write(&context, NODE_SIGNAL_SENSOR_2_BUS_ISO, true);
    size_t power_off = first_write(&context, NODE_SIGNAL_SENSOR_2_EN, false);
    assert(isolate != SIZE_MAX && power_off != SIZE_MAX && isolate < power_off);
    assert(!app.sps30.measuring);
    assert(!context.rail_on[NODE_DOMAIN_SENSOR_2]);
    assert(!power_manager_is_active(&app.power, NODE_DOMAIN_SENSOR_2));
    assert((app.error_flags & NODE_ERROR_SENSOR_READ) != 0u);
    assert((app.error_flags & NODE_ERROR_SPS30_STOP) != 0u);
    assert((app.error_flags & NODE_ERROR_SDP33_STOP) == 0u);
    assert((app.error_flags & NODE_ERROR_POWER_CONTROL) == 0u);
    assert(!app.low_power_fault_latched);

    node_app_tick(&app);
    assert(app.optional_module == NODE_MODULE_SDP33);
    assert(context.rail_on[NODE_DOMAIN_SENSOR_3]);
}

static void test_hello_frame(void)
{
    node_hal_t hal;
    board_port_stub_init(&hal);
    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    uint8_t response[64];
    size_t response_length = 0u;
    assert(node_app_build_hello(&app, response, sizeof(response),
                                &response_length) == NODE_OK);
    node_frame_t frame;
    uint8_t payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &frame, payload, sizeof(payload)) == NODE_OK);
    assert(frame.message_type == NODE_MSG_HELLO);
    assert(frame.device_id == 0x42u);
    assert(frame.payload_length == 0u);
}

static void test_lorawan_downlink_ack_echoes_request_sequence(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;
    config.lorawan_ack_timeout_s = 5u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    app.lorawan_joined = 1u;

    node_command_t command = {
        .command = NODE_CMD_NOOP,
        .module = (node_module_id_t)0xFFu
    };
    uint8_t command_payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t command_length = 0u;
    assert(node_payload_encode_command(&command, command_payload,
                                       sizeof(command_payload),
                                       &command_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_COMMAND,
        .flags = 0u,
        .device_id = 0x42u,
        .sequence = 0x55667788u,
        .payload_length = (uint16_t)command_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, command_payload, NULL, 0u,
                             encoded, sizeof(encoded), &encoded_length) == NODE_OK);
    queue_lorawan_bytes(&context, encoded, encoded_length);

    node_app_tick(&app);

    assert(context.lorawan_send_count == 1u);
    assert(!context.last_lorawan_confirmed);
    assert(context.last_lorawan_ack_timeout_ms ==
           config.lorawan_ack_timeout_s * 1000u);
    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(context.lorawan_tx, context.lorawan_tx_length,
                             NULL, 0u, &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_ACK);

    node_ack_t ack;
    assert(node_payload_decode_ack(response_payload,
                                   response_frame.payload_length,
                                   &ack) == NODE_OK);
    assert(ack.original_message_type == NODE_MSG_COMMAND);
    assert(ack.success);
    assert(ack.request_sequence == request.sequence);
}

static void test_lorawan_downlink_config_response_uses_configured_timeout(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;
    config.lorawan_ack_timeout_s = 5u;
    config.app_key_valid = true;
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config.app_key[index] = (uint8_t)(0x50u + index);
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    app.lorawan_joined = 1u;

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_GET_CONFIG,
        .flags = NODE_FRAME_FLAG_ENCRYPTED,
        .device_id = 0x42u,
        .sequence = 0x12345678u,
        .payload_length = 0u
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, NULL, config.app_key,
                             NODE_APP_KEY_BYTES, encoded, sizeof(encoded),
                             &encoded_length) == NODE_OK);
    queue_lorawan_bytes(&context, encoded, encoded_length);

    node_app_tick(&app);

    size_t expected_frame_length = node_frame_encoded_size_for_flags(
        NODE_PAYLOAD_CONFIG_BYTES, NODE_FRAME_FLAG_ENCRYPTED);
    size_t expected_fragments =
        node_lorawan_fragment_count(expected_frame_length);
    assert(expected_fragments == 8u);
    assert(context.lorawan_send_count == expected_fragments);
    assert(context.lorawan_tx_fragment_count == expected_fragments);
    assert(context.last_lorawan_ack_timeout_ms ==
           config.lorawan_ack_timeout_s * 1000u);

    node_lorawan_reassembler_t reassembler;
    node_lorawan_reassembler_reset(&reassembler);
    uint8_t reconstructed[NODE_DEBUG_FRAME_BYTES];
    size_t reconstructed_length = 0u;
    bool complete = false;
    for (size_t index = 0u; index < expected_fragments; ++index) {
        node_status_t fragment_status = node_lorawan_reassembler_accept(
            &reassembler, context.lorawan_tx_fragments[index],
            context.lorawan_tx_fragment_lengths[index],
            100u + (uint32_t)index, reconstructed, sizeof(reconstructed),
            &reconstructed_length, &complete);
        assert(fragment_status ==
               (index + 1u == expected_fragments ? NODE_OK
                                                  : NODE_ERR_NOT_FOUND));
        assert(complete == (index + 1u == expected_fragments));
    }

    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(reconstructed, reconstructed_length,
                             config.app_key, NODE_APP_KEY_BYTES,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_CONFIG);
    node_config_t decoded;
    assert(node_payload_decode_config(response_payload,
                                      response_frame.payload_length,
                                      &decoded) == NODE_OK);
    assert(memcmp(&decoded, &config, sizeof(decoded)) == 0);
}

static void test_config_ack_uses_old_identity_key_and_request_sequence(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);

    node_config_t old_config;
    node_config_set_defaults(&old_config);
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        old_config.device_id[index] = (uint8_t)(0x10u + index);
    }
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        old_config.app_key[index] = (uint8_t)(0x20u + index);
    }
    old_config.app_key_valid = true;

    node_app_t app;
    assert(node_app_init(&app, &hal, &old_config) == NODE_OK);
    app.lorawan_joined = 1u;

    node_config_t new_config = old_config;
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        new_config.device_id[index] = (uint8_t)(0x80u + index);
    }
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        new_config.app_key[index] = (uint8_t)(0xA0u + index);
    }

    uint8_t config_payload[NODE_PAYLOAD_CONFIG_BYTES];
    size_t config_length = 0u;
    assert(node_payload_encode_config(&new_config, config_payload,
                                      sizeof(config_payload),
                                      &config_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_CONFIG,
        .flags = NODE_FRAME_FLAG_ENCRYPTED,
        .device_id = 0x1716151413121110ULL,
        .sequence = 0x10203040u,
        .payload_length = (uint16_t)config_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, config_payload, old_config.app_key,
                             NODE_APP_KEY_BYTES, encoded, sizeof(encoded),
                             &encoded_length) == NODE_OK);

    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    assert(node_app_handle_frame(&app, encoded, encoded_length, response,
                                 sizeof(response), &response_length) == NODE_OK);
    assert(memcmp(&app.config, &new_config, sizeof(new_config)) == 0);

    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(response, response_length, old_config.app_key,
                             NODE_APP_KEY_BYTES, &response_frame,
                             response_payload, sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_ACK);
    assert(response_frame.device_id == request.device_id);

    node_ack_t ack;
    assert(node_payload_decode_ack(response_payload,
                                   response_frame.payload_length,
                                   &ack) == NODE_OK);
    assert(ack.original_message_type == NODE_MSG_CONFIG);
    assert(ack.success);
    assert(ack.request_sequence == request.sequence);
}

static size_t encode_config_request(const node_config_t *encryption_config,
                                    const node_config_t *new_config,
                                    uint32_t sequence,
                                    uint8_t *encoded,
                                    size_t encoded_capacity)
{
    assert(encryption_config != NULL);
    assert(new_config != NULL);
    assert(encoded != NULL);

    uint8_t payload[NODE_PAYLOAD_CONFIG_BYTES];
    size_t payload_length = 0u;
    assert(node_payload_encode_config(new_config, payload, sizeof(payload),
                                      &payload_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_CONFIG,
        .flags = NODE_FRAME_FLAG_ENCRYPTED,
        .device_id = 0u,
        .sequence = sequence,
        .payload_length = (uint16_t)payload_length
    };
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, payload, encryption_config->app_key,
                             NODE_APP_KEY_BYTES, encoded, encoded_capacity,
                             &encoded_length) == NODE_OK);
    return encoded_length;
}

static void set_test_identity(node_config_t *config,
                              uint8_t device_id_base,
                              uint8_t app_key_base)
{
    assert(config != NULL);
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        config->device_id[index] = (uint8_t)(device_id_base + index);
    }
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config->app_key[index] = (uint8_t)(app_key_base + index);
    }
    config->app_key_valid = true;
}

static void test_lorawan_config_identity_persists_across_reboot(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t old_config;
    node_config_set_defaults(&old_config);
    set_test_identity(&old_config, 0x10u, 0x20u);

    node_app_t app;
    assert(node_app_init(&app, &hal, &old_config) == NODE_OK);
    app.lorawan_joined = 1u;

    node_config_t new_config = old_config;
    for (size_t index = 0u; index < NODE_DEVICE_ID_BYTES; ++index) {
        new_config.device_id[index] = (uint8_t)(0x80u + index);
    }
    new_config.report_interval_s = 120u;

    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = encode_config_request(
        &old_config, &new_config, 0x10203040u, encoded, sizeof(encoded));
    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               response, sizeof(response), &response_length) == NODE_OK);
    assert(memcmp(&app.config, &new_config, sizeof(new_config)) == 0);
    assert(!app.config_dirty);

    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(response, response_length, old_config.app_key,
                             NODE_APP_KEY_BYTES, &response_frame,
                             response_payload, sizeof(response_payload)) == NODE_OK);
    node_ack_t ack;
    assert(node_payload_decode_ack(response_payload,
                                   response_frame.payload_length,
                                   &ack) == NODE_OK);
    assert(ack.success);

    /*
     * The AppKey is intentionally unchanged here. The old CONFIG frame must
     * still be rejected by the new replay identity domain, even though it can
     * be decrypted with the same key.
     */
    response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               response, sizeof(response), &response_length) == NODE_ERR_STATE);
    assert(response_length == 0u);

    node_app_t rebooted;
    assert(node_app_init(&rebooted, &hal, &old_config) == NODE_OK);
    assert(memcmp(&rebooted.config, &new_config, sizeof(new_config)) == 0);

    /*
     * Simulate a torn cross-partition commit by writing an older config after
     * the replay identity has already moved to the new identity. Boot must
     * reject the mismatch instead of starting an authenticated session.
     */
    assert(nor_flash_save_config(&rebooted.nor, &old_config) == NODE_OK);
    node_app_t mismatched;
    assert(node_app_init(&mismatched, &hal, &old_config) == NODE_OK);
    assert(!mismatched.lorawan_security_ready);
    assert((mismatched.error_flags & NODE_ERROR_NOR_LOG) != 0u);
}

static void test_lorawan_config_identity_save_failure_rolls_back(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t old_config;
    node_config_set_defaults(&old_config);
    set_test_identity(&old_config, 0x30u, 0x40u);

    node_app_t app;
    assert(node_app_init(&app, &hal, &old_config) == NODE_OK);
    node_config_t new_config = old_config;
    set_test_identity(&new_config, 0xB0u, 0xC0u);

    /* Seed a known-good old configuration record before fault injection. */
    assert(node_app_apply_config(&app, &old_config) == NODE_OK);
    assert(node_app_save_config(&app) == NODE_OK);

    /*
     * The replay record is appended before the CONFIG record is erased, so
     * failing the next erase targets configuration persistence specifically.
     */
    nor_context.fail_erase_count = 1u;
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = encode_config_request(
        &old_config, &new_config, 0x55667788u, encoded, sizeof(encoded));
    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               response, sizeof(response), &response_length) == NODE_OK);
    assert(memcmp(&app.config, &old_config, sizeof(old_config)) == 0);
    assert(!app.config_dirty);

    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(response, response_length, old_config.app_key,
                             NODE_APP_KEY_BYTES, &response_frame,
                             response_payload, sizeof(response_payload)) == NODE_OK);
    node_ack_t ack;
    assert(node_payload_decode_ack(response_payload,
                                   response_frame.payload_length,
                                   &ack) == NODE_OK);
    assert(!ack.success);
    assert(ack.error_code == (uint8_t)(-NODE_ERR_IO));

    /*
     * Replay state is restored to the pre-request snapshot, so the same
     * request can be retried after a transient NOR erase failure.
     */
    response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               response, sizeof(response), &response_length) == NODE_OK);
    assert(memcmp(&app.config, &new_config, sizeof(new_config)) == 0);
    assert(!app.config_dirty);

    node_app_t rebooted;
    assert(node_app_init(&rebooted, &hal, &old_config) == NODE_OK);
    assert(memcmp(&rebooted.config, &new_config, sizeof(new_config)) == 0);
}

static void test_debug_config_identity_requires_explicit_save(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t old_config;
    node_config_set_defaults(&old_config);
    set_test_identity(&old_config, 0x50u, 0x60u);

    node_app_t app;
    assert(node_app_init(&app, &hal, &old_config) == NODE_OK);
    node_config_t new_config = old_config;
    set_test_identity(&new_config, 0xD0u, 0xE0u);

    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = encode_config_request(
        &old_config, &new_config, 0x01020304u, encoded, sizeof(encoded));
    assert(node_app_handle_frame(&app, encoded, encoded_length, NULL, 0u,
                                 NULL) == NODE_OK);
    assert(memcmp(&app.config, &new_config, sizeof(new_config)) == 0);
    assert(app.config_dirty);

    node_app_t rebooted;
    assert(node_app_init(&rebooted, &hal, &old_config) == NODE_OK);
    assert(memcmp(&rebooted.config, &old_config, sizeof(old_config)) == 0);
}

static void test_lorawan_downlink_accepts_maximum_encrypted_config(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t old_config;
    node_config_set_defaults(&old_config);
    old_config.app_key_valid = true;
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        old_config.app_key[index] = (uint8_t)(0x30u + index);
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &old_config) == NODE_OK);
    app.lorawan_joined = 1u;

    node_config_t new_config = old_config;
    new_config.report_interval_s = 120u;
    uint8_t config_payload[NODE_PAYLOAD_CONFIG_BYTES];
    size_t config_length = 0u;
    assert(node_payload_encode_config(&new_config, config_payload,
                                      sizeof(config_payload),
                                      &config_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_CONFIG,
        .flags = NODE_FRAME_FLAG_ENCRYPTED,
        .device_id = 0u,
        .sequence = 0xCAFEBABEu,
        .payload_length = (uint16_t)config_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, config_payload, old_config.app_key,
                             NODE_APP_KEY_BYTES, encoded, sizeof(encoded),
                             &encoded_length) == NODE_OK);
    assert(encoded_length == node_frame_encoded_size_for_flags(
                                 config_length, NODE_FRAME_FLAG_ENCRYPTED));
    assert(encoded_length > NODE_FRAME_HEADER_BYTES + NODE_MAX_PAYLOAD_BYTES +
                              NODE_FRAME_CRC_BYTES);
    queue_lorawan_bytes(&context, encoded, encoded_length);

    node_app_tick(&app);

    assert(context.lorawan_send_count == 1u);
    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(context.lorawan_tx, context.lorawan_tx_length,
                             old_config.app_key, NODE_APP_KEY_BYTES,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_ACK);
    node_ack_t ack;
    assert(node_payload_decode_ack(response_payload,
                                   response_frame.payload_length,
                                   &ack) == NODE_OK);
    assert(ack.original_message_type == NODE_MSG_CONFIG);
    assert(ack.request_sequence == request.sequence);
    assert(ack.success);
}

static void test_lorawan_security_persists_replay_and_tx_state(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;
    config.app_key_valid = true;
    for (size_t index = 0u; index < NODE_APP_KEY_BYTES; ++index) {
        config.app_key[index] = (uint8_t)(0x70u + index);
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.lorawan_security_ready);

    node_command_t command = {
        .command = NODE_CMD_SET_MODULE,
        .module = NODE_MODULE_SDP33,
        .enabled = true,
        .interval_s = 300u,
        .warmup_ms = 100u,
        .active_ms = 1000u
    };
    uint8_t command_payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t command_length = 0u;
    assert(node_payload_encode_command(&command, command_payload,
                                       sizeof(command_payload),
                                       &command_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_COMMAND,
        .flags = NODE_FRAME_FLAG_ENCRYPTED,
        .device_id = 0x42u,
        .sequence = 100u,
        .payload_length = (uint16_t)command_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, command_payload, config.app_key,
                             NODE_APP_KEY_BYTES, encoded, sizeof(encoded),
                             &encoded_length) == NODE_OK);

    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               response, sizeof(response), &response_length) == NODE_OK);
    assert(app.config.modules[NODE_MODULE_SDP33].enabled);

    response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               response, sizeof(response), &response_length) == NODE_ERR_STATE);
    assert(response_length == 0u);

    uint8_t hello[NODE_DEBUG_FRAME_BYTES];
    size_t hello_length = 0u;
    assert(node_app_build_hello(&app, hello, sizeof(hello), &hello_length) ==
           NODE_OK);
    node_frame_t first_hello;
    uint8_t hello_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(hello, hello_length, config.app_key,
                             NODE_APP_KEY_BYTES, &first_hello, hello_payload,
                             sizeof(hello_payload)) == NODE_OK);

    /*
     * Recreate the app over the same NOR image. The old downlink is still
     * rejected and the next TX reservation starts after the burned block.
     */
    node_app_t rebooted;
    assert(node_app_init(&rebooted, &hal, &app.config) == NODE_OK);
    assert(rebooted.lorawan_security_ready);
    response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &rebooted, NODE_FRAME_SOURCE_LORAWAN, encoded,
               encoded_length, response, sizeof(response),
               &response_length) == NODE_ERR_STATE);

    size_t reboot_hello_length = 0u;
    assert(node_app_build_hello(&rebooted, hello, sizeof(hello),
                                &reboot_hello_length) == NODE_OK);
    node_frame_t second_hello;
    assert(node_frame_decode(hello, reboot_hello_length, config.app_key,
                             NODE_APP_KEY_BYTES, &second_hello,
                             hello_payload, sizeof(hello_payload)) == NODE_OK);
    assert(second_hello.sequence > first_hello.sequence);
}

static void test_lorawan_plaintext_state_change_requires_app_key(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    uint32_t next_cycle_before = app.next_cycle_ms;

    node_command_t command = {
        .command = NODE_CMD_FORCE_SAMPLE
    };
    uint8_t payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t payload_length = 0u;
    assert(node_payload_encode_command(&command, payload, sizeof(payload),
                                       &payload_length) == NODE_OK);
    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_COMMAND,
        .flags = 0u,
        .device_id = 0x42u,
        .sequence = 1u,
        .payload_length = (uint16_t)payload_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);

    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               NULL, 0u, NULL) == NODE_ERR_NOT_CONFIGURED);
    assert(app.next_cycle_ms == next_cycle_before);
}

static void test_lorawan_plaintext_state_change_rejected_with_configured_key(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t config;
    node_config_set_defaults(&config);
    set_test_identity(&config, 0x10u, 0x20u);

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.lorawan_security_ready);

    node_module_schedule_t schedule_before =
        app.config.modules[NODE_MODULE_SDP33];
    node_command_t command = {
        .command = NODE_CMD_SET_MODULE,
        .module = NODE_MODULE_SDP33,
        .enabled = !schedule_before.enabled,
        .interval_s = 17u,
        .warmup_ms = 250u,
        .active_ms = 750u
    };
    uint8_t payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t payload_length = 0u;
    assert(node_payload_encode_command(&command, payload, sizeof(payload),
                                       &payload_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_COMMAND,
        .flags = 0u,
        .device_id = 0x1716151413121110ULL,
        .sequence = 100u,
        .payload_length = (uint16_t)payload_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);

    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    assert(node_app_handle_frame_from_source(
               &app, NODE_FRAME_SOURCE_LORAWAN, encoded, encoded_length,
               response, sizeof(response), &response_length) ==
           NODE_ERR_INVALID);
    assert(response_length == 0u);
    assert(memcmp(&app.config.modules[NODE_MODULE_SDP33], &schedule_before,
                  sizeof(schedule_before)) == 0);
}

static void test_force_sample_makes_enabled_modules_due(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.power_good = true;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    disable_all_switched_modules(&config);
    config.modules[NODE_MODULE_SDP33].enabled = true;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.now_ms = 12345u;
    app.next_cycle_ms = context.now_ms + 60000u;

    uint32_t previous_due[NODE_MODULE_COUNT];
    for (node_module_id_t module = 0u;
         module < NODE_MODULE_COUNT;
         ++module) {
        previous_due[module] = context.now_ms + 1000u + (uint32_t)module;
        app.module_next_due_ms[module] = previous_due[module];
    }

    node_command_t command = {
        .command = NODE_CMD_FORCE_SAMPLE
    };
    uint8_t command_payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t command_length = 0u;
    assert(node_payload_encode_command(&command, command_payload,
                                       sizeof(command_payload),
                                       &command_length) == NODE_OK);
    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_COMMAND,
        .device_id = 0u,
        .sequence = 1u,
        .payload_length = (uint16_t)command_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, command_payload, NULL, 0u,
                             encoded, sizeof(encoded),
                             &encoded_length) == NODE_OK);
    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    assert(node_app_handle_frame(&app, encoded, encoded_length,
                                 response, sizeof(response),
                                 &response_length) == NODE_OK);
    assert(response_length > 0u);
    assert(app.next_cycle_ms == context.now_ms);

    for (node_module_id_t module = 0u;
         module < NODE_MODULE_COUNT;
         ++module) {
        if (app.config.modules[module].enabled) {
            assert(app.module_next_due_ms[module] == context.now_ms);
        } else {
            assert(app.module_next_due_ms[module] == previous_due[module]);
        }
    }
}

static void test_nor_security_ab_rotation_and_fail_closed(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    nor_flash_t flash;
    assert(nor_flash_init(&flash, &hal) == NODE_OK);
    assert(nor_flash_probe(&flash) == NODE_OK);

    uint32_t first_sequence = 0u;
    for (uint32_t expected = 1u; expected <= 17u; ++expected) {
        assert(nor_flash_reserve_tx_sequences(
                   &flash, 1u, &first_sequence) == NODE_OK);
        assert(first_sequence == expected);
    }
    assert(flash.security_active_partition == NOR_PART_SECURITY_B);

    nor_flash_t rebooted;
    assert(nor_flash_init(&rebooted, &hal) == NODE_OK);
    assert(nor_flash_probe(&rebooted) == NODE_OK);
    assert(!rebooted.security_state_fault);
    assert(nor_flash_reserve_tx_sequences(
               &rebooted, 1u, &first_sequence) == NODE_OK);
    assert(first_sequence == 18u);

    rebooted.security_next_tx_sequence = UINT32_MAX;
    assert(nor_flash_reserve_tx_sequences(
               &rebooted, 1u, &first_sequence) == NODE_ERR_FULL);

    /*
     * A damaged security record must never make the scanner restart at
     * sequence one. With no other valid A/B copy, the safe result is a
     * fail-closed security fault.
     */
    nor_test_init(&nor_context);
    nor_flash_t damaged;
    assert(nor_flash_init(&damaged, &hal) == NODE_OK);
    assert(nor_flash_probe(&damaged) == NODE_OK);
    assert(nor_flash_reserve_tx_sequences(
               &damaged, 1u, &first_sequence) == NODE_OK);
    nor_context.memory[damaged.partitions[NOR_PART_SECURITY_A].start] ^= 0x01u;
    nor_flash_t recovered;
    assert(nor_flash_init(&recovered, &hal) == NODE_OK);
    assert(nor_flash_probe(&recovered) == NODE_OK);
    assert(recovered.security_state_fault);
    assert(nor_flash_reserve_tx_sequences(
               &recovered, 1u, &first_sequence) == NODE_ERR_STATE);
}

static void test_nor_downlink_sequence_wrap_is_rejected(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    nor_flash_t flash;
    assert(nor_flash_init(&flash, &hal) == NODE_OK);
    assert(nor_flash_probe(&flash) == NODE_OK);
    assert(nor_flash_set_downlink_identity(&flash, 0x12345678u,
                                           UINT32_MAX) == NODE_OK);

    assert(nor_flash_accept_downlink_sequence(
               &flash, 0x12345678u, 0u) == NODE_ERR_FULL);
    assert(flash.security_last_downlink_sequence == UINT32_MAX);
}

static void test_data_responses_echo_request_sequence(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    uint8_t payload[NODE_MAX_PAYLOAD_BYTES];
    size_t response_length = 0u;
    size_t payload_length = 0u;

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_GET_CONFIG,
        .flags = 0u,
        .device_id = 0x42u,
        .sequence = 0x12345678u,
        .payload_length = 0u
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    assert(node_frame_encode(&request, NULL, NULL, 0u, encoded,
                             sizeof(encoded), &payload_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, payload_length, response,
                                 sizeof(response), &response_length) == NODE_OK);
    node_frame_t response_frame;
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, payload, sizeof(payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_CONFIG);
    assert(response_frame.sequence == request.sequence);

    request.message_type = NODE_MSG_POWER_SNAPSHOT;
    unsigned starts = mock_starts;
    assert(node_frame_encode(&request, NULL, NULL, 0u, encoded,
                             sizeof(encoded), &payload_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, payload_length, response,
                                 sizeof(response), &response_length) == NODE_OK);
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, payload, sizeof(payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_POWER_SNAPSHOT);
    assert(response_frame.payload_length == 72 && payload[0] == 1);
    assert(mock_starts == starts);
    assert(node_app_handle_frame_from_source(&app, NODE_FRAME_SOURCE_LORAWAN,
        encoded, payload_length, response, sizeof(response), &response_length) ==
        NODE_ERR_UNSUPPORTED);

    node_command_t command = {
        .command = NODE_CMD_REQUEST_STATUS,
        .module = NODE_MODULE_BMP585
    };
    assert(node_payload_encode_command(&command, payload, sizeof(payload),
                                       &payload_length) == NODE_OK);
    request.message_type = NODE_MSG_COMMAND;
    request.sequence = 0x9ABCDEF0u;
    request.payload_length = (uint16_t)payload_length;
    assert(node_frame_encode(&request, payload, NULL, 0u, encoded,
                             sizeof(encoded), &response_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, response_length, response,
                                 sizeof(response), &response_length) == NODE_OK);
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, payload, sizeof(payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_STATUS);
    assert(response_frame.sequence == request.sequence);
}

static void test_log_read_dispatch_and_wire_limit(void)
{
    test_hal_context_t context;
    nor_test_context_t nor_context;
    memset(&context, 0, sizeof(context));
    nor_test_init(&nor_context);
    node_hal_t hal = make_secure_test_hal(&context, &nor_context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(app.nor_ready);
    assert(!app.internal_log_ready);

    uint8_t record[NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES];
    for (size_t index = 0u; index < sizeof(record); ++index) {
        record[index] = (uint8_t)(index ^ 0x5Au);
    }
    assert(nor_flash_append(&app.nor, 7u, 1700000500u, record,
                            (uint16_t)sizeof(record)) == NODE_OK);

    node_log_read_request_t log_request = {
        .source = NODE_LOG_SOURCE_NOR,
        .cursor = 0u
    };
    uint8_t request_payload[NODE_PAYLOAD_LOG_READ_REQUEST_BYTES];
    size_t request_payload_length = 0u;
    assert(node_payload_encode_log_read_request(
               &log_request, request_payload, sizeof(request_payload),
               &request_payload_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_LOG_READ_REQUEST,
        .flags = 0u,
        .device_id = 0x42u,
        .sequence = 0x10203040u,
        .payload_length = (uint16_t)request_payload_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, request_payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);

    uint8_t response[NODE_DEBUG_FRAME_BYTES];
    size_t response_length = 0u;
    assert(node_app_handle_frame(&app, encoded, encoded_length, response,
                                 sizeof(response), &response_length) == NODE_OK);

    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_LOG_PAGE);
    assert(response_frame.sequence == request.sequence);

    node_log_page_t page;
    assert(node_payload_decode_log_page(response_payload,
                                        response_frame.payload_length,
                                        &page) == NODE_OK);
    assert(page.source == NODE_LOG_SOURCE_NOR);
    assert(!page.end_of_log);
    assert(page.next_cursor == 1u);
    assert(page.sequence == 0u);
    assert(page.timestamp_or_sequence == 1700000500u);
    assert(page.type == 7u);
    assert(page.length == sizeof(record));
    assert(memcmp(page.payload, record, sizeof(record)) == 0);

    log_request.cursor = 1u;
    assert(node_payload_encode_log_read_request(
               &log_request, request_payload, sizeof(request_payload),
               &request_payload_length) == NODE_OK);
    request.sequence += 1u;
    request.payload_length = (uint16_t)request_payload_length;
    assert(node_frame_encode(&request, request_payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, encoded_length, response,
                                 sizeof(response), &response_length) == NODE_OK);
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(node_payload_decode_log_page(response_payload,
                                        response_frame.payload_length,
                                        &page) == NODE_OK);
    assert(page.end_of_log);
    assert(page.next_cursor == 1u);
    assert(page.length == 0u);

    log_request.cursor = UINT32_MAX;
    assert(node_payload_encode_log_read_request(
               &log_request, request_payload, sizeof(request_payload),
               &request_payload_length) == NODE_OK);
    request.sequence += 1u;
    assert(node_frame_encode(&request, request_payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, encoded_length, response,
                                 sizeof(response), &response_length) == NODE_OK);
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(node_payload_decode_log_page(response_payload,
                                        response_frame.payload_length,
                                        &page) == NODE_OK);
    assert(page.end_of_log);
    assert(page.next_cursor == UINT32_MAX);
    assert(page.length == 0u);

    log_request.source = NODE_LOG_SOURCE_INTERNAL_FLASH;
    log_request.cursor = 0u;
    assert(node_payload_encode_log_read_request(
               &log_request, request_payload, sizeof(request_payload),
               &request_payload_length) == NODE_OK);
    request.sequence += 1u;
    assert(node_frame_encode(&request, request_payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, encoded_length, response,
                                 sizeof(response), &response_length) ==
           NODE_OK);
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_NACK);
    node_ack_t ack;
    assert(node_payload_decode_ack(response_payload,
                                   response_frame.payload_length, &ack) ==
           NODE_OK);
    assert(ack.original_message_type == NODE_MSG_LOG_READ_REQUEST);
    assert(!ack.success);
    assert(ack.error_code == (uint8_t)(-NODE_ERR_NOT_CONFIGURED));

    internal_test_context_t internal_context;
    memset(&internal_context, 0, sizeof(internal_context));
    memset(internal_context.memory, 0xFF, sizeof(internal_context.memory));
    node_hal_t internal_hal = make_internal_test_hal(&internal_context,
                                                     &nor_context);
    assert(internal_flash_log_init(&app.internal_log, &internal_hal, 0u, 256u,
                                   sizeof(internal_context.memory)) == NODE_OK);
    uint8_t internal_record[] = {0x31u, 0x41u, 0x59u};
    assert(internal_flash_log_append(&app.internal_log, 12u, 1700000510u,
                                     internal_record,
                                     sizeof(internal_record)) == NODE_OK);
    app.internal_log_ready = true;
    size_t internal_programs_before_read = internal_context.program_count;
    size_t internal_erases_before_read = internal_context.erase_count;
    size_t nor_programs_before_read = nor_context.program_count;
    size_t nor_erases_before_read = nor_context.erase_count;

    log_request.source = NODE_LOG_SOURCE_INTERNAL_FLASH;
    log_request.cursor = 0u;
    assert(node_payload_encode_log_read_request(
               &log_request, request_payload, sizeof(request_payload),
               &request_payload_length) == NODE_OK);
    request.sequence += 1u;
    request.payload_length = (uint16_t)request_payload_length;
    assert(node_frame_encode(&request, request_payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, encoded_length, response,
                                 sizeof(response), &response_length) == NODE_OK);
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_LOG_PAGE);
    assert(response_frame.sequence == request.sequence);
    assert(node_payload_decode_log_page(response_payload,
                                        response_frame.payload_length,
                                        &page) == NODE_OK);
    assert(page.source == NODE_LOG_SOURCE_INTERNAL_FLASH);
    assert(!page.end_of_log);
    assert(page.next_cursor == 1u);
    assert(page.sequence == 0u);
    assert(page.timestamp_or_sequence == 1700000510u);
    assert(page.type == 12u);
    assert(page.length == sizeof(internal_record));
    assert(memcmp(page.payload, internal_record, sizeof(internal_record)) == 0);
    assert(internal_context.program_count == internal_programs_before_read);
    assert(internal_context.erase_count == internal_erases_before_read);
    assert(nor_context.program_count == nor_programs_before_read);
    assert(nor_context.erase_count == nor_erases_before_read);

    log_request.source = NODE_LOG_SOURCE_NOR;
    log_request.cursor = 1u;
    uint8_t oversized[NODE_PAYLOAD_LOG_PAGE_MAX_RECORD_BYTES + 1u];
    memset(oversized, 0xA5, sizeof(oversized));
    assert(nor_flash_append(&app.nor, 8u, 1700000501u, oversized,
                            (uint16_t)sizeof(oversized)) == NODE_OK);
    assert(node_payload_encode_log_read_request(
               &log_request, request_payload, sizeof(request_payload),
               &request_payload_length) == NODE_OK);
    request.sequence += 1u;
    assert(node_frame_encode(&request, request_payload, NULL, 0u, encoded,
                             sizeof(encoded), &encoded_length) == NODE_OK);
    assert(node_app_handle_frame(&app, encoded, encoded_length, response,
                                 sizeof(response), &response_length) ==
           NODE_OK);
    assert(node_frame_decode(response, response_length, NULL, 0u,
                             &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_NACK);
    assert(node_payload_decode_ack(response_payload,
                                   response_frame.payload_length, &ack) ==
           NODE_OK);
    assert(ack.original_message_type == NODE_MSG_LOG_READ_REQUEST);
    assert(!ack.success);
    assert(ack.error_code == (uint8_t)(-NODE_ERR_UNSUPPORTED));
}

static void test_config_dirty_persistence(void)
{
    nor_test_context_t context;
    nor_test_init(&context);
    node_hal_t hal = make_nor_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    assert(!app.config_dirty);

    node_config_t updated = app.config;
    updated.report_interval_s = 120u;
    updated.modules[NODE_MODULE_SDP33].enabled = true;
    assert(node_app_apply_config(&app, &updated) == NODE_OK);
    assert(app.config.report_interval_s == 120u);
    assert(app.config.modules[NODE_MODULE_SDP33].enabled);
    assert(app.config_dirty);

    assert(node_app_save_config(&app) == NODE_OK);
    assert(!app.config_dirty);
}

static void test_live_report_interval_rebases_after_active_cycle(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.environment_temperature_centi_c = 2200;
    context.environment_humidity_centi_pct = 5000;
    context.environment_pressure_pa = 100000;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.probe_on_boot = false;
    config.report_interval_s = 60u;
    config.thp_window_s = 1u;
    config.thp_sample_period_ms = 1000u;
    config.modules[NODE_MODULE_WS302].enabled = false;
    for (node_module_id_t module = NODE_MODULE_SPS30;
         module < NODE_MODULE_COUNT;
         ++module) {
        config.modules[module].enabled = false;
    }

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.now_ms = app.next_cycle_ms;
    node_app_tick(&app);
    assert(app.cycle_active);
    assert(app.thp_window_active);

    node_config_t updated = app.config;
    updated.report_interval_s = 5u;
    assert(node_app_apply_config(&app, &updated) == NODE_OK);
    assert(app.report_schedule_rebase_pending);

    context.now_ms += 1000u;
    node_app_tick(&app);
    assert(!app.cycle_active);
    assert(!app.report_schedule_rebase_pending);
    assert(app.next_cycle_ms == context.now_ms + 5000u);
}

static void test_synced_time_advances_from_monotonic_tick(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);

    assert(node_app_set_time(&app, 1770000000ULL) == NODE_OK);
    context.now_ms = 2500u;
    node_app_tick(&app);
    assert(app.time.time_valid);
    assert(app.time.epoch_s == 1770000002ULL);

    context.now_ms = 2999u;
    node_app_tick(&app);
    assert(app.time.epoch_s == 1770000002ULL);

    context.now_ms = 3500u;
    node_app_tick(&app);
    assert(app.time.epoch_s == 1770000003ULL);
}

static void test_debug_service_status_response(void)
{
    test_hal_context_t context;
    memset(&context, 0, sizeof(context));
    context.debug_rx_chunk_limit = 23u;
    node_hal_t hal = make_test_hal(&context);

    node_config_t config;
    node_config_set_defaults(&config);
    config.device_id[0] = 0x42u;
    config.modules[NODE_MODULE_WS302].enabled = false;

    node_app_t app;
    assert(node_app_init(&app, &hal, &config) == NODE_OK);
    context.debug_tx_length = 0u;

    node_command_t command = {
        .command = NODE_CMD_REQUEST_STATUS,
        .module = NODE_MODULE_BMP585
    };
    uint8_t command_payload[NODE_PAYLOAD_COMMAND_BYTES];
    size_t command_length = 0u;
    assert(node_payload_encode_command(&command, command_payload,
                                       sizeof(command_payload),
                                       &command_length) == NODE_OK);

    node_frame_t request = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_COMMAND,
        .flags = 0u,
        .device_id = 0x42u,
        .sequence = 9u,
        .payload_length = (uint16_t)command_length
    };
    uint8_t encoded[NODE_DEBUG_FRAME_BYTES];
    size_t encoded_length = 0u;
    assert(node_frame_encode(&request, command_payload, NULL, 0u,
                             encoded, sizeof(encoded), &encoded_length) == NODE_OK);
    queue_debug_bytes(&context, encoded, encoded_length);

    /*
     * The test HAL intentionally delivers a frame in multiple chunks. This
     * exercises the same incremental parser used by a DMA or interrupt UART.
     */
    node_app_tick(&app);
    assert(context.debug_tx_length == 0u);
    node_app_tick(&app);
    assert(context.debug_tx_length == 0u);
    node_app_tick(&app);
    assert(context.debug_tx_length > 0u);

    node_frame_t response_frame;
    uint8_t response_payload[NODE_MAX_PAYLOAD_BYTES];
    assert(node_frame_decode(context.debug_tx, context.debug_tx_length,
                             NULL, 0u, &response_frame, response_payload,
                             sizeof(response_payload)) == NODE_OK);
    assert(response_frame.message_type == NODE_MSG_STATUS);

    node_status_snapshot_t status;
    assert(node_payload_decode_status(response_payload,
                                      response_frame.payload_length,
                                      &status) == NODE_OK);
    assert(response_payload[0] == 2u && response_payload[1] == 8u && response_payload[2] == 0u);
    assert(status.firmware_version_major == NODE_SYSTEM_VERSION_MAJOR);
    assert(status.firmware_version_minor == NODE_SYSTEM_VERSION_MINOR);
    assert(status.firmware_version_patch == NODE_SYSTEM_VERSION_PATCH);
    assert(status.device_id == 0x42u);
    assert(status.power_domain_mask == 0u);
    assert(!status.config_dirty);
}

int main(void)
{
    test_protocol_round_trip();
    test_ack_decoder_rejects_inconsistent_error_codes();
    test_telemetry_round_trip();
    test_status_round_trip();
    test_command_semantic_validation();
    test_power_sequence();
    test_boot_all_off_ignores_floating_power_good();
    test_power_manager_reports_gpio_failure();
    test_power_manager_requires_settle_barrier_for_sensor_3();
    test_power_manager_keeps_rail_on_after_isolation_failure();
    test_power_manager_aborts_u15_sequence_after_inhibit_failure();
    test_power_manager_does_not_cut_power_after_prepare_failure();
    test_power_manager_preserves_unknown_state_after_poweroff_failure();
    test_mx25r6435_transaction_lifecycle();
    test_nor_flash_uses_mx25r6435_backend();
    test_flash_persistence_and_migration();
    test_flash_migration_recovers_after_reset_before_clear();
    test_flash_migration_does_not_rescan_history_per_record();
    test_nor_migration_requires_valid_payload();
    test_nor_log_cursor_skips_invalid_slots_across_ab();
    test_nor_log_cursor_empty_and_payload_bounds();
    test_nor_config_low_write_policy();
    test_nor_append_verifies_programmed_record();
    test_internal_sequence_wrap();
    test_boot_state_and_probe();
    test_requested_default_profile_is_enabled();
    test_no_system_power_keeps_usb_service_state_safe();
    test_boot_probe_discovers_devices_and_turns_domains_off();
    test_boot_probe_maps_detected_gas_type_to_logical_module();
    test_boot_probe_shutdown_failures_latch_and_stop_following_domains();
    test_bmp585_driver_forced_sample();
    test_app_uses_bmp585_for_environment_window();
    test_app_uses_optional_sht40_for_humidity();
    test_detected_sht40_read_failure_is_reported();
    test_environment_success_clears_previous_read_error();
    test_app_runs_a_60_second_serialized_cycle();
    test_ws302_interval_runs_independently_when_report_is_idle();
    test_ws302_success_clears_previous_read_error();
    test_ws302_retries_a_legal_startup_zero();
    test_ws302_accepts_bounded_final_zero();
    test_ws302_honors_minimum_active_window();
    test_app_uses_dedicated_lorawan_context();
    test_cycle_sends_chirpstack_summary_on_port_three();
    test_configured_lorawan_waits_for_join_before_downlink_poll();
    test_unconfigured_lorawan_does_not_block_usb_telemetry();
    test_ws302_power_down_failure_blocks_cycle_progress();
    test_cycle_mirrors_telemetry_to_debug_uart();
    test_cycle_preserves_last_valid_optional_measurements();
    test_debug_telemetry_failure_is_reported_in_cycle();
    test_optional_sdp33_honors_active_window();
    test_missing_optional_modules_are_not_retried();
    test_gas_domain_selects_u15_before_power_and_honors_active_window();
    test_gas_waits_500_ms_after_power_up_before_first_request();
    test_each_gas_id_uses_its_channel_and_telemetry_slot();
    test_gas_read_failure_releases_sensor_domain();
    test_optional_power_down_failure_blocks_next_job_and_uplink();
    test_sdp33_stop_retry_and_shutdown(1u, false);
    test_sdp33_ina_rejects_fresh_sag();
    test_sdp33_brownout_discards_sample_and_isolates();
    test_sdp33_stop_retry_and_shutdown(10u, false);
    test_sdp33_stop_retry_and_shutdown(10u, true);
    test_sps30_stop_failure_releases_rail_and_continues();
    test_hello_frame();
    test_lorawan_downlink_ack_echoes_request_sequence();
    test_lorawan_downlink_config_response_uses_configured_timeout();
    test_config_ack_uses_old_identity_key_and_request_sequence();
    test_lorawan_config_identity_persists_across_reboot();
    test_lorawan_config_identity_save_failure_rolls_back();
    test_debug_config_identity_requires_explicit_save();
    test_lorawan_downlink_accepts_maximum_encrypted_config();
    test_lorawan_security_persists_replay_and_tx_state();
    test_lorawan_plaintext_state_change_requires_app_key();
    test_lorawan_plaintext_state_change_rejected_with_configured_key();
    test_force_sample_makes_enabled_modules_due();
    test_nor_security_ab_rotation_and_fail_closed();
    test_nor_downlink_sequence_wrap_is_rejected();
    test_data_responses_echo_request_sequence();
    test_log_read_dispatch_and_wire_limit();
    test_config_dirty_persistence();
    test_live_report_interval_rebases_after_active_cycle();
    test_synced_time_advances_from_monotonic_tick();
    test_debug_service_status_response();
    puts("sensor_node_core_tests: PASS");
    return 0;
}
