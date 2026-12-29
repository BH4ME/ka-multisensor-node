#include "mx25r6435.h"

#include <string.h>

enum {
    MX25R6435_CMD_READ = 0x03u,
    MX25R6435_CMD_READ_STATUS = 0x05u,
    MX25R6435_CMD_WRITE_ENABLE = 0x06u,
    MX25R6435_CMD_PAGE_PROGRAM = 0x02u,
    MX25R6435_CMD_SECTOR_ERASE = 0x20u,
    MX25R6435_CMD_RELEASE_POWER_DOWN = 0xABu,
    MX25R6435_CMD_DEEP_POWER_DOWN = 0xB9u
};

enum {
    MX25R6435_STATUS_WIP = 1u << 0,
    MX25R6435_STATUS_WEL = 1u << 1
};

static bool mx25r6435_handle_is_valid(const mx25r6435_t *flash)
{
    return flash != NULL && flash->hal != NULL &&
           flash->hal->spi_transfer != NULL;
}

static void notify_event(mx25r6435_t *flash,
                         mx25r6435_event_t event,
                         node_status_t status)
{
    if (flash == NULL) {
        return;
    }
    flash->last_status = status;
    if (flash->event_callback != NULL) {
        flash->event_callback(flash->event_context, event, status,
                              flash->status_register);
    }
}

static int spi_transfer(mx25r6435_t *flash,
                        const uint8_t *tx,
                        uint8_t *rx,
                        size_t length)
{
    if (!mx25r6435_handle_is_valid(flash) || tx == NULL || rx == NULL ||
        length == 0u) {
        return -1;
    }
    return flash->hal->spi_transfer(flash->hal->ctx, NODE_SPI_1, tx, rx,
                                    length);
}

static bool address_range_is_valid(uint32_t address, size_t length)
{
    return length > 0u && address < MX25R6435_TOTAL_BYTES &&
           length <= (size_t)(MX25R6435_TOTAL_BYTES - address);
}

static bool jedec_id_is_present(const uint8_t *jedec_id)
{
    bool all_zero = true;
    bool all_ff = true;
    for (size_t index = 0u; index < MX25R6435_JEDEC_ID_BYTES; ++index) {
        all_zero = all_zero && jedec_id[index] == 0u;
        all_ff = all_ff && jedec_id[index] == 0xFFu;
    }
    return !all_zero && !all_ff;
}

static node_status_t power_down_raw(mx25r6435_t *flash)
{
    uint8_t tx[1] = {MX25R6435_CMD_DEEP_POWER_DOWN};
    uint8_t rx[1] = {0u};
    node_status_t status = spi_transfer(flash, tx, rx, sizeof(tx)) == 0
                               ? NODE_OK
                               : NODE_ERR_IO;
    flash->state = status == NODE_OK ? MX25R6435_STATE_DEEP_POWER_DOWN
                                     : MX25R6435_STATE_ERROR;
    notify_event(flash, MX25R6435_EVENT_POWER_DOWN, status);
    return status;
}

static node_status_t wake_raw(mx25r6435_t *flash)
{
    uint8_t tx[4] = {
        MX25R6435_CMD_RELEASE_POWER_DOWN, 0u, 0u, 0u
    };
    uint8_t rx[sizeof(tx)] = {0u};
    node_status_t status = spi_transfer(flash, tx, rx, sizeof(tx)) == 0
                               ? NODE_OK
                               : NODE_ERR_IO;
    if (status == NODE_OK && flash->hal->delay_ms != NULL) {
        flash->hal->delay_ms(flash->hal->ctx, 1u);
    }
    flash->state = status == NODE_OK ? MX25R6435_STATE_READY
                                     : MX25R6435_STATE_ERROR;
    notify_event(flash, MX25R6435_EVENT_WAKE, status);
    return status;
}

static node_status_t read_status_raw(mx25r6435_t *flash,
                                     uint8_t *status_register)
{
    uint8_t tx[2] = {MX25R6435_CMD_READ_STATUS, 0u};
    uint8_t rx[sizeof(tx)] = {0u};
    if (status_register == NULL) {
        return NODE_ERR_INVALID;
    }
    if (spi_transfer(flash, tx, rx, sizeof(tx)) != 0) {
        flash->state = MX25R6435_STATE_ERROR;
        notify_event(flash, MX25R6435_EVENT_STATUS_READ, NODE_ERR_IO);
        return NODE_ERR_IO;
    }
    *status_register = rx[1];
    flash->status_register = rx[1];
    notify_event(flash, MX25R6435_EVENT_STATUS_READ, NODE_OK);
    return NODE_OK;
}

static node_status_t wait_ready_raw(mx25r6435_t *flash,
                                     uint32_t timeout_ms)
{
    const uint32_t poll_ms = MX25R6435_POLL_INTERVAL_MS;
    uint32_t elapsed_ms = 0u;
    uint32_t start_ms = flash->hal->millis != NULL
                            ? flash->hal->millis(flash->hal->ctx)
                            : 0u;

    while (true) {
        uint8_t status_register = 0u;
        node_status_t status = read_status_raw(flash, &status_register);
        if (status != NODE_OK) {
            notify_event(flash, MX25R6435_EVENT_WAIT_READY, status);
            return status;
        }
        if ((status_register & MX25R6435_STATUS_WIP) == 0u) {
            flash->state = MX25R6435_STATE_READY;
            notify_event(flash, MX25R6435_EVENT_WAIT_READY, NODE_OK);
            return NODE_OK;
        }
        flash->state = MX25R6435_STATE_BUSY;
        if (elapsed_ms >= timeout_ms) {
            flash->last_status = NODE_ERR_TIMEOUT;
            notify_event(flash, MX25R6435_EVENT_WAIT_READY,
                         NODE_ERR_TIMEOUT);
            return NODE_ERR_TIMEOUT;
        }
        if (flash->hal->delay_ms != NULL) {
            flash->hal->delay_ms(flash->hal->ctx, poll_ms);
        }
        if (flash->hal->millis != NULL) {
            uint32_t measured_ms =
                flash->hal->millis(flash->hal->ctx) - start_ms;
            /*
             * Keep a software fallback when millis() is available but the
             * adapter does not advance it while no delay callback is present.
             */
            elapsed_ms = measured_ms > elapsed_ms
                             ? measured_ms
                             : elapsed_ms + poll_ms;
        } else {
            elapsed_ms += poll_ms;
        }
    }
}

static node_status_t begin_transaction(mx25r6435_t *flash)
{
    node_status_t status = wake_raw(flash);
    if (status != NODE_OK) {
        return status;
    }
    return wait_ready_raw(flash, MX25R6435_DEFAULT_READY_TIMEOUT_MS);
}

static node_status_t finish_transaction(mx25r6435_t *flash,
                                         node_status_t operation_status)
{
    node_status_t power_down_status = power_down_raw(flash);
    if (operation_status != NODE_OK) {
        flash->last_status = operation_status;
        return operation_status;
    }
    flash->last_status = power_down_status;
    return power_down_status;
}

static node_status_t write_enable(mx25r6435_t *flash)
{
    uint8_t tx[1] = {MX25R6435_CMD_WRITE_ENABLE};
    uint8_t rx[1] = {0u};
    uint8_t status_register = 0u;
    if (spi_transfer(flash, tx, rx, sizeof(tx)) != 0) {
        return NODE_ERR_IO;
    }
    if (read_status_raw(flash, &status_register) != NODE_OK) {
        return NODE_ERR_IO;
    }
    return (status_register & MX25R6435_STATUS_WEL) != 0u
               ? NODE_OK
               : NODE_ERR_STATE;
}

node_status_t mx25r6435_init(mx25r6435_t *flash, node_hal_t *hal)
{
    if (flash == NULL || hal == NULL || hal->spi_transfer == NULL) {
        return NODE_ERR_INVALID;
    }
    memset(flash, 0, sizeof(*flash));
    flash->hal = hal;
    flash->state = MX25R6435_STATE_DEEP_POWER_DOWN;
    flash->last_status = NODE_OK;
    return NODE_OK;
}

node_status_t mx25r6435_set_event_callback(mx25r6435_t *flash,
                                            mx25r6435_event_callback_t callback,
                                            void *context)
{
    if (!mx25r6435_handle_is_valid(flash)) {
        return NODE_ERR_INVALID;
    }
    flash->event_callback = callback;
    flash->event_context = context;
    return NODE_OK;
}

node_status_t mx25r6435_probe(mx25r6435_t *flash)
{
    if (!mx25r6435_handle_is_valid(flash)) {
        return NODE_ERR_INVALID;
    }
    flash->present = false;
    node_status_t status = begin_transaction(flash);
    if (status == NODE_OK) {
        uint8_t tx[4] = {0x9Fu, 0u, 0u, 0u};
        uint8_t rx[sizeof(tx)] = {0u};
        if (spi_transfer(flash, tx, rx, sizeof(tx)) != 0) {
            status = NODE_ERR_IO;
        } else {
            memcpy(flash->jedec_id, &rx[1], sizeof(flash->jedec_id));
            flash->present = jedec_id_is_present(flash->jedec_id);
            status = flash->present ? NODE_OK : NODE_ERR_NOT_FOUND;
        }
    }
    notify_event(flash, MX25R6435_EVENT_PROBE, status);
    return finish_transaction(flash, status);
}

node_status_t mx25r6435_read(mx25r6435_t *flash,
                             uint32_t address,
                             uint8_t *data,
                             size_t length)
{
    if (!mx25r6435_handle_is_valid(flash) || data == NULL ||
        !address_range_is_valid(address, length)) {
        return NODE_ERR_INVALID;
    }

    node_status_t status = begin_transaction(flash);
    size_t offset = 0u;
    while (status == NODE_OK && offset < length) {
        size_t chunk = length - offset;
        if (chunk > MX25R6435_PAGE_BYTES) {
            chunk = MX25R6435_PAGE_BYTES;
        }
        uint8_t tx[4u + MX25R6435_PAGE_BYTES] = {0u};
        uint8_t rx[sizeof(tx)] = {0u};
        uint32_t current_address = address + (uint32_t)offset;
        tx[0] = MX25R6435_CMD_READ;
        tx[1] = (uint8_t)(current_address >> 16u);
        tx[2] = (uint8_t)(current_address >> 8u);
        tx[3] = (uint8_t)current_address;
        if (spi_transfer(flash, tx, rx, 4u + chunk) != 0) {
            status = NODE_ERR_IO;
            break;
        }
        memcpy(data + offset, &rx[4], chunk);
        offset += chunk;
    }
    notify_event(flash, MX25R6435_EVENT_READ, status);
    return finish_transaction(flash, status);
}

node_status_t mx25r6435_program(mx25r6435_t *flash,
                                uint32_t address,
                                const uint8_t *data,
                                size_t length)
{
    if (!mx25r6435_handle_is_valid(flash) || data == NULL ||
        !address_range_is_valid(address, length)) {
        return NODE_ERR_INVALID;
    }

    node_status_t status = begin_transaction(flash);
    size_t offset = 0u;
    while (status == NODE_OK && offset < length) {
        uint32_t current_address = address + (uint32_t)offset;
        size_t page_offset = current_address % MX25R6435_PAGE_BYTES;
        size_t chunk = MX25R6435_PAGE_BYTES - page_offset;
        if (chunk > length - offset) {
            chunk = length - offset;
        }

        status = write_enable(flash);
        if (status != NODE_OK) {
            break;
        }

        uint8_t tx[4u + MX25R6435_PAGE_BYTES] = {0u};
        uint8_t rx[sizeof(tx)] = {0u};
        tx[0] = MX25R6435_CMD_PAGE_PROGRAM;
        tx[1] = (uint8_t)(current_address >> 16u);
        tx[2] = (uint8_t)(current_address >> 8u);
        tx[3] = (uint8_t)current_address;
        memcpy(&tx[4], data + offset, chunk);
        flash->state = MX25R6435_STATE_BUSY;
        if (spi_transfer(flash, tx, rx, 4u + chunk) != 0) {
            status = NODE_ERR_IO;
            break;
        }
        status = wait_ready_raw(flash, MX25R6435_DEFAULT_READY_TIMEOUT_MS);
        offset += chunk;
    }
    notify_event(flash, MX25R6435_EVENT_PROGRAM, status);
    return finish_transaction(flash, status);
}

node_status_t mx25r6435_erase_sector(mx25r6435_t *flash,
                                     uint32_t address)
{
    if (!mx25r6435_handle_is_valid(flash) ||
        address % MX25R6435_SECTOR_BYTES != 0u ||
        !address_range_is_valid(address, MX25R6435_SECTOR_BYTES)) {
        return NODE_ERR_INVALID;
    }

    node_status_t status = begin_transaction(flash);
    if (status == NODE_OK) {
        status = write_enable(flash);
    }
    if (status == NODE_OK) {
        uint8_t tx[4] = {
            MX25R6435_CMD_SECTOR_ERASE,
            (uint8_t)(address >> 16u),
            (uint8_t)(address >> 8u),
            (uint8_t)address
        };
        uint8_t rx[sizeof(tx)] = {0u};
        flash->state = MX25R6435_STATE_BUSY;
        if (spi_transfer(flash, tx, rx, sizeof(tx)) != 0) {
            status = NODE_ERR_IO;
        } else {
            status = wait_ready_raw(flash, MX25R6435_DEFAULT_READY_TIMEOUT_MS);
        }
    }
    notify_event(flash, MX25R6435_EVENT_ERASE_SECTOR, status);
    return finish_transaction(flash, status);
}

node_status_t mx25r6435_power_down(mx25r6435_t *flash)
{
    if (!mx25r6435_handle_is_valid(flash)) {
        return NODE_ERR_INVALID;
    }
    if (flash->state == MX25R6435_STATE_BUSY) {
        node_status_t status =
            wait_ready_raw(flash, MX25R6435_DEFAULT_READY_TIMEOUT_MS);
        if (status != NODE_OK) {
            (void)power_down_raw(flash);
            return status;
        }
    }
    return power_down_raw(flash);
}

mx25r6435_state_t mx25r6435_get_state(const mx25r6435_t *flash)
{
    return flash == NULL ? MX25R6435_STATE_UNINITIALIZED : flash->state;
}

bool mx25r6435_is_busy(const mx25r6435_t *flash)
{
    return flash != NULL && flash->state == MX25R6435_STATE_BUSY;
}
