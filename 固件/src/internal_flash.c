#include "internal_flash.h"

#include <limits.h>
#include <string.h>

#include "nor_flash.h"
#include "protocol.h"

_Static_assert(sizeof(internal_flash_record_header_t) == 20u,
               "internal Flash record header layout changed");
_Static_assert(INTERNAL_FLASH_RECORD_PAYLOAD_BYTES <= UINT16_MAX,
               "internal Flash payload length must fit the wire field");

static bool is_erased(const uint8_t *data, size_t length)
{
    for (size_t index = 0u; index < length; ++index) {
        if (data[index] != 0xFFu) {
            return false;
        }
    }
    return true;
}

static bool valid_header(const internal_flash_record_header_t *header)
{
    return header != NULL &&
           header->magic == INTERNAL_FLASH_RECORD_MAGIC &&
           header->length > 0u &&
           header->length <= INTERNAL_FLASH_RECORD_PAYLOAD_BYTES &&
           header->reserved == 0xFFFFu;
}

static uint32_t record_end(const internal_flash_log_t *log)
{
    return log->base_address + log->record_capacity;
}

static node_status_t read_record(const internal_flash_log_t *log,
                                 uint32_t address,
                                 internal_flash_record_header_t *header,
                                 uint8_t *record)
{
    if (log == NULL || header == NULL || record == NULL ||
        log->hal == NULL || log->hal->flash_read == NULL ||
        address < log->base_address ||
        address > record_end(log) - INTERNAL_FLASH_RECORD_BYTES ||
        (address - log->base_address) % INTERNAL_FLASH_RECORD_BYTES != 0u) {
        return NODE_ERR_INVALID;
    }
    if (log->hal->flash_read(log->hal->ctx, address, record,
                             INTERNAL_FLASH_RECORD_BYTES) != 0) {
        return NODE_ERR_IO;
    }
    memcpy(header, record, sizeof(*header));
    if (!valid_header(header) ||
        node_crc16(record + sizeof(*header), header->length) != header->crc) {
        return NODE_ERR_CRC;
    }
    return NODE_OK;
}

node_status_t internal_flash_log_init(internal_flash_log_t *log,
                                      node_hal_t *hal,
                                      uint32_t base_address,
                                      uint32_t page_size,
                                      uint32_t capacity)
{
    if (log == NULL || hal == NULL || hal->flash_program == NULL ||
        hal->flash_read == NULL || hal->flash_erase_page == NULL ||
        page_size == 0u || capacity < page_size ||
        capacity % page_size != 0u ||
        base_address % page_size != 0u ||
        capacity > UINT32_MAX - base_address) {
        return NODE_ERR_INVALID;
    }
    memset(log, 0, sizeof(*log));
    log->hal = hal;
    log->base_address = base_address;
    log->page_size = page_size;
    log->capacity = capacity;
    /* Keep only complete records; the final partial tail is never programmed. */
    log->record_capacity =
        capacity - (capacity % INTERNAL_FLASH_RECORD_BYTES);
    if (log->record_capacity < INTERNAL_FLASH_RECORD_BYTES) {
        return NODE_ERR_INVALID;
    }
    log->next_address = base_address;
    log->flush_address = base_address;
    log->next_sequence = 0u;
    log->clear_pending = false;
    for (uint32_t address = base_address;
         address < record_end(log);
         address += INTERNAL_FLASH_RECORD_BYTES) {
        uint8_t record[INTERNAL_FLASH_RECORD_BYTES];
        internal_flash_record_header_t header;
        if (hal->flash_read(hal->ctx, address, record,
                            sizeof(record)) != 0) {
            return NODE_ERR_IO;
        }
        if (is_erased(record, sizeof(header))) {
            break;
        }
        memcpy(&header, record, sizeof(header));
        if (!valid_header(&header) ||
            node_crc16(record + sizeof(header), header.length) !=
                header.crc) {
            /*
             * A reset can leave one partially programmed slot. Preserve all
             * preceding records, but never program over the damaged slot.
             * A successful NOR migration will erase the whole region.
             */
            log->append_blocked = true;
            break;
        }
        log->next_address = address + INTERNAL_FLASH_RECORD_BYTES;
        log->next_sequence = header.sequence == UINT32_MAX
                                 ? 0u
                                 : header.sequence + 1u;
    }
    log->ready = true;
    return NODE_OK;
}

node_status_t internal_flash_log_append(internal_flash_log_t *log,
                                        uint16_t type,
                                        uint32_t timestamp_or_sequence,
                                        const uint8_t *data,
                                        uint16_t length)
{
    if (log == NULL || !log->ready || data == NULL || length == 0u ||
        length > INTERNAL_FLASH_RECORD_PAYLOAD_BYTES) {
        return NODE_ERR_INVALID;
    }
    if (internal_flash_log_full(log)) {
        return NODE_ERR_FULL;
    }

    uint8_t record[INTERNAL_FLASH_RECORD_BYTES];
    memset(record, 0xFF, sizeof(record));
    internal_flash_record_header_t header = {
        .magic = INTERNAL_FLASH_RECORD_MAGIC,
        .type = type,
        .length = length,
        .sequence = log->next_sequence,
        .timestamp_or_sequence = timestamp_or_sequence,
        .crc = node_crc16(data, length),
        .reserved = 0xFFFFu
    };
    memcpy(record, &header, sizeof(header));
    memcpy(record + sizeof(header), data, length);
    if (log->hal->flash_program(log->hal->ctx, log->next_address,
                                 record, sizeof(record)) != 0) {
        /*
         * The HAL may have programmed only part of the slot before reporting
         * an error. Block further writes until the batch is migrated/erased.
         */
        log->append_blocked = true;
        return NODE_ERR_IO;
    }
    log->next_address += INTERNAL_FLASH_RECORD_BYTES;
    log->next_sequence = header.sequence == UINT32_MAX
                             ? 0u
                             : header.sequence + 1u;
    return NODE_OK;
}

bool internal_flash_log_full(const internal_flash_log_t *log)
{
    return log == NULL || !log->ready ||
           log->append_blocked ||
           log->clear_pending ||
           log->next_address >= record_end(log);
}

node_status_t internal_flash_log_read(const internal_flash_log_t *log,
                                      uint32_t address,
                                      internal_flash_record_header_t *header,
                                      uint8_t *payload,
                                      size_t payload_capacity)
{
    if (log == NULL || !log->ready || header == NULL ||
        address < log->base_address ||
        address > record_end(log) - INTERNAL_FLASH_RECORD_BYTES ||
        (address - log->base_address) % INTERNAL_FLASH_RECORD_BYTES != 0u ||
        log->hal->flash_read == NULL) {
        return NODE_ERR_INVALID;
    }
    uint8_t record[INTERNAL_FLASH_RECORD_BYTES];
    node_status_t status = read_record(log, address, header, record);
    if (status != NODE_OK) {
        return status;
    }
    if (header->length > payload_capacity ||
        (header->length > 0u && payload == NULL)) {
        return NODE_ERR_INVALID;
    }
    memcpy(payload, record + sizeof(*header), header->length);
    return NODE_OK;
}

node_status_t internal_flash_log_clear(internal_flash_log_t *log)
{
    if (log == NULL || !log->ready || log->hal->flash_erase_page == NULL) {
        return NODE_ERR_INVALID;
    }
    /*
     * Erase from high to low so an interrupted clear leaves the valid prefix
     * contiguous for reboot-time recovery.
     */
    log->clear_pending = true;
    uint32_t page_count = log->capacity / log->page_size;
    for (uint32_t page = page_count; page > 0u; --page) {
        uint32_t address = log->base_address + (page - 1u) * log->page_size;
        if (log->hal->flash_erase_page(log->hal->ctx, address) != 0) {
            return NODE_ERR_IO;
        }
    }
    log->next_address = log->base_address;
    log->flush_address = log->base_address;
    log->next_sequence = 0u;
    log->append_blocked = false;
    log->clear_pending = false;
    return NODE_OK;
}

static bool nor_record_matches_internal(
    const nor_record_header_t *nor_record,
    const internal_flash_record_header_t *internal_record)
{
    return nor_record != NULL && internal_record != NULL &&
           nor_record->reserved ==
               nor_flash_internal_marker(internal_record->sequence) &&
           nor_record->type == internal_record->type &&
           nor_record->length == internal_record->length &&
           nor_record->timestamp_or_sequence ==
               internal_record->timestamp_or_sequence &&
           nor_record->crc == internal_record->crc;
}

static void recover_flush_address(internal_flash_log_t *log,
                                   struct nor_flash *nor)
{
    if (log == NULL || nor == NULL || log->next_address == log->base_address) {
        return;
    }

    nor_record_header_t latest_internal;
    bool found = false;
    if (nor_flash_find_latest_internal_record(nor, &latest_internal, &found) !=
            NODE_OK ||
        !found) {
        return;
    }

    uint8_t record[INTERNAL_FLASH_RECORD_BYTES];
    for (uint32_t address = log->base_address;
         address < log->next_address;
         address += INTERNAL_FLASH_RECORD_BYTES) {
        internal_flash_record_header_t header;
        if (read_record(log, address, &header, record) != NODE_OK) {
            break;
        }
        if (nor_record_matches_internal(&latest_internal, &header)) {
            log->flush_address = address + INTERNAL_FLASH_RECORD_BYTES;
        }
    }
}

node_status_t internal_flash_log_flush_to_nor(internal_flash_log_t *log,
                                               struct nor_flash *nor)
{
    if (log == NULL || nor == NULL || !log->ready) {
        return NODE_ERR_INVALID;
    }
    if (log->flush_address < log->base_address ||
        log->flush_address > log->next_address ||
        (log->flush_address - log->base_address) %
                INTERNAL_FLASH_RECORD_BYTES != 0u) {
        return NODE_ERR_STATE;
    }
    if (log->clear_pending) {
        return internal_flash_log_clear(log);
    }
    if (log->flush_address == log->next_address &&
        !log->append_blocked) {
        return NODE_OK;
    }

    recover_flush_address(log, nor);

    uint8_t payload[INTERNAL_FLASH_RECORD_PAYLOAD_BYTES];
    for (uint32_t address = log->flush_address;
         address < log->next_address;
         address += INTERNAL_FLASH_RECORD_BYTES) {
        internal_flash_record_header_t header;
        node_status_t status = internal_flash_log_read(log, address, &header,
                                                        payload, sizeof(payload));
        if (status != NODE_OK) {
            return status;
        }
        status = nor_flash_append_from_internal(
            nor, header.type, header.sequence, header.timestamp_or_sequence,
            payload, header.length);
        if (status != NODE_OK) {
            return status;
        }
        log->flush_address = address + INTERNAL_FLASH_RECORD_BYTES;
    }
    log->clear_pending = true;
    return internal_flash_log_clear(log);
}
